"""Real-export numerical and FSM/ROS payload checks; no ROS graph or robot connection."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from common.robot_data import RobotData
from FSM.fsm_base import FSMStateName
from policy.zero.fsm_zero import FSMStateZero
from .fsm_instant_track import FSMStateINSTANTTRACK, ROOT
from .runtime import Runtime, observation, rotation, stationary_goal
from .reference import MotionReference, InstantPlaylist


class InstantTrackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runtime = Runtime(ROOT/'policy/instant_track/model/ckpt_438000')

    def setUp(self):
        self.stdout = contextlib.redirect_stdout(io.StringIO())
        self.stdout.__enter__()
        self.addCleanup(self.stdout.__exit__, None, None, None)
        self.rd = RobotData()
        self.rd.control_dt_ = .01
        self.rd.q_a_s_[-29:] = self.runtime.default[self.runtime.policy_to_serial]
        zero = FSMStateZero(self.rd)
        self.rd.joint_kp_s_[:] = zero.kp_pos_
        self.rd.joint_kd_s_[:] = zero.kd_pos_
        self.state = FSMStateINSTANTTRACK(self.rd, runtime=self.runtime)
        idle = self.state.idle_reference
        self.rd.q_a_s_[-29:] = idle.q[0, self.runtime.policy_to_serial]
        self.rd.imu_data_[:3] = Rotation.from_quat(idle.quat[0, [1,2,3,0]]).as_euler('xyz')[::-1]
        self.state.on_enter()

    def ready(self):
        for _ in range(201):
            self.reach_reference()
            self.state.run(self.rd.control_flag)
        self.assertEqual(self.state.phase, 'IDLE')

    def reach_reference(self):
        q, _, _, quat = self.state.playlist.sample(self.state.elapsed)
        self.rd.q_a_s_[-29:] = q[0, self.runtime.policy_to_serial]
        self.rd.imu_data_[:3] = Rotation.from_quat(quat[0, [1,2,3,0]]).as_euler('xyz')[::-1]

    def event(self, command):
        flag = self.rd.control_flag
        flag.motion_command = command
        flag.motion_event_id += 1
        self.state.run(flag)

    def test_original_training_observation_and_torch_policy_vectors(self):
        r = self.runtime
        with np.load(r.export/'validation.npz', allow_pickle=False) as vectors:
            for i, frame in enumerate(vectors['frame']):
                ref = r.motions[int(vectors['motion'][i])]
                actual = observation(vectors['q'][i], vectors['dq'][i], vectors['omega'][i],
                                     vectors['quat'][i], vectors['previous'][i], r.default, ref['root_R'][frame])
                np.testing.assert_allclose(actual, vectors['obs'][i], rtol=1e-5, atol=1e-6)
                action, target = r.infer(vectors['history'][i], ref['goal'][frame])
                np.testing.assert_allclose(action, vectors['action'][i], rtol=2e-5, atol=2e-5)
                np.testing.assert_allclose(target, r.default+r.scale*vectors['action'][i], atol=1e-5)
        self.assertEqual(r.manifest['iteration'], 438000)
        self.assertTrue(r.manifest['reference_residual'])

    def test_heading_alignment_and_six_dimensional_rotation_layout(self):
        R = Rotation.from_euler('xyz', [.1, -.2, .3]).as_matrix()
        ref = Rotation.from_euler('xyz', [-.2, .1, .8]).as_matrix()
        yaw = Rotation.from_euler('z', 1.3).as_matrix()
        quat = lambda mat: Rotation.from_matrix(mat).as_quat()[[3, 0, 1, 2]]
        q = self.runtime.default
        a = observation(q, q*0, np.ones(3), quat(R), q*0, q, ref)
        b = observation(q, q*0, np.ones(3), quat(yaw@R), q*0, q, yaw@ref)
        np.testing.assert_allclose(a, b, atol=1e-6)
        np.testing.assert_allclose(a[-6:], (R.T@ref)[:, :2].reshape(6), atol=1e-6)

    def test_stationary_goal_has_zero_motion_and_repeated_pose(self):
        R = Rotation.from_euler('xyz', [.1, -.2, .8]).as_matrix()
        q = self.runtime.motions[0]['q'][0]
        goal = stationary_goal(q, R).reshape(10, 73)
        expected_R = Rotation.from_euler('z', -.8).as_matrix() @ R
        np.testing.assert_allclose(goal[:, 3:9], np.tile(expected_R[:, :2].reshape(6), (10, 1)), atol=1e-7)
        np.testing.assert_allclose(goal[:, 15:44], np.tile(q, (10, 1)), atol=1e-7)
        np.testing.assert_array_equal(goal[:, :3], 0)
        np.testing.assert_array_equal(goal[:, 9:15], 0)
        np.testing.assert_array_equal(goal[:, 44:], 0)

    def test_pd_limit_recomputed_on_hold_ticks_without_changing_raw_action(self):
        self.ready()
        self.event('play')
        s, r = self.state, self.runtime
        s.run(self.rd.control_flag)
        raw = s.last_action.copy()
        s.raw_target = np.full(29, 100.)
        self.rd.q_dot_a_s_[-29:] = np.linspace(-1, 1, 29)
        s.run(self.rd.control_flag)  # held inference tick
        q, dq = self.rd.get_joint_pos(), self.rd.get_joint_vel()
        tau = self.rd.joint_kp_s_*(self.rd.q_d_s_[-29:]-q)-self.rd.joint_kd_s_*dq
        np.testing.assert_allclose(tau, r.effort[r.policy_to_serial], atol=1e-5)
        np.testing.assert_array_equal(raw, s.last_action)
        self.assertTrue(np.all(s.raw_target == 100.))

    def test_play_requires_support_pose_and_upright_tilt(self):
        self.ready()
        self.rd.q_a_s_[6] += 1.
        self.event('play')
        self.assertEqual(self.state.phase, 'IDLE')
        self.reach_reference()
        self.rd.imu_data_[2] += 1.
        self.event('play')
        self.assertEqual(self.state.phase, 'IDLE')
        self.reach_reference()
        # Arm residuals are expected under a live policy and must not prevent p.
        self.rd.q_a_s_[-1] += .6
        self.event('play')
        self.assertEqual(self.state.phase, 'PLAYING')

    def test_nonfinite_feedback_and_inference_do_not_commit_targets(self):
        self.ready()
        count = self.state.inference_count
        before = self.rd.q_d_s_.copy()
        self.rd.q_a_s_[6] = np.nan
        with self.assertRaises(RuntimeError):
            self.state.run(self.rd.control_flag)
        np.testing.assert_array_equal(self.rd.q_d_s_, before)
        self.reach_reference()
        self.state.clock.reset()
        with patch.object(self.runtime, 'session') as session:
            session.run.return_value = [np.full((1, 29), np.nan)]
            with self.assertRaises(RuntimeError):
                self.state.run(self.rd.control_flag)
        np.testing.assert_array_equal(self.rd.q_d_s_, before)
        self.assertEqual(self.state.inference_count, count)

    def test_corrupt_export_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            m = dict(self.runtime.manifest)
            (path/'manifest.json').write_text(json.dumps(m))
            (path/'policy.onnx').write_bytes(b'corrupt')
            with self.assertRaisesRegex(ValueError, 'checksum mismatch'):
                Runtime(path)

    def test_preparation_never_queues_play_and_idle_continuously_tracks(self):
        self.event('play')
        self.assertEqual(self.state.phase, 'PREPARING')
        self.ready()
        s = self.state
        self.assertFalse(any(e['action'] == 'play' for e in s.playlist.events))
        self.assertEqual(s.inference_count, 101)
        before = s.last_goal.copy()
        for _ in range(20):
            self.reach_reference()
            s.run(self.rd.control_flag)
        self.assertEqual(s.inference_count, 111)
        self.assertFalse(np.allclose(before, s.last_goal))
        self.assertEqual(s.frame, 0)
        self.assertEqual(s.status()['active_motion'], None)
        self.assertEqual(s.status()['idle_motion'], s.idle_reference.path.stem)

    def test_goal_matches_frozen_export_and_previews_return(self):
        s, r = self.state, self.runtime
        self.ready()
        self.event('play')
        for frame in (20, 100, 300, 580):
            goal, _ = s.playlist.goal(s.playlist.started+s.blend+frame*.02)
            np.testing.assert_allclose(goal, s.motion['goal'][frame], rtol=1e-5, atol=1e-5)
        # The last horizon must preview the actual return, not a held final frame.
        goal, _ = s.playlist.goal(s.playlist.return_start-.02)
        self.assertFalse(np.allclose(goal, s.motion['goal'][-2]))

    def test_finish_returns_idle_and_can_replay_without_history_reset(self):
        self.ready()
        self.event('play')
        s = self.state
        started = s.playlist.started
        self.event('play')
        self.assertEqual(s.playlist.started, started)
        s._ticks = round((s.playlist.return_start-.02)/s.dt)
        s.clock.reset()
        s.run(self.rd.control_flag)
        self.assertEqual(s.frame, len(s.motion['q'])-2)
        for _ in range(2):
            s.run(self.rd.control_flag)
        self.assertEqual((s.phase, s.frame), ('RETURNING', len(s.motion['q'])-1))
        previous = s.last_action.copy()
        history = s.history.copy()
        count = s.inference_count
        s._ticks = round((s.playlist.return_start+s.blend)/s.dt)
        s.clock.reset()
        s.run(self.rd.control_flag)
        self.assertEqual(s.phase, 'IDLE')
        self.assertEqual(s.status()['completed_motions'], 1)
        self.assertEqual(s.inference_count, count+1)
        np.testing.assert_array_equal(s.history[:-1], history[1:])
        np.testing.assert_array_equal(s.history[-1, 64:93], previous)
        self.reach_reference()
        self.event('play')
        self.assertEqual(s.phase, 'PLAYING')
        self.assertGreater(s.playlist.started, started)

    def test_pause_resume_and_manual_idle_preserve_running_policy(self):
        self.ready()
        self.event('play')
        s = self.state
        for _ in range(220):
            s.run(self.rd.control_flag)
        self.event('pause')
        held = s.playlist.sample(s.elapsed)
        frame, count = s.frame, s.inference_count
        for _ in range(20):
            s.run(self.rd.control_flag)
        self.assertEqual((s.phase, s.frame, s.inference_count), ('HOLD', frame, count+10))
        for a, b in zip(held, s.playlist.sample(s.elapsed)):
            np.testing.assert_array_equal(a, b)
        self.event('play')
        self.assertEqual(s.phase, 'PLAYING')
        self.event('idle')
        self.assertEqual(s.phase, 'RETURNING')
        for _ in range(101):
            s.run(self.rd.control_flag)
        self.assertEqual(s.phase, 'IDLE')
        self.assertEqual(s.status()['completed_motions'], 0)
        self.assertIn('stop', [e['action'] for e in s.playlist.events])

    def test_selection_does_not_replace_idle_or_active_clip(self):
        s = self.state
        a = s.references[0]
        b = MotionReference(self.runtime, 'other', a.q+.01, a.vel, a.pos, a.quat)
        p = InstantPlaylist([a,b], s.idle_reference, a.q[0], a.quat[0], 2., 1., 1.)
        before, _ = p.goal(3.)
        p.select(1, 3.)
        np.testing.assert_array_equal(p.goal(3.)[0], before)
        p.play(3.)
        before, _ = p.goal(4.)
        p.select(-1, 4.)
        np.testing.assert_array_equal(p.goal(4.)[0], before)
        self.assertEqual(p.active, 1)

    def test_idle_loop_seam_and_goal_are_continuous(self):
        s = self.state
        p = s.playlist
        seam = p.idle_epoch + p.idle_loop.period
        for boundary in (p.idle_epoch+p.idle_loop.duration, seam):
            left, right = p.sample(boundary-1e-6), p.sample(boundary+1e-6)
            for a, b in zip(left[:3], right[:3]):
                np.testing.assert_allclose(a,b,atol=2e-4)
            np.testing.assert_allclose(rotation(left[3][0]), rotation(right[3][0]), atol=2e-5)
            self.assertTrue(np.isfinite(p.goal(boundary)[0]).all())
        np.testing.assert_allclose(p.sample(seam)[0], p.sample(p.idle_epoch)[0], atol=1e-8)


if __name__ == '__main__':
    unittest.main()
