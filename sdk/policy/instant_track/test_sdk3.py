"""SDK3 integration checks with real ONNX and sptlib; no ROS node or hardware I/O."""
import asyncio
import json
import contextlib
import io
from pathlib import Path
import queue
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from common.robot_data import RobotData
from common.robot_interface import RobotInterfaceImpl
from common.state_terminal import parse_terminal_command
from common.websocket_control import WebsocketController
from FSM.fsm_base import FSMStateName as State
from FSM.robot_fsm import RobotFSMImpl
from .fsm_instant_track import ROOT, DEFAULT_CONFIG, FSMStateINSTANTTRACK
from .runtime import Runtime


class SDK3Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = yaml.safe_load(DEFAULT_CONFIG.read_text())
        export = Path(config['export_dir']).expanduser()
        cls.runtime = Runtime(export if export.is_absolute() else ROOT/export)

    def setUp(self):
        out = contextlib.redirect_stdout(io.StringIO())
        out.__enter__()
        self.addCleanup(out.__exit__, None, None, None)
        self.cfgpath = ROOT / 'config/sdk_a_hardware.yaml'
        self.cfg = yaml.safe_load(self.cfgpath.read_text())
        self.rd = RobotData()
        self.rd.config_file_ = str(self.cfgpath)
        self.rd.control_dt_ = self.cfg['dt']
        self.fsm = RobotFSMImpl(self.rd, self.cfg)
        self.ctrl = WebsocketController(self.rd, self.fsm)
        self.ctrl.flag.fsm_state_command = "gotoSTOP"
        self.state = self.fsm.state_objects[State.INSTANTTRACK]
        self.reference_feedback()

    def reference_feedback(self):
        r, s = self.runtime, self.state
        if hasattr(s, 'playlist'):
            q, _, _, quat = s.playlist.sample(s.elapsed)
            q, quat = q[0], quat[0]
        else:
            q, quat = s.idle_reference.q[0], s.idle_reference.quat[0]
        self.rd.q_a_s_[-29:] = q[r.policy_to_serial]
        self.rd.q_a_p_[:] = self.rd.q_a_s_
        self.rd.imu_data_[:3] = Rotation.from_quat(quat[[1,2,3,0]]).as_euler('xyz')[::-1]

    def ready(self):
        self.execute('ZERO')
        self.execute('INSTANTTRACK')
        for _ in range(105):
            self.reference_feedback()
            self.tick()
        self.assertEqual(self.state.phase, 'IDLE')

    def execute(self, command):
        event, payload = parse_terminal_command(command)
        reply = queue.Queue()
        self.ctrl._apply_event('terminal_request', (event, payload, reply))
        self.tick()
        self.ctrl.complete_terminal_requests()
        return reply.get_nowait()

    def tick(self):
        self.fsm.run_fsm(self.ctrl.get_ws_flag())

    def test_terminal_entry_idle_play_return_and_reselect(self):
        self.assertIn('Not executed', self.execute('INSTANTTRACK'))
        self.ready()
        count, elapsed = self.state.inference_count, self.state.elapsed
        self.execute('INSTANTTRACK')
        self.assertEqual(self.state.phase, 'IDLE')
        self.assertEqual(self.state.inference_count, count+1)
        self.assertAlmostEqual(self.state.elapsed, elapsed+self.rd.control_dt_)
        self.reference_feedback()
        self.assertIn('PLAYING', self.execute('PLAY'))
        started = self.state.playlist.started
        self.execute('INSTANTTRACK')
        self.assertEqual(self.state.playlist.started, started)
        self.assertIn('HOLD', self.execute('PAUSE'))
        self.assertIn('PLAYING', self.execute('PLAY'))
        self.assertIn('RETURNING', self.execute('I'))
        for _ in range(55):
            self.tick()
        self.assertIn('IDLE', self.execute('INSTANTTRACK'))
        self.execute('FIX')
        self.assertIsNone(self.rd.policy_effort_limits_)
        self.assertEqual(self.state.phase, 'INACTIVE')

    def test_direct_and_early_play_cannot_bypass_idle(self):
        self.assertIn('Not executed', self.execute('PLAY'))
        self.execute('FIX')
        self.assertIn('Not executed', self.execute('PLAY'))
        self.assertEqual(self.fsm.current_state, State.FIX)
        # Raw keyboard PLAY also cannot enter from FIX.
        self.ctrl.flag.motion_command = 'play'
        self.ctrl.flag.motion_event_id += 1
        self.tick()
        self.assertEqual(self.fsm.current_state, State.FIX)
        self.execute('INSTANTTRACK')
        self.execute('PLAY')
        for _ in range(110):
            self.tick()
        self.assertEqual(self.state.phase, 'IDLE')
        self.assertFalse(self.state.playlist.events)
        self.execute('FIX')
        self.execute('INSTANTTRACK')
        self.assertEqual(self.state.phase, 'PREPARING')

    def test_selection_does_not_restart_preparation_or_idle(self):
        self.ready()
        playlist = self.state.playlist
        elapsed = self.state.elapsed
        self.execute('NEXT')
        self.execute('PREVIOUS')
        self.execute('INSTANTTRACK')
        self.assertEqual(self.state.phase, 'IDLE')
        self.assertIs(self.state.playlist, playlist)
        self.assertGreater(self.state.elapsed, elapsed)

    def test_stop_wins_over_play_received_in_same_tick(self):
        self.ready()
        self.ctrl._apply_event('motion_play', 2)
        self.ctrl._apply_event('stop', 2)
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.execute('FIX')
        self.tick()
        self.assertEqual(self.fsm.current_state, State.FIX)

    def test_faults_and_disabled_input_stop_without_auto_restart(self):
        self.ready()
        with patch.object(self.state.runtime.session, 'run', return_value=[np.full((1,29), np.nan)]):
            self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.assertTrue(np.isfinite(self.rd.q_d_s_).all())
        self.execute('ZERO')
        self.execute('INSTANTTRACK')
        self.rd.imu_data_[3] = np.nan
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.assertTrue(np.isfinite(self.rd.q_d_s_).all())
        self.rd.imu_data_[3] = 0.
        self.ready()
        self.ctrl.flag.enable = False
        self.tick()
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)

    def test_status_reports_idle_and_playing_independently(self):
        async def status():
            return json.loads((await self.ctrl._handle_sdka_status(None)).text)['instant_track']
        self.assertEqual(asyncio.run(status())['phase'], 'INACTIVE')
        self.ready()
        idle = asyncio.run(status())
        self.assertEqual(idle['idle_motion'], self.state.idle_reference.path.stem)
        self.assertIsNone(idle['active_motion'])
        self.assertTrue(idle['ready'])
        self.reference_feedback()
        self.execute('PLAY')
        playing = asyncio.run(status())
        self.assertEqual(playing['active_motion'], idle['selected_motion'])

    def test_50hz_policy_at_both_controller_rates(self):
        for dt in (.01, .02):
            self.rd.control_dt_ = dt
            state = FSMStateINSTANTTRACK(self.rd, runtime=self.runtime)
            state.on_enter()
            for _ in range(round(1/dt)):
                state.run(self.rd.control_flag)
            self.assertEqual(state.inference_count, 50)
            self.assertAlmostEqual(state._ticks * dt, 1.)
        self.rd.control_dt_ = .015
        with self.assertRaisesRegex(ValueError, '50 Hz'):
            FSMStateINSTANTTRACK(self.rd, runtime=self.runtime)

    def test_29_motor_payloads_and_real_parallel_ankles(self):
        self.ready()
        for sim in (True, False):
            config = ROOT / ('config/sdk_a_sim.yaml' if sim else 'config/sdk_a_hardware.yaml')
            interface = RobotInterfaceImpl(self.rd, str(config))
            interface.node = SimpleNamespace(get_logger=lambda: Mock(), get_clock=lambda:
                SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
            interface.load_config()
            interface.initialized = True
            captured = []
            for group in ('leg','waist','arm'):
                setattr(interface, f'pub_{group}_motor_cmd', SimpleNamespace(publish=captured.append))
            if not sim:
                # Use the actual installed sptlib FK/Jacobian, with reachable actuator feedback.
                self.rd.q_a_p_[interface.left_ankle_indices] = 0.
                self.rd.q_a_p_[interface.right_ankle_indices] = 0.
                interface.ankle_parallel_to_serial()
            interface.update_param(State.INSTANTTRACK)
            np.testing.assert_array_equal(interface.effective_effort_limits,
                np.minimum(interface._configured_effort_limits, self.rd.policy_effort_limits_))
            self.rd.q_d_s_[-29:] += np.linspace(-3,3,29)
            before = self.rd.q_d_s_.copy()
            interface.send_motor_commands(self.rd.control_flag)
            self.assertEqual([len(m.cmds) for m in captured], [12,3,14])
            cmds = [c for m in captured for c in m.cmds]
            self.assertEqual([c.name for c in cmds], [interface.id_map.get_id_by_index(i) for i in range(29)])
            torque = (np.array([c.kp for c in cmds])*(np.array([c.pos for c in cmds])-self.rd.q_a_p_[-29:].astype(np.float32))
                      - np.array([c.kd for c in cmds])*self.rd.q_dot_a_p_[-29:].astype(np.float32)
                      + np.array([c.tor for c in cmds]))
            self.assertTrue(np.all(np.abs(torque) <= interface.effective_effort_limits+1e-5))
            np.testing.assert_array_equal(self.rd.q_d_s_, before)
            if not sim:
                for idx in (4,5,10,11):
                    self.assertEqual((cmds[idx].kp, cmds[idx].kd), (15.,1.25))
            interface.update_param(State.FIX)
            np.testing.assert_array_equal(interface.effective_effort_limits, interface._configured_effort_limits)


if __name__ == '__main__':
    unittest.main()
