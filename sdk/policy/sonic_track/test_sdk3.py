"""SDK3 SONIC command routing, fault exits and real motor conversion; no network I/O."""
import asyncio
import contextlib
import io
import json
import queue
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
import numpy as np
import yaml

from common.robot_data import RobotData
from common.robot_interface import RobotInterfaceImpl
from common.state_terminal import parse_terminal_command
from common.stdin_keyboard_control import KeyboardController
from common.websocket_control import WebsocketController
from FSM.fsm_base import FSMStateName as State
from FSM.robot_fsm import RobotFSMImpl
from .fsm_sonic_track import FSMStateSONICTRACK, ROOT


class SDK3SonicTests(unittest.TestCase):
    def setUp(self):
        out = contextlib.redirect_stdout(io.StringIO())
        out.__enter__()
        self.addCleanup(out.__exit__, None, None, None)
        self.cfgpath = ROOT/'config/sdk_a_hardware.yaml'
        self.cfg = yaml.safe_load(self.cfgpath.read_text())
        self.rd = RobotData()
        self.rd.config_file_ = str(self.cfgpath)
        self.rd.control_dt_ = self.cfg['dt']
        self.fsm = RobotFSMImpl(self.rd, self.cfg)
        self.state = self.fsm.state_objects[State.SONICTRACK]
        self.c = self.state.contract
        self.rd.q_a_s_[-29:] = self.c.default[self.c.policy_to_serial]
        self.rd.q_a_p_[:] = self.rd.q_a_s_
        self.ctrl = WebsocketController(self.rd, self.fsm)
        self.ctrl.flag.fsm_state_command = 'gotoSTOP'

    def tick(self, count=1):
        for _ in range(count):
            self.fsm.run_fsm(self.ctrl.get_ws_flag())

    def execute(self, command):
        event, payload = parse_terminal_command(command)
        reply = queue.Queue()
        self.ctrl._apply_event('terminal_request', (event, payload, reply))
        self.tick()
        self.ctrl.complete_terminal_requests()
        return reply.get_nowait()

    def ready(self):
        self.execute('ZERO')
        self.execute('SONICTRACK')
        self.tick(110)
        self.assertEqual(self.state.phase, 'IDLE')
        self.assertTrue(self.state.status()['ready'])

    def test_terminal_preparation_play_selection_return_and_reselect(self):
        self.assertIn('Not executed', self.execute('SONICTRACK'))
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.execute('ZERO')
        self.assertIn('PREPARING', self.execute('SONIC'))
        self.execute('PLAY')  # Not queued while preparing.
        self.tick(110)
        self.assertEqual(self.state.playlist.mode, 'IDLE')
        self.assertFalse(self.state.playlist.events)
        self.assertIn('squat', self.execute('NEXT'))
        self.assertIn('PLAYING', self.execute('PLAY'))
        self.assertEqual(self.state.playlist.active, 1)
        history, started = self.state.history, self.state.playlist.started
        self.execute('PLAY')
        self.execute('SONICTRACK')
        self.assertIs(self.state.history, history)
        self.assertEqual(self.state.playlist.started, started)
        self.execute('PREVIOUS')  # Select walk without interrupting squat.
        self.assertEqual((self.state.playlist.active, self.state.playlist.selected), (1, 0))
        self.assertIn('RETURNING', self.execute('IDLE'))
        self.tick(55)
        self.assertEqual(self.state.phase, 'IDLE')
        self.assertIs(self.state.history, history)
        self.assertIn('PLAYING', self.execute('PLAY'))
        self.execute('PAUSE')
        self.tick(55)
        self.assertEqual(self.state.phase, 'IDLE')

    def test_natural_finish_returns_to_moving_idle_without_history_reset(self):
        self.ready()
        self.execute('NEXT')
        self.execute('PLAY')
        history = self.state.history
        self.tick(620)
        actions = [event['action'] for event in self.state.playlist.events]
        self.assertIn('motion_finished', actions)
        self.assertEqual(self.state.phase, 'IDLE')
        self.assertIs(self.state.history, history)

    def test_policy_switches_exit_and_no_stale_play(self):
        self.ready()
        self.assertIn('Not executed', self.execute('INSTANTTRACK'))
        self.assertEqual(self.fsm.current_state, State.SONICTRACK)
        for destination in ('STOP', 'ZERO', 'FIX'):
            self.execute(destination)
            self.assertEqual(self.fsm.current_state.name, destination)
            self.assertEqual(self.state.phase, 'INACTIVE')
            self.assertIsNone(self.rd.policy_effort_limits_)
            self.execute('FIX')
            self.execute('INSTANTTRACK')
            self.assertEqual(self.fsm.current_state, State.INSTANTTRACK)
            self.execute('ZERO')
            self.execute('SONICTRACK')
            self.tick(110)
            self.assertEqual(self.state.phase, 'IDLE')
        self.execute('PLAY')
        self.execute('ZERO')
        self.execute('SONICTRACK')
        self.tick(110)
        self.assertFalse(self.state.playlist.events)

    def test_faults_and_disabled_input_stop_without_auto_restart(self):
        self.ready()
        with patch.object(self.state.policy, 'infer', side_effect=RuntimeError('test decoder failure')):
            self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.assertIsNone(self.rd.policy_effort_limits_)
        self.ready()
        self.rd.imu_data_[3] = np.nan
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        self.assertTrue(np.isfinite(self.rd.q_d_s_).all())
        self.rd.imu_data_[3] = 0.
        self.ready()
        self.ctrl.flag.enable = False
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)

    def test_stop_wins_over_play_and_keyboard_events(self):
        self.ready()
        self.ctrl._apply_event('motion_play', 2)
        self.ctrl._apply_event('stop', 2)
        self.tick()
        self.assertEqual(self.fsm.current_state, State.STOP)
        with patch.object(KeyboardController, '_load_config'):
            keyboard = KeyboardController()
        keyboard._process_key('z')
        self.fsm.run_fsm(keyboard.get_keyboard_flag())
        keyboard._process_key('t')
        self.fsm.run_fsm(keyboard.get_keyboard_flag())
        self.assertEqual(self.fsm.current_state, State.SONICTRACK)
        for _ in range(110):
            self.fsm.run_fsm(keyboard.get_keyboard_flag())
        keyboard._process_key('p')
        self.fsm.run_fsm(keyboard.get_keyboard_flag())
        self.assertEqual(self.state.playlist.mode, 'PLAYING')
        keyboard._process_key('c')
        self.fsm.run_fsm(keyboard.get_keyboard_flag())
        self.assertEqual(self.fsm.current_state, State.STOP)

    def test_50hz_inference_at_both_control_rates(self):
        for dt in (.01, .02):
            self.rd.control_dt_ = dt
            state = FSMStateSONICTRACK(self.rd)
            state.on_enter()
            for _ in range(round(2./dt)):
                state.run(self.rd.control_flag)
            self.assertEqual(state.inference_count, 50)  # 1 s preparation, 1 s inference.
        self.rd.control_dt_ = .015
        with self.assertRaisesRegex(ValueError, '0.02 s'):
            FSMStateSONICTRACK(self.rd)

    def test_hardware_and_sim_motor_ids_gains_effort_and_buffer_isolation(self):
        self.ready()
        for sim in (True, False):
            config = ROOT/('config/sdk_a_sim.yaml' if sim else 'config/sdk_a_hardware.yaml')
            interface = RobotInterfaceImpl(self.rd, str(config))
            interface.node = SimpleNamespace(get_logger=lambda: Mock(), get_clock=lambda:
                SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
            interface.load_config()
            interface.initialized = True
            captured = []
            for group in ('leg','waist','arm'):
                setattr(interface, f'pub_{group}_motor_cmd', SimpleNamespace(publish=captured.append))
            if not sim:
                self.rd.q_a_p_[interface.left_ankle_indices] = 0.
                self.rd.q_a_p_[interface.right_ankle_indices] = 0.
                interface.ankle_parallel_to_serial()
            interface.update_param(State.SONICTRACK)
            np.testing.assert_array_equal(interface.effective_effort_limits,
                np.minimum(interface._configured_effort_limits, self.c.effort[self.c.policy_to_serial]))
            self.rd.q_d_s_[-29:] += np.linspace(-3, 3, 29)
            before = self.rd.q_d_s_.copy()
            action = self.state.history.last.copy()
            interface.send_motor_commands(self.rd.control_flag)
            self.assertEqual([len(m.cmds) for m in captured], [12,3,14])
            cmds = [c for m in captured for c in m.cmds]
            self.assertEqual([c.name for c in cmds], [51,52,53,54,55,56,61,62,63,64,65,66,33,32,31,
                                                     11,12,13,14,15,16,17,21,22,23,24,25,26,27])
            torque = (np.array([c.kp for c in cmds])*(np.array([c.pos for c in cmds])-self.rd.q_a_p_[-29:].astype(np.float32))
                      - np.array([c.kd for c in cmds])*self.rd.q_dot_a_p_[-29:].astype(np.float32)
                      + np.array([c.tor for c in cmds]))
            self.assertTrue(np.all(np.abs(torque) <= interface.effective_effort_limits+1e-5))
            np.testing.assert_array_equal(self.rd.q_d_s_, before)
            np.testing.assert_array_equal(self.state.history.last, action)
            if not sim:
                for idx in (4,5,10,11):
                    self.assertEqual((cmds[idx].kp, cmds[idx].kd), (15.,1.25))
            interface.update_param(State.FIX)
            np.testing.assert_array_equal(interface.effective_effort_limits, interface._configured_effort_limits)

    def test_web_status_reports_idle_and_selected_motion(self):
        response = asyncio.run(self.ctrl._handle_sdka_status(None))
        payload = json.loads(response.text)
        self.assertEqual(payload['sonic_track']['phase'], 'INACTIVE')
        self.ready()
        self.execute('NEXT')
        response = asyncio.run(self.ctrl._handle_sdka_status(None))
        payload = json.loads(response.text)
        self.assertEqual(payload['state'], 'SONICTRACK')
        self.assertIn('squat', payload['sonic_track']['selected_motion'])
        self.assertTrue(payload['sonic_track']['ready'])
        self.assertEqual(self.ctrl._current_state_id(), 19)


if __name__ == '__main__':
    unittest.main()
