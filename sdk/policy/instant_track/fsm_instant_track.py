"""InstantTrack FSM: live IDLE loop, manual playback and smooth return to IDLE."""
import os
from pathlib import Path

import numpy as np
import yaml

from common.control_timing import TickDecimator
from FSM.fsm_base import FSMState, FSMStateName
from .runtime import Runtime, observation, rotation
from .reference import MotionReference, InstantPlaylist

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = Path(__file__).with_name('config') / 'instant_track.yaml'


class FSMStateINSTANTTRACK(FSMState):
    def __init__(self, robot_data, config_path=DEFAULT_CONFIG, runtime=None):
        super().__init__(robot_data)
        self.current_state_name = FSMStateName.INSTANTTRACK
        self.config_path = Path(config_path)
        cfg = yaml.safe_load(self.config_path.read_text())
        export = Path(cfg['export_dir']).expanduser()
        selected = os.environ.get('XMIMIC_PARTYMIMIC_MODEL')
        if (not selected and runtime is None and export == Path('policy/instant_track/model/ckpt_438000')
                and not (ROOT / export / 'policy.onnx').is_file()):
            from policy.partymimic import DEFAULT_MODEL
            selected = DEFAULT_MODEL
            print(f'[INSTANTTRACK] Using bundled PartyMimic model {selected}')
        self.policy_name = selected or export.name
        if selected:
            from policy.partymimic import MODELS, MODEL_DIR
            if selected not in MODELS:
                raise ValueError(f'Unknown PartyMimic policy: {selected}')
            export = MODEL_DIR / selected
        self.runtime = runtime if runtime is not None else Runtime(export if export.is_absolute() else ROOT/export)
        if selected and os.environ.get('XMIMIC_PARTYMIMIC_MOTION'):
            from policy.partymimic.reference import load_motion
            path = Path(os.environ['XMIMIC_PARTYMIMIC_MOTION'])
            motion = load_motion(path, self.runtime.manifest['joint_names'])
            self.runtime.motions = [motion]
            self.runtime.manifest['motions'] = [dict(name=path.stem, frames=len(motion['q']))]
        # SDK3 launch profiles currently use 50 Hz; legacy profiles use 100 Hz.
        # Derive integer decimation from the actual controller, never wall time.
        self.dt = float(robot_data.control_dt_ if robot_data.control_dt_ is not None else cfg['dt'])
        policy_dt = float(self.runtime.manifest['control_dt'])
        if not np.isfinite(self.dt) or self.dt <= 0:
            raise ValueError('Invalid InstantTrack control-loop dt')
        decimation = round(policy_dt / self.dt)
        if decimation < 1 or not np.isclose(self.dt*decimation, policy_dt, rtol=0, atol=1e-12):
            raise ValueError('InstantTrack requires 50 Hz inference')
        self.clock = TickDecimator(decimation, self.dt, robot_data.control_dt_)
        if robot_data.motor_num != 29 or robot_data.q_a_s_.shape != (35,):
            raise ValueError('InstantTrack requires 29 serial joints')
        self.preparation = float(cfg['control']['preparation_seconds'])
        if not np.isfinite(self.preparation) or self.preparation <= 0:
            raise ValueError('Invalid InstantTrack preparation duration')
        self.entry_joint_error = float(cfg['control']['entry_max_joint_error'])
        self.entry_tilt_error = float(cfg['control']['entry_max_tilt_error'])
        if any(not np.isfinite(x) or x <= 0 for x in (self.entry_joint_error, self.entry_tilt_error)):
            raise ValueError('Invalid InstantTrack entry tolerances')
        self.torque_limit_enabled = cfg['control']['torque_limit_enabled']
        if not isinstance(self.torque_limit_enabled, bool):
            raise ValueError('torque_limit_enabled must be boolean')
        idle = Path(cfg['idle_motion_file']).expanduser()
        self.idle_reference = MotionReference.from_idle(idle if idle.is_absolute() else ROOT/idle, self.runtime)
        self.references = [MotionReference.from_export(self.runtime, i) for i in range(len(self.runtime.motions))]
        self.blend = float(cfg['control']['blend_seconds'])
        self.loop_blend = float(cfg['control']['idle_loop_blend_seconds'])
        if any(not np.isfinite(x) or x <= 0 for x in (self.blend, self.loop_blend)):
            raise ValueError('Invalid InstantTrack blend duration')
        self.selected = 0
        self.phase = 'INACTIVE'
        self.inference_count = 0
        print(f"[INSTANTTRACK] Loaded checkpoint {self.runtime.manifest['iteration']}, "
              f"29 joints / 50 Hz, {len(self.runtime.motions)} motion(s)")

    @property
    def motion(self):
        return self.runtime.motions[self.selected]

    def can_enter_from(self, state, flag):
        self.last_block_reason = 'Enter ZERO or FIX before INSTANTTRACK'
        return state in (FSMStateName.ZERO, FSMStateName.FIX, FSMStateName.STAND)

    def _feedback(self):
        rd, r = self.robot_data_, self.runtime
        q = rd.get_joint_pos()[r.serial_to_policy]
        dq = rd.get_joint_vel()[r.serial_to_policy]
        omega = rd.get_angular_velocity()
        quat = np.asarray(rd.get_robot_quat())
        if not all(np.isfinite(x).all() for x in (q, dq, omega, quat)):
            raise RuntimeError('Non-finite InstantTrack feedback')
        rotation(quat)
        return q, dq, omega, quat

    @property
    def elapsed(self):
        return getattr(self, '_ticks', 0) * self.dt

    def on_enter(self):
        rd, r = self.robot_data_, self.runtime
        q, _, _, quat = self._feedback()
        self.playlist = InstantPlaylist(self.references, self.idle_reference, q, quat,
                                        self.preparation, self.blend, self.loop_blend)
        self.playlist.selected = self.selected
        self._start_kp = rd.joint_kp_s_[r.serial_to_policy].copy()
        self._start_kd = rd.joint_kd_s_[r.serial_to_policy].copy()
        if any(not np.isfinite(x).all() or np.any(x < 0) for x in (self._start_kp, self._start_kd)):
            raise RuntimeError('Invalid InstantTrack entry gains')
        self._last_event = rd.control_flag.motion_event_id
        self._ticks = 0
        self.frame = 0
        self.last_frame = None
        self.history = None
        self.last_action = np.zeros(29, np.float32)
        self.raw_target = q.copy()
        self.inference_count = 0
        self.clock.reset()
        self.phase = 'PREPARING'
        rd.policy_effort_limits_ = r.effort[r.policy_to_serial].copy()
        rd.walk_cmd_[:] = 0.
        print('[INSTANTTRACK] PREPARING -> IDLE loop; wait for READY, then PLAY')

    def _entry_errors(self, q, quat):
        qref, _, _, quatref = self.playlist.sample(self.elapsed)
        R, ref = rotation(quat), rotation(quatref[0])
        supporting = self.runtime.serial_to_policy < 15
        joint_error = float(np.max(np.abs(q[supporting]-qref[0, supporting])))
        tilt_error = float(np.arccos(np.clip(np.dot(R[2], ref[2]), -1., 1.)))
        return joint_error, tilt_error

    def _event(self, flag, q, quat):
        if flag.motion_event_id == self._last_event:
            return
        self._last_event = flag.motion_event_id
        command = flag.motion_command
        if command == 'play':
            if self.phase == 'PREPARING' or self.elapsed + 1e-9 < self.preparation:
                print('[INSTANTTRACK] Preparing IDLE: PLAY ignored; send again after READY')
                return
            if self.playlist.mode == 'IDLE':
                joint_error, tilt_error = self._entry_errors(q, quat)
                if joint_error > self.entry_joint_error or tilt_error > self.entry_tilt_error:
                    print(f'[INSTANTTRACK] Play blocked: IDLE tracking error {joint_error:.3f} rad, '
                          f'tilt error {tilt_error:.3f} rad; wait for tracking to settle')
                    return
            print(f'[INSTANTTRACK] {self.playlist.play(self.elapsed)}')
        elif command == 'pause':
            self.playlist.pause(self.elapsed)
        elif command == 'idle':
            print(f'[INSTANTTRACK] {self.playlist.stop(self.elapsed)}')
        elif command in ('next', 'previous'):
            self.playlist.select(1 if command == 'next' else -1, self.elapsed)
            self.selected = self.playlist.selected
            print(f"[INSTANTTRACK] Selected: {self.runtime.manifest['motions'][self.selected]['name']}")

    def _write(self, target, kp, kd, q, dq):
        r, rd = self.runtime, self.robot_data_
        if not all(np.isfinite(x).all() for x in (target, kp, kd)):
            raise RuntimeError('Non-finite InstantTrack target/gains')
        if self.torque_limit_enabled:
            # Same serial PD bound as DEXAMP; preserves raw actions in history.
            lower, upper = np.full(29, -np.inf), np.full(29, np.inf)
            mask = kp > 0
            lower[mask] = q[mask] + (kd[mask]*dq[mask]-r.effort[mask])/kp[mask]
            upper[mask] = q[mask] + (kd[mask]*dq[mask]+r.effort[mask])/kp[mask]
            target = np.clip(target, lower, upper)
        rd.q_d_s_[-29:] = target[r.policy_to_serial]
        rd.q_dot_d_s_[-29:] = 0.
        rd.tau_d_s_[-29:] = 0.
        rd.joint_kp_s_[:] = kp[r.policy_to_serial]
        rd.joint_kd_s_[:] = kd[r.policy_to_serial]

    def run(self, flag):
        q, dq, omega, quat = self._feedback()
        r = self.runtime
        self.playlist.advance(self.elapsed)
        self._event(flag, q, quat)
        phase = 'PREPARING' if self.elapsed + 1e-9 < self.preparation else self.playlist.mode
        if phase != self.phase:
            print(f'[INSTANTTRACK] {phase}' + (' / READY: tracking IDLE loop; PLAY starts selection' if phase == 'IDLE' else ''))
        self.phase = phase
        u = min(self.elapsed/self.preparation, 1.)
        blend = u*u*(3.-2.*u)
        kp = self._start_kp + blend*(r.kp-self._start_kp)
        kd = self._start_kd + blend*(r.kd-self._start_kd)
        if self.clock.step():
            goal, ref_R = self.playlist.goal(self.elapsed)
            obs = observation(q, dq, omega, quat, self.last_action, r.default, ref_R)
            history = (np.repeat(obs[None], 10, axis=0) if self.history is None else
                       np.concatenate((self.history[1:], obs[None])))
            action, target = r.infer(history, goal)
            self.history = history
            self.last_action = action.copy()
            self.raw_target = target
            self.last_goal = goal
            if self.playlist.active >= 0:
                t = self.playlist.paused_at if self.phase == 'HOLD' else self.elapsed
                frame = int(np.floor(max(0., t-self.playlist.started-self.blend)/.02+1e-6))
                self.frame = min(frame, len(r.motions[self.playlist.active]['q'])-1)
            else:
                self.frame = 0
            self.last_frame = self.frame
            self.inference_count += 1
        self._write(self.raw_target, kp, kd, q, dq)
        self._ticks += 1

    def status(self):
        playlist = getattr(self, 'playlist', None)
        active = playlist.active if playlist is not None else -1
        names = self.runtime.manifest['motions']
        return dict(model=self.policy_name, phase=self.phase, ready=self.phase not in ('INACTIVE', 'PREPARING'),
                    elapsed=self.elapsed, frame=getattr(self, 'frame', 0),
                    frames=len(self.runtime.motions[active if active >= 0 else self.selected]['q']),
                    motion=names[active if active >= 0 else self.selected]['name'],
                    selected_motion=names[self.selected]['name'],
                    active_motion=names[active]['name'] if active >= 0 else None,
                    idle_motion=self.idle_reference.path.stem,
                    completed_motions=sum(e['action'] == 'motion_finished' for e in playlist.events) if playlist else 0,
                    inference_count=self.inference_count)

    def on_exit(self):
        self.phase = 'INACTIVE'
        self.robot_data_.policy_effort_limits_ = None

    def check_transition(self, flag):
        if not flag.enable:
            return FSMStateName.STOP
        return {'gotoSTOP': FSMStateName.STOP, 'gotoZERO': FSMStateName.ZERO,
                'gotoFIX': FSMStateName.FIX,
                'gotoINSTANTTRACK': FSMStateName.INSTANTTRACK}.get(flag.fsm_state_command)
