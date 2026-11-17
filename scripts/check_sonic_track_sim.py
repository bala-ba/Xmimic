"""Run SDK3 SONIC FSM -> MotorCtrl -> xmujoco PD offline, without DDS/hardware I/O."""
import argparse
import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import queue
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from builtin_interfaces.msg import Time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'sdk'), str(ROOT/'xmujoco/scripts')]
from common.robot_data import RobotData
from common.robot_interface import RobotInterfaceImpl
from common.state_terminal import parse_terminal_command
from common.websocket_control import WebsocketController
from FSM.robot_fsm import RobotFSMImpl
from FSM.fsm_base import FSMStateName
from policy.sonic_track.sonic_runtime import SERIAL_JOINT_NAMES
# No viewer or keyboard listener is created by this offline runner.
os.environ.setdefault('PYNPUT_BACKEND', 'dummy')
from simulator_view_asyn import RobotSimulator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, help='Default: enough to cover the chosen scenario')
    parser.add_argument('--dt', type=float, choices=(.01,.02), default=.02)
    parser.add_argument('--scenario', choices=('idle','walk','squat'), default='walk')
    parser.add_argument('--band-seconds', type=float, default=3., help='Initial SDK3 suspension, then removed')
    parser.add_argument('--output', type=Path, default=ROOT/'output/sonic_track/offline_sim.json')
    args = parser.parse_args()
    if args.seconds is not None and (not np.isfinite(args.seconds) or args.seconds < 6):
        parser.error('--seconds must be finite and >= 6')
    if not np.isfinite(args.band_seconds) or args.band_seconds < 0:
        parser.error('--band-seconds must be finite and nonnegative')
    cfgpath = ROOT/'sdk/config/sdk_a_sim.yaml'
    cfg = yaml.safe_load(cfgpath.read_text())
    rd = RobotData()
    rd.config_file_ = str(cfgpath)
    rd.control_dt_ = args.dt
    with contextlib.redirect_stdout(io.StringIO()):
        fsm = RobotFSMImpl(rd, cfg)
        ctrl = WebsocketController(rd, fsm)
    ctrl.flag.fsm_state_command = 'gotoSTOP'
    state = fsm.state_objects[FSMStateName.SONICTRACK]
    model_path = ROOT/'sdk/policy/sdk_a_to/scene_unitree_visual.xml'
    model = mj.MjModel.from_xml_path(str(model_path))
    model.opt.timestep = .001
    model.opt.solver = mj.mjtSolver.mjSOL_NEWTON
    model.opt.iterations = 100
    model.opt.ls_iterations = 50
    model.opt.tolerance = 1e-8
    data = mj.MjData(model)
    qa = np.array([model.joint(n).qposadr[0] for n in SERIAL_JOINT_NAMES])
    va = np.array([model.joint(n).dofadr[0] for n in SERIAL_JOINT_NAMES])
    c = state.contract
    with np.load(ROOT/'sdk/policy/sdk_a_to/fixtures.npz', allow_pickle=False) as fixtures:
        data.qpos[:] = fixtures['normal_p0_qpos']
        data.qvel[:] = fixtures['normal_p0_qvel']
    seconds = args.seconds or (60. if args.scenario == 'idle' else 35. if args.scenario == 'walk' else 25.)
    play_at = 5.
    mj.mj_forward(model, data)
    from policy.sdk_a_to.sim_suspension import SimSuspension
    band = SimSuspension(float(model.body_mass.sum()))
    torso = model.body('waist_pitch_link').id
    if args.band_seconds:
        band.command('ON', data.xpos[torso])
    interface = RobotInterfaceImpl(rd, str(cfgpath))
    interface.node = SimpleNamespace(get_logger=lambda: Mock(), get_clock=lambda:
        SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
    interface.load_config()
    interface.initialized = True
    # Use the production xmujoco command decoder/PD without its ROS/viewer constructor.
    sim = RobotSimulator.__new__(RobotSimulator)
    sim.model, sim.data, sim.debug = model, data, False
    sim.joint_names = list(SERIAL_JOINT_NAMES)
    sim.motor_id_to_joint = {interface.id_map.get_id_by_index(i): n for i,n in enumerate(SERIAL_JOINT_NAMES)}
    sim.motor_actuator_indices_map = {f'motor_{n}': model.actuator(n).id for n in SERIAL_JOINT_NAMES}
    sim.joint_cmd_lock = threading.Lock()
    sim.raw_joint_commands = queue.Queue()
    sim.last_raw_joint_commands, sim.joint_commands = {}, {}
    indices = {n:i for i,n in enumerate(SERIAL_JOINT_NAMES)}
    sim.get_status = lambda n: dict(position=data.qpos[qa[indices[n]]], velocity=data.qvel[va[indices[n]]])
    for group in ('leg','waist','arm'):
        setattr(interface, f'pub_{group}_motor_cmd', SimpleNamespace(publish=sim.joint_cmd_callback))

    def event(command):
        name, value = parse_terminal_command(command)
        if not ctrl._apply_event(name, value):
            raise RuntimeError(f'Command rejected: {command}')

    cadence = round(args.dt/model.opt.timestep)
    records, phases = [], set()
    played = selected = False
    failure = None
    started = False
    for step in range(round(seconds/model.opt.timestep)):
        if step % cadence == 0:
            rd.q_a_s_[-29:] = data.qpos[qa]
            rd.q_dot_a_s_[-29:] = data.qvel[va]
            rd.q_a_p_[:] = rd.q_a_s_
            rd.q_dot_a_p_[:] = rd.q_dot_a_s_
            rd.imu_data_[:3] = Rotation.from_quat(data.qpos[[4,5,6,3]]).as_euler('xyz')[::-1]
            rd.imu_data_[3:6] = data.qvel[3:6]
            if step == 0:
                event('ZERO')
                fsm.run_fsm(ctrl.get_ws_flag())
                event('SONICTRACK')
                started = True
            if args.scenario == 'squat' and not selected and data.time + 1e-9 >= play_at - args.dt:
                event('NEXT')
                selected = True
            if args.scenario != 'idle' and not played and data.time + 1e-9 >= play_at:
                event('PLAY')
                played = True
            fsm.run_fsm(ctrl.get_ws_flag())
            interface.update_param(fsm.current_state)
            interface.send_motor_commands(rd.control_flag)
            phase = state.phase if fsm.current_state == FSMStateName.SONICTRACK else fsm.current_state.name
            phases.add(phase)
            records.append([float(data.time), float(data.qpos[2]), float(np.max(np.abs(data.qvel[va]))),
                            state.playlist.active if started else -1, state.inference_count])
            if started and fsm.current_state != FSMStateName.SONICTRACK:
                failure = 'FSM left SONICTRACK'
                break
        sim.set_motor_cmd()
        data.xfrc_applied[:] = 0.
        if data.time < args.band_seconds:
            velocity = np.zeros(6)
            mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, torso, velocity, 0)
            data.xfrc_applied[torso,:3] = band.force(data.xpos[torso], velocity[3:])
        mj.mj_step(model, data)
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            failure = 'non-finite physics'
        elif data.qpos[2] < .45:
            failure = 'root below 0.45 m'
        elif np.max(np.abs(data.qvel[va])) > 30.:
            failure = 'joint speed exceeds 30 rad/s'
        if failure:
            break
    completed = any(e['action'] == 'motion_finished' for e in state.playlist.events)
    cycles = max(0., state.elapsed-state.playlist.idle_epoch) / state.playlist.idle_loop.period
    covered = cycles >= 2 if args.scenario == 'idle' else completed and state.phase == 'IDLE'
    report = dict(passed=failure is None and covered, failure=failure,
                  scenario=args.scenario, mujoco_version=mj.__version__, command_dt=args.dt, physics_dt=model.opt.timestep,
                  model=str(model_path.relative_to(ROOT)), model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),
                  policy_hashes=c.manifest['hashes'], simulated_seconds=float(data.time), phases=sorted(phases),
                  final_status=state.status(), inferences=state.inference_count, motion_finished=completed,
                  completed_idle_cycles=int(cycles), events=state.playlist.events,
                  minimum_root_height=min(v[1] for v in records), maximum_joint_speed=max(v[2] for v in records),
                  suspension=args.band_seconds > 0, band_seconds=args.band_seconds, ros_graph=False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    if not report['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
