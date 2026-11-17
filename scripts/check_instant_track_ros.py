"""Exercise InstantTrack on the SDK3 simulator/controller pair using localhost DDS only."""
import argparse
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import mujoco
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from network import dds_profile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, default=177)
    parser.add_argument('--scenario', choices=('idle', 'play'), default='play')
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--output', type=Path, default=ROOT/'output/instant_track'/datetime.datetime.now().strftime('ros_%Y%m%d_%H%M%S'))
    args = parser.parse_args()
    if not 1 <= args.domain <= 232:
        parser.error('Require DDS domain 1..232')
    out = args.output.resolve()
    if (out/'normal_p0/result.json').exists() or (out/'live_status.json').exists():
        parser.error('Output already contains a run; choose a fresh --output directory')
    out.mkdir(parents=True, exist_ok=True)
    profile = out/'dds.xml'
    profile.write_text(dds_profile('127.0.0.1', '127.0.0.1'))
    config = yaml.safe_load((ROOT/'sdk/config/sdk_a_sim.yaml').read_text())
    # Avoid occupying the user's interactive console port during this test.
    config['websocket'].update(host='127.0.0.1', port=0)
    config_path = out/'sim_config.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    env = {**os.environ, 'PYTHONUNBUFFERED': '1',
           'PYTHONPATH': str(ROOT/'sdk')+os.pathsep+os.environ.get('PYTHONPATH', ''),
           'XMIGCS_CONFIG': str(config_path),
           'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': str(args.domain),
           'ROS_LOG_DIR': str(out/'ros_logs'), 'PYNPUT_BACKEND': 'dummy',
           'MPLCONFIGDIR': str(out/'matplotlib'), 'FASTRTPS_DEFAULT_PROFILES_FILE': str(profile)}
    env.pop('FASTDDS_DEFAULT_PROFILES_FILE', None)
    env.pop('TG_CONSOLE_FD', None)
    seconds = args.seconds or (65. if args.scenario == 'idle' else 30.)
    if not np.isfinite(seconds) or seconds < 10:
        parser.error('--seconds must be finite and >= 10')
    command = [sys.executable, str(ROOT/'sdk/policy/sdk_a_to/run_chain.py'),
               'pair', '--standard-sdk', '--cases', 'normal_p0', '--seconds', str(seconds), '--output', str(out)]
    with (out/'console.log').open('w') as log:
        proc = subprocess.Popen(command, cwd=ROOT/'sdk', env=env, stdin=subprocess.PIPE,
                                stdout=log, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        try:
            deadline = time.monotonic()+25
            while not (out/'live_status.json').exists():
                if proc.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f'Local DDS startup failed; inspect {out / "console.log"}')
                time.sleep(.1)

            def send(command):
                proc.stdin.write(command+'\n')
                proc.stdin.flush()

            for command in ('HANG ON', 'ZERO', 'INSTANTTRACK'):
                send(command)
                time.sleep(.2)
            phases, commands = set(), set()
            deadline = time.monotonic()+seconds+30
            live = {}
            while proc.poll() is None:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'Local DDS run timed out; inspect {out / "console.log"}')
                try:
                    live = json.loads((out/'live_status.json').read_text())
                except json.JSONDecodeError:
                    time.sleep(.1)
                    continue
                status = live.get('performance', {}).get('instant_track', {})
                phases.add(status.get('phase', 'UNKNOWN'))
                elapsed = status.get('elapsed', 0.)
                for due, command, needed in ((4., 'HANG OFF', True),
                                              (6., 'PLAY', args.scenario != 'idle')):
                    if needed and elapsed >= due and command not in commands:
                        send(command)
                        commands.add(command)
                time.sleep(.1)
            code = proc.wait()
            live = json.loads((out/'live_status.json').read_text())
            result = json.loads((out/'normal_p0/result.json').read_text())
            status = live.get('performance', {}).get('instant_track', {})
            covered = (status.get('elapsed', 0.) >= 60. if args.scenario == 'idle'
                       else 'PLAYING' in phases and status.get('completed_motions', 0) >= 1)
            with np.load(out/'normal_p0/trace.npz', allow_pickle=False) as trace:
                report = dict(returncode=code, scenario=args.scenario, mujoco_version=mujoco.__version__,
                              ros_domain=args.domain, localhost_only=True,
                              band_release_at_policy_s=4., phases=sorted(phases),
                              minimum_root_height=float(trace['height'].min()),
                              maximum_joint_speed=float(np.abs(trace['qvel'][:,6:]).max()),
                              jitter=result.get('jitter', {}),
                              performance=live.get('performance', {}), simulated_seconds=result['sim_seconds'])
            report['passed'] = (code == 0 and covered and 'HANG OFF' in commands
                                and report['minimum_root_height'] > .45
                                and report['maximum_joint_speed'] < 30
                                and status.get('phase') == 'IDLE')
            (out/'instant_report.json').write_text(json.dumps(report, indent=2)+'\n')
            print(json.dumps(report, indent=2))
            print(f'Report: {out / "instant_report.json"}')
            if not report['passed']:
                raise SystemExit(1)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


if __name__ == '__main__':
    main()
