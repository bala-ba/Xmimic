"""Verify packaged InstantTrack exports on CPU; no ROS or hardware connection."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'sdk'))
from policy.instant_track.runtime import Runtime, observation
from policy.instant_track.reference import MotionReference, InstantPlaylist


def check(export):
    runtime = Runtime(export)
    error = 0.0
    with np.load(runtime.export / 'validation.npz', allow_pickle=False) as vectors:
        for i, frame in enumerate(vectors['frame']):
            motion = runtime.motions[int(vectors['motion'][i])]
            actual = observation(vectors['q'][i], vectors['dq'][i], vectors['omega'][i],
                                 vectors['quat'][i], vectors['previous'][i], runtime.default,
                                 motion['root_R'][frame])
            np.testing.assert_allclose(actual, vectors['obs'][i], rtol=1e-5, atol=1e-6)
            action, _ = runtime.infer(vectors['history'][i], motion['goal'][frame])
            np.testing.assert_allclose(action, vectors['action'][i], rtol=2e-5, atol=2e-5)
            error = max(error, float(np.max(np.abs(action - vectors['action'][i]))))
    cfg = yaml.safe_load((ROOT/'sdk/policy/instant_track/config/instant_track.yaml').read_text())
    idle_path = (ROOT/'sdk'/Path(cfg['idle_motion_file']).expanduser()).resolve()
    idle = MotionReference.from_idle(idle_path, runtime)
    goal_error = 0.
    for i, motion in enumerate(runtime.motions):
        ref = MotionReference.from_export(runtime, i)
        playlist = InstantPlaylist([ref], idle, idle.q[0], idle.quat[0], 2., 1., 1.)
        playlist.play(3.)
        for frame in np.linspace(2, len(ref.q)-12, 5, dtype=int):
            goal, _ = playlist.goal(4.+.02*frame)
            np.testing.assert_allclose(goal, motion['goal'][frame], rtol=2e-5, atol=2e-5)
            goal_error = max(goal_error, float(np.max(np.abs(goal-motion['goal'][frame]))))
    print(f'PASS {export.name}: checksums, observations, ONNX, IDLE/goal layout; '
          f'max action error {error:.8g}, goal error {goal_error:.8g}')
    return dict(bundle=export.name, max_action_error=error,
                max_goal_error=goal_error, idle_frames=len(idle.q),
                idle_sha256=hashlib.sha256(idle_path.read_bytes()).hexdigest(),
                motion_frames=[len(m['q']) for m in runtime.motions])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--export-dir', type=Path, help='Check only this bundle; default: all packaged bundles')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.export_dir:
        exports = [args.export_dir.resolve()]
    else:
        folder = ROOT / 'sdk/policy/instant_track'
        cfg = yaml.safe_load((folder / 'config/instant_track.yaml').read_text())
        selected = (ROOT / 'sdk' / cfg['export_dir']).resolve()
        exports = sorted({selected, *(p.parent for p in (folder / 'model').glob('*/manifest.json'))})
        exports = [directory for directory in exports if (directory/'policy.onnx').is_file()]
        if not exports:
            print('No optional legacy InstantTrack ONNX installed; the SDK uses bundled PartyMimic.')
    results = [check(export) for export in exports]
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
