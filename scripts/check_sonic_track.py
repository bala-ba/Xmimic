"""Verify the bundled SONIC encoder/decoder and references, without ROS or hardware."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'sdk'))
from policy.sonic_track.sonic_runtime import Contract, Reference, SonicPolicy, sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    folder = ROOT/'sdk/policy/sonic_track'
    cfg = yaml.safe_load((folder/'config/sonic_track.yaml').read_text())
    resolve = lambda name: (ROOT/'sdk'/Path(name).expanduser()).resolve()
    contract = Contract(resolve(cfg['export_dir']))
    policy = SonicPolicy(contract)
    if sha256(contract.export/'validation_vectors.npz') != contract.manifest['hashes']['validation_vectors.npz']:
        raise ValueError('Frozen SONIC validation vectors changed')
    token_error = action_error = 0.
    with np.load(contract.export/'validation_vectors.npz', allow_pickle=False) as vectors:
        for enc, dec, token_ref, action_ref in zip(vectors['encoder_input'], vectors['decoder_input'],
                                                 vectors['token_reference'], vectors['action_reference']):
            action, token, _ = policy.infer(enc, dec[64:])
            np.testing.assert_allclose(token, token_ref, atol=1e-5, rtol=1e-5)
            np.testing.assert_allclose(action, action_ref, atol=1e-4, rtol=1e-5)
            token_error = max(token_error, float(np.max(np.abs(token-token_ref))))
            action_error = max(action_error, float(np.max(np.abs(action-action_ref))))
    motions = []
    for name in [cfg['idle_motion_file'], *cfg['motion_files']]:
        path = resolve(name)
        ref = Reference(path, contract, 0., 0., 0.)
        motions.append(dict(file=path.name, sha256=sha256(path), frames=len(ref.q), duration=float(ref.times[-1])))
    report = dict(passed=True, training_step=contract.manifest['training_step'],
                  max_token_error=token_error, max_action_error=action_error, motions=motions)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
