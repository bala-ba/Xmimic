"""Run the released TienKung3 controllers in native MuJoCo, with no ROS or Torch dependency."""
import argparse
import contextlib
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sdk"))
from policy.partymimic import DEFAULT_MODEL, MODELS, MODEL_DIR


def load_scene(runtime):
    import mujoco
    import numpy as np
    if mujoco.mj_versionString().split(".")[0] != "4":
        raise RuntimeError("The native benchmark requires MuJoCo 4")
    base = ROOT / "assets/tienkung3"
    model = mujoco.MjModel.from_xml_path(str(base / "scene.xml"))
    with np.load(base / "training_parameters.npz", allow_pickle=False) as oracle:
        for key in oracle.files:
            np.testing.assert_allclose(getattr(model, key), oracle[key], rtol=2e-5, atol=1e-7, err_msg=key)
    names = runtime.manifest["joint_names"]
    joints = np.array([model.joint("robot/" + name).id for name in names])
    ids = np.array([model.actuator("robot/" + name).id for name in names])
    np.testing.assert_array_equal(model.jnt_qposadr[joints], np.arange(7, 36))
    np.testing.assert_array_equal(model.jnt_dofadr[joints], np.arange(6, 35))
    np.testing.assert_array_equal(model.actuator_trnid[ids, 0], joints)
    np.testing.assert_allclose(model.actuator_gainprm[ids, 0], runtime.kp)
    np.testing.assert_allclose(-model.actuator_biasprm[ids, 2], runtime.kd)
    np.testing.assert_allclose(model.actuator_forcerange[ids], np.column_stack((-runtime.effort, runtime.effort)))
    np.testing.assert_allclose(model.opt.timestep, .005)
    model.geom_friction[:, 0] = 1.
    return model, ids


def check(label):
    import numpy as np
    from policy.instant_track.runtime import Runtime
    r = Runtime(MODEL_DIR / label)
    meta = r.manifest
    with (r.export / meta["checkpoint"]).open("rb") as f:
        digest = hashlib.sha256()
        for block in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(block)
    if digest.hexdigest() != meta["checkpoint_sha256"]:
        raise ValueError(f"{label}: checkpoint checksum mismatch")
    load_scene(r)
    with np.load(r.export / "validation.npz") as v:
        actual = [r.infer(h, g)[0] for h, g in zip(v["history"], v["goal"])]
        np.testing.assert_allclose(actual, v["action"], atol=4e-5, rtol=2e-5)
        print(f"{label}: checkpoint, ONNX, scene and PyTorch vectors OK. Max action error {np.max(np.abs(actual-v['action'])):.2g}")


def simulate(args):
    import mujoco
    import numpy as np
    from policy.instant_track.runtime import Runtime, observation, rotation
    from policy.partymimic.reference import load_motion
    r = Runtime(MODEL_DIR / args.model)
    motion = load_motion(args.motion, r.manifest["joint_names"]) if args.motion else r.motions[0]
    model, ids = load_scene(r)
    d = mujoco.MjData(model)
    q, quat = motion["q"], motion["root_quat"]
    d.qpos[:] = np.r_[motion["root_pos"][0], quat[0], np.clip(q[0], *model.jnt_range[1:].T)]
    d.qvel[:] = np.r_[motion["root_vel"][0], rotation(quat[0]).T @ motion["root_omega"][0], motion["dq"][0]]
    mujoco.mj_forward(model, d)
    action = np.zeros(29, dtype=np.float32)
    history = None
    error2 = 0.
    steps = 0
    reason = "complete"
    frames = len(q)-1
    viewer = contextlib.nullcontext(None)
    if args.view:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, d)
    with viewer as window:
        start = time.monotonic()
        for i in range(frames):
            if window and not window.is_running():
                reason = "viewer closed"
                break
            obs = observation(d.qpos[7:], d.qvel[6:], d.qvel[3:6], d.qpos[3:7], action, r.default, rotation(quat[i]))
            if history is None:
                history = np.repeat(obs[None], 10, axis=0)
            else:
                history[:-1] = history[1:]
                history[-1] = obs
            action, target = r.infer(history, motion["goal"][i])
            d.ctrl[ids] = target
            mujoco.mj_step(model, d, nstep=4)
            if not np.all(np.isfinite(d.qpos)) or not np.all(np.isfinite(d.qvel)) or any(w.number for w in d.warning):
                raise RuntimeError(f"MuJoCo dynamics warning at step {i+1}")
            steps += 1
            error2 += np.mean((d.qpos[7:]-q[steps])**2)
            if window:
                window.cam.lookat[:] = d.qpos[:3]
                window.sync()
                time.sleep(max(0, start+steps*.02-time.monotonic()))
            if abs(d.qpos[2]-motion["root_pos"][steps, 2]) > .25:
                reason = "height"
                break
            if abs(rotation(d.qpos[3:7])[2, 2]-rotation(quat[steps])[2, 2]) > .8:
                reason = "tilt"
                break
    print(json.dumps(dict(model=args.model, motion=args.motion.name if args.motion else r.manifest["motions"][0]["name"],
                          steps=steps, reference_steps=frames, reason=reason, seconds=steps*.02,
                          joint_rmse_deg=float(np.rad2deg(np.sqrt(error2/steps))) if steps else None)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    verify = sub.add_parser("check")
    verify.add_argument("--model", choices=MODELS)
    sim = sub.add_parser("sim")
    sim.add_argument("--model", choices=MODELS, default=DEFAULT_MODEL)
    sim.add_argument("--motion", type=Path, help="Retarget_X NPZ with qpos and fps")
    sim.add_argument("--view", action="store_true", help="Open the real-time MuJoCo viewer")
    args = p.parse_args()
    if args.cmd == "list":
        for label in MODELS:
            print(label, json.loads((MODEL_DIR / label / "manifest.json").read_text())["training_run"])
    elif args.cmd == "check":
        for label in [args.model] if args.model else MODELS:
            check(label)
    else:
        simulate(args)


if __name__ == "__main__":
    main()
