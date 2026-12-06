"""Prepare a TienKung3 qpos reference and its 50 Hz PartyMimic goals."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

DT = 0.02


def load_motion(path, joint_names):
    with np.load(path, allow_pickle=False) as source:
        pose = np.asarray(source["qpos"], dtype=np.float64)
        fps = float(source["fps"].item())
        names = source["joint_names"].astype(str).tolist() if "joint_names" in source else list(joint_names)
    if len(names) != 29 or set(names) != set(joint_names):
        raise ValueError("Expected the 29 TienKung3 serial joint names")
    if pose.ndim != 2 or pose.shape[1] != 36 or len(pose) < 3 or not np.isfinite(pose).all():
        raise ValueError("Expected at least three finite qpos rows with 36 columns")
    if not np.isfinite(fps) or fps <= 0 or np.any(np.linalg.norm(pose[:, 3:7], axis=1) < 1e-8):
        raise ValueError("Invalid motion frame rate or root quaternion")
    q = pose[:, [7 + names.index(name) for name in joint_names]]
    pos = pose[:, :3]
    root = Rotation.from_quat(pose[:, [4, 5, 6, 3]])
    if fps != 50.:
        times = np.arange(len(q)) / fps
        target = np.arange(int(np.floor(np.nextafter(times[-1] / DT, np.inf))) + 1) * DT
        target = np.minimum(target, times[-1])
        if len(target) < 3:
            raise ValueError("Clip must span at least two policy steps")
        q = np.column_stack([np.interp(target, times, v) for v in q.T])
        pos = np.column_stack([np.interp(target, times, v) for v in pos.T])
        root = Slerp(times, root)(target)
    R = root.as_matrix()
    dq = np.gradient(q, DT, axis=0)
    vel = np.gradient(pos, DT, axis=0)
    omega = np.empty_like(vel)
    omega[1:-1] = (root[2:] * root[:-2].inv()).as_rotvec() / (2 * DT)
    omega[0] = (root[1] * root[0].inv()).as_rotvec() / DT
    omega[-1] = (root[-1] * root[-2].inv()).as_rotvec() / DT
    # Preserve the velocity of the true last frame. Only virtual held samples are stationary.
    future = np.arange(len(q))[:, None] + np.arange(1, 11)
    valid = (future < len(q))[..., None]
    ix = np.minimum(future, len(q) - 1)
    yaw = np.arctan2(R[:, 1, 0], R[:, 0, 0])
    heading_inv = Rotation.from_euler("z", -yaw).as_matrix()
    dp = np.einsum("nij,nkj->nki", heading_inv, pos[ix] - pos[:, None])
    orientation = (heading_inv[:, None] @ R[ix])[..., :2].reshape(len(q), 10, 6)
    goal = np.concatenate((dp, orientation, root.inv().apply(vel)[ix] * valid,
                           root.inv().apply(omega)[ix] * valid, q[ix], .1 * dq[ix] * valid), axis=-1)
    return dict(q=q, dq=dq, root_pos=pos, root_quat=root.as_quat()[:, [3, 0, 1, 2]],
                root_vel=vel, root_omega=omega, goal=goal.reshape(len(q), 730).astype(np.float32))
