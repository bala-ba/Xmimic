"""InstantTrack's 20 ms future goals over the shared IDLE/PLAYING playlist."""
from pathlib import Path

import joblib
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from common.motion_reference import ReferencePlaylist, blend_pose, rotation, wxyz


class MotionReference:
    def __init__(self, runtime, name, q, dq, pos, quat):
        self.c, self.path = runtime, Path(name)
        self.start = self.blend = 0.
        self.ground_height = float(pos[0, 2])
        self.q, self.vel = np.asarray(q), np.asarray(dq)
        self.times = np.arange(len(q)) * .02
        if (len(q) < 3 or self.q.shape != (len(q), 29) or self.vel.shape != self.q.shape
                or np.shape(pos) != (len(q), 3) or np.shape(quat) != (len(q), 4)
                or not all(np.isfinite(x).all() for x in (q, dq, pos, quat))):
            raise ValueError('Invalid InstantTrack reference arrays')
        rots = rotation(quat)
        R = rots[0].as_matrix()
        align = Rotation.from_euler('z', -np.arctan2(R[1, 0], R[0, 0]))
        self.pos = align.apply(pos - pos[0])
        self.pos[:, 2] += self.ground_height
        self.quat = wxyz(align * rots)
        self.rotations = Slerp(self.times, rotation(self.quat))

    @classmethod
    def from_export(cls, runtime, index):
        m = runtime.motions[index]
        return cls(runtime, runtime.manifest['motions'][index]['name'],
                   m['q'], m['dq'], m['root_pos'], m['root_quat'])

    @classmethod
    def from_idle(cls, path, runtime):
        path = Path(path)
        data = joblib.load(path)  # Trusted bundled MotionLib file, MJCF/serial order.
        if list(data) != [path.stem]:
            raise ValueError('Expected one named IDLE motion')
        data = data[path.stem]
        fps = float(data['fps'])
        q = np.asarray(data['dof'], dtype=float)[:, runtime.serial_to_policy]
        pos = np.asarray(data['root_trans_offset'], dtype=float)
        quat = np.asarray(data['root_rot'], dtype=float)  # source xyzw
        if (not np.isfinite(fps) or fps <= 0 or len(q) < 3 or q.shape != (len(q), 29)
                or pos.shape != (len(q), 3) or quat.shape != (len(q), 4)
                or not all(np.isfinite(x).all() for x in (q, pos, quat))):
            raise ValueError('Invalid IDLE source motion')
        source_times = np.arange(len(q)) / fps
        # InstantTrack MotionLib includes every 50 Hz sample up to the last source time.
        times = np.arange(int(np.floor(source_times[-1]/.02))+1) * .02
        if len(times) < 3:
            raise ValueError('IDLE reference is too short')
        q = np.stack([np.interp(times, source_times, x) for x in q.T], axis=1)
        pos = np.stack([np.interp(times, source_times, x) for x in pos.T], axis=1)
        quat = wxyz(Slerp(source_times, Rotation.from_quat(quat))(times))
        # InstantTrack training uses central differences, unlike SONIC forward differences.
        dq = np.gradient(q, .02, axis=0)
        return cls(runtime, path, q, dq, pos, quat)

    def sample(self, times):
        times = np.atleast_1d(times)
        ts = np.clip(times, 0., self.times[-1])
        interp = lambda a: np.stack([np.interp(ts, self.times, x) for x in a.T], axis=1)
        q, dq, pos = interp(self.q), interp(self.vel), interp(self.pos)
        dq[(times < 0) | (times > self.times[-1])] = 0.
        return q, dq, pos, wxyz(self.rotations(ts))


class InstantPlaylist(ReferencePlaylist):
    def __init__(self, references, idle, initial_q, initial_quat, preparation, blend, loop_blend):
        heading_R = rotation(initial_quat).as_matrix()
        heading = np.arctan2(heading_R[1, 0], heading_R[0, 0])
        super().__init__(references, preparation, blend, heading, idle_reference=idle,
                         idle_start=0., idle_loop_blend=loop_blend)
        self.preparation = preparation
        self.ready_time = preparation
        self.ground_height = idle.ground_height
        initial = (initial_q.copy(), np.zeros(29), np.array([0., 0., idle.ground_height]),
                   np.asarray(initial_quat).copy())
        self._set_idle_transition(initial, 0.)
        self.idle_epoch = preparation
        self.initializing = True

    def _set_idle_transition(self, origin, start):
        self.initializing = False
        super()._set_idle_transition(origin, start)

    def _idle_pose(self, t):
        if self.initializing and t < self.idle_epoch:
            return blend_pose(self.idle_origin, self._loop_pose(0.), t, self.preparation)
        return super()._idle_pose(t)

    def pause(self, t):
        self.advance(t)
        if self.mode != 'PLAYING':
            return
        self.held = tuple(x[0].copy() for x in self.sample(t))
        self.held[1][:] = 0.
        self.paused_at = t
        self.mode = 'HOLD'
        self._event(t, 'pause')

    def play(self, t):
        if self.mode == 'HOLD':
            shift = t-self.paused_at
            self.started += shift
            self.return_start += shift
            self.idle_start += shift
            self.idle_epoch += shift
            self.mode = 'PLAYING'
            self._event(t, 'resume')
            return 'Resuming motion'
        return super().play(t)

    def sample(self, times):
        if self.mode == 'HOLD':
            return tuple(np.repeat(x[None], len(np.atleast_1d(times)), axis=0) for x in self.held)
        return super().sample(times)

    def goal(self, t):
        # MotionLib.goal: f+1..f+10 at 20 ms, NOT SONIC's 100 ms future spacing.
        times = t + np.arange(1, 11)*.02
        _, _, current_pos, current_quat = self.sample(t)
        q, dq, pos, quat = self.sample(times)
        _, _, prev_pos, prev_quat = self.sample(times-.02)
        _, _, next_pos, next_quat = self.sample(times+.02)
        R = rotation(quat).as_matrix()
        current_R = rotation(current_quat[0]).as_matrix()
        H = Rotation.from_euler('z', np.arctan2(current_R[1, 0], current_R[0, 0])).as_matrix()
        # Central root derivatives match MotionLib; preview also sees seams and returns.
        velocity = (next_pos-prev_pos)/.04
        omega = (rotation(next_quat)*rotation(prev_quat).inv()).as_rotvec()/.04
        local = lambda x: np.einsum('nji,nj->ni', R, x)
        goal = np.concatenate(((pos-current_pos[0])@H,
                               (H.T@R)[..., :2].reshape(10, 6),
                               local(velocity), local(omega), q, .1*dq), axis=1)
        return goal.reshape(730).astype(np.float32), current_R
