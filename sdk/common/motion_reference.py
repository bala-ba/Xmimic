"""Shared pose blending and interactive motion playlists; no policy or ROS imports."""
import numpy as np
from scipy.spatial.transform import Rotation


def rotation(wxyz):
    return Rotation.from_quat(np.asarray(wxyz)[..., [1, 2, 3, 0]])


def wxyz(rot):
    return rot.as_quat()[..., [3, 0, 1, 2]]


def blend_pose(first, last, elapsed, duration):
    """Hermite joint transition preserving endpoint positions and velocities."""
    if elapsed <= 0:
        return first
    if elapsed >= duration:
        return last
    u = elapsed / duration
    q0, v0, p0, r0 = first
    q1, v1, p1, r1 = last
    q = ((2*u**3-3*u**2+1)*q0 + (u**3-2*u**2+u)*duration*v0
         + (-2*u**3+3*u**2)*q1 + (u**3-u**2)*duration*v1)
    v = ((6*u**2-6*u)/duration*q0 + (3*u**2-4*u+1)*v0
         + (-6*u**2+6*u)/duration*q1 + (3*u**2-2*u)*v1)
    weight = u*u*(3-2*u)
    relative = rotation(r0).inv() * rotation(r1)
    quat = wxyz(rotation(r0) * Rotation.from_rotvec(relative.as_rotvec()*weight))
    return q, v, p0 + weight*(p1-p0), quat


class LoopingReference:
    """Play the complete clip, then close its seam without a frame-zero jump."""
    def __init__(self, reference, blend_duration=1.):
        if not np.isfinite(blend_duration) or blend_duration <= 0:
            raise ValueError("Idle loop seam duration must be positive and finite")
        if reference.start != 0 or reference.blend != 0:
            raise ValueError("Idle loop requires an unprefixed motion reference")
        self.reference = reference
        self.duration = float(reference.times[-1])
        self.blend = float(blend_duration)
        self.period = self.duration + self.blend
        self.first = tuple(x[0].copy() for x in reference.sample(0.))
        self.last = tuple(x[0].copy() for x in reference.sample(self.duration))

    def sample(self, elapsed):
        phase = max(0., float(elapsed)) % self.period
        if phase < self.duration:
            return tuple(x[0] for x in self.reference.sample(phase))
        return blend_pose(self.last, self.first, phase-self.duration, self.blend)


class ReferencePlaylist:
    """Interactive references only: never write robot state or reset policy history.

    IDLE continuously tracks a dedicated loop, independently of clip selection.
    Stop and natural completion blend back to that loop. Future samples include
    the same loop seam and return transition as the current reference samples.
    """
    def __init__(self, references, ready_time=4., blend_duration=1., heading=0.,
                 *, idle_reference=None, idle_start=0., idle_loop_blend=1.):
        if not references or not np.isfinite(blend_duration) or blend_duration <= 0:
            raise ValueError("Interactive playback requires references and a positive blend")
        if not np.isfinite(ready_time) or ready_time < 0:
            raise ValueError("Interactive ready time must be nonnegative and finite")
        if not np.isfinite(idle_start) or idle_start < 0:
            raise ValueError("Idle start must be nonnegative and finite")
        self.references = references
        self.c = references[0].c
        self.ground_height = references[0].ground_height
        self.ready_time = max(ready_time, idle_start + blend_duration)
        self.blend = blend_duration
        self.selected = 0
        self.active = -1
        self.mode = "IDLE"
        self.events = []
        self.idle_loop = LoopingReference(idle_reference or references[0], idle_loop_blend)
        initial = (self.c.default.copy(), np.zeros(29),
                   np.array([0., 0., self.ground_height]), wxyz(Rotation.from_euler("z", heading)))
        self._set_idle_transition(initial, idle_start)

    def _event(self, t, action):
        event = dict(time=float(t), action=action, selected_motion_index=self.selected,
                     active_motion_index=self.active)
        self.events.append(event)

    def select(self, offset, t):
        self.selected = (self.selected + offset) % len(self.references)
        self._event(t, "select")

    def _set_idle_transition(self, origin, start):
        self.idle_origin = origin
        self.idle_start = start
        self.idle_epoch = start + self.blend
        mat = rotation(origin[3]).as_matrix()
        yaw = np.arctan2(mat[1, 0], mat[0, 0])
        self.idle_alignment = Rotation.from_euler("z", yaw)
        anchor = np.array([origin[2][0], origin[2][1], self.ground_height])
        self.idle_offset = anchor - self.idle_alignment.apply(self.idle_loop.first[2])

    def _loop_pose(self, elapsed):
        q, v, pos, quat = self.idle_loop.sample(elapsed)
        return (q, v, self.idle_alignment.apply(pos) + self.idle_offset,
                wxyz(self.idle_alignment * rotation(quat)))

    def _idle_pose(self, t):
        if t < self.idle_epoch:
            return self._transition(self.idle_origin, self._loop_pose(0.), t-self.idle_start)
        return self._loop_pose(t-self.idle_epoch)

    def _motion_pose(self, elapsed):
        q, v, pos, quat = (x[0] for x in self.references[self.active].sample(elapsed))
        return q, v, self.alignment.apply(pos) + self.offset, wxyz(self.alignment * rotation(quat))

    def _transition(self, first, last, elapsed):
        return blend_pose(first, last, elapsed, self.blend)

    def play(self, t):
        self.advance(t)
        if t + 1e-9 < self.ready_time:
            return f"Standing preparation: play is available at t={self.ready_time:g}s"
        if self.mode != "IDLE":
            return "Motion is active: return to IDLE before playing again"
        self.play_origin = self._idle_pose(t)
        self.active = self.selected
        self.started = t
        self.mode = "PLAYING"
        mat = rotation(self.play_origin[3]).as_matrix()
        self.alignment = Rotation.from_euler("z", np.arctan2(mat[1, 0], mat[0, 0]))
        initial_pos = self.references[self.active].pos[0]
        self.offset = self.play_origin[2] - self.alignment.apply(initial_pos)
        self.first = self._motion_pose(0.)
        self.return_start = t + self.blend + self.references[self.active].times[-1]
        self.last = self._motion_pose(self.references[self.active].times[-1])
        self._set_idle_transition(self.last, self.return_start)
        self._event(t, "play")
        return f"Playing {self.active + 1}/{len(self.references)}: {self.references[self.active].path.stem}"

    def stop(self, t):
        self.advance(t)
        if self.mode == "IDLE":
            return "Already IDLE"
        if self.mode == "RETURNING":
            return "Returning to IDLE"
        self.last = tuple(x[0].copy() for x in self.sample(t))
        self.return_start = t
        self._set_idle_transition(self.last, self.return_start)
        self.mode = "RETURNING"
        self._event(t, "stop")
        return "Returning to IDLE"

    def advance(self, t):
        if self.mode == "PLAYING" and t + 1e-9 >= self.return_start:
            self.mode = "RETURNING"
            self._event(self.return_start, "motion_finished")
        if self.mode == "RETURNING" and t + 1e-9 >= self.return_start + self.blend:
            self.mode = "IDLE"
            self.active = -1
            self._event(self.return_start + self.blend, "idle")

    def sample(self, sim_times):
        poses = []
        for t in np.atleast_1d(sim_times).astype(float):
            if self.mode == "IDLE":
                pose = self._idle_pose(t)
            elif self.mode == "RETURNING" or t >= self.return_start:
                pose = self._idle_pose(t)
            elif t < self.started + self.blend:
                pose = self._transition(self.play_origin, self.first, t-self.started)
            else:
                pose = self._motion_pose(t-self.started-self.blend)
            poses.append(pose)
        return tuple(np.asarray([pose[i] for pose in poses]) for i in range(4))

    def future(self, t):
        # IDLE previews its loop, never a selected but not yet started clip.
        return self.sample(t + np.arange(10) * .1)

    def status(self):
        selected = self.references[self.selected].path.stem
        playing = self.references[self.active].path.stem if self.active >= 0 else "none"
        idle = self.idle_loop.reference.path.stem
        return f"IDLE loop: {idle}\nSelected [{self.selected+1}/{len(self.references)}]: {selected}\nPlaying: {playing}"

