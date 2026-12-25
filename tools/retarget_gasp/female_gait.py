"""Give GASP clips the walk, run and idle of a female reference.

Epic's loops and the reference's loops are compared at the same points of the stride. The difference is
split into posture, its average, and movement, the rest. Every clip receives both at its own stride phase,
so starts, stops, turns and strafes all move alike. Epic's root motion, contacts, timing and swinging feet
stay as authored. Each footprint moves sideways by one fixed amount and holds still on the ground.

GameReference reads Starfield's own female animations. Its output contains poses derived from them, so keep
that out of commits. female_carriage.py has a reference that uses none.
"""
from __future__ import annotations

import re
import struct
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from af_reader import FPS, decode_af
from ba2_reader import Ba2Archive
from retarget_starfield import RetargetedClip, StarfieldRig, rebuild_clip

GAME_RIG = "meshes/actors/human/characterassets/female/skeleton.rig"
GAME_CLIPS = "meshes/actors/human/animations/melee/unarmed/{}.af"

# Game references. Runs are listed by speed in m/s and blended to match Epic's loop.
IDLE = "player/female/relaxed_idle"
WALK = "female/relaxed_walkforward"
RUNS = ((3.30, "player/female/relaxed_jogforward"), (5.00, "player/female/relaxed_runforward"),
        (7.78, "player/female/sprint"))
# GASP direction: angle, game direction, mirrored. The game has no matching back left footwork of its own.
DIRECTIONS = {"LL": (90, "left", False), "BL": (135, "backwardright", True), "B": (180, "backward", False),
              "BR": (-135, "backwardright", False), "RL": (-90, "right", False)}
STYLES = ("Relaxed", "Neutral")
# Every source FemaleGait learns from.
LOOPS = tuple(f"{folder}/M_{style}_{name}.uasset" for style in STYLES for folder, name in (
    ("Idle", "Stand_Idle_Loop"), ("Sprint", "Sprint_Loop_F"),
    *((pace, f"{pace}_Loop_{direction}") for pace in ("Walk", "Run") for direction in ("F", *DIRECTIONS))))

# How many harmonics of the stride her movement may use.
HARMONICS = {"walk": 5, "jog": 4, "sprint": 3}

PHASES = 96               # samples per stride
MAX_WALK = 1.9            # m/s
UPRIGHT = (0.87, 0.97)    # body height, as a share of the idle's, over which a crouched clip counts as standing
POSTURE_EASE_SEC = 0.12   # how quickly posture may move between gaits
PHASE_EASE_SEC = 0.10
MAX_PLANTED_REACH = 0.985   # a planted leg this straight still gets the foot to the floor
MAX_LEG_REACH = 0.992       # same soft limit as foot IK in game
# Share of a leg's length over which it eases into full reach. A foot in the air can give way sooner.
PLANTED_EASE = 0.006
SWING_EASE = 0.060
EASE_CHANGE_SEC = 0.07  # how gradually one takes over from the other
TAKEOFF_SEC = 0.30      # how long she takes to rise into the posture of a jump
LANDING_SEC = 0.60      # and to come out of it once a foot is down
HAND_CLEARANCE = 0.125    # m from hip joint to wrist. The game's own walk stays just outside it.
UNMOVED = 0.002           # m, a foot this close to its place counts as there

SPINE = ("COM", "C_Waist", "C_Spine", "C_Spine1", "C_Spine2", "C_Chest", "C_Neck", "C_Neck1", "C_Head")
ARM = ("Clavicle", "Biceps", "Forearm", "Wrist")
LEG = ("Thigh", "Calf", "Foot", "Toe")
# Share of a bone's roll that each helper bone takes up, from the game's rig.
TWIST_SHARES = {"C_Neck": {"C_Neck_Twist": -0.7}} | {
    f"{side}_{bone}": {f"{side}_{bone}_Twist{suffix}": share for suffix, share in shares.items()} for side in "LR"
    for bone, shares in {"Thigh": {"": -0.9, 1: -0.5}, "Biceps": {"": -0.8, 1: -0.5},
                         "Wrist": {"": 0.3, 1: 0.5, 2: 0.9}}.items()}
TAU = 2 * np.pi


# Rotations are x, y, z, w with any number of leading axes.

def q_mul(a, b):
    ax, ay, az, aw = np.moveaxis(a, -1, 0)
    bx, by, bz, bw = np.moveaxis(b, -1, 0)
    return np.stack([aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz], -1)


def q_conj(q):
    return q * np.array([-1.0, -1.0, -1.0, 1.0])


def q_unit(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def q_rotate(q, v):
    t = 2 * np.cross(q[..., :3], v)
    return v + q[..., 3:] * t + np.cross(q[..., :3], t)


def q_near(q, reference):
    """The same rotation, signed to interpolate the short way from `reference`."""
    return np.where((q * reference).sum(-1, keepdims=True) < 0, -q, q)


def q_log(q):
    """Rotation vector in radians."""
    q = np.where(q[..., 3:] < 0, -q, q)
    size = np.linalg.norm(q[..., :3], axis=-1, keepdims=True)
    return q[..., :3] * np.where(size > 1e-9, 2 * np.arctan2(size, q[..., 3:]) / np.maximum(size, 1e-12), 2.0)


def q_exp(v):
    angle = np.linalg.norm(v, axis=-1, keepdims=True)
    scale = np.where(angle > 1e-9, np.sin(angle / 2) / np.maximum(angle, 1e-12), 0.5)
    return np.concatenate([v * scale, np.cos(angle / 2)], -1)


def q_between(a, b):
    """Shortest rotation taking unit vector `a` onto `b`."""
    return q_unit(np.concatenate([np.cross(a, b), 1 + (a * b).sum(-1, keepdims=True)], -1) + [1e-12, 0, 0, 0])


def q_mean(q):
    return q_unit(q_near(q, q[:1]).mean(0))


def heading(q):
    """Counter-clockwise yaw of the forward axis."""
    forward = q_rotate(q, np.broadcast_to([0.0, 1.0, 0.0], q.shape[:-1] + (3,)))
    return np.arctan2(-forward[..., 0], forward[..., 1])


def unit(v):
    return v / np.maximum(1e-9, np.linalg.norm(v, axis=-1, keepdims=True))


def wrap(angle):
    return (angle + np.pi) % TAU - np.pi


def turn(angle, v):
    """Rotate ground vectors counter-clockwise."""
    c, s = np.cos(angle), np.sin(angle)
    return np.stack([v[..., 0] * c - v[..., 1] * s, v[..., 0] * s + v[..., 1] * c], -1)


# Signals run along the first axis, one row per frame.

def ease(x):
    x = np.clip(x, 0, 1)
    return x * x * (3 - 2 * x)


def ramp(low, high, x):
    return ease((x - low) / (high - low))


def scale(weight, x):
    """Multiply each frame of `x` by its weight."""
    return weight.reshape(weight.shape + (1,) * (np.ndim(x) - weight.ndim)) * x


def smooth(x, sigma, keep_ends=False):
    """Gaussian blur over `sigma` frames. `keep_ends` leaves the first and last value unchanged."""
    if sigma < 0.2 or len(x) < 2:
        return x
    radius = int(np.ceil(3.5 * sigma))
    kernel = np.exp(-0.5 * (np.arange(-radius, radius + 1) / sigma) ** 2)
    mode = {"mode": "reflect", "reflect_type": "odd"} if keep_ends else {"mode": "edge"}
    padded = np.pad(x, [(radius, radius)] + [(0, 0)] * (np.ndim(x) - 1), **mode)
    return np.apply_along_axis(np.convolve, 0, padded, kernel / kernel.sum(), "valid")


def _small(x, limit):
    """Keep small vectors and fade out those longer than `limit`, which are no accident."""
    return x * np.exp(-(np.linalg.norm(x, axis=-1, keepdims=True) / limit) ** 2)


def running_max(x, radius):
    return np.lib.stride_tricks.sliding_window_view(np.pad(x, radius, mode="edge"), 2 * radius + 1).max(-1)


def low_pass(x, harmonics):
    """Keep the first harmonics of one stride."""
    spectrum = np.fft.rfft(x, axis=0)
    spectrum[harmonics + 1:] = 0
    return np.fft.irfft(spectrum, len(x), 0)


def spans(mask) -> List[Tuple[int, int]]:
    edges = np.flatnonzero(np.diff(np.concatenate([[0], mask.astype(int), [0]])))
    return list(zip(edges[::2], edges[1::2]))


@dataclass
class Motion:
    """Local poses per frame and bone, with the root's path in metres and yaw in radians."""
    pos: np.ndarray
    rot: np.ndarray
    root: np.ndarray
    yaw: np.ndarray
    fps: float
    contact: Optional[np.ndarray] = None  # foot, frame

    @property
    def frames(self) -> int:
        return len(self.pos)

    @property
    def step(self) -> np.ndarray:
        return self.root[-1] - self.root[0]

    @property
    def speed(self) -> float:
        """Of a loop, in m/s."""
        return np.hypot(*self.step) * self.fps / (self.frames - 1)


class Skeleton:
    def __init__(self, rig: StarfieldRig) -> None:
        index = rig.name_to_idx
        self.parents = [bone.parent for bone in rig.bones]
        self.bind_pos = np.array([bone.bind_pos for bone in rig.bones])
        self.bind_rot = np.array([bone.bind_rot for bone in rig.bones])
        self.world_bind = np.array(rig.world_bind_rot)
        self.com = index["COM"]
        self.hips = index["C_Hips"]
        self.legs = [[index[f"{side}_{bone}"] for bone in LEG] for side in "LR"]
        self.spine = [index[name] for name in SPINE]
        self.arms = [[index[f"{side}_{bone}"] for bone in ARM] for side in "LR"]
        self.styled = [self.hips, *self.spine, *self.arms[0], *self.arms[1]]
        self.hinges = [self._hinge(leg) for leg in self.legs]
        self.leg_length = [np.linalg.norm(self.bind_pos[leg[1:3]], axis=1).sum() for leg in self.legs]
        self.twists = [(index[helper], index[bone], share)
                       for bone, helpers in TWIST_SHARES.items() for helper, share in helpers.items()]
        swap = {"L_": "R_", "R_": "L_"}
        self.twin = [index.get(swap.get(bone.name[:2], bone.name[:2]) + bone.name[2:], i)
                     for i, bone in enumerate(rig.bones)]

    def _hinge(self, leg):
        """The knee's axis in the thigh's own frame, from the slight bend of the bind pose."""
        _, calf, foot, _ = leg
        return unit(np.cross(self.bind_pos[calf], q_rotate(self.bind_rot[calf], self.bind_pos[foot])))

    def world(self, pos, rot):
        world_pos, world_rot = np.empty_like(pos), np.empty_like(rot)
        for i, parent in enumerate(self.parents):
            if parent < 0:
                world_pos[:, i], world_rot[:, i] = pos[:, i], rot[:, i]
            else:
                world_rot[:, i] = q_mul(world_rot[:, parent], rot[:, i])
                world_pos[:, i] = world_pos[:, parent] + q_rotate(world_rot[:, parent], pos[:, i])
        return world_pos, world_rot

    def ankles(self, pos, rot):
        world_pos = self.world(pos, rot)[0]
        return np.stack([world_pos[:, leg[2]] for leg in self.legs], 1)

    def knee(self, world_pos, world_rot, foot):
        """Unit direction the knee points, square to the line from hip to ankle.

        A nearly straight leg can bend far off its hinge without showing it. The thigh does not turn along, so
        the knee would swing sideways once the leg bends more. The hinge decides in those frames.
        """
        hip, knee, ankle = (world_pos[:, bone] for bone in self.legs[foot][:3])
        along = unit(ankle - hip)
        hinged = unit(np.cross(along, q_rotate(world_rot[:, self.legs[foot][0]], self.hinges[foot])))
        beside = np.cross(along, hinged)
        off = np.arctan2(((knee - hip) * beside).sum(-1), ((knee - hip) * hinged).sum(-1))
        off *= 1 - ramp(0.2, 0.5, np.abs(off))
        return scale(np.cos(off), hinged) + scale(np.sin(off), beside)

    def foot_heading(self, world_rot, foot):
        return heading(q_mul(world_rot, q_conj(self.world_bind[self.legs[foot][2]])))

    def roll(self, rot, bone):
        """Turn about the bone's own length, relative to the bind pose."""
        delta = q_mul(q_conj(self.bind_rot[bone]), rot[:, bone])
        return 2 * np.arctan2(delta[:, 0], delta[:, 3])

    def mirrored(self, motion: Motion) -> Motion:
        world = self.world(motion.pos, motion.rot)[1]
        world = q_mul(q_mul(world, q_conj(self.world_bind))[:, self.twin] * [1, -1, -1, 1], self.world_bind)
        rot = np.stack([world[:, i] if parent < 0 else q_mul(q_conj(world[:, parent]), world[:, i])
                        for i, parent in enumerate(self.parents)], 1)
        pos = motion.pos.copy()
        pos[:, self.com, 0] *= -1
        return Motion(pos, rot, motion.root * [-1, 1], -motion.yaw, motion.fps)


def read_game_clip(archive: Ba2Archive, name: str, skeleton: Skeleton) -> Motion:
    low, high = struct.unpack_from("<2f", archive.read(GAME_RIG), 48)
    frames, tracks = decode_af(archive.read(GAME_CLIPS.format(name)), low, high)
    pos, rot = (np.repeat(bind[None], frames, 0) for bind in (skeleton.bind_pos, skeleton.bind_rot))
    time = np.arange(frames)
    for bone, ((rot_keys, rots), (pos_keys, moves)) in tracks.items():
        if bone >= len(skeleton.parents):
            continue
        if len(rot_keys):
            rot[:, bone] = q_mul(skeleton.bind_rot[bone], _slerp(rot_keys, rots, time))
        if len(pos_keys):
            move = np.stack([np.interp(time, pos_keys, axis) for axis in moves.T], 1)
            pos[:, bone] += q_rotate(skeleton.bind_rot[bone], move)
    root = pos[:, 0, :2] - pos[0, 0, :2]
    pos[:, 0], rot[:, 0] = skeleton.bind_pos[0], skeleton.bind_rot[0]
    # Locomotion loops never turn, so only the travel matters.
    return Motion(pos, rot, root, np.zeros(frames), FPS)


def _slerp(keys, rots, time):
    if len(keys) == 1:
        return np.repeat(rots, len(time), 0)
    rots = rots.copy()
    for i in range(1, len(rots)):
        rots[i] = q_near(rots[i], rots[i - 1])
    right = np.clip(np.searchsorted(keys, time, "right"), 1, len(keys) - 1)
    left = right - 1
    share = np.clip((time - keys[left]) / np.maximum(1e-9, keys[right] - keys[left]), 0, 1)
    return q_mul(rots[left], q_exp(scale(share, q_log(q_mul(q_conj(rots[left]), rots[right])))))


# Strides

def _steps(contact):
    """Touch-down and lift-off times of one foot, between frames."""
    down = np.flatnonzero((contact[:-1] < 0.5) & (contact[1:] >= 0.5))
    up = np.flatnonzero((contact[:-1] >= 0.5) & (contact[1:] < 0.5))
    return (down + (0.5 - contact[down]) / (contact[down + 1] - contact[down]),
            up + (contact[up] - 0.5) / (contact[up] - contact[up + 1]))


def _loop_phase(contact):
    """Stride phase through a loop, counted from left touch-downs."""
    n = contact.shape[1] - 1
    down = _steps(np.tile(contact[0, :n], 3))[0]
    phase = np.interp(np.arange(3 * n + 1), down, np.arange(len(down)))[n:2 * n + 1]
    return phase - np.floor(phase[0])


def _lookup(table, phase, rotation=False):
    """Sample one stride at any phase."""
    position = (phase % 1) * len(table)
    left = np.floor(position).astype(int)
    a, b = table[left % len(table)], table[(left + 1) % len(table)]
    share = position - left
    if rotation:
        return q_unit(scale(1 - share, a) + scale(share, q_near(b, a)))
    return scale(1 - share, a) + scale(share, b)


def _average_stride(phase, values, rotation=False):
    """Resample a loop by phase and average its strides."""
    n = len(phase) - 1
    strides = round(phase[n] - phase[0])
    stream_phase = np.concatenate([phase[:n] + k * strides for k in (-1, 0, 1)])
    stream = np.concatenate([values[:n]] * 3)
    samples = []
    for stride in range(strides):
        at = np.arange(PHASES) / PHASES + np.ceil(phase[0]) + stride
        left = np.clip(np.searchsorted(stream_phase, at) - 1, 0, len(stream) - 2)
        share = (at - stream_phase[left]) / (stream_phase[left + 1] - stream_phase[left])
        a, b = stream[left], stream[left + 1]
        samples.append(scale(1 - share, a) + scale(share, q_near(b, a) if rotation else b))
    if not rotation:
        return sum(samples) / strides
    mean = q_unit(sum(q_near(s, samples[0]) for s in samples))
    for k in range(1, PHASES):
        mean[k] = q_near(mean[k], mean[k - 1])
    return mean


class Stride:
    """One average stride of a loop."""
    ROTATIONS = ("rot", "foot_rot")
    TRACKS = ("com", "feet", "knees") + ROTATIONS

    def __init__(self, motion: Motion, phase, skeleton: Skeleton) -> None:
        world_pos, world_rot = skeleton.world(motion.pos, motion.rot)
        ankles = [leg[2] for leg in skeleton.legs]
        self.direction = unit(motion.step)
        self.rot = _average_stride(phase, motion.rot, True)
        self.com = _average_stride(phase, motion.pos[:, skeleton.com])
        self.feet = _average_stride(phase, world_pos[:, ankles])
        self.foot_rot = _average_stride(phase, world_rot[:, ankles], True)
        self.knees = unit(_average_stride(phase, np.stack([skeleton.knee(world_pos, world_rot, i) for i in (0, 1)], 1)))

    def _derive(self, track: Callable[[str], np.ndarray]) -> "Stride":
        out = object.__new__(Stride)
        out.direction = self.direction
        for name in self.TRACKS:
            setattr(out, name, track(name))
        return out

    def shifted(self, phase: float) -> "Stride":
        at = np.arange(PHASES) / PHASES + phase
        return self._derive(lambda name: _lookup(getattr(self, name), at, name in self.ROTATIONS))

    @staticmethod
    def blended(strides: Sequence["Stride"], weights: Sequence[float]) -> "Stride":
        def track(name):
            first = getattr(strides[0], name)
            rotation = name in Stride.ROTATIONS
            total = sum(w * (q_near(getattr(s, name), first) if rotation else getattr(s, name))
                        for s, w in zip(strides, weights))
            return q_unit(total) if rotation else unit(total) if name == "knees" else total
        return strides[0]._derive(track)


def _align(game: Motion, epic: Stride, skeleton: Skeleton) -> Tuple[float, Stride]:
    """The game's stride shifted so its footfalls line up with Epic's, and how far they still differ."""
    def path(stride):
        feet = stride.feet - stride.feet.mean(0)
        return feet / feet.std()

    target, best = path(epic), None
    for strides in (1, 2):
        stride = Stride(game, np.linspace(0, strides, game.frames), skeleton)
        feet = path(stride)
        error = [((np.roll(feet, -k, 0) - target) ** 2).mean() for k in range(PHASES)]
        k = int(np.argmin(error))
        before, here, after = error[k - 1], error[k], error[(k + 1) % PHASES]
        shift = k + 0.5 * (before - after) / max(1e-9, before - 2 * here + after)
        if best is None or here < best[0]:
            best = here, stride.shifted(shift / PHASES)
    return best


@dataclass
class Posture:
    """What stays constant between her pose and Epic's."""
    rot: np.ndarray       # bone, rotation vector
    com: np.ndarray
    feet: np.ndarray      # foot, sideways offset on the ground
    foot_yaw: np.ndarray
    knee_yaw: np.ndarray  # clockwise


def _knee_yaw(direction):
    return np.arctan2(direction[..., 0], direction[..., 1])


def _compare_idle(epic: Motion, game: Motion, skeleton: Skeleton) -> Posture:
    def measure(motion):
        world_pos, world_rot = skeleton.world(motion.pos, motion.rot)
        ankles = [leg[2] for leg in skeleton.legs]
        return (np.stack([world_pos[:, ankle, :2].mean(0) for ankle in ankles]),
                np.array([skeleton.foot_heading(world_rot[:, ankle], i).mean() for i, ankle in enumerate(ankles)]),
                np.array([np.median(_knee_yaw(skeleton.knee(world_pos, world_rot, i))) for i in (0, 1)]))

    (feet, foot_yaw, knee_yaw), (new_feet, new_foot_yaw, new_knee_yaw) = measure(epic), measure(game)
    return Posture(rot=q_log(q_mul(q_conj(q_mean(epic.rot)), q_mean(game.rot))),
                   com=(game.pos[:, skeleton.com].mean(0) - epic.pos[:, skeleton.com].mean(0)),
                   feet=new_feet - feet, foot_yaw=wrap(new_foot_yaw - foot_yaw), knee_yaw=wrap(new_knee_yaw - knee_yaw))


class Gait:
    """The difference between her stride and Epic's for one speed and direction."""

    def __init__(self, epic: Motion, reference, pace: str, direction: str, skeleton: Skeleton):
        harmonics = HARMONICS[pace]
        phase = _loop_phase(epic.contact)
        self.strides_per_sec = (phase[-1] - phase[0]) * epic.fps / (epic.frames - 1)
        self.epic = Stride(epic, phase, skeleton)
        self.down, self.up = self._step_phases(epic.contact, phase)
        error, hers = reference.stride(epic, phase, self.epic, pace, direction)
        # Movement is only comparable while the footwork is. Posture always is.
        self.trust = float(1 - ramp(0.1, 0.3, error))

        def change(rot):
            return low_pass(q_log(q_mul(q_conj(self.epic.rot), rot)), harmonics)

        rot = change(hers.rot)
        hand_swing = reference.hand_swing if (pace, direction) == ("walk", "F") else np.inf
        calm_arms = change(steady_arms(hers.rot, skeleton, hand_swing)) - rot
        centre = [np.append(0.5 * sum(self._planted(s.feet[:, i, :2], i) for i in (0, 1)), 0) for s in (self.epic, hers)]
        com = low_pass((hers.com - centre[1]) - (self.epic.com - centre[0]), min(harmonics, 4))
        across = np.array([-self.epic.direction[1], self.epic.direction[0]])
        feet = [np.stack([self._planted(s.feet[:, i, :2], i) - c[:2] for i in (0, 1)])
                for s, c in zip((self.epic, hers), centre)]
        yaw = [np.stack([skeleton.foot_heading(s.foot_rot[:, i], i) for i in (0, 1)], 1) for s in (self.epic, hers)]
        self.posture = Posture(
            rot=rot.mean(0), com=com.mean(0),
            feet=((feet[1] - feet[0]) @ across)[:, None] * across,  # step length stays Epic's
            foot_yaw=np.array([self._planted(wrap(yaw[1] - yaw[0])[:, i], i) for i in (0, 1)]),
            knee_yaw=wrap(_knee_yaw(hers.knees) - _knee_yaw(self.epic.knees)).mean(0))
        self.rot = self.trust * (rot - rot.mean(0))
        self.com = self.trust * (com - com.mean(0))
        self.calm_arms = self.trust * (calm_arms - calm_arms.mean(0))
        reach = (self.epic.feet[:, 0, :2] - self.epic.feet[:, 1, :2]) @ self.epic.direction
        self.planted_reach = reference.planted_reach.get(pace, MAX_PLANTED_REACH)
        self.swing_ease = reference.swing_ease.get(pace, SWING_EASE)
        self.step_centre, self.step_size = reach.mean(), np.abs(reach - reach.mean()).max()

    @staticmethod
    def _step_phases(contact, phase):
        n = contact.shape[1] - 1
        strides = round(phase[n] - phase[0])
        stream = np.concatenate([phase[:n] + k * strides for k in (-1, 0, 1)])

        def mean_phase(times):
            times = times[(times >= n) & (times < 2 * n)]
            return np.angle(np.exp(1j * TAU * np.interp(times, np.arange(3 * n), stream)).mean()) / TAU % 1

        steps = [_steps(np.tile(foot[:n], 3)) for foot in contact]
        return tuple(np.array([mean_phase(foot[k]) for foot in steps]) for k in (0, 1))

    def _planted(self, values, foot):
        """Average while the foot is flat on the ground."""
        progress = ((np.arange(PHASES) / PHASES - self.down[foot]) % 1) / ((self.up[foot] - self.down[foot]) % 1)
        return values[(progress > 0.15) & (progress < 0.7)].mean(0)

    def lean_on(self, forward: "Gait") -> "Gait":
        """Take what this direction cannot tell from walking or running forward."""
        own = self.posture
        k = self.trust * float(1 - ramp(20, 60, np.degrees(np.abs(own.foot_yaw)).max()))
        limit = max(1.0, np.linalg.norm(own.com[:2]) / 0.06)
        self.posture = Posture(
            rot=k * own.rot + (1 - k) * forward.posture.rot,
            com=k * own.com / [limit, limit, 1] + (1 - k) * forward.posture.com * [0, 0, 1],
            feet=k * own.feet, foot_yaw=k * np.clip(own.foot_yaw, -0.2, 0.2),
            knee_yaw=k * np.clip(own.knee_yaw, -0.35, 0.35))
        self.rot, self.com, self.calm_arms = k * self.rot, k * self.com, k * self.calm_arms
        return self


@dataclass
class Style:
    """All references for one GASP style. Each ring lists a gait by direction in degrees."""
    idle: Posture
    stance: np.ndarray  # ankles in the idle pose that Epic's clips start from and return to
    walk: List[Tuple[float, Gait]]
    run: List[Tuple[float, Gait]]
    sprint: List[Tuple[float, Gait]]
    fast: Tuple[float, float]  # speed of the forward run and sprint
    rest: np.ndarray  # where Epic's idle holds the body

    def blend(self, speed, direction, strength, fps) -> "Blend":
        sprint = ramp(self.fast[0] + 0.1, self.fast[1] - 0.1, speed)
        run = ramp(MAX_WALK, 3.0, speed) * (1 - sprint)
        shares, gaits = [], []
        for ring, amount in ((self.walk, 1 - sprint - run), (self.run, run), (self.sprint, sprint)):
            shares.extend(_ring_weights([angle for angle, _ in ring], direction) * amount)
            gaits.extend(gait for _, gait in ring)
        def settled(share):
            return np.clip(smooth(share, POSTURE_EASE_SEC * fps, keep_ends=True), 0, 1)

        used = [(settled(share), gait) for share, gait in zip(shares, gaits) if share.max() > 1e-3]
        total = sum(share for share, _ in used)
        return Blend(self.idle, settled(1 - ramp(0.1, 1.1, speed)), [(share / total, gait) for share, gait in used],
                     strength)


def _ring_weights(angles, direction):
    """Share of each direction in every frame, blended between the nearest two."""
    order = np.argsort(angles)
    edges = np.array(angles, float)[order]
    edges = np.append(edges, edges[0] + 360) - edges[0]
    offset = (np.degrees(direction) - min(angles)) % 360
    low = np.clip(np.searchsorted(edges, offset, "right") - 1, 0, len(order) - 1)
    share = ease((offset - edges[low]) / (edges[low + 1] - edges[low]))
    weights, frames = np.zeros((len(order), len(direction))), np.arange(len(direction))
    weights[order[low], frames] += 1 - share
    weights[order[(low + 1) % len(order)], frames] += share
    return weights


@dataclass
class Blend:
    """The references a clip uses in each frame."""
    idle: Posture
    idle_share: np.ndarray
    gaits: List[Tuple[np.ndarray, Gait]]
    strength: np.ndarray  # share of the whole change

    @property
    def resting(self):
        return self.strength * self.idle_share

    @property
    def moving(self):
        return self.strength * (1 - self.idle_share)

    def posture(self, name):
        moving = self.moving
        idle = getattr(self.idle, name)
        return scale(self.resting, np.broadcast_to(idle, (len(moving), *idle.shape))) + sum(
            scale(share * moving, np.broadcast_to(getattr(gait.posture, name), (len(moving), *idle.shape)))
            for share, gait in self.gaits)

    def phase(self, name, foot):
        """Phase at which the blended loops plant or lift a foot."""
        return np.angle(sum(share * np.exp(1j * TAU * getattr(gait, name)[foot]) for share, gait in self.gaits)) / TAU % 1

    def value(self, name):
        return sum(share * getattr(gait, name) for share, gait in self.gaits)


# Clips

def _repeated(motion: Motion) -> Motion:
    """Three passes of a loop, so filters see a seamless stream around the middle one."""
    n = motion.frames - 1
    turned = motion.yaw[-1] - motion.yaw[0]
    before = motion.root[0] - turn(-turned, motion.step)
    starts = (before, motion.root[0], motion.root[-1])
    path = motion.root[:n] - motion.root[0]
    return Motion(np.concatenate([motion.pos[:n]] * 3), np.concatenate([motion.rot[:n]] * 3),
                  np.concatenate([start + turn(k * turned, path) for start, k in zip(starts, (-1, 0, 1))]),
                  np.concatenate([motion.yaw[:n] + k * turned for k in (-1, 0, 1)]), motion.fps,
                  np.concatenate([motion.contact[:, :n]] * 3, 1))


def _travel(motion: Motion):
    """Speed, ignoring the dip as a turn reverses, and direction relative to the body."""
    fps = motion.fps
    order = min(2, motion.frames - 1)
    velocity = smooth(turn(-motion.yaw, np.gradient(motion.root, axis=0, edge_order=order)) * fps, 0.09 * fps, keep_ends=True)
    speed = np.hypot(*velocity.T)
    reach = int(0.28 * fps)
    filled = -running_max(-running_max(np.pad(speed, 2 * reach, mode="edge"), reach), reach)[2 * reach:-2 * reach]
    course = smooth(scale(1 / np.maximum(0.3, speed), velocity), 0.24 * fps, keep_ends=True)
    direction = np.arctan2(-course[:, 0], course[:, 1])
    known = np.flatnonzero(np.hypot(*course.T) > 0.25)
    if len(known):
        direction = np.interp(np.arange(motion.frames), known, np.unwrap(direction[known]))
    return smooth(filled, 0.04 * fps, keep_ends=True), direction


def _without_flickers(contact, speed, fps):
    """Drop brief scuffs in a swing and brief gaps in a stance. They are not steps.

    A sprinting foot can land for a single frame, so at speed only gaps are dropped.
    """
    contact = contact.copy()
    for planted in (False, True):
        for a, b in spans((contact >= 0.5) == planted):
            shortest = 0.13 if speed[a] < 2.6 else 0.0 if planted else 0.05
            if a and b < len(contact) and b - a < shortest * fps:
                contact[a:b] = 0.0 if planted else 1.0
    return contact


def _foot_phase(contact, down, up, strides, rests):
    """One foot's stride phase, read from its own steps. None if it takes no step.

    In each frame, `down` and `up` are the phases at which the blended loops plant and lift the foot, and
    `strides` is how many they have run. `rests` tells whether the body stands still at each end.
    """
    frames = np.arange(len(contact))
    planted = (up - down) % 1
    steps = sorted((t, target) for times, target in zip(_steps(contact), (0, 1)) for t in times)
    if not steps:
        return None
    times, phases = [], []
    for time, lifting in steps:
        target = np.interp(time, frames, up if lifting else down)
        if not phases:
            phases.append(target % 1)
        else:
            # Go to the target nearest to where the loops would be by now. A swing can hide a step that
            # Epic never marked, and a step taken early sets the phase back a little.
            ran = np.interp(time, frames, strides) - np.interp(times[-1], frames, strides)
            ahead = (target - phases[-1]) % 1
            missed = np.round(ran - ahead)
            phases.append(phases[-1] + ahead + (min(missed, 0) if lifting else missed))
        times.append(time)
    # The stride runs on past the first and last known step. Where the body rests, it ends mid-stance.
    first, last = np.interp([times[0], times[-1]], frames, strides)
    before, after = (0.5 * planted.mean() if resting else np.inf for resting in rests)
    return np.interp(frames, times, phases) - np.clip(first - strides, 0, before) + np.clip(strides - last, 0, after)


def _stride_phases(contact, blend, strides, rests):
    """Stride phase of each foot. One that takes no step goes along with the other."""
    down, up = ([blend.phase(name, foot) for foot in (0, 1)] for name in ("down", "up"))
    phases = [_foot_phase(contact[i], down[i], up[i], strides, rests) for i in (0, 1)]
    for i, other in ((0, 1), (1, 0)):
        if phases[i] is None:
            phases[i] = phases[other]
    if phases[0] is None:
        planted = [(up[i] - down[i]) % 1 for i in (0, 1)]
        return [down[i] + 0.4 * planted[i] if contact[i].mean() > 0.5 else up[i] + 0.5 * (1 - planted[i]) for i in (0, 1)]
    return phases


def _solve_leg(skeleton, world_pos, world_rot, rot, foot, ankle, foot_rot, knee, give=PLANTED_EASE,
               reach=MAX_LEG_REACH):
    """Two-bone solve that eases into full reach over a share `give` of the leg. The knee stays a hinge and the
    thigh takes the roll."""
    thigh, calf, end, _ = skeleton.legs[foot]
    hip = world_pos[:, thigh]
    upper, lower = world_pos[:, calf] - hip, world_pos[:, end] - world_pos[:, calf]
    a, b = np.linalg.norm(upper, axis=1), np.linalg.norm(lower, axis=1)
    distance = np.linalg.norm(ankle - hip, axis=1)
    along = unit(ankle - hip)
    margin = give * (a + b)
    soft = reach * (a + b) - margin
    distance = np.where(distance > soft, soft + margin * (1 - np.exp((soft - distance) / margin)), distance)
    knee = unit(knee - along * (knee * along).sum(1, keepdims=True))
    cosine = np.clip((a * a + distance ** 2 - b * b) / (2 * a * distance), -1, 1)
    new_upper = scale(a, scale(cosine, along) + scale(np.sqrt(1 - cosine ** 2), knee))
    new_lower = scale(distance, along) - new_upper

    # Aim the thigh, then roll it until its hinge lies square to the new bend.
    axis = unit(new_upper)
    aim = q_between(unit(upper), axis)
    hinge = np.cross(skeleton.knee(world_pos, world_rot, foot), unit(world_pos[:, end] - hip))
    hinge, bend = q_rotate(aim, hinge), unit(np.cross(new_upper, new_lower))
    hinge, bend = (unit(v - axis * (v * axis).sum(1, keepdims=True)) for v in (hinge, bend))
    angle = np.arctan2((np.cross(hinge, bend) * axis).sum(1), (hinge * bend).sum(1))
    aim = q_mul(q_exp(scale(angle, axis)), aim)
    new_thigh = q_mul(aim, world_rot[:, thigh])
    new_calf = q_mul(q_mul(q_between(q_rotate(aim, unit(lower)), unit(new_lower)), aim), world_rot[:, calf])
    rot[:, thigh] = q_unit(q_mul(q_conj(world_rot[:, skeleton.parents[thigh]]), new_thigh))
    rot[:, calf] = q_unit(q_mul(q_conj(new_thigh), new_calf))
    rot[:, end] = q_unit(q_mul(q_conj(new_calf), foot_rot))


def steady_arms(rot, skeleton: Skeleton, limit: float):
    """Calm each arm whose hand swings further ahead and back than `limit`, in metres. `rot` covers whole strides."""
    rot, bind_pos = rot.copy(), np.repeat(skeleton.bind_pos[None], len(rot), 0)
    for _ in range(4 if np.isfinite(limit) else 0):  # the shoulders carry part of the swing, so one pass falls short
        world_pos = skeleton.world(bind_pos, rot)[0]
        shoulders = world_pos[:, [arm[1] for arm in skeleton.arms], 1].mean(1)
        for _, biceps, forearm, wrist in skeleton.arms:
            share = min(1.0, limit / np.ptp(world_pos[:, wrist, 1] - shoulders))
            for bone in (biceps, forearm):
                middle = q_mean(rot[:, bone])
                rot[:, bone] = q_unit(q_mul(middle, q_exp(share * q_log(q_mul(q_conj(middle), rot[:, bone])))))
    return rot


class GameReference:
    """Her loops as Starfield plays them."""
    calm = 0.65       # share of the variation between Epic's strides that is taken out
    rest_sway = 1.0   # share of the idle's side to side sway that stays
    crouches = True   # a crouched body changes as well
    max_pin = 0.03    # m, largest correction that keeps a planted foot still
    planted_reach = {}  # straightest planted leg by pace, or "idle". MAX_PLANTED_REACH where nothing is set.
    swing_ease = {}     # by pace, SWING_EASE where nothing is set
    hand_swing = np.inf  # m, how far a hand may swing ahead and back while walking forward
    flight = None     # how she holds herself in a jump, where that is more than the gait's posture
    fidget = None     # how she shifts about while standing, where that is not Epic's way
    balance = np.inf  # m, how far a fidget may move the body past where the idle holds it. Finite if one leg rests it.
    change_over = 1.0  # share of a swing within which a foot is back on Epic's path
    epic_legs = False  # whether Epic's own legs return wherever they still reach the footprints
    braking_steps = True  # whether a foot that lands while the body still travels moves towards the idle's stance
    low_landings = True   # a landing changes while it folds the body up as well

    def __init__(self, archive: Ba2Archive, skeleton: Skeleton) -> None:
        self.archive, self.skeleton = archive, skeleton

    def _clip(self, name, mirrored=False) -> Motion:
        motion = read_game_clip(self.archive, name, self.skeleton)
        return self.skeleton.mirrored(motion) if mirrored else motion

    def idle(self, epic: Motion) -> Motion:
        """The pose that both styles rest in. `epic` is the relaxed idle."""
        return self._clip(IDLE)

    def _loops(self, epic: Motion, pace: str, direction: str) -> List[Tuple[Motion, float]]:
        if direction != "F":
            _, name, mirrored = DIRECTIONS[direction]
            return [(self._clip(f"player/female/relaxed_{pace}{name}", mirrored), 1.0)]
        if pace == "walk":
            return [(self._clip(WALK), 1.0)]
        # An easy run stays a jog. Only a fast one borrows from the game's full run.
        speed = epic.speed if epic.speed > 4.4 else RUNS[0][0]
        speeds = [s for s, _ in RUNS]
        shares = [np.interp(speed, speeds, row) for row in np.eye(len(RUNS))]
        return [(self._clip(name), share) for (_, name), share in zip(RUNS, shares) if share > 0.02]

    def stride(self, epic: Motion, phase, epic_stride: Stride, pace: str, direction: str) -> Tuple[float, Stride]:
        """Her stride at Epic's footfalls, and how far the footwork still differs."""
        loops = self._loops(epic, pace, direction)
        matches = [_align(loop, epic_stride, self.skeleton) for loop, _ in loops]
        return (max(error for error, _ in matches),
                Stride.blended([stride for _, stride in matches], [weight for _, weight in loops]))


class FemaleGait:
    """Learns the difference once, then applies it to any retargeted GASP clip."""

    def __init__(self, rig: StarfieldRig, reference, load_clip: Callable[[str], RetargetedClip]) -> None:
        """`load_clip` retargets a looping GASP source such as `Walk/M_Relaxed_Walk_Loop_F.uasset`."""
        self.rig = rig
        self.skeleton = Skeleton(rig)
        self.calm, self.rest_sway = reference.calm, reference.rest_sway
        self.crouches, self.low_landings, self.max_pin = reference.crouches, reference.low_landings, reference.max_pin
        self.balance, self.hand_swing = reference.balance, reference.hand_swing
        self.flight = reference.flight
        self.hold_in_flight = reference.hold_in_flight if self.flight else None
        self.fidget = reference.fidget
        self.fidget_from_the_hips = reference.fidget_from_the_hips if self.fidget else None
        self.change_over, self.epic_legs = reference.change_over, reference.epic_legs
        self.braking_steps = reference.braking_steps
        self.rest_reach = reference.planted_reach.get("idle", MAX_PLANTED_REACH)
        resting = reference.idle(self._motion(load_clip("Idle/M_Relaxed_Stand_Idle_Loop.uasset")))
        self.styles = {style: self._learn(style, reference, resting, load_clip) for style in STYLES}

    def _learn(self, style: str, reference, resting: Motion, load_clip) -> Style:
        skeleton = self.skeleton

        def loop(folder, name):
            return self._motion(load_clip(f"{folder}/M_{style}_{name}.uasset"))

        def ring(folder, pace):
            first = Gait(loop(folder, f"{folder}_Loop_F"), reference, pace, "F", skeleton)
            return [(0.0, first)] + [
                (angle, Gait(loop(folder, f"{folder}_Loop_{direction}"), reference, pace, direction, skeleton).lean_on(first))
                for direction, (angle, _, _) in DIRECTIONS.items()]

        run, sprint = loop("Run", "Run_Loop_F"), loop("Sprint", "Sprint_Loop_F")
        idle = loop("Idle", "Stand_Idle_Loop")
        return Style(idle=_compare_idle(idle, resting, skeleton), stance=skeleton.ankles(idle.pos[:1], idle.rot[:1])[0],
                     walk=ring("Walk", "walk"), run=ring("Run", "jog"),
                     sprint=[(0.0, Gait(sprint, reference, "sprint", "F", skeleton))], fast=(run.speed, sprint.speed),
                     rest=idle.pos[:, skeleton.com].mean(0))

    @staticmethod
    def _motion(clip: RetargetedClip) -> Motion:
        root = np.array(clip.root_pos_world)[:, :2]
        contact = np.array([[frame.contact_l, frame.contact_r] for frame in clip.features]).T
        return Motion(np.array(clip.sf_local_pos), q_unit(np.array(clip.sf_local_rot)), root - root[0],
                      np.unwrap(clip.root_yaw_world), clip.fps, contact)

    def apply(self, clip: RetargetedClip, style: Optional[str] = None) -> RetargetedClip:
        """`style` overrides the clip's own when it plays among clips of the other style."""
        motion = self._motion(clip)
        style = self.styles[style or ("Neutral" if "_Neutral_" in clip.name else "Relaxed")]
        crouches, jumps = "_Crouch" in clip.name, self.flight is not None and "_Jump_" in clip.name
        fidgets = self.fidget is not None and "_Stand_Idle_Break" in clip.name
        upright_only = (crouches and not self.crouches) or ("_Jump_" in clip.name and not self.low_landings)
        if clip.is_loop:
            n = motion.frames - 1
            hand_swing = self.hand_swing if re.search("_Walk_.*_F", clip.name) else np.inf
            pos, rot = self._transfer(_repeated(motion), style, crouches, jumps, upright_only, hand_swing)
            pos, rot = pos[n:2 * n + 1], rot[n:2 * n + 1]
            pos[-1], rot[-1] = pos[0], rot[0]
        else:
            pos, rot = self._transfer(motion, style, crouches, jumps, upright_only, fidgets=fidgets)
        return self.rebuilt(clip, pos, rot)

    def rebuilt(self, clip: RetargetedClip, pos, rot) -> RetargetedClip:
        """`clip` with new poses and the matching data that follows from them."""
        for f in range(1, len(rot)):
            rot[f] = q_near(rot[f], rot[f - 1])
        pos, rot, world_pos = ([[tuple(bone) for bone in frame] for frame in poses.tolist()]
                               for poses in (pos, rot, self.skeleton.world(pos, rot)[0]))
        return rebuild_clip(clip, self.rig, pos, rot, world_pos)

    def _transfer(self, motion: Motion, style: Style, crouches: bool, jumps: bool, upright_only: bool,
                  hand_swing: Optional[float] = None, fidgets: bool = False):
        """`upright_only` leaves Epic's pose alone while the body is low. `hand_swing` limits the arms of a loop. Any other
        clip has no whole stride to measure and follows its loop.
        """
        skeleton, fps, n = self.skeleton, motion.fps, motion.frames
        pos, rot = motion.pos.copy(), motion.rot.copy()
        feet = skeleton.ankles(pos, rot)
        speed, direction = _travel(motion)
        strength = np.ones(n)
        if crouches:
            speed = np.minimum(speed, MAX_WALK)  # a crouched body never breaks into a run
        if upright_only:
            strength = smooth(ramp(*UPRIGHT, pos[:, skeleton.com, 2] / style.rest[2]), POSTURE_EASE_SEC * fps, keep_ends=True)
            if strength.max() < 0.01:
                return pos, rot
        away = np.ones(n)  # 0 where the clip meets the idle
        for end, frames in ((0, np.arange(n)), (-1, np.arange(n)[::-1])):
            if np.abs(feet[end] - style.stance).max() < 0.02:
                away *= ramp(0, 0.2 * fps, frames)
        speed = speed * away  # small steps leave the idle pose at full speed
        blend = style.blend(speed, direction, strength, fps)
        contact = np.stack([_without_flickers(foot, speed, fps) for foot in motion.contact])
        strides = np.cumsum(blend.value("strides_per_sec")) / fps
        phase = [smooth(foot, PHASE_EASE_SEC * fps, keep_ends=True)
                 for foot in _stride_phases(contact, blend, strides, speed[[0, -1]] < 0.3)]
        lead = np.stack([0.1 + smooth((foot < 0.5).astype(float), 0.08 * fps) for foot in contact])
        lead /= lead.sum(0)

        def follow(track, weight=1.0):
            """A track of the loops at this clip's phase. The body follows whichever foot is in the air."""
            return sum(scale(share * weight * lead[i], _lookup(track(gait), phase[i]))
                       for share, gait in blend.gaits for i in (0, 1))

        world_pos, world_rot = skeleton.world(pos, rot)
        foot_rot = np.stack([world_rot[:, leg[2]] for leg in skeleton.legs], 1)
        knees = [skeleton.knee(world_pos, world_rot, i) for i in (0, 1)]
        moving = blend.moving
        amount = self._step_amount(contact, feet, direction, blend, fps) * moving
        loop = q_unit(sum(scale(share * lead[i], q_near(_lookup(gait.epic.rot, phase[i], True), rot))
                          for share, gait in blend.gaits for i in (0, 1)))
        fit = self._fit(rot, loop, fps)

        # No two strides of a loop are alike. Bring each closer to the average for as long as the body follows it.
        calm = self.calm * scale(moving, fit ** 4)
        steady = calm[:, skeleton.hips]
        average_feet = np.stack([sum(scale(share, _lookup(gait.epic.feet[:, i], phase[i])) for share, gait in blend.gaits)
                                 for i in (0, 1)], 1)
        # Forward travel keeps its variation because the feet follow the root.
        com_wander = (pos[:, skeleton.com] - follow(lambda gait: gait.epic.com)) * [1, 0, 1]
        foot_wander = (feet - average_feet)[..., :2] * [1, 0]

        calmed = q_mul(rot, q_exp(calm[..., None] * q_log(q_mul(q_conj(rot), loop))))
        change = blend.posture("rot") + fit[..., None] * follow(lambda gait: gait.rot, amount)
        if hand_swing is None:
            change += fit[..., None] * follow(lambda gait: gait.calm_arms, amount)
        rot[:, skeleton.styled] = q_unit(q_mul(calmed, q_exp(change)))[:, skeleton.styled]
        idle_wander = _small(pos[:, skeleton.com, :1] - style.rest[:1], 0.05) * [1, 0, 0]
        pos[:, skeleton.com] -= scale((1 - self.rest_sway) * blend.resting, idle_wander)
        pos[:, skeleton.com] += (blend.posture("com") + scale(fit[:, skeleton.hips], follow(lambda gait: gait.com, amount))
                                 - scale(steady, _small(com_wander, 0.05)))
        if np.isfinite(self.balance):
            self._keep_balance(pos, contact, style, blend.resting, away, fps)

        offsets = blend.posture("feet") - scale(steady, _small(foot_wander, 0.06))
        ankles, foot_rot = self._place_feet(motion, contact, offsets, blend.posture("foot_yaw"), feet, foot_rot)
        if hand_swing is not None:
            rot = steady_arms(rot, skeleton, hand_swing)
        flight = self._flight(contact, fps) if jumps else np.zeros(n)
        if jumps:
            self.hold_in_flight(pos, rot, flight, fps)
        clearance = HAND_CLEARANCE
        if fidgets:
            over_left, calmed = self.fidget_from_the_hips(pos, rot, ankles, fps)
            clearance = HAND_CLEARANCE + self.fidget.hands_out * calmed
        self._clear_hips(pos, rot, world_pos, fps, clearance)
        straighter = (blend.resting * (self.rest_reach - MAX_PLANTED_REACH)
                      + moving * (blend.value("planted_reach") - MAX_PLANTED_REACH))
        self._reach_floor(pos, rot, contact, ankles, MAX_PLANTED_REACH + straighter, fps)
        world_pos, world_rot = skeleton.world(pos, rot)
        knee_yaw = blend.posture("knee_yaw")
        if fidgets:
            knee_yaw = knee_yaw - scale(over_left, np.full((1, 2), np.radians(self.fidget.knees_in)))
        if jumps:
            left, right = (world_pos[:, leg[1], 0] for leg in skeleton.legs)
            flight = flight * smooth(ease(ramp(*self.flight.knees_apart, right - left)), 0.05 * fps, keep_ends=True)
            knee_yaw = knee_yaw + scale(flight, np.radians(self.flight.knees_in) * np.array([[1.0, -1.0]]))
            middle = world_pos[:, [leg[0] for leg in skeleton.legs], 0].mean(1)
            for i in (0, 1):
                free = flight * (1 - self._planted_share(contact[i], fps).clip(0, 1))
                closer = smooth(free, 0.05 * fps, keep_ends=True) * (self.flight.legs - 1)
                ankles[:, i, 0] += closer * (ankles[:, i, 0] - middle)
        swing_ease = SWING_EASE + moving * (blend.value("swing_ease") - SWING_EASE)
        for i in (0, 1):
            knee = np.concatenate([turn(-knee_yaw[:, i], knees[i][:, :2]), knees[i][:, 2:]], 1)
            planted = smooth(self._planted_share(contact[i], fps), EASE_CHANGE_SEC * fps, keep_ends=True).clip(0, 1)
            give = swing_ease + (PLANTED_EASE - swing_ease) * planted
            _solve_leg(skeleton, world_pos, world_rot, rot, i, ankles[:, i], foot_rot[:, i], knee, give,
                       MAX_LEG_REACH + straighter * planted)
        if self.epic_legs:
            self._give_back_legs(motion, pos, rot, ankles)
        for helper, bone, share in skeleton.twists:
            roll = share * wrap(skeleton.roll(rot, bone) - skeleton.roll(motion.rot, bone))
            rot[:, helper] = q_unit(q_mul(rot[:, helper], q_exp(roll[:, None] * [1.0, 0.0, 0.0])))
        return pos, rot

    def _give_back_legs(self, motion, pos, rot, ankles) -> None:
        """The solved legs ease into full reach in their own way, which would alter steps that nothing else changes.

        Keep them only around frames where Epic's joints would miss `ankles`, because a foot or the body moved or the hips
        turned.
        """
        fps, epic = motion.fps, rot.copy()
        legs = [bone for leg in self.skeleton.legs for bone in leg[:3]]
        epic[:, legs] = motion.rot[:, legs]
        missed = np.linalg.norm(self.skeleton.ankles(pos, epic) - ankles, axis=2).max(1)
        share = smooth(running_max((missed > UNMOVED).astype(float), int(np.ceil(0.1 * fps))), 0.04 * fps).clip(0, 1)
        share[share < 1e-3] = 0
        kept = scale(share, q_log(q_mul(q_conj(epic[:, legs]), rot[:, legs])))
        rot[:, legs] = q_unit(q_mul(epic[:, legs], q_exp(kept)))

    @staticmethod
    def _flight(contact, fps):
        """How far into a jump each frame of a clip is, which starts or ends in the air. The loop never comes down."""
        down = np.flatnonzero((contact >= 0.5).any(0))
        frames = np.arange(contact.shape[1])
        if not len(down):
            return np.ones(len(frames))
        share = np.zeros(len(frames))
        if down[0]:
            share = 1 - ease((frames - down[0]) / (LANDING_SEC * fps))
        if down[-1] < frames[-1]:
            share = np.maximum(share, ease((frames - down[-1]) / (TAKEOFF_SEC * fps) + 0.4))
        return share

    def _keep_balance(self, pos, contact, style, resting, away, fps) -> None:
        """Take the body off the leg it rests on while that foot is in the air, and stop fidgets swaying far past it."""
        weight = style.idle.com[0]
        side = np.sign(weight)
        air = running_max((contact[1 if side > 0 else 0] < 0.5).astype(float), int(0.1 * fps))
        air = away * smooth(air, 0.08 * fps, keep_ends=True).clip(0, 1)
        beyond = np.maximum(0, side * (pos[:, self.skeleton.com, 0] - style.rest[0] - weight))
        beyond -= self.balance * (1 - np.exp(-beyond / self.balance))
        pos[:, self.skeleton.com, 0] -= resting * (weight * air + side * beyond * (1 - air))

    @staticmethod
    def _step_amount(contact, feet, direction, blend, fps):
        """Step size against the matching loop, read where each foot lands."""
        landings = np.sort(np.concatenate([_steps(foot)[0] for foot in contact]))
        if not len(landings):
            return np.zeros(len(direction))
        course = np.stack([-np.sin(direction), np.cos(direction)], -1)
        reach = ((feet[:, 0, :2] - feet[:, 1, :2]) * course).sum(1)
        size = np.abs(reach - blend.value("step_centre")) / blend.value("step_size")
        steps = [size[max(0, int(t) - 2):int(t) + 4].max() for t in landings]
        return smooth(np.clip(np.interp(np.arange(len(direction)), landings, steps), 0, 1), 0.08 * fps)

    def _fit(self, rot, loop, fps):
        """How closely each limb still follows its loop. A braking arm keeps Epic's motion."""
        skeleton = self.skeleton
        away = np.linalg.norm(q_log(q_mul(q_conj(loop), rot)), axis=-1)
        fit = np.zeros(rot.shape[:2])
        for bones, limit in (([skeleton.hips], 0.35), (skeleton.spine, 0.3), *((arm, 0.6) for arm in skeleton.arms)):
            fit[:, bones] = np.exp(-(smooth(away[:, bones].mean(1), 0.1 * fps) / limit) ** 2)[:, None]
        return fit

    def _place_feet(self, motion, contact, offsets, yaws, feet, foot_rot):
        """Shift each footprint once, change over in the air, and hold planted feet still.

        Epic's clips begin and end in the pose of the clip they follow or lead to, so a footprint that is
        already down in the first frame, or still down in the last, takes its place from that frame.
        """
        fps, n = motion.fps, motion.frames
        frames = np.arange(n)
        ankles, foot_rot = feet.copy(), foot_rot.copy()
        for i, leg in enumerate(self.skeleton.legs):
            # A foot that never lifts keeps to the body, which may turn on it.
            planted = [(a, b) for a, b in spans(contact[i] >= 0.5) if b - a < n]
            swings = [(b, a) for (_, b), (a, _) in zip([(0, 0), *planted], [*planted, (n, n)]) if a > b]

            def bridge(values):
                """Ease between footprints during each swing."""
                for a, b in swings:
                    if not a and b == n:
                        continue
                    live = values[a:b].copy()
                    start = values[a - 1] if a else live
                    end = values[b] if b < n else live
                    across = np.broadcast_to(end - start, live.shape)
                    # Not when he turns on the spot, where the offset only changes direction.
                    returning = np.linalg.norm(end) < 0.99 * np.linalg.norm(start if a else live[0])
                    length = (self.change_over if returning else 1.0) * (b - a + 1)
                    values[a:b] = start + scale(ease((frames[a:b] - a + 1) / length), across)

            shift, yaw = turn(motion.yaw, offsets[:, i]), yaws[:, i].copy()
            least = np.linalg.norm(offsets[:, i], axis=1)
            fixed = [0 if a == 0 else b - 1 if b == n else (a + b - 1) // 2 if self.braking_steps
                     else a + int(least[a:b].argmin()) for a, b in planted]
            for (a, b), at in zip(planted, fixed):
                shift[a:b], yaw[a:b] = turn(motion.yaw[at], offsets[at, i]), yaws[at, i]
            bridge(shift), bridge(yaw)
            foot_rot[:, i] = q_unit(q_mul(q_exp(yaw[:, None] * [0.0, 0.0, 1.0]), foot_rot[:, i]))

            # Follow the part that rests: the heel first, then the ball as it rolls off.
            ball = ankles[:, i] + q_rotate(foot_rot[:, i], self.skeleton.bind_pos[leg[3]])
            heel, ball = (np.diff(motion.root + turn(motion.yaw, p[:, :2]) + shift, axis=0) for p in (ankles[:, i], ball))
            heel_speed, ball_speed = np.linalg.norm(heel, axis=1), np.linalg.norm(ball, axis=1)
            on_heel = ramp(0.35, 0.65, ball_speed / np.maximum(1e-9, heel_speed + ball_speed))
            slide = smooth(scale(on_heel, heel) + scale(1 - on_heel, ball), 0.02 * fps)
            pin = np.zeros((n, 2))
            for (a, b), at in zip(planted, fixed):
                drift = np.concatenate([np.zeros((1, 2)), np.cumsum(slide[a:b - 1], 0)])
                drift -= drift[at - a]
                pin[a:b] = drift * np.minimum(1, self.max_pin / np.maximum(1e-6, np.linalg.norm(drift, axis=1)))[:, None]
            bridge(pin)
            ankles[:, i, :2] += turn(-motion.yaw, shift - pin)
        return ankles, foot_rot

    def _clear_hips(self, pos, rot, epic, fps, clearance=HAND_CLEARANCE) -> None:
        """Swing an arm out where its hand would brush the hip, unless Epic's comes as close."""
        skeleton = self.skeleton
        world_pos, world_rot = skeleton.world(pos, rot)
        for out, leg, (_, shoulder, _, hand) in zip((-1, 1), skeleton.legs, skeleton.arms):
            limit = np.minimum(clearance, np.linalg.norm(epic[:, hand] - epic[:, leg[0]], axis=1))
            gap = world_pos[:, hand] - world_pos[:, leg[0]]
            beside = 1 - (gap[:, 1:] ** 2).sum(1) / limit ** 2  # zero once the hand is past the hip
            short = np.maximum(0, limit * np.sqrt(np.maximum(0, beside)) - out * gap[:, 0]) * np.clip(4 * beside, 0, 1)
            angle = np.arctan2(short, np.maximum(0.25, world_pos[:, shoulder, 2] - world_pos[:, hand, 2]))
            angle = smooth(running_max(angle, int(0.1 * fps)), 0.08 * fps)
            swing = q_mul(q_exp(angle[:, None] * [0.0, -out, 0.0]), world_rot[:, shoulder])
            rot[:, shoulder] = q_unit(q_mul(q_conj(world_rot[:, skeleton.parents[shoulder]]), swing))

    @staticmethod
    def _planted_share(contact, fps):
        """1 while the foot is down, easing to 0 just outside the step."""
        return np.clip(1.6 * smooth((contact >= 0.5).astype(float), 0.03 * fps), 0, 1)

    def _reach_floor(self, pos, rot, contact, ankles, reach, fps) -> None:
        """Lower the hips only as far as a planted leg needs."""
        skeleton = self.skeleton
        world_pos = skeleton.world(pos, rot)[0]
        need = np.zeros(len(pos))
        for i, leg in enumerate(skeleton.legs):
            hip = world_pos[:, leg[0]]
            across = ((ankles[:, i, :2] - hip[:, :2]) ** 2).sum(1)
            highest = ankles[:, i, 2] + np.sqrt(np.maximum(0, (reach * skeleton.leg_length[i]) ** 2 - across))
            need = np.maximum(need, self._planted_share(contact[i], fps) * (hip[:, 2] - highest))
        pos[:, skeleton.com, 2] -= smooth(running_max(need, int(0.05 * fps)), 0.05 * fps)
