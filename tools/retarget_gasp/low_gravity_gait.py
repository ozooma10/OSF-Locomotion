"""Make a lunar walk and jog from the finished standard clips.

Bodies fall about 2.5 times slower on the Moon, so a pace that is a walk on Earth is already a jog there. Between
steps both feet leave the ground, and the body hangs. The walk is Epic's jog played slowly, with part of his walk's
posture mixed in. The jog becomes a lope, shaped after what NASA measured in simulated lunar gravity (TN D-3363): the
trunk leans, the arms stay bent in front, and the legs wait apart in the air until the next foot is down.

Every step has the same length and timing. The hips follow the Moon's gravity: a parabola in the air, then a push
that turns the fall around. Planted feet hold still on the ground and the legs are solved to reach them.

Curves and slopes start from the same two loops and take only their lean and path from the clips they replace. All
loops of a gait therefore share one rhythm. Starts keep Epic's first step and go into the loop from there.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import cached_property
from typing import Dict, List, Optional, Tuple

import numpy as np

from female_carriage import NECK, TORSO, _roll_helpers
from female_gait import (Skeleton, _solve_leg, _steps, q_conj, q_exp, q_log, q_mean, q_mul, q_near, q_rotate,
                         q_unit, ramp, scale, spans, turn, unit)
from level_walk import pose
from motion_features import extract_motion_features
from retarget_starfield import RetargetedClip, StarfieldRig

GRAVITY = 1.62  # m/s^2
FPS = 30.0
LEAD = 1        # frames before the first touch-down, as in Epic's loops
# The matcher leaves a straight start this many frames before its end.
START_TAIL = 24

SETTLE_SEC = 0.20       # how long a foot takes to leave the drift of its last plant behind
CONTACT_EASE = 1.5      # frames over which a contact fades
STANCE_SAMPLES = 25
PLANTED_REACH = 0.985   # share of its length a planted leg may use, so the foot reaches the ground
FULL_REACH = 0.997      # a trailing leg straightens nearly all the way, as in Epic's jog


@dataclass(frozen=True)
class Arms:
    """How they are carried. Angles are in degrees, forward and up."""
    swing: float    # share of the jog's own swing
    upper: float    # upper arms held further forward
    forearm: float  # forearms held higher
    float_up: float  # how far they rise as the body hangs


@dataclass(frozen=True)
class Gait:
    contact: float        # seconds each foot is down
    flight: float         # seconds between steps with both feet up
    walk: float = 0.0     # share of the walk's posture
    kick: float = 1.0     # share of the jog's foot height behind the body
    ahead: float = 0.0    # m the feet move forward under the body
    lean: float = 0.0     # degrees the trunk tips further forward
    split: float = 0.0    # how much the legs wait in the air, one ahead and one behind
    tuck: Tuple[float, float] = (0.0, 0.0)  # m the waiting foot behind is held further forward and up
    arms: Optional[Arms] = None
    crouch: float = 0.0   # m the hips come down at least, so the planted feet reach the ground

    @property
    def step(self) -> float:
        return self.contact + self.flight


WALK = Gait(contact=0.36, flight=0.34, walk=0.5, kick=0.6, ahead=0.05, lean=6.0)
JOG = Gait(contact=0.24, flight=0.66, kick=0.45, ahead=-0.08, lean=14.0, split=1.0, tuck=(0.07, 0.04),
           arms=Arms(swing=0.25, upper=36.0, forearm=24.0, float_up=6.0))
# A foot that is down for long slides at the push-off, as the game rarely turns at exactly the clip's rate.
# Its hips would ride higher than on the straight, where the longer reach of the feet pulls them down.
JOG_CURVE = replace(JOG, contact=0.14, flight=0.76, crouch=0.07)

# How the legs wait in the air: at which share of the flight each has made which share of its way. The one behind
# trails from the push-off and hurries forward around the landing. The one ahead is in place early.
TRAILING = ((0.30, 0.40), (0.85, 0.65))
LEADING = ((0.30, 0.70), (0.80, 0.92))
# Share of the lean each part of the body gets. The head keeps looking ahead.
LEAN = {"C_Hips": 0.5, "C_Spine": 0.7, "C_Spine1": 0.85, "C_Spine2": 0.95, "C_Chest": 1.0,
        "C_Neck": 0.7, "C_Neck1": 0.5, "C_Head": 0.3}
ARM_LAG_SEC = 0.08  # the arms follow the body's rise and fall


def bounce(gait: Gait, time):
    """Height of the hips above touch-down, at seconds since the touch-down of any step.

    The push is half a sine wave, just strong enough to send the body up as fast as it came down.
    """
    time = np.mod(time, gait.step)
    fall = GRAVITY * gait.flight / 2
    rate = np.pi / gait.contact
    push = GRAVITY * gait.step * rate / 2
    down = -fall * time - GRAVITY * time ** 2 / 2 + push / rate * (time - np.sin(rate * time) / rate)
    air = time - gait.contact
    return np.where(air < 0, down, fall * air - GRAVITY * air ** 2 / 2)


def monotone(x, y, at):
    """A smooth curve through rising points that never runs backwards."""
    width, slope = np.diff(x), np.diff(y) / np.diff(x)
    before, after = 2 * width[1:] + width[:-1], width[1:] + 2 * width[:-1]
    tangent = np.concatenate([slope[:1], (before + after) / (before / slope[:-1] + after / slope[1:]), slope[-1:]])
    i = np.clip(np.searchsorted(x, at, "right") - 1, 0, len(width) - 1)
    u, h = (at - x[i]) / width[i], width[i]
    return (y[i] * (1 + 2 * u) * (1 - u) ** 2 + h * tangent[i] * u * (1 - u) ** 2 +
            y[i + 1] * u ** 2 * (3 - 2 * u) - h * tangent[i + 1] * u ** 2 * (1 - u))


def mix(share, a, b, rotation=False):
    """Move from `a` to `b` by a share per frame."""
    share = np.broadcast_to(share, len(a)).astype(float)
    if rotation:
        return q_unit(q_mul(a, q_exp(scale(share, q_log(q_mul(q_conj(a), b))))))
    return a + scale(share, b - a)


@dataclass
class Clip:
    """A standard clip at 30 fps. Loops come without their repeated last frame."""
    pos: np.ndarray
    rot: np.ndarray
    contact: np.ndarray  # foot, frame
    speed: np.ndarray
    yaw_rate: float
    warping: np.ndarray
    entry: Optional[Tuple[int, int]]
    is_loop: bool

    def sample(self, at):
        """Local poses between the frames, on a smooth curve."""
        base = np.floor(at).astype(int)
        share, count = at - base, len(self.pos)
        near = [base + i for i in (-1, 0, 1, 2)]
        near = [i % count if self.is_loop else np.clip(i, 0, count - 1) for i in near]
        weights = (((2 - share) * share - 1) * share / 2, ((3 * share - 5) * share ** 2 + 2) / 2,
                   ((4 - 3 * share) * share + 1) * share / 2, (share - 1) * share ** 2 / 2)
        rots = [q_near(self.rot[i], self.rot[near[1]]) for i in near]
        return (sum(scale(weight, self.pos[i]) for weight, i in zip(weights, near)),
                q_unit(sum(scale(weight, rot) for weight, rot in zip(weights, rots))))

    @cached_property
    def steps(self) -> Tuple[np.ndarray, np.ndarray]:
        """Touch-down and lift-off frames of each step of a loop, starting with the left foot."""
        n = len(self.pos)
        steps = []
        for foot in (0, 1):
            down, up = _steps(np.tile(self.contact[foot], 3))
            steps += [(at - n, up[up > at][0] - n, foot) for at in down if n <= at < 2 * n]
        steps.sort()
        if steps[0][2]:
            steps = steps[1:] + [(steps[0][0] + n, steps[0][1] + n, 1)]
        if [foot for _, _, foot in steps] != [0, 1] * (len(steps) // 2):
            raise ValueError("expected whole strides with alternating feet")
        return tuple(np.array([step[i] for step in steps]) for i in (0, 1))

    def frames(self, gait: Gait, time, stance: bool, foot: Optional[int] = None):
        """The frames of this loop to show at `time`, in seconds from the first touch-down of the new gait.

        `stance` also lines up the lift-offs. Two walking feet share the ground, so only their touch-downs can meet.
        With a `foot`, the frames are for that leg, which waits in the air as the gait asks.
        """
        (down, up), n = self.steps, len(self.pos)
        count = len(down)
        k = np.arange(-count, 3 * count)
        turns = n * (k // count)
        x, y = [k * gait.step], [down[k % count] + turns]
        if stance:
            x.append(k * gait.step + gait.contact)
            y.append(up[k % count] + turns)
        if foot is not None and gait.split:
            aloft = down[(k + 1) % count] + n * ((k + 1) // count) - y[1]
            for behind, ahead in zip(TRAILING, LEADING):
                when, way = np.where((k % 2 == foot)[:, None], behind, ahead).T
                x.append(x[1] + when * gait.flight)
                y.append(y[1] + (when + gait.split * (way - when)) * aloft)
        order = np.argsort(np.concatenate(x))
        return monotone(np.concatenate(x)[order], np.concatenate(y)[order], time)

    @cached_property
    def distance(self) -> np.ndarray:
        """Metres travelled by each frame of a straight clip. The stored speeds are central differences."""
        travel = np.zeros(len(self.speed))
        travel[1] = self.speed[0] / FPS
        for i in range(1, len(travel) - 1):
            travel[i + 1] = travel[i - 1] + 2 * self.speed[i] / FPS
        return travel


@dataclass
class Course:
    """Where a clip leads, and how the body leans for it."""
    speed: float
    yaw_rate: float = 0.0
    slope: float = 0.0  # rise over run
    lean: Dict[int, np.ndarray] = field(default_factory=dict)  # world rotation per bone
    hips: np.ndarray = field(default_factory=lambda: np.zeros(3))  # how far they move, in metres
    feet: np.ndarray = field(default_factory=lambda: np.zeros(2))
    launch: Optional[np.ndarray] = None  # metres travelled by each frame until the speed is steady

    def at(self, time) -> Tuple[np.ndarray, np.ndarray]:
        """Ground position and yaw after `time` seconds."""
        if self.launch is not None:
            last = (len(self.launch) - 1) / FPS
            travel = np.interp(time * FPS, np.arange(len(self.launch)), self.launch)
            travel += self.speed * np.maximum(0, time - last)
            return np.stack([np.zeros_like(travel), travel], -1), np.zeros_like(travel)
        yaw = self.yaw_rate * time
        chord = self.speed * time * np.sinc(yaw / 2 / np.pi)
        return np.stack([-np.sin(yaw / 2) * chord, np.cos(yaw / 2) * chord], -1), yaw


@dataclass
class Pose:
    """Local poses with the feet and knees the legs are solved for, relative to the root."""
    pos: np.ndarray
    rot: np.ndarray
    toes: np.ndarray   # frame, foot, 3
    feet: np.ndarray   # frame, foot, 4
    knees: np.ndarray  # frame, foot, 3


class LowGravityGait:
    def __init__(self, rig: StarfieldRig, walk: Clip, run: Clip) -> None:
        """`walk` and `run` are the straight loops on level ground."""
        self.rig, self.skeleton, self.index = rig, Skeleton(rig), rig.name_to_idx
        self.walk, self.run = walk, run
        self.leaning = [self.skeleton.hips, *(self.index[name] for name in (*TORSO, *NECK))]

    # What a curve or slope adds to the straight loop

    def _carriage(self, loop: Clip):
        """Mean world rotation per bone, slope of the ground, and where the hips and the planted toes are."""
        world_pos, world_rot = self.skeleton.world(loop.pos, loop.rot)
        planted = [world_pos[contact >= 0.8 * contact.max(), leg[3]]  # a fast run barely marks its contacts
                   for contact, leg in zip(loop.contact, self.skeleton.legs)]
        slope = 0.0 if loop.yaw_rate else np.mean([np.polyfit(toe[:, 1], toe[:, 2], 1)[0] for toe in planted])
        feet = np.mean([toe.mean(0) for toe in planted], 0)
        hips = loop.pos[:, self.skeleton.com].mean(0)
        return q_mean(world_rot), slope, hips - [0, 0, slope * hips[1]], feet

    def course(self, loop: Clip, straight: Clip) -> Course:
        """Lean as `loop` does beyond `straight`, on its slope or curve."""
        (turned, slope, hips, feet), (level, flat, over, under) = (self._carriage(each) for each in (loop, straight))
        # Speed moves the body forward too. Of a curve only the sideways part is its own, of a slope the rest.
        along = np.array([1, 0, 0] if loop.yaw_rate else [0, 1, 1])
        lean = {bone: q_mul(turned[bone], q_conj(level[bone])) for bone in self.leaning}
        # Epic ran his curves faster than the straight. The game does not.
        speed = (straight if loop.yaw_rate else loop).speed.mean()
        return Course(speed, loop.yaw_rate, 0.0 if loop.yaw_rate else slope - flat, lean,
                      (hips - over) * along, ((feet - under) * along)[:2])

    # Poses before the feet are held in place

    def _aimed(self, pos, rot) -> Pose:
        world_pos, world_rot = self.skeleton.world(pos, rot)
        legs = self.skeleton.legs
        return Pose(pos, rot, *(np.stack(parts, 1) for parts in (
            [world_pos[:, leg[3]] for leg in legs], [world_rot[:, leg[2]] for leg in legs],
            [self.skeleton.knee(world_pos, world_rot, foot) for foot in (0, 1)])))

    def _bound(self, gait: Gait, time) -> Pose:
        """The gait on straight and level ground. The left foot touches down at 0."""
        com = self.skeleton.com
        shown = self._aimed(*self.run.sample(self.run.frames(gait, time, stance=True)))
        for foot in (0, 1):
            since = np.mod(time - foot * gait.step, 2 * gait.step) - gait.contact
            swing = np.clip(since / (2 * gait.step - gait.contact), 0, 1)
            lower = (1 - gait.kick) * ramp(0, 0.35, swing) * ramp(0, 0.35, 1 - swing)
            if gait.split:
                leg = self._aimed(*self.run.sample(self.run.frames(gait, time, stance=True, foot=foot)))
                for part in ("toes", "feet", "knees"):
                    getattr(shown, part)[:, foot] = getattr(leg, part)[:, foot]
                # A waiting leg rises and falls with the body. The one behind stays up until it swings through.
                shown.toes[:, foot, 2] += gait.split * np.maximum(0, bounce(gait, time))
                behind = 1 - ramp(0.75 * gait.flight, gait.flight + 0.8 * gait.contact, since)
                lower *= 1 - gait.split * behind
                shown.toes[:, foot, 1:] += scale(behind * ramp(0, 0.5 * gait.flight, since),
                                                 np.broadcast_to(gait.tuck, (len(time), 2)))
            flat, floor = self._planted[foot]
            shown.toes[:, foot, 2] -= lower * (shown.toes[:, foot, 2] - floor)
            shown.feet[:, foot] = mix(lower, shown.feet[:, foot], np.broadcast_to(flat, (len(time), 4)), rotation=True)
        shown.toes[..., 1] += gait.ahead
        pos, rot = self.walk.sample(self.walk.frames(gait, time, stance=False))
        shown.rot = mix(gait.walk, shown.rot, rot, rotation=True)
        shown.pos[:, com] = mix(gait.walk, shown.pos[:, com], pos[:, com])
        shown.pos[:, com, 2] = self._height(gait) + bounce(gait, time)
        self._carry(gait, time, shown)
        return shown

    def _carry(self, gait: Gait, time, shown: Pose) -> None:
        """Tip the trunk forward and hold the arms in front of it."""
        skeleton, before = self.skeleton, shown.rot.copy()
        world_pos, world_rot = skeleton.world(shown.pos, shown.rot)

        def pitched(bone, degrees):  # swings a hanging limb forward and tips an upright one back
            return q_mul(q_exp(np.radians(np.broadcast_to(degrees, len(time)))[:, None] * [1.0, 0.0, 0.0]),
                         world_rot[:, bone])

        wanted = {self.index[name]: pitched(self.index[name], -share * gait.lean) for name, share in LEAN.items()}
        if gait.arms:
            risen = bounce(gait, time - ARM_LAG_SEC) / (GRAVITY * gait.flight ** 2 / 8)
            for arm, means in zip(skeleton.arms, self._arm_angles):
                for bone, end, mean, held in zip(arm[1:3], arm[2:4], means, (gait.arms.upper, gait.arms.forearm)):
                    swing = self._pitch(world_pos, bone, end) - mean
                    wanted[bone] = pitched(bone, held + gait.arms.float_up * risen - (1 - gait.arms.swing) * swing)
        else:
            # Tipping the chest would take the arms along. They keep hanging.
            wanted.update({arm[1]: world_rot[:, arm[1]] for arm in skeleton.arms})
        pose(skeleton, shown.rot, world_rot, wanted)
        _roll_helpers(skeleton, before, shown.rot)

    @staticmethod
    def _pitch(world_pos, bone: int, end: int):
        """How far forward a hanging limb points, in degrees."""
        along = world_pos[:, end] - world_pos[:, bone]
        return np.degrees(np.arctan2(along[:, 1], -along[:, 2]))

    @cached_property
    def _arm_angles(self):
        """Mean angles of the upper arm and forearm in the jog, left and right."""
        world_pos = self.skeleton.world(self.run.pos, self.run.rot)[0]
        return [[self._pitch(world_pos, bone, end).mean() for bone, end in zip(arm[1:3], arm[2:4])]
                for arm in self.skeleton.arms]

    @cached_property
    def _planted(self):
        """Rotation and toe height of each foot in the middle of its stance."""
        middle = np.mean(self.run.steps, 0)
        shown = self._aimed(*self.run.sample(middle))
        return [(q_mean(shown.feet[foot::2, foot]), shown.toes[foot::2, foot, 2].mean()) for foot in (0, 1)]

    def _height(self, gait: Gait) -> float:
        """How high the hips are as a foot touches down or lifts off."""
        com = self.skeleton.com
        ends = self.run.sample(np.concatenate(self.run.steps))[0][:, com, 2].mean()
        return ends + gait.walk * (self.walk.pos[:, com, 2].mean() - ends)

    # Feet that hold still on the ground

    def _track(self, shown, stances: List[Tuple[float, float]], course: Course, time, foot: int):
        """Toe positions and foot rotations of one foot. `shown` gives the poses at any time."""
        poses = shown(time)
        toe, rot = poses.toes[:, foot].copy(), poses.feet[:, foot]
        move = np.zeros((len(time), 3))  # ground offset and yaw
        last = None
        for start, end in stances:
            stance = np.linspace(start, end, STANCE_SAMPLES)
            near = shown(stance).toes[:, foot, :2] + course.feet
            root, yaw = course.at(stance)
            path = root + turn(yaw, near)
            place = path.mean(0) if last else path[0]  # a start leaves the feet where the idle has them
            hold = np.concatenate([turn(-yaw, place - root) - near, (yaw.mean() - yaw)[:, None]], 1)
            rate = np.gradient(hold, stance, axis=0, edge_order=2)
            down = (time >= start) & (time <= end)
            move[down] = np.stack([np.interp(time[down], stance, axis) for axis in hold.T], 1)
            if last:
                since, left, leaving = last
                swing = (time > since) & (time < start)
                after, until = time[swing] - since, start - time[swing]
                share = after / (after + until)
                across = share ** 3 * (share * (6 * share - 15) + 10)
                fade = [each * np.maximum(0, 1 - each / SETTLE_SEC) ** 2 for each in (after, until)]
                move[swing] = (left + across[:, None] * (hold[0] - left) + fade[0][:, None] * leaving -
                               fade[1][:, None] * rate[0])
            last = end, hold[-1], rate[-1]
        toe[:, :2] += move[:, :2] + course.feet
        rot = q_mul(q_exp(move[:, 2:] * [0.0, 0.0, 1.0]), rot)
        toe[:, 2] += course.slope * toe[:, 1]
        return toe, q_mul(q_exp(np.array([np.arctan(course.slope), 0.0, 0.0])), rot)

    def _too_high(self, world_pos, ankles, contacts, least: float) -> float:
        """How far the whole clip has to come down for every planted foot to reach the ground."""
        need = [least]
        for (thigh, *_), ankle, contact, length in zip(self.skeleton.legs, ankles, contacts, self.skeleton.leg_length):
            apart = (ankle - world_pos[:, thigh])[contact >= 0.5]
            across = (apart[:, :2] ** 2).sum(1)
            need.append((-apart[:, 2] - np.sqrt(np.maximum(0, (PLANTED_REACH * length) ** 2 - across))).max())
        return max(need)

    # Whole clips

    def loop(self, name: str, gait: Gait, course: Course) -> RetargetedClip:
        if course.slope > 0:
            gait = replace(gait, lean=0.0)  # Epic's actor already leans into a hill
        count = len(self.run.steps[0])
        time = (np.arange(round(count * gait.step * FPS)) - LEAD) / FPS
        stances = [[(k * gait.step, k * gait.step + gait.contact) for k in range(foot - 4, count + 3, 2)]
                   for foot in (0, 1)]
        return self._clip(name, lambda at: self._bound(gait, at), stances, course, time, is_loop=True,
                          warping=np.ones(len(time)), entry=(0, round(2 * gait.step * FPS) + 1), crouch=gait.crouch)

    def start(self, name: str, gait: Gait, source: Clip) -> RetargetedClip:
        """Epic's first step out of the idle, then the loop."""
        steps = [spans(contact >= 0.5) for contact in source.contact]
        first = min((0, 1), key=lambda foot: steps[foot][1][0])
        landing = _steps(source.contact[first])[0][0] / FPS
        ahead = first * gait.step - landing  # the gait counts from a left touch-down
        com = self.skeleton.com

        def shown(at) -> Pose:
            before, after = self._aimed(*source.sample(np.maximum(0, at * FPS))), self._bound(gait, at + ahead)
            share = ramp(landing, landing + gait.step, at)
            both = Pose(*(mix(share, getattr(before, part), getattr(after, part), rotation=part in ("rot", "feet"))
                          for part in ("pos", "rot", "toes", "feet", "knees")))
            # The hips have to follow the new gravity as soon as the feet leave the ground.
            share = ramp(landing, landing + gait.contact, at)
            both.pos[:, com, 2] = mix(share, before.pos[:, com, 2], after.pos[:, com, 2])
            both.knees = unit(both.knees)
            return both

        frames = round((landing + 2 * gait.step) * FPS) + START_TAIL
        time = np.arange(frames) / FPS
        stances = []
        for foot in (0, 1):
            down = landing + (gait.step if foot != first else 0)
            stances.append([(0.0, _steps(source.contact[foot])[1][0] / FPS)])
            while down < time[-1] + 2 * gait.step:
                stances[foot].append((down, down + gait.contact))
                down += 2 * gait.step
        steady = int(np.argmax(source.speed >= 0.98 * source.speed[-1])) + 6
        course = Course(source.speed[-10:].mean(), launch=source.distance[:steady + 1])
        warping = np.pad(source.warping, (0, max(0, frames - len(source.warping))), mode="edge")[:frames]
        return self._clip(name, shown, stances, course, time, is_loop=False, warping=warping, entry=source.entry)

    def _clip(self, name, shown, stances, course: Course, time, *, is_loop, warping, entry, crouch=0.0) -> RetargetedClip:
        skeleton, com = self.skeleton, self.skeleton.com
        poses = shown(time)
        pos, rot, knees = poses.pos, poses.rot, [poses.knees[:, foot] for foot in (0, 1)]
        before = rot.copy()
        pos[:, com] += course.hips
        pos[:, com, 2] += course.slope * pos[:, com, 1]
        if course.lean:
            world_rot = skeleton.world(pos, rot)[1]
            pose(skeleton, rot, world_rot, {bone: q_mul(lean, world_rot[:, bone]) for bone, lean in course.lean.items()})
            knees = [q_rotate(course.lean[skeleton.hips], knee) for knee in knees]
        feet = [self._track(shown, stances[foot], course, time, foot) for foot in (0, 1)]
        ankles = [toe - q_rotate(foot_rot, skeleton.bind_pos[leg[3]])
                  for (toe, foot_rot), leg in zip(feet, skeleton.legs)]
        contact = np.stack([np.max([np.clip(np.minimum(time - start, end - time) * FPS / CONTACT_EASE + 0.5, 0, 1)
                                    for start, end in each], 0) for each in stances])
        lower = self._too_high(skeleton.world(pos, rot)[0], ankles, contact, crouch)
        if not is_loop:
            contact[:, 0] = 1.0  # standing
            lower = lower * ramp(0, min(each[1][0] for each in stances), time)
        pos[:, com, 2] -= lower
        world_pos, world_rot = skeleton.world(pos, rot)
        for foot in (0, 1):
            _solve_leg(skeleton, world_pos, world_rot, rot, foot, ankles[foot], feet[foot][1], knees[foot],
                       reach=FULL_REACH)
        _roll_helpers(skeleton, before, rot)

        if is_loop:
            pos, rot, contact, warping = (np.concatenate([track, track[:1]])
                                          for track in (pos, rot, contact.T, warping))
            contact = contact.T
        for f in range(1, len(rot)):
            rot[f] = q_near(rot[f], rot[f - 1])
        return self._bake(name, pos, rot, contact, course, warping, is_loop, entry)

    def _bake(self, name, pos, rot, contact, course: Course, warping, is_loop, entry) -> RetargetedClip:
        root, yaw = course.at(np.arange(len(pos)) / FPS)
        root = [(x, y, 0.0) for x, y in root.tolist()]
        world_pos = self.skeleton.world(pos, rot)[0]
        ankles = [[tuple(point) for point in world_pos[:, leg[2]].tolist()] for leg in self.skeleton.legs]
        rest = np.mean([self.rig.world_bind_pos[leg[2]][2] for leg in self.skeleton.legs])
        motion = extract_motion_features(
            fps=FPS, is_loop=is_loop, root_pos_world=root, root_yaw_world=yaw.tolist(),
            left_foot=ankles[0], right_foot=ankles[1],
            hips=[tuple(point) for point in world_pos[:, self.skeleton.hips].tolist()], ankle_z=float(rest),
            contact_l=contact[0].tolist(), contact_r=contact[1].tolist(), enable_warping=warping.tolist())
        return RetargetedClip(
            name=name, fps=FPS, num_frames=len(pos), is_loop=is_loop,
            sf_local_pos=[[tuple(value) for value in frame] for frame in pos.tolist()],
            sf_local_rot=[[tuple(value) for value in frame] for frame in rot.tolist()],
            root_pos_world=root, root_yaw_world=yaw.tolist(), features=motion.frames,
            min_foot_z=motion.min_foot_z, max_foot_z=motion.max_foot_z, peak_root_speed=motion.peak_root_speed,
            entry_window=entry)
