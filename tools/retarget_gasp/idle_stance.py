"""Gives the standard idle some swagger.

Epic's actor waits with his weight in the middle, both arms alike, flat hands and the left foot turned in, which looks
blank. Here he rests on the right leg with the feet wider and turned out, the body turned to the right, the chest and
chin up, one arm ahead of the other and the hands half closed. A slow shift of the weight keeps him moving.

FemaleGait carries the pose into every clip that starts, ends or passes through the idle. Once he moves, all of it is
gone and the clips are what they were. Epic's fidgets turn large bends of the trunk into shifts of the weight.

The settings were chosen by eye. No Starfield pose goes into the result.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Callable, Tuple

import numpy as np

from closed_hands import ClosedHands, gait_speed
from female_carriage import NECK, TORSO, Fidget, _local, _roll_helpers, _stay_in_reach, fidget_from_the_hips
from female_gait import (
    PLANTED_EASE, TAU, FemaleGait, Motion, Skeleton, _solve_leg, ease, heading, q_between, q_conj, q_exp, q_mul, q_near,
    q_rotate, q_unit, ramp, turn, unit)
from retarget_starfield import RetargetedClip, StarfieldRig
from stand_tall import WALKING, StandTall

RIGHT, AHEAD, UP = np.eye(3)


@dataclass(frozen=True)
class Arm:
    """How an arm hangs on average, in degrees. Epic's small movements stay on top."""
    out: float     # upper arm away from the body
    ahead: float   # and forward
    elbow: float   # bend
    inward: float  # forearm turned across the body from pointing ahead


@dataclass(frozen=True)
class Stance:
    """Metres and degrees. Pairs are left and right, triples are hips, chest and head."""
    weight: float = 0.065  # body moved to the right
    lift: float = 0.03     # body raised as far as the legs allow
    turned: Tuple[float, float, float] = (-13.0, -8.0, 3.0)  # counter-clockwise
    raised: Tuple[float, float, float] = (1.0, 5.0, 4.0)     # tipped back
    rolled: Tuple[float, float, float] = (5.5, -4.5, -2.5)   # right side up
    feet: Tuple[Tuple[float, float], ...] = ((-0.045, 0.08), (0.035, 0.0))  # moved to the right and ahead
    toes: Tuple[float, float] = (26.0, 18.0)  # turned out
    knees: Tuple[float, float] = (6.0, 0.0)   # turned out further than the foot
    arms: Tuple[Arm, Arm] = (Arm(out=23.0, ahead=0.0, elbow=34.0, inward=8.0),
                             Arm(out=22.0, ahead=-13.0, elbow=40.0, inward=6.0))
    fist: float = 0.5      # how far the hands close
    sway: float = 0.9      # share of Epic's own side to side movement
    rock: float = 0.012    # m, how far the weight shifts to each side on top of that
    beats: int = 2         # shifts there and back per loop
    hips_rock: float = 1.0       # degrees that the right hip rises with it
    shoulders_rock: float = 1.1  # and the right shoulder drops, a little later
    reach: float = 0.9915  # straightest leg, just inside what the game's foot placement allows


STANCE = Stance()
SHOULDER_LAG = 0.06  # share of a beat

# He stands more upright than she does and keeps more of Epic's looks around.
FIDGET = Fidget(hips=(5.0, 4.0, 16.0), chest=(9.0, 7.0, 24.0), head=(22.0, 9.0, 45.0), arm=34.0, elbow=85.0, shift=0.075,
                furthest=0.13, over=0.11, travel=0.06, hip_drop=38.0, shoulders=0.35, hands_out=0.03, knees_in=0.0)


class StanceReference:
    """For FemaleGait. Only the idle differs from Epic's, so the strides stay his."""
    calm = 0.0
    rest_sway = 1.0
    crouches = False
    max_pin = 0.0
    planted_reach = {"idle": STANCE.reach, "walk": 0.9975, "jog": 0.9975, "sprint": 0.9975}
    swing_ease = {}
    hand_swing = np.inf
    flight = None
    fidget = FIDGET
    balance = 0.045
    # Matching compares the feet on screen, so a foot has to be back on Epic's path early in the first step. If the
    # change takes the whole step, a 180 degree walk start enters its curve late and slides by 40 cm.
    change_over = 0.35
    epic_legs = True
    # The game holds the braking foot in place and finds it by how far ahead it is. Only the step after that one settles
    # him into the stance.
    braking_steps = False
    # A landing swings the arms wide while it folds him up, and the stance would put the left hand through the thigh.
    low_landings = False

    def __init__(self, rig: StarfieldRig) -> None:
        self.skeleton, self.index = Skeleton(rig), rig.name_to_idx

    def idle(self, epic: Motion) -> Motion:
        return stand(epic, self.skeleton, self.index, STANCE)

    def fidget_from_the_hips(self, pos, rot, ankles, fps):
        return fidget_from_the_hips(pos, rot, ankles, self.skeleton, self.index, self.fidget, fps)

    def stride(self, epic, phase, epic_stride, pace, direction):
        return 0.0, epic_stride


class IdleStance:
    def __init__(self, rig: StarfieldRig, posture: StandTall, hands: ClosedHands,
                 load_clip: Callable[[str], RetargetedClip]) -> None:
        """`load_clip` gives a looping source the posture that clips have when they get here."""
        self.posture, self.hands, self.reference = posture, hands, StanceReference(rig)
        self.gait = FemaleGait(rig, self.reference, load_clip)

    def apply(self, clip: RetargetedClip) -> RetargetedClip:
        resting = self._resting(clip)
        if resting.max() < 0.01:
            return clip
        if "_Relaxed_Stand_Idle_Loop" in clip.name:
            idle = self.reference.idle(FemaleGait._motion(clip))
            clip = self.gait.rebuilt(clip, idle.pos, idle.rot)
        else:
            clip = self.gait.apply(clip)
        return self.hands.close(clip, STANCE.fist * resting)

    def _resting(self, clip: RetargetedClip) -> np.ndarray:
        """How much of each frame is spent standing."""
        if "_Loop_Fall" in clip.name:
            return np.zeros(clip.num_frames)
        standing = self.posture.standing(clip, np.array(clip.sf_local_pos))
        if "avoid_idle_move_" in clip.name:  # small steps are over before he would leave the pose
            return standing
        return standing * (1 - ramp(*WALKING, gait_speed(clip)))


def _about(axis, degrees):
    return q_exp(np.radians(np.asarray(degrees, float))[..., None] * axis)


def _aim(old, old_beside, new, new_beside):
    """Rotation taking direction `old` to `new` and the side that `old_beside` lies on to that of `new_beside`."""
    swing = q_between(old, new)
    normal, wanted = q_rotate(swing, unit(np.cross(old, old_beside))), unit(np.cross(new, new_beside))
    return q_mul(q_exp(np.arctan2(np.cross(normal, wanted) @ new, normal @ wanted) * new), swing)


def stand(motion: Motion, skeleton: Skeleton, index, stance: Stance) -> Motion:
    """Epic's idle in another stance. `index` maps bone names to their place in the rig."""
    pos, rot, n = motion.pos.copy(), motion.rot.copy(), motion.frames
    epic_pos, epic_rot = skeleton.world(pos, rot)
    knees = [skeleton.knee(epic_pos, epic_rot, i) for i in (0, 1)]
    ankles = np.stack([epic_pos[:, leg[2]] for leg in skeleton.legs], 1) + np.pad(stance.feet, ((0, 0), (0, 1)))

    beat = stance.beats * np.arange(n) / (n - 1)
    rock, late = np.sin(TAU * beat), np.sin(TAU * (beat - SHOULDER_LAG))
    com = pos[:, skeleton.com]
    middle = com[:, 0].mean()
    com[:, 0] = middle + (com[:, 0] - middle) * stance.sway + stance.weight + stance.rock * rock
    com[:, 2] += stance.lift

    _hold_trunk(rot, epic_rot, skeleton, index, stance, rock, late)
    world_rot = skeleton.world(pos, rot)[1]
    facing = _about(UP, np.degrees(_heading(skeleton, world_rot, index["C_Chest"])))
    for out, arm, bones in zip((-1, 1), stance.arms, skeleton.arms):
        _hang_arm(rot, world_rot, skeleton, out, arm, bones, facing)

    _stay_in_reach(pos, rot, np.ones((2, n)), ankles, skeleton, stance.reach, motion.fps)
    leg_pos, leg_rot = skeleton.world(pos, rot)
    for i, out in ((0, 1), (1, -1)):
        foot_rot = epic_rot[:, skeleton.legs[i][2]]
        yaw = np.radians(out * stance.toes[i]) - skeleton.foot_heading(foot_rot, i).mean()
        foot_rot = q_unit(q_mul(q_exp(yaw * UP), foot_rot))
        aside = np.full(n, yaw + out * np.radians(stance.knees[i]))
        knee = np.concatenate([turn(aside, knees[i][:, :2]), knees[i][:, 2:]], 1)
        _solve_leg(skeleton, leg_pos, leg_rot, rot, i, ankles[:, i], foot_rot, knee, reach=stance.reach + PLANTED_EASE)
    _roll_helpers(skeleton, motion.rot, rot)
    pos[-1], rot[-1] = pos[0], rot[0]
    for f in range(1, n):
        rot[f] = q_near(rot[f], rot[f - 1])
    return replace(motion, pos=pos, rot=rot)


def _heading(skeleton: Skeleton, world_rot, bone: int) -> float:
    return heading(q_mul(world_rot[:, bone], q_conj(skeleton.world_bind[bone]))).mean()


def _hold_trunk(rot, world_rot, skeleton: Skeleton, index, stance: Stance, rock, late) -> None:
    """Turn, raise and roll the hips, chest and head, with the joints between them sharing the difference."""
    hips, chest, head = np.stack([stance.turned, stance.raised, stance.rolled], 1)
    held = {skeleton.hips: (hips, stance.hips_rock * rock)}
    for step, name in enumerate(TORSO):
        up = step / (len(TORSO) - 1)
        waist = hips * [1, 0, 0.45]  # the lowest joint follows part of the hips' roll
        bent = waist + (chest - waist) * ease(up)
        bent[1] = chest[1] * (step + 1) / len(TORSO)
        held[index[name]] = bent, -stance.shoulders_rock * up * late
    for step, name in enumerate(NECK, 1):
        share = step / len(NECK)
        held[index[name]] = chest + (head - chest) * share, -stance.shoulders_rock * (1 - share) * late

    wanted = world_rot.copy()
    for bone, ((turned, raised, rolled), rocking) in held.items():
        level = _about(UP, np.degrees(_heading(skeleton, world_rot, bone)))
        tip = _about(q_rotate(level, RIGHT), raised)
        side = _about(q_rotate(level, AHEAD), -(rolled + rocking))
        wanted[:, bone] = q_mul(_about(UP, turned), q_mul(tip, q_mul(side, world_rot[:, bone])))
    for bone in held:
        rot[:, bone] = _local(skeleton, wanted, bone, wanted[:, bone])


def _hang_arm(rot, world_rot, skeleton: Skeleton, out: int, arm: Arm, bones, facing) -> None:
    """Turn the whole arm at once, so that it keeps moving as Epic's does. `facing` is where the chest points."""
    _, biceps, forearm, wrist = bones
    upper = unit(q_rotate(world_rot[:, biceps], skeleton.bind_pos[forearm]).mean(0))
    lower = unit(q_rotate(world_rot[:, forearm], skeleton.bind_pos[wrist]).mean(0))
    aside, ahead, elbow, inward = np.radians([arm.out, arm.ahead, arm.elbow, arm.inward])
    new_upper = unit(np.array([out * np.tan(aside), np.tan(ahead), -1.0]))
    across = np.array([-out * np.sin(inward), np.cos(inward), 0.0])
    new_lower = np.cos(elbow) * new_upper + np.sin(elbow) * unit(across - new_upper * (across @ new_upper))
    new_upper, new_lower = q_rotate(facing, new_upper), q_rotate(facing, new_lower)
    turned = q_mul(_aim(upper, lower, new_upper, new_lower), world_rot[:, biceps])
    folded = q_mul(_aim(lower, upper, new_lower, new_upper), world_rot[:, forearm])
    rot[:, biceps] = _local(skeleton, world_rot, biceps, turned)
    rot[:, forearm] = q_unit(q_mul(q_conj(turned), folded))
