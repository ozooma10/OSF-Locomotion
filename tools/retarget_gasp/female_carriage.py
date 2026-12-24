"""A female walk and run made from Epic's own, on the same footfalls, and an idle that rests on one leg.

The game's male and female skeletons share every leg, hip and spine bone, so nothing here corrects proportions.
What reads as female is a steady head and shoulders over hips that move. Epic's walk already drops the hips and
turns the chest as far as the game's female walk. It also swings and bounces the whole body about twice as far.
Only that excess is taken out. The spine bends so that the hips keep swaying under steady shoulders.
His sprint is the exception. The game's women turn the hips and chest much further there, so hers does as well.

The settings were chosen by comparing measurements. No Starfield pose goes into the result.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Optional, Tuple

import numpy as np

from female_gait import (
    DIRECTIONS, PLANTED_EASE, SPINE, Motion, Skeleton, Stride, _repeated, _solve_leg, ease, q_conj, q_exp, q_log, q_mul,
    q_near, q_rotate, q_unit, ramp, running_max, scale, smooth, turn, unit, wrap)

TORSO = SPINE[2:6]  # C_Spine to C_Chest
NECK = SPINE[6:]    # C_Neck to C_Head
CHEST_LEAN = 0.35   # share of the spine's sideways bend that the chest follows
FLIGHT_EASE_SEC = 0.07  # keeps a flailing arm from whipping the change to it along


@dataclass(frozen=True)
class Arms:
    """How she carries her arms in a run. Shares are of Epic's own movement, angles are in degrees."""
    elbow: float      # average bend
    pump: float       # share of the elbow's opening and closing
    swing: float      # share of the upper arm's swing
    back: float       # upper arms held further back
    shoulders: float  # collarbones raised
    even: bool = False  # both upper arms swing as far as the average of the two
    out: float = 0.0    # upper arms held further from the body


@dataclass(frozen=True)
class Carriage:
    """Shares are of Epic's own movement around its average. Angles are in degrees."""
    sway: float          # side to side travel of the body
    bounce: float        # up and down travel of the body
    chest_roll: float    # tipping of the shoulders
    head_roll: float
    head_turn: float
    upright: float       # chest raised by this angle
    gaze: float          # head raised by this angle
    stance: float        # width between the footprints
    knees_in: float      # each knee turned towards the other
    lift: float = 0.0    # m, body raised where the legs allow it
    weight: float = 0.0  # m, body moved to the right
    reach: float = 0.9975  # straightest leg, as a share of its length
    hips_lead: float = 0.0  # share of Epic's side to side travel that the hips make without the shoulders
    side_lean: float = 0.0  # share of a constant lean to one side that stays
    pelvis: float = 0.0     # pelvis raised from Epic's forward tilt by this angle
    hip_turn: float = 1.0    # turn of the pelvis with each step
    chest_turn: float = 1.0  # turn of the chest against it
    arms: Optional[Arms] = None


# No two of Epic's strides are alike, and FemaleGait leaves that alone. The walk's settings allow for it.
# Standing taller keeps her knees straighter, up to what the game's foot placement allows.
WALK = Carriage(sway=0.8, hips_lead=0.6, bounce=0.85, lift=0.008, chest_roll=0.25, head_roll=0.1, head_turn=0.6,
                upright=5.0, gaze=3.0, stance=0.95, knees_in=5.0)
# Running shoulders are steady already. The head swings and the chest leans too far.
STEADY_RUN = Carriage(sway=0.8, bounce=1.0, chest_roll=0.7, head_roll=0.3, head_turn=0.7, upright=3.5, gaze=3.0,
                      stance=0.95, knees_in=3.0)
# The jog also stands up straighter, with the arms folded and swinging from the shoulder.
JOG = replace(STEADY_RUN, hips_lead=0.3, chest_roll=0.4, head_roll=0.2, head_turn=0.6, upright=8.5, pelvis=9.0, gaze=4.0,
              stance=0.85, arms=Arms(elbow=108.0, pump=0.4, swing=1.35, back=1.0, shoulders=6.0))
# Epic already strafes and backs up upright. Lifting her there too would tip her backward.
SIDE_JOG = replace(STEADY_RUN, arms=Arms(elbow=103.0, pump=0.5, swing=1.0, back=0.0, shoulders=6.0))
# The sprint twists further than Epic's under level shoulders. His right arm swings less than his left, hers are even.
SPRINT = replace(STEADY_RUN, hips_lead=0.3, chest_roll=0.4, head_roll=0.2, head_turn=0.6, upright=8.0, pelvis=1.0,
                 gaze=2.0, stance=0.85, hip_turn=1.5, chest_turn=1.4,
                 arms=Arms(elbow=95.0, pump=0.65, swing=1.1, back=3.0, shoulders=5.0, even=True, out=4.0))
# rest_on_right then moves the idle's weight onto one leg.
IDLE = Carriage(sway=0.6, bounce=1.0, chest_roll=0.6, head_roll=0.6, head_turn=0.7, upright=5.5, gaze=5.0,
                stance=0.72, knees_in=0.0)


@dataclass(frozen=True)
class Flight:
    """How she holds herself in the air, on top of the gait she jumped from. Angles are in degrees."""
    upright: float = 6.0     # chest raised
    unfold: float = 0.40     # share of any forward lean that is taken back as well
    gaze: float = 4.0        # head raised
    arms_in: float = 0.55    # share of an arm's spread beyond `spread` that is taken back
    spread: float = 18.0     # upper arm out from the body
    elbow: float = 26.0      # further bend of a straight arm. A folded one gets less.
    fold: float = 125.0      # an elbow bent this far stays as it is
    hands_apart: Tuple[float, float] = (0.35, 0.95)  # m, closer hands move less and the closest not at all
    legs: float = 0.92       # share of the width between the feet that stays while they are off the ground
    knees_in: float = 7.0    # knees turned towards each other
    knees_apart: Tuple[float, float] = (0.22, 0.40)  # m to the side, as for the hands


@dataclass(frozen=True)
class Rest:
    """How she stands with her weight on the right leg, in metres and degrees. Epic's idle has the left foot in front."""
    weight: float = 0.068        # body moved to the right
    lift: float = 0.022          # body raised as far as the right leg allows
    hip_drop: float = 6.5        # left hip lowered
    waist: float = 0.45          # share of the hip drop that the lowest spine joint follows
    shoulder_drop: float = 3.0   # right shoulder lowered
    head_tip: float = 1.0        # head tipped to the right
    front: Tuple[float, float] = (0.01, 0.06)  # left foot moved in and forward
    toes: Tuple[float, float] = (14.0, -10.0)  # left and right foot turned, counter-clockwise
    knees_in: Tuple[float, float] = (24.0, 12.0)  # each knee turned towards the other, on top of following its foot
    reach: float = 0.9915        # just inside what the game's foot placement allows


FIDGET_EASE_SEC = 0.1


@dataclass(frozen=True)
class Fidget:
    """How she shifts about while standing. Epic's actor bends, twists and swings his arms. She moves from the hips.

    The limits are for tip, roll and turn away from the idle, in degrees. Small movements stay as they are and
    larger ones close in on the limit.
    """
    hips: Tuple[float, float, float] = (6.0, 5.0, 22.0)
    chest: Tuple[float, float, float] = (8.0, 6.0, 20.0)
    head: Tuple[float, float, float] = (28.0, 10.0, 42.0)
    arm: float = 28.0
    elbow: float = 85.0
    shift: float = 0.10      # m, how far the weight moves to the left leg while she does what he does with his trunk
    furthest: float = 0.15   # m, and at most with Epic's own shift
    over: float = 0.11       # m, there the left leg carries her
    travel: float = 0.07     # m ahead and back
    hip_drop: float = 45.0   # degrees per metre that the hip over the free leg drops
    shoulders: float = 0.35  # share of that by which the shoulders tip the other way
    hands_out: float = 0.045  # m more between hand and hip where the trunk stays upright
    knees_in: float = 10.0   # the free knee turns in and the other one out


REST = Rest()
FLIGHT = Flight()
FIDGET = Fidget()


class CarriageReference:
    """Her loops for FemaleGait, made from Epic's own."""
    calm = 0.0
    rest_sway = IDLE.sway
    crouches = False  # the game's sexes sneak alike
    max_pin = 0.0     # her steps are Epic's
    planted_reach = {"idle": REST.reach, "walk": 0.99}
    swing_ease = {"walk": 0.02}  # a walking leg swings slowly enough to land nearly straight
    hand_swing = 0.30   # Epic's actor swings the left hand 47 cm and the right 27. The game's women stay near 30.
    flight = FLIGHT
    fidget = FIDGET
    balance = 0.045   # a fidget moves the body at most this far beyond the leg it rests on
    change_over = 1.0
    epic_legs = False
    braking_steps = True
    low_landings = True

    def __init__(self, rig) -> None:
        self.skeleton, self.index = Skeleton(rig), rig.name_to_idx

    def hold_in_flight(self, pos, rot, share, fps) -> None:
        hold_in_flight(pos, rot, self.skeleton, self.index, share, self.flight, fps)

    def fidget_from_the_hips(self, pos, rot, ankles, fps):
        return fidget_from_the_hips(pos, rot, ankles, self.skeleton, self.index, self.fidget, fps)

    def idle(self, epic: Motion) -> Motion:
        return rest_on_right(carry(epic, self.skeleton, self.index, IDLE), self.skeleton, self.index, REST)

    def stride(self, epic: Motion, phase, epic_stride: Stride, pace: str, direction: str) -> Tuple[float, Stride]:
        carriage = {"walk": WALK, "jog": JOG, "sprint": SPRINT}[pace]
        if direction != "F":
            carriage = sidelong(SIDE_JOG if pace == "jog" else carriage, np.radians(DIRECTIONS[direction][0]))
        return 0.0, Stride(carry(epic, self.skeleton, self.index, carriage), phase, self.skeleton)


def sidelong(carriage: Carriage, direction: float) -> Carriage:
    """What `carriage` leaves of itself in a strafe, where moving side to side is the way ahead."""
    share = np.cos(direction) ** 2
    return replace(carriage, sway=1 - share * (1 - carriage.sway), stance=1 - share * (1 - carriage.stance),
                   hips_lead=share * carriage.hips_lead, side_lean=1 - share)


def carry(motion: Motion, skeleton: Skeleton, index, carriage: Carriage) -> Motion:
    """`motion` is a loop. `index` maps bone names to their place in the rig."""
    n = motion.frames - 1
    pos, rot = _carry(_repeated(motion), skeleton, index, carriage)
    pos, rot = pos[n:2 * n + 1], rot[n:2 * n + 1]
    pos[-1], rot[-1] = pos[0], rot[0]
    for f in range(1, len(rot)):
        rot[f] = q_near(rot[f], rot[f - 1])
    return Motion(pos, rot, motion.root, motion.yaw, motion.fps, motion.contact)


def rest_on_right(motion: Motion, skeleton: Skeleton, index, rest: Rest) -> Motion:
    """Move the weight of an idle onto its right leg. The left hip drops, the spine curves back over the feet."""
    pos, rot, n = motion.pos.copy(), motion.rot.copy(), motion.frames
    world_pos, world_rot = skeleton.world(pos, rot)
    knees = [skeleton.knee(world_pos, world_rot, i) for i in (0, 1)]
    ankles = np.stack([world_pos[:, leg[2]] for leg in skeleton.legs], 1)
    ankles[:, 0, :2] += rest.front
    pos[:, skeleton.com] += [rest.weight, 0, rest.lift]

    def rolled(degrees):
        """Positive lowers the right side."""
        return q_exp(np.radians([[0.0, degrees, 0.0]]))

    def missing(bone, wanted):
        turned = q_log(q_mul(world_rot[:, bone], q_conj(skeleton.world_bind[bone])))
        return wanted - np.degrees(turned[:, 1].mean())

    chest, head = missing(index["C_Chest"], rest.shoulder_drop), missing(index["C_Head"], rest.head_tip)
    low = -rest.waist * rest.hip_drop
    rolls = [(skeleton.hips, -rest.hip_drop)]
    rolls += [(index[name], low + (chest - low) * ease(i / (len(TORSO) - 1))) for i, name in enumerate(TORSO)]
    rolls += [(index[name], chest + (head - chest) * i / len(NECK)) for i, name in enumerate(NECK, 1)]
    curved = world_rot.copy()
    for bone, degrees in rolls:
        curved[:, bone] = q_mul(rolled(degrees), world_rot[:, bone])
    for bone, _ in rolls:
        rot[:, bone] = _local(skeleton, curved, bone, curved[:, bone])
    # The arms keep hanging as the shoulders tip.
    curved = skeleton.world(pos, rot)[1]
    for _, biceps, _, _ in skeleton.arms:
        rot[:, biceps] = _local(skeleton, curved, biceps, q_mul(rolled(-0.7 * chest), curved[:, biceps]))

    _stay_in_reach(pos, rot, np.ones((2, n)), ankles, skeleton, rest.reach, motion.fps)
    leg_pos, leg_rot = skeleton.world(pos, rot)
    for i, inward in ((0, 1), (1, -1)):
        toes = np.radians(rest.toes[i])
        foot_rot = q_unit(q_mul(q_exp(np.array([[0.0, 0.0, toes]])), world_rot[:, skeleton.legs[i][2]]))
        yaw = np.full(n, toes - inward * np.radians(rest.knees_in[i]))
        knee = np.concatenate([turn(yaw, knees[i][:, :2]), knees[i][:, 2:]], 1)
        _solve_leg(skeleton, leg_pos, leg_rot, rot, i, ankles[:, i], foot_rot, knee, reach=rest.reach + PLANTED_EASE)
    _roll_helpers(skeleton, motion.rot, rot)
    pos[-1], rot[-1] = pos[0], rot[0]
    for f in range(1, n):
        rot[f] = q_near(rot[f], rot[f - 1])
    return replace(motion, pos=pos, rot=rot)


def _within(x, limit):
    return limit * np.tanh(x / limit)


def fidget_from_the_hips(pos, rot, ankles, skeleton: Skeleton, index, fidget: Fidget, fps: float):
    """Turn the trunk's large movements into weight shifts.

    Returns two shares per frame: how far she is over the left leg, and how much of the trunk's movement went.
    """
    world_pos, world_rot = skeleton.world(pos, rot)
    before, moved = rot.copy(), {}

    def away(bone):
        """World rotation from where the idle holds a bone: tip, roll and turn."""
        return q_log(q_mul(world_rot[:, bone], q_conj(world_rot[:1, bone])))

    chest = away(index["C_Chest"])
    limits = np.radians(fidget.chest)
    lost = np.degrees(np.abs(chest - _within(chest, limits))) / [12.0, 8.0, 20.0]
    lost = smooth(running_max(lost.sum(1), int(0.35 * fps)), 0.25 * fps, keep_ends=True)
    left_ankle = world_pos[:, skeleton.legs[0][2], 2]
    lifted = running_max(ramp(0.012, 0.035, left_ankle - left_ankle[0]), int(0.2 * fps))
    standing = 1 - smooth(lifted, 0.12 * fps, keep_ends=True)
    frames = np.arange(len(pos))
    ends = ease(ramp(0, 0.5 * fps, frames)) * ease(ramp(0, 0.5 * fps, frames[::-1]))
    com = pos[:, skeleton.com]
    aside, ahead = (com[:, i] - com[0, i] for i in (0, 1))
    calmed = (1 - np.exp(-lost)) * ends
    aside = aside - fidget.shift * calmed * standing.clip(0, 1)
    aside = np.where(aside < 0, _within(aside, fidget.furthest), aside)
    com[:, 0], com[:, 1] = com[0, 0] + aside, com[0, 1] + _within(ahead, fidget.travel)

    roll = -np.radians(fidget.hip_drop) * np.minimum(aside, 0)[:, None] * [0.0, 1.0, 0.0]
    moved[skeleton.hips] = _within(away(skeleton.hips), np.radians(fidget.hips)) + roll
    for step, name in enumerate(TORSO, 1):
        share = step / len(TORSO)
        waist = roll * (REST.waist * (1 - share) - fidget.shoulders * share)
        moved[index[name]] = _within(away(index[name]), limits * (0.5 + 0.5 * share)) + waist
    for step, name in enumerate(NECK, 1):
        share = step / len(NECK)
        moved[index[name]] = (_within(away(index[name]), limits * (1 - share) + np.radians(fidget.head) * share)
                              - roll * fidget.shoulders * (1 - share))
    for _, biceps, _, _ in skeleton.arms:
        swing = away(biceps)
        angle = np.linalg.norm(swing, axis=1, keepdims=True)
        moved[biceps] = swing * _within(angle, np.radians(fidget.arm)) / np.maximum(1e-6, angle)
    wanted = {bone: q_mul(q_exp(turned), world_rot[:1, bone]) for bone, turned in moved.items()}
    for _, _, forearm, _ in skeleton.arms:
        bend = q_log(q_mul(q_conj(rot[:1, forearm]), rot[:, forearm]))
        angle = np.linalg.norm(bend, axis=1, keepdims=True)
        bend = bend * _within(angle, np.radians(fidget.elbow)) / np.maximum(1e-6, angle)
        rot[:, forearm] = q_mul(rot[:1, forearm], q_exp(bend))
    for bone, parent in enumerate(skeleton.parents):
        if bone in wanted:
            rot[:, bone] = q_unit(q_mul(q_conj(world_rot[:, parent]), wanted[bone]))
        if parent >= 0:
            world_rot[:, bone] = q_mul(world_rot[:, parent], rot[:, bone])
    # A limit would let go of a quick movement within a frame or two, so ease what changed.
    changed = [*moved, *(arm[2] for arm in skeleton.arms)]
    change = q_log(q_mul(q_conj(before[:, changed]), rot[:, changed]))
    rot[:, changed] = q_unit(q_mul(before[:, changed], q_exp(smooth(change, FIDGET_EASE_SEC * fps, keep_ends=True))))
    over_left = ease(-aside / fidget.over)

    # Stand up on the left leg as far as she does on the right.
    hip = skeleton.world(pos, rot)[0][:, skeleton.legs[0][0]]
    across = ((ankles[:, 0, :2] - hip[:, :2]) ** 2).sum(1)
    room = ankles[:, 0, 2] + np.sqrt(np.maximum(0, (REST.reach * skeleton.leg_length[0]) ** 2 - across)) - hip[:, 2]
    com[:, 2] += over_left * smooth(np.maximum(0, room), 0.1 * fps, keep_ends=True)
    return over_left, calmed


def hold_in_flight(pos, rot, skeleton: Skeleton, index, share, flight: Flight, fps: float) -> None:
    """Stand taller, with the arms closer and the elbows bent. `share` is how much of that each frame gets."""
    world_pos, world_rot = skeleton.world(pos, rot)
    raised = world_rot.copy()
    back = world_pos[:, index["C_Chest"]] - world_pos[:, skeleton.hips]
    lean = np.maximum(0, np.degrees(np.arctan2(back[:, 1], back[:, 2])))
    chest, head = ((np.radians(angle) * share)[:, None] * [1.0, 0.0, 0.0]
                   for angle in (flight.upright + flight.unfold * lean, flight.gaze + 0.3 * flight.unfold * lean))
    for step, name in enumerate(TORSO, 1):
        raised[:, index[name]] = q_mul(q_exp(chest * step / len(TORSO)), world_rot[:, index[name]])
    for step, name in enumerate(NECK, 1):
        turned = chest + (head - chest) * step / len(NECK)
        raised[:, index[name]] = q_mul(q_exp(turned), world_rot[:, index[name]])
    for name in (*TORSO, *NECK):
        rot[:, index[name]] = _local(skeleton, raised, index[name], raised[:, index[name]])

    world_pos, world_rot = skeleton.world(pos, rot)
    apart = np.linalg.norm(np.subtract(*(world_pos[:, arm[3]] for arm in skeleton.arms)), axis=1)
    share = share * ease(ramp(*flight.hands_apart, apart))
    for out, (collar, biceps, forearm, wrist) in zip((-1, 1), skeleton.arms):
        upper = unit(world_pos[:, forearm] - world_pos[:, biceps])
        lower = unit(world_pos[:, wrist] - world_pos[:, forearm])
        spread = np.degrees(np.arcsin(np.clip(out * upper[:, 0], -1, 1)))
        beyond = np.logaddexp(0, (spread - flight.spread) / 6) * 6  # eases in over a few degrees
        # Towards hanging in front of the body. The fixed part is longer than any arm's own share, so this never flips.
        beside = unit(upper * [0.0, 1.0, 1.0] + [0.0, 0.35, -1.0])
        pull = (np.radians(flight.arms_in * beyond) * share)[:, None] * unit(np.cross(upper, beside))
        swing = q_exp(smooth(pull, FLIGHT_EASE_SEC * fps, keep_ends=True))
        upper, lower = q_rotate(swing, upper), q_rotate(swing, lower)
        bend = np.degrees(np.arccos(np.clip((upper * lower).sum(1), -1, 1)))
        further = flight.elbow * ramp(0, 40, flight.fold - bend) * share
        further = smooth(further, FLIGHT_EASE_SEC * fps, keep_ends=True)
        fold = q_exp(np.radians(further)[:, None] * unit(np.cross(upper, lower)))
        turned = q_mul(swing, world_rot[:, biceps])
        rot[:, biceps] = _local(skeleton, world_rot, biceps, turned)
        rot[:, forearm] = q_unit(q_mul(q_conj(turned), q_mul(q_mul(fold, swing), world_rot[:, forearm])))


def _roll_helpers(skeleton: Skeleton, before, rot) -> None:
    for helper, bone, share in skeleton.twists:
        roll = share * wrap(skeleton.roll(rot, bone) - skeleton.roll(before, bone))
        rot[:, helper] = q_unit(q_mul(rot[:, helper], q_exp(roll[:, None] * [1.0, 0.0, 0.0])))


def _carry(motion: Motion, skeleton: Skeleton, index, carriage: Carriage):
    pos, rot, fps = motion.pos.copy(), motion.rot.copy(), motion.fps
    world_pos, world_rot = skeleton.world(pos, rot)
    ankles = np.stack([world_pos[:, leg[2]] for leg in skeleton.legs], 1)
    foot_rot = [world_rot[:, leg[2]] for leg in skeleton.legs]
    knees = [skeleton.knee(world_pos, world_rot, i) for i in (0, 1)]

    centre = ankles[..., 0].mean()
    ankles[..., 0] = centre + (ankles[..., 0] - centre) * carriage.stance
    com = pos[:, skeleton.com]
    mean = com.mean(0)
    before = com.copy()
    apart = carriage.hips_lead * (com[:, 0] - mean[0])
    com[:, 0] = mean[0] + carriage.weight + (com[:, 0] - mean[0]) * carriage.sway
    com[:, 2] = mean[2] + carriage.lift + (com[:, 2] - mean[2]) * carriage.bounce

    _steady_torso(rot, world_rot, skeleton, index, carriage, apart)
    if carriage.pelvis or carriage.hip_turn != 1:
        yaw = q_log(q_mul(world_rot[:, skeleton.hips], q_conj(skeleton.world_bind[skeleton.hips])))[:, 2]
        change = (carriage.hip_turn - 1) * (yaw - yaw.mean())[:, None] * [0.0, 0.0, 1.0]
        raised = q_mul(q_exp(change + np.radians([carriage.pelvis, 0.0, 0.0])), world_rot[:, skeleton.hips])
        rot[:, skeleton.hips] = _local(skeleton, world_rot, skeleton.hips, raised)
        # The legs hang below and behind the pelvis joint. Keep them where they were.
        thighs = [leg[0] for leg in skeleton.legs]
        moved = skeleton.world(pos, rot)[0][:, thighs] - world_pos[:, thighs] - (com - before)[:, None]
        com[:, 1:] -= moved.mean((0, 1))[1:]
    if carriage.arms:
        _fold_arms(pos, rot, skeleton, carriage.arms)
    _stay_in_reach(pos, rot, motion.contact, ankles, skeleton, carriage.reach, fps)
    world_pos, world_rot = skeleton.world(pos, rot)
    for i, inward in ((0, 1), (1, -1)):
        yaw = np.full(len(pos), -inward * np.radians(carriage.knees_in))
        knee = np.concatenate([turn(yaw, knees[i][:, :2]), knees[i][:, 2:]], 1)
        _solve_leg(skeleton, world_pos, world_rot, rot, i, ankles[:, i], foot_rot[i], knee, reach=carriage.reach)
    _roll_helpers(skeleton, motion.rot, rot)
    return pos, rot


def _local(skeleton, world_rot, bone, wanted):
    return q_unit(q_mul(q_conj(world_rot[:, skeleton.parents[bone]]), wanted))


def _steady_torso(rot, world_rot, skeleton, index, carriage: Carriage, apart) -> None:
    """Quieten the chest and head. The pelvis hangs from the body beside the spine, so it keeps moving.

    `apart` is how far the hips go sideways without the shoulders, in metres.
    """
    def correction(bone, shares, raised):
        """World rotation vector that scales the bone's tip, roll and turn around their averages."""
        held = q_mul(world_rot[:, bone], q_conj(skeleton.world_bind[bone]))
        now = q_log(held)
        mean = now.mean(0)
        wanted = mean * [1, carriage.side_lean, 1] + (now - mean) * shares + [np.radians(raised), 0, 0]
        return q_log(q_mul(q_exp(wanted), q_conj(held)))

    chest = correction(index["C_Chest"], [1, carriage.chest_roll, carriage.chest_turn], carriage.upright)
    head = correction(index["C_Head"], [1, carriage.head_roll, carriage.head_turn], carriage.gaze)
    # Bend the spine back over the feet. The chest follows only part of the way, so the shoulders stay level.
    spine, bust = (np.linalg.norm(skeleton.bind_pos[[index[name] for name in names]], axis=1).sum()
                   for names in (TORSO[1:], NECK[:1]))
    bend = -(apart / (spine + CHEST_LEAN * bust))[:, None] * [0.0, 1.0, 0.0]
    steadied = world_rot.copy()
    for step, name in enumerate(TORSO, 1):
        share = CHEST_LEAN if name == "C_Chest" else 1.0
        steadied[:, index[name]] = q_mul(q_exp(chest * step / len(TORSO) + share * bend), world_rot[:, index[name]])
    for step, name in enumerate(NECK, 1):
        share = step / len(NECK)
        steadied[:, index[name]] = q_mul(q_exp((chest + CHEST_LEAN * bend) * (1 - share) + head * share), world_rot[:, index[name]])
    for name in (*TORSO, *NECK):
        rot[:, index[name]] = _local(skeleton, steadied, index[name], steadied[:, index[name]])

    # Raising the chest would swing both arms forward. They keep hanging and swinging as they did.
    settle = q_exp(np.radians([-carriage.upright, 0.0, 0.0]))
    steadied = skeleton.world(np.repeat(skeleton.bind_pos[None], len(rot), 0), rot)[1]
    for _, biceps, _, _ in skeleton.arms:
        rot[:, biceps] = _local(skeleton, steadied, biceps, q_mul(settle, steadied[:, biceps]))


def _fold_arms(pos, rot, skeleton, arms: Arms) -> None:
    """Hold the forearms up and swing from the shoulder instead of pumping the elbow."""
    world_pos, world_rot = skeleton.world(pos, rot)
    uppers = [world_pos[:, forearm] - world_pos[:, biceps] for _, biceps, forearm, _ in skeleton.arms]
    reach = np.array([np.ptp(np.arctan2(upper[:, 1], -upper[:, 2])) for upper in uppers])
    shares = arms.swing * (reach.mean() / reach if arms.even else np.ones(2))
    for out, share, (collar, biceps, forearm, wrist) in zip((-1, 1), shares, skeleton.arms):
        upper = unit(world_pos[:, forearm] - world_pos[:, biceps])
        lower = unit(world_pos[:, wrist] - world_pos[:, forearm])
        ahead = np.arctan2(upper[:, 1], -upper[:, 2])
        swing = q_exp(((share - 1) * (ahead - ahead.mean()) - np.radians(arms.back))[:, None] * [1.0, 0.0, 0.0])
        swing = q_mul(q_exp(np.radians([[0.0, -out * arms.out, 0.0]])), swing)
        upper, lower = q_rotate(swing, upper), q_rotate(swing, lower)
        bend = np.arccos(np.clip((upper * lower).sum(1), -1, 1))
        wanted = np.radians(arms.elbow) + arms.pump * (bend - bend.mean())
        fold = q_exp((wanted - bend)[:, None] * unit(np.cross(upper, lower)))

        raised = q_mul(q_exp(np.radians([[0.0, -out * arms.shoulders, 0.0]])), world_rot[:, collar])
        turned = q_mul(swing, world_rot[:, biceps])
        rot[:, collar] = _local(skeleton, world_rot, collar, raised)
        rot[:, biceps] = q_unit(q_mul(q_conj(raised), turned))
        rot[:, forearm] = q_unit(q_mul(q_conj(turned), q_mul(q_mul(fold, swing), world_rot[:, forearm])))


def _stay_in_reach(pos, rot, contact, ankles, skeleton, reach, fps) -> None:
    """Lower the body only as far as a planted leg needs."""
    world_pos = skeleton.world(pos, rot)[0]
    need = np.zeros(len(pos))
    for i, leg in enumerate(skeleton.legs):
        hip = world_pos[:, leg[0]]
        across = ((ankles[:, i, :2] - hip[:, :2]) ** 2).sum(1)
        highest = ankles[:, i, 2] + np.sqrt(np.maximum(0, (reach * skeleton.leg_length[i]) ** 2 - across))
        planted = np.clip(1.6 * smooth((contact[i] >= 0.5).astype(float), 0.03 * fps), 0, 1)
        need = np.maximum(need, planted * (hip[:, 2] - highest))
    pos[:, skeleton.com, 2] -= smooth(running_max(need, int(0.05 * fps)), 0.05 * fps)
