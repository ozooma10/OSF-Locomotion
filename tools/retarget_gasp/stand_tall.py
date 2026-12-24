"""Stands Epic's clips up straight, on the same footfalls.

Epic's actor idles with the chest about 8 degrees further forward than Starfield's characters and carries lower
shoulders and hands. He also pitches far forward to brake. While walking he swings the left hand almost twice as far
as the right, on straight elbows and a loose wrist. Only the spine, neck and arms change here. The hips, legs and root
keep Epic's motion, so footfalls, matching features and clip choices stay the same.

The settings were chosen by comparing the relaxed idle and the walk with Starfield's. No Starfield pose goes into the
result.
"""
from __future__ import annotations

import numpy as np

from female_carriage import _roll_helpers, _within
from female_gait import (
    POSTURE_EASE_SEC, UPRIGHT, FemaleGait, Skeleton, _travel, ease, q_conj, q_exp, q_log, q_mean, q_mul, q_rotate, q_unit,
    ramp, smooth, unit)
from level_walk import bend_spine, pose, tilt, with_rotations
from retarget_starfield import RetargetedClip, StarfieldRig

# Degrees.
CHEST = 8.0      # chest raised, shared by the joints from C_Spine up
HEAD = 8.0       # head raised
SHOULDERS = 9.0  # collarbones raised
ARMS_OUT = 6.0   # upper arms held further from the body

# Share of a stop's forward pitch, beyond the lean it ends in, that is gone once the body has halted. All of it
# would leave a stiff back over bent knees.
BRAKING = 0.6
HALTED = 0.1     # m/s

# Arms while walking ahead.
HAND_SWING = 0.31      # m, how far each hand travels ahead and back of the shoulders
LIVELIER = 1.4         # at most this much more swing for the right arm, which would otherwise start to twitch
FURTHEST = 20.0        # degrees from its average that an upper arm approaches however far Epic's swings
ELBOWS = 38.0          # degrees, average bend
PUMP = 0.6             # share of the elbows' opening and closing
WRISTS = 0.35          # share of the hands' wagging
WALKING = (0.3, 1.0)   # m/s, over which the arms take this up
JOGGING = (2.2, 3.2)   # m/s, over which they go back to Epic's
ASIDE = (0.5, 0.85)    # cosine of the angle to the way ahead, below which they stay his


class StandTall:
    """Every clip changes by the same angles, so a clip still meets the ones it leads to."""

    def __init__(self, rig: StarfieldRig, idle: RetargetedClip, walk: RetargetedClip) -> None:
        self.skeleton, self.index = Skeleton(rig), rig.name_to_idx
        self.height = np.mean([frame[self.skeleton.com][2] for frame in idle.sf_local_pos])
        self.arms = [WalkingArm(self.skeleton, arm, q_unit(np.array(walk.sf_local_rot))) for arm in self.skeleton.arms]

    def apply(self, clip: RetargetedClip) -> RetargetedClip:
        skeleton, index = self.skeleton, self.index
        pos, before = np.array(clip.sf_local_pos), q_unit(np.array(clip.sf_local_rot))
        amount = self._standing(clip, pos)
        if amount.max() < 0.01:
            return clip

        rot = before.copy()
        walking = amount * _walking(clip)
        for arm in self.arms:
            arm.calm(rot, walking)
        world_rot = skeleton.world(pos, rot)[1]
        forward, _, ahead, right = tilt(skeleton, world_rot, index["C_Chest"])
        raised = np.radians(amount * (CHEST + self._braking(clip, forward)))[:, None] * right
        level = np.radians(amount * HEAD)[:, None] * tilt(skeleton, world_rot, index["C_Head"])[3]
        wanted = bend_spine(index, world_rot, np.zeros(3), raised, level)
        for out, (collar, biceps, _, _) in zip((-1, 1), skeleton.arms):
            def lifted(degrees):
                return q_exp(np.radians(-out * degrees * amount)[:, None] * ahead)
            wanted[collar] = q_mul(lifted(SHOULDERS), q_mul(q_exp(raised), world_rot[:, collar]))
            # The arms keep hanging and swinging as they did instead of swinging forward with the chest.
            wanted[biceps] = q_mul(lifted(ARMS_OUT), world_rot[:, biceps])
        pose(skeleton, rot, world_rot, wanted)
        _roll_helpers(skeleton, before, rot)
        hands = [bone for arm in skeleton.arms for bone in arm[2:]]
        return with_rotations(clip, rot, [*wanted, *hands, *(helper for helper, _, _ in skeleton.twists)])

    def _standing(self, clip: RetargetedClip, pos) -> np.ndarray:
        """Crouched and sliding poses stay Epic's. Clips that rise or go down ease between the two."""
        if "_Crouch" not in clip.name and "_Slide_" not in clip.name:
            return np.ones(len(pos))
        height = pos[:, self.skeleton.com, 2] / self.height
        return smooth(ramp(*UPRIGHT, height), POSTURE_EASE_SEC * clip.fps, keep_ends=True)

    @staticmethod
    def _braking(clip: RetargetedClip, forward) -> np.ndarray:
        """How much further to raise the chest in a stop, in degrees. `forward` is how far it tips."""
        moving = np.flatnonzero([frame.root_speed_xy > HALTED for frame in clip.features])
        if "_Stop" not in clip.name or not len(moving):
            return np.zeros(len(forward))
        entry, halt = clip.entry_window[0] if clip.entry_window else 0, moving[-1] + 1
        halted = ease((np.arange(len(forward)) - entry) / max(halt - entry, 1))
        return BRAKING * halted * np.maximum(0, forward - forward[-1])


def _walking(clip: RetargetedClip) -> np.ndarray:
    """How much of each frame is a walk straight ahead. A run that slows down or a landing keeps Epic's arms."""
    if "_Walk_" not in clip.name or "_Jump_" in clip.name:
        return np.zeros(clip.num_frames)
    speed, direction = _travel(FemaleGait._motion(clip))
    share = ramp(*WALKING, speed) * (1 - ramp(*JOGGING, speed)) * ramp(*ASIDE, np.cos(direction))
    return smooth(share, POSTURE_EASE_SEC * clip.fps, keep_ends=True)


class WalkingArm:
    """Swings an arm around its average in the walk. The same pose always changes alike, whichever clip it is in."""

    def __init__(self, skeleton: Skeleton, arm, walk) -> None:
        self.skeleton, (self.collar, self.biceps, self.forearm, self.wrist) = skeleton, arm
        self.middle = {bone: q_mean(walk[:, bone]) for bone in (self.biceps, self.wrist)}
        self.bend = self._elbow(walk)[0].mean()
        self.swing = 1.0
        for _ in range(4):  # the elbow and collarbone carry part of the swing, so one pass falls short
            rot = walk.copy()
            self.calm(rot, np.ones(len(rot)))
            self.swing = min(LIVELIER, self.swing * HAND_SWING / np.ptp(self._ahead(rot)))

    def _ahead(self, rot):
        """The hand ahead of the shoulders, in metres."""
        world_pos = self.skeleton.world(np.repeat(self.skeleton.bind_pos[None], len(rot), 0), rot)[0]
        return world_pos[:, self.wrist, 1] - world_pos[:, [arm[1] for arm in self.skeleton.arms], 1].mean(1)

    def _elbow(self, rot):
        """Bend in radians, and the axis it bends about in the upper arm's frame."""
        upper = unit(self.skeleton.bind_pos[self.forearm])
        lower = unit(self.skeleton.bind_pos[self.wrist])
        lower = q_rotate(rot[:, self.forearm], np.repeat(lower[None], len(rot), 0))
        return np.arccos(np.clip((upper * lower).sum(1), -1, 1)), unit(np.cross(upper, lower))

    def calm(self, rot, share) -> None:
        def bring(bone, calmed):
            """Turn a bone away from its average by `calmed` of the angle it does."""
            middle = self.middle[bone]
            away = q_log(q_mul(q_conj(middle), rot[:, bone]))
            angle = np.linalg.norm(away, axis=1)
            away *= (1 + share * (calmed(angle) / np.maximum(angle, 1e-6) - 1))[:, None]
            rot[:, bone] = q_unit(q_mul(middle, q_exp(away)))

        bring(self.biceps, lambda angle: _within(self.swing * angle, np.radians(FURTHEST)))
        bring(self.wrist, lambda angle: WRISTS * angle)
        bend, axis = self._elbow(rot)
        further = np.radians(ELBOWS) - self.bend + (PUMP - 1) * (bend - self.bend)
        rot[:, self.forearm] = q_unit(q_mul(q_exp((share * further)[:, None] * axis), rot[:, self.forearm]))
