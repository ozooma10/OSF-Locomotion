"""Stands Epic's clips up straight, on the same footfalls.

Epic's actor idles with the chest about 8 degrees further forward than Starfield's characters and carries lower
shoulders and hands. He also pitches far forward to brake. Only the spine, neck, collarbones and upper arms change
here. The hips, legs and root keep Epic's motion, so footfalls, matching features and clip choices stay the same.

The angles were chosen by comparing the relaxed idle with Starfield's. No Starfield pose goes into the result.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from female_carriage import NECK, TORSO, _roll_helpers
from female_gait import (
    POSTURE_EASE_SEC, UPRIGHT, Skeleton, ease, q_conj, q_exp, q_mul, q_near, q_rotate, q_unit, ramp, smooth, unit)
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


class StandTall:
    """Every clip changes by the same angles, so a clip still meets the ones it leads to."""

    def __init__(self, rig: StarfieldRig, idle: RetargetedClip) -> None:
        self.skeleton, self.index = Skeleton(rig), rig.name_to_idx
        self.height = np.mean([frame[self.skeleton.com][2] for frame in idle.sf_local_pos])

    def apply(self, clip: RetargetedClip) -> RetargetedClip:
        skeleton, index = self.skeleton, self.index
        pos, before = np.array(clip.sf_local_pos), q_unit(np.array(clip.sf_local_rot))
        amount = self._standing(clip, pos)
        if amount.max() < 0.01:
            return clip

        world_rot = skeleton.world(pos, before)[1]
        chest = self._sideways(world_rot, "C_Chest")
        head = self._sideways(world_rot, "C_Head")
        ahead = np.stack([-chest[:, 1], chest[:, 0], np.zeros(len(chest))], 1)
        raised = np.radians(amount * (CHEST + self._braking(clip, world_rot, chest)))[:, None] * chest
        level = np.radians(amount * HEAD)[:, None] * head

        wanted = {}
        for step, name in enumerate(TORSO, 1):
            wanted[index[name]] = raised * step / len(TORSO)
        for step, name in enumerate(NECK, 1):
            share = step / len(NECK)
            wanted[index[name]] = raised * (1 - share) + level * share
        wanted = {bone: q_mul(q_exp(turned), world_rot[:, bone]) for bone, turned in wanted.items()}
        for out, (collar, biceps, _, _) in zip((-1, 1), skeleton.arms):
            def lifted(degrees):
                return q_exp(np.radians(-out * degrees * amount)[:, None] * ahead)
            wanted[collar] = q_mul(lifted(SHOULDERS), q_mul(q_exp(raised), world_rot[:, collar]))
            # The arms keep hanging and swinging as they did instead of swinging forward with the chest.
            wanted[biceps] = q_mul(lifted(ARMS_OUT), world_rot[:, biceps])

        rot = before.copy()
        for bone, parent in enumerate(skeleton.parents):
            if bone in wanted:
                rot[:, bone] = q_unit(q_mul(q_conj(world_rot[:, parent]), wanted[bone]))
                world_rot[:, bone] = wanted[bone]
            elif parent >= 0:
                world_rot[:, bone] = q_mul(world_rot[:, parent], rot[:, bone])
        _roll_helpers(skeleton, before, rot)

        changed = [*wanted, *(helper for helper, _, _ in skeleton.twists)]
        for f in range(1, len(rot)):
            rot[f] = q_near(rot[f], rot[f - 1])
        poses = [list(frame) for frame in clip.sf_local_rot]
        for frame, values in zip(poses, rot[:, changed].tolist()):
            for bone, value in zip(changed, values):
                frame[bone] = tuple(value)
        return replace(clip, sf_local_rot=poses)

    def _standing(self, clip: RetargetedClip, pos) -> np.ndarray:
        """Crouched poses stay Epic's. Clips that rise or crouch down ease between the two."""
        if "_Crouch" not in clip.name:
            return np.ones(len(pos))
        height = pos[:, self.skeleton.com, 2] / self.height
        return smooth(ramp(*UPRIGHT, height), POSTURE_EASE_SEC * clip.fps, keep_ends=True)

    def _sideways(self, world_rot, name: str) -> np.ndarray:
        """Level axis to the bone's own right."""
        bone = self.index[name]
        right = q_rotate(q_mul(world_rot[:, bone], q_conj(self.skeleton.world_bind[bone])), np.array([1.0, 0.0, 0.0]))
        return unit(right * [1, 1, 0])

    def _braking(self, clip: RetargetedClip, world_rot, right) -> np.ndarray:
        """How much further to raise the chest in a stop, in degrees."""
        moving = np.flatnonzero([frame.root_speed_xy > HALTED for frame in clip.features])
        if "_Stop" not in clip.name or not len(moving):
            return np.zeros(len(right))
        bone = self.index["C_Chest"]
        up = q_rotate(q_mul(world_rot[:, bone], q_conj(self.skeleton.world_bind[bone])), np.array([0.0, 0.0, 1.0]))
        forward = np.degrees(np.arctan2(up[:, 1] * right[:, 0] - up[:, 0] * right[:, 1], up[:, 2]))
        entry, halt = clip.entry_window[0] if clip.entry_window else 0, moving[-1] + 1
        halted = ease((np.arange(len(right)) - entry) / max(halt - entry, 1))
        return BRAKING * halted * np.maximum(0, forward - forward[-1])
