"""Takes the lean out of Epic's walking curves and softens the push-off into his walking turns.

His actor tips 13 to 14 degrees into a tight walking curve and bends the chest up to 23 degrees forward to push off
into a turn. The plugin leans the body with the speed of each turn, as far as the player's turn lean setting allows.
A lean in the clip would come on top of that and stay at a setting of 0.

The ankles, the path of the body and all matching data keep Epic's motion.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from female_carriage import NECK, TORSO, _roll_helpers
from female_gait import Skeleton, _solve_leg, q_conj, q_exp, q_mul, q_near, q_rotate, q_unit, smooth, unit
from retarget_starfield import RetargetedClip, StarfieldRig

HIPS = 0.5           # share of the pelvis's lean in a curve that is taken out. The legs still slant from outside.
PUSH_OFF = 0.5       # share of a turn's lean beyond the furthest of the walk itself that is taken out
EASE_SEC = 0.05
FULL_REACH = 0.9999  # Epic's own legs decide how straight they get


def tilt(skeleton: Skeleton, world_rot, bone: int):
    """How far a bone tips forward and to its right, in degrees, with the level axes ahead of it and to its right."""
    held = q_mul(world_rot[:, bone], q_conj(skeleton.world_bind[bone]))
    right, up = (q_rotate(held, np.array(axis)) for axis in ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]))
    right = unit(right * [1, 1, 0])
    ahead = np.stack([-right[:, 1], right[:, 0], np.zeros(len(right))], 1)
    forward, side = (np.degrees(np.arctan2((up * axis).sum(1), up[:, 2])) for axis in (ahead, right))
    return forward, side, ahead, right


def bend_spine(index, world_rot, hips, chest, head) -> dict:
    """World rotations of the spine and neck. The turns are rotation vectors that add up from joint to joint."""
    turned = {name: hips + (chest - hips) * step / len(TORSO) for step, name in enumerate(TORSO, 1)}
    turned |= {name: chest + (head - chest) * step / len(NECK) for step, name in enumerate(NECK, 1)}
    return {index[name]: q_mul(q_exp(turn), world_rot[:, index[name]]) for name, turn in turned.items()}


def pose(skeleton: Skeleton, rot, world_rot, wanted: dict) -> None:
    """Give bones their `wanted` world rotations in `rot`. The others keep their local ones."""
    world_rot = world_rot.copy()
    for bone, parent in enumerate(skeleton.parents):
        if bone in wanted:
            rot[:, bone] = q_unit(q_mul(q_conj(world_rot[:, parent]), wanted[bone]))
            world_rot[:, bone] = wanted[bone]
        elif parent >= 0:
            world_rot[:, bone] = q_mul(world_rot[:, parent], rot[:, bone])


def with_rotations(clip: RetargetedClip, rot, bones) -> RetargetedClip:
    """`clip` with new local rotations for `bones`."""
    for f in range(1, len(rot)):
        rot[f] = q_near(rot[f], rot[f - 1])
    poses = [list(frame) for frame in clip.sf_local_rot]
    for frame, values in zip(poses, rot[:, bones].tolist()):
        for bone, value in zip(bones, values):
            frame[bone] = tuple(value)
    return replace(clip, sf_local_rot=poses)


class LevelWalk:
    def __init__(self, rig: StarfieldRig, walk: RetargetedClip) -> None:
        """`walk` is the straight loop, which the curves and turns lead back to."""
        self.skeleton, self.index = Skeleton(rig), rig.name_to_idx
        world_rot = self.skeleton.world(*self._pose(walk))[1]
        self.upright = {name: self._side(world_rot, name)[0] for name in ("C_Hips", "C_Chest", "C_Head")}
        forward, side, _, _ = tilt(self.skeleton, world_rot, self.index["C_Chest"])
        self.furthest = forward.max(), np.abs(side).max()

    @staticmethod
    def _pose(clip: RetargetedClip):
        return np.array(clip.sf_local_pos), q_unit(np.array(clip.sf_local_rot))

    def _side(self, world_rot, name: str):
        """Average lean of a bone to its right in degrees, and the average way it faces."""
        _, side, ahead, _ = tilt(self.skeleton, world_rot, self.index[name])
        return side.mean(), unit(ahead.mean(0))

    def _upright(self, world_rot, name: str) -> np.ndarray:
        """Rotation vector that gives a bone the average lean it has in the straight walk."""
        side, ahead = self._side(world_rot, name)
        return np.radians(self.upright[name] - side) * ahead

    def apply(self, clip: RetargetedClip) -> RetargetedClip:
        if "_Walk_Arc_" in clip.name:
            return self._level(clip)
        if "_Walk_Turn_" in clip.name:
            return self._soften(clip)
        return clip

    def _level(self, clip: RetargetedClip) -> RetargetedClip:
        """The same turn for every frame, so the curve keeps the movement of each step."""
        skeleton = self.skeleton
        pos, before = self._pose(clip)
        world_pos, world_rot = skeleton.world(pos, before)
        ankles = [(world_pos[:, leg[2]], world_rot[:, leg[2]]) for leg in skeleton.legs]
        knees = [skeleton.knee(world_pos, world_rot, i) for i in (0, 1)]
        hips = HIPS * self._upright(world_rot, "C_Hips")
        chest, head = (self._upright(world_rot, name) for name in ("C_Chest", "C_Head"))
        wanted = bend_spine(self.index, world_rot, hips, chest, head)
        wanted[skeleton.hips] = q_mul(q_exp(hips), world_rot[:, skeleton.hips])
        rot = before.copy()
        pose(skeleton, rot, world_rot, wanted)
        world_pos, world_rot = skeleton.world(pos, rot)
        for i, (ankle, foot_rot) in enumerate(ankles):
            _solve_leg(skeleton, world_pos, world_rot, rot, i, ankle, foot_rot, knees[i], reach=FULL_REACH)
        _roll_helpers(skeleton, before, rot)
        legs = [bone for leg in skeleton.legs for bone in leg[:3]]
        return with_rotations(clip, rot, [*wanted, *legs, *(helper for helper, _, _ in skeleton.twists)])

    def _soften(self, clip: RetargetedClip) -> RetargetedClip:
        skeleton, index = self.skeleton, self.index
        pos, before = self._pose(clip)
        world_rot = skeleton.world(pos, before)[1]
        forward, side, ahead, right = tilt(skeleton, world_rot, index["C_Chest"])

        def back(angle, furthest):
            beyond = np.sign(angle) * np.maximum(0, np.abs(angle) - furthest)
            return np.radians(PUSH_OFF * smooth(beyond, EASE_SEC * clip.fps, keep_ends=True))[:, None]

        chest = back(np.maximum(0, forward), self.furthest[0]) * right - back(side, self.furthest[1]) * ahead
        wanted = bend_spine(index, world_rot, np.zeros(3), chest, chest)
        for collar, biceps, _, _ in skeleton.arms:
            wanted[collar] = q_mul(q_exp(chest), world_rot[:, collar])
            wanted[biceps] = world_rot[:, biceps].copy()  # the arms keep hanging as they did
        rot = before.copy()
        pose(skeleton, rot, world_rot, wanted)
        _roll_helpers(skeleton, before, rot)
        return with_rotations(clip, rot, [*wanted, *(helper for helper, _, _ in skeleton.twists)])
