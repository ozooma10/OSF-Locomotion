"""Closes the hands of a walking or running body.

Epic's actor walks with flat hands and keeps opening and closing them as he runs. Here a walk carries loose fists and
anything faster tight ones, which hold still. Sneaking and falling keep his fingers. Standing hands are left to
idle_stance.py.

The fist is built from the rig's own finger hinges. No Starfield pose goes into it.
"""
from __future__ import annotations

import numpy as np

from female_gait import POSTURE_EASE_SEC, Skeleton, q_conj, q_exp, q_log, q_mul, q_unit, ramp, smooth
from level_walk import with_rotations
from retarget_starfield import RetargetedClip, StarfieldRig
from stand_tall import JOGGING, WALKING

WALK = 0.75  # how far a walk closes the hands from Epic's pose. Faster gaits close them fully.

# Degrees each joint bends beyond the rig's half-closed bind pose, from the knuckle out.
FIST = {"Index": (45, 48, 50), "Middle": (45, 45, 45), "Ring": (45, 25, 55), "Pinky": (30, 35, 50), "Thumb": (-12, 48, 20)}
# Degrees the thumb swings out, so that it lies across the fingers. At every share of the fist it clears them.
THUMB_OUT = 22


class ClosedHands:
    def __init__(self, rig: StarfieldRig) -> None:
        bind = Skeleton(rig).bind_rot
        self.fist = {}
        for side, out in (("L", -1), ("R", 1)):
            for finger, bends in FIST.items():
                for joint, bend in zip(("", "1", "2"), bends):
                    bone = rig.name_to_idx[f"{side}_{finger}{joint}"]
                    aside = out * THUMB_OUT if (finger, joint) == ("Thumb", "") else 0
                    self.fist[bone] = q_mul(bind[bone], q_exp(np.radians([0.0, bend, aside])))

    def apply(self, clip: RetargetedClip) -> RetargetedClip:
        share = _closed(clip)
        if share.max() < 0.01:
            return clip
        return self.close(clip, share)

    def close(self, clip: RetargetedClip, share) -> RetargetedClip:
        """Bring the fingers closer to the fist by a share per frame of what is left."""
        rot = q_unit(np.array(clip.sf_local_rot))
        for bone, fist in self.fist.items():
            left = q_log(q_mul(q_conj(rot[:, bone]), fist))
            rot[:, bone] = q_unit(q_mul(rot[:, bone], q_exp(share[:, None] * left)))
        return with_rotations(clip, rot, list(self.fist))


def gait_speed(clip: RetargetedClip) -> np.ndarray:
    """Speed in m/s. A jump counts as the gait it leaves throughout and a landing as the gait it runs into."""
    speed = np.array([frame.root_speed_xy for frame in clip.features])
    return np.full(len(speed), speed[-1 if "_Land_" in clip.name else 0]) if "_Jump_" in clip.name else speed


def _closed(clip: RetargetedClip) -> np.ndarray:
    """How far the hands are closed in each frame."""
    speed = gait_speed(clip)
    # Small steps leave the idle at full speed and are over before a hand could close.
    if "_Crouch" in clip.name or "avoid_idle_move_" in clip.name:
        return np.zeros(len(speed))
    share = WALK * ramp(*WALKING, speed) + (1 - WALK) * ramp(*JOGGING, speed)
    # They stay closed while a turn reverses.
    share = np.minimum(np.maximum.accumulate(share), np.maximum.accumulate(share[::-1])[::-1])
    return smooth(share, POSTURE_EASE_SEC * clip.fps, keep_ends=True)
