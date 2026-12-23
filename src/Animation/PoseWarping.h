#pragma once

// Umbrella header for upper- and lower-body pose warping controllers:
//   - CombatTurnGate.h        : weapon-lowered posture detection & stationary turn gate
//   - OffsetRootBone.h        : yaw & horizontal XY root-bone decoupling
//   - OrientationWarper.h     : stride alignment & spine counter-rotation
//   - AdditivePoseLibraries.h : UE 5.8 mesh-space lean (.mmlp) & AimOffset (.mmao) libraries
//   - LeanAndLook.h           : banking/acceleration leans & cascaded head/chest look-ahead
//   - ArmClearance.h          : adaptive arm carriage & spacesuit clearance
//   - BodyPosition.h          : fixed shoulder, chest & head offsets from the settings

#include "Animation/AdditivePoseLibraries.h"
#include "Animation/ArmClearance.h"
#include "Animation/BodyPosition.h"
#include "Animation/CombatTurnGate.h"
#include "Animation/LeanAndLook.h"
#include "Animation/OffsetRootBone.h"
#include "Animation/OrientationWarper.h"
