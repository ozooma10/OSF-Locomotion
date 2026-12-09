#pragma once

// Engine-free UE 5.8 GASP Third-Person Camera Framing & FOV Controller
// (CameraRigPrefab_ThirdPerson + CameraRig_{Close,Medium,Far}_Freecam +
//  CameraRig_Medium_Strafe + CameraRig_Medium_Aim + CameraRig_CrouchOffset).
//
// Designed to drive Starfield 1.16.244.0's native pre-collision ThirdPersonState
// camera rig (Camera3rd +0x1f8 & Camera3rdTarget +0x200) and fTPWorldFOV /
// f3rdPersonAimFOV so that:
//   - Starfield's native Havok sphere-cast wall collision & water-surface clamp
//     validate the exact GASP boom-arm with zero wall clipping.
//   - Camera3rd.x = 0 and Camera3rdTarget.x = +rightOffsetM keeps the look-at ray
//     100% parallel to the crosshair forward ray with zero yaw parallax skew.
//   - Camera3rd.z and Camera3rdTarget.z shift in lockstep around Starfield's live
//     inferred eye/pivot height so level pitch stays exact 0 deg across standing,
//     crouching, and actor scales.
//   - Starfield's native V-key Close 3P <-> Far 3P and mouse-wheel zoom stay
//     functional without blowing out arm distance (Medium Close 3P = -2.20 m ->
//     Far 3P = -3.00 m exact GASP Medium <-> Far!).
//   - Opt-in (defaults to Off): when Off, framingWeight settles smoothly to 0.0
//     and vanilla Starfield framing + FOV remain 100% untouched.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace OSF::Locomotion::Movement
{
	enum class CameraFramingPreset : std::uint8_t
	{
		kOff = 0,     // Opt-in OFF: 100% vanilla Starfield framing & FOV
		kMedium = 1,  // UE 5.8 GASP Medium (Freecam -2.20 m / Far-3P -3.00 m, Strafe -1.80 m, Aim -1.60 m, FOV 80/70)
		kFar = 2,     // UE 5.8 GASP Far (Freecam -3.00 m / Far-3P -3.60 m, Strafe -2.30 m, Aim -1.70 m, FOV 80/70)
		kClose = 3,   // UE 5.8 GASP Close (Freecam -1.65 m / Far-3P -2.20 m, Strafe -1.55 m, Aim -1.40 m, FOV 80/70)
	};

	struct CameraRigPose
	{
		float armDistM = 2.20f;      // positive distance behind pivot along camera -Y
		float rightOffsetM = 0.40f;  // +X over right shoulder
		float heightM = 1.35f;       // height above actor feet at level pitch
	};

	struct CameraFramingConfig
	{
		CameraFramingPreset preset = CameraFramingPreset::kOff;
		bool                overrideFov = true;          // drive 3P World FOV (80 deg) & Aim FOV (70 deg, 0.20 s)
		float               worldFovDeg = 80.0f;         // UE 5.8 GASP Freecam/Strafe horizontal 16:9 FOV
		float               aimFovDeg = 70.0f;           // UE 5.8 GASP CameraRig_Medium_Aim FOV
		float               aimFovBlendSec = 0.20f;      // UE 5.8 GASP Aim SmootherStep duration
		float               armDistanceScale = 1.0f;     // user multiplier on preset arm distance [0.70..1.40]
		float               shoulderOffsetScale = 1.0f;  // user multiplier on preset +X right offset [0.0..1.60]
		float               heightBiasM = 0.0f;          // user vertical framing offset [-0.30..+0.30 m]
		bool                leftShoulder = false;        // false = Right shoulder (+X), true = Left shoulder (-X)

		// UE 5.8 CameraRig_CrouchOffset applied cleanly pre-collision when framing is active.
		bool                enableCrouchOffset = true;
		float               crouchPullInM = 0.40f;       // UE 5.8 exact +40 cm closer on crouch
		float               crouchDropM = 0.30f;         // UE 5.8 exact -30 cm Z drop on crouch
		float               crouchBlendSec = 0.36f;      // UE 5.8 SmootherStep plush crouch glide
		float               crouchDebounceSec = 0.06f;

		// AAA Dynamic Framing Choreography (active whenever CameraFraming != Off):
		//   1. Speed / Gait / Tactical / Airborne breathing (idle intimacy, sprint FOV kick + pull-back,
		//      tactical weapon-drawn focus, expansive jump/boostpack open-up).
		//   2. Pitch-aware look-up / look-down curve (prevents floor/thigh burial when looking up,
		//      gives clear ledge/stairs visibility when looking down; disabled in ADS).
		//   3. Corridor / tight-space shoulder tuck (prevents screen-edge clipping & doorway pumping).
		bool                enableDynamicFraming = true;
		float               idlePullInM = 0.14f;             // gentle intimacy pull-in at standstill/walk
		float               sprintArmPullBackM = 0.32f;      // extra pre-collision arm pull-back at full sprint
		float               sprintFovKickDeg = 5.5f;         // smooth FOV kick on sprint (80 -> 85.5 deg)
		float               sprintHeightLiftM = 0.04f;       // subtle forward sightline lift while sprinting
		float               weaponDrawnFovDeltaDeg = -4.0f;  // tactical hip-fire focus tighten (80 -> 76 deg)
		float               airborneArmPullBackM = 0.34f;    // expansive pull-back while jumping/boostpacking
		float               airborneFovKickDeg = 3.5f;       // expansive FOV boost while airborne
		float               airborneHeightLiftM = 0.08f;     // clearer landing-spot sightline mid-air
		float               maxDynamicFovBoostDeg = 7.5f;    // soft ceiling on combined sprint + airborne FOV boost
		float               fovDamperW0 = 12.0f;             // silky ~0.32 s critical-damper FOV glides

		float               pitchFramingScale = 1.0f;        // [0..1.5] master multiplier for pitch look-up/down curve
		float               pitchUpArmShortenM = 0.44f;      // arm pull-in looking steeply up (avoids ground/thigh slam)
		float               pitchUpHeightLiftM = 0.20f;      // heroic low-angle vertical pivot lift looking up
		float               pitchUpRightBiasM = 0.07f;       // subtle rule-of-thirds lateral framing looking up
		float               pitchDownArmExtendM = 0.34f;     // arm pull-back looking down (clears head/backpack)
		float               pitchDownHeightLiftM = 0.10f;    // gentle vertical overview lift looking down

		float               corridorTuckScale = 1.0f;        // [0..1.5] master multiplier for tight-space shoulder tuck
		float               corridorStartDistM = 1.70f;      // wall-compressed arm distance where shoulder tuck begins
		float               corridorFullTuckDistM = 0.95f;   // distance where shoulder tuck reaches max inward tuck
		float               corridorMaxTuckFrac = 0.58f;     // max shoulder inward tuck fraction in Freecam/Strafe
		float               corridorAimMaxTuckFrac = 0.22f;  // conservative ADS tuck so helmet never blocks crosshair

		float               lateralLeadScale = 1.0f;         // [0..1.5] holstered cross-screen directional lead (0 = off)
		float               lateralLeadMaxM = 0.22f;         // max lateral camera lead toward travel direction (+22 cm)

		// Smooth C1/C2 transition dynamics matching UE 5.8 CameraAsset_SandboxCharacter:
		//   - Shared transitions (Close/Medium/Far, Freecam/Strafe): lush ~0.45-0.50 s glide
		//   - Aim enter transitions: crisp ~0.20 s SmootherStep cadence
		float               enableBlendSec = 0.42f;      // Off <-> Active SmootherStep duration
		float               styleDamperW0 = 9.0f;        // ~0.45 s critical-damper settle for preset/weapon transitions
		float               aimDamperW0 = 18.5f;         // ~0.20 s crisp critical-damper settle for ADS transitions
		float               minArmDistM = 1.25f;         // stays safely clear of Starfield actor fade-out band
		float               minHeightM = 0.92f;
	};

	struct CameraFramingInput
	{
		bool  canApply = false;          // enabled && in 3P && !paused && !osfBlocks && !vanity && !animCamOverride
		bool  weaponDrawn = false;       // weaponState != 0 (uses Strafe / Aim framing)
		bool  isAiming = false;          // ThirdPersonState +0x290 live 3P ADS flag
		bool  isCrouching = false;       // sneaking && !nativeMovementOverride
		bool  isSprinting = false;       // ActorState::IsSprinting (bit 8 @ +0xF8)
		bool  isAirborne = false;        // jump / fall / boostpack / grav-dash airborne state
		float horizontalSpeedMps = 0.0f;    // live smoothed horizontal capsule speed (m/s)
		float cameraLateralSpeedMps = 0.0f; // signed player speed along camera Right (+ = screen right, - = screen left)
		float prevWallArmDistM = 0.0f;      // previous frame's collision-resolved 3D arm distance (0 = unknown)
		bool  isFarCamera = false;       // ThirdPersonState +0x28a (Starfield V-key Far 3P state)
		float currentZoom = 0.0f;        // ThirdPersonState +0x228 [0.0..2.0]
		float farDistSettingM = 2.20f;   // fFarCameraDistanceOffset:Camera
		float pitchZoomScalar = 0.60f;   // fPitchFarCameraZoomScalar:Camera
		float enginePitchRad = 0.0f;     // Creation Engine pitch (player->data.angle.x: < 0 = looking up, > 0 = looking down)
		float dt = 1.0f / 60.0f;

		// Live vanilla Camera3rd (+0x1f8) and Camera3rdTarget (+0x200) local.translate values.
		float vanillaCamX = 0.0f;
		float vanillaCamY = -1.75f;
		float vanillaCamZ = 0.0f;
		float vanillaTgtX = 0.0f;
		float vanillaTgtY = 0.0f;
		float vanillaTgtZ = 1.55f;
		bool  hasValidNodes = false;

		// User's original vanilla fTPWorldFOV:Camera baseline (for smooth FOV blend in/out).
		float vanillaWorldFovDeg = 90.0f;
	};

	struct CameraFramingOutput
	{
		bool  applyNodeOverride = false;
		float camX = 0.0f;
		float camY = 0.0f;
		float camZ = 0.0f;
		float tgtX = 0.0f;
		float tgtY = 0.0f;
		float tgtZ = 0.0f;

		bool  applyFovOverride = false;
		float worldFovDeg = 90.0f;
		float aimFovDeg = 50.0f;
		float aimFovBlendSec = 0.15f;

		// Inform CameraSpring so it avoids double-crouching and never false-triggers wall ease-out
		// during intentional framing/preset/ADS/weapon transitions.
		float framingWeight = 0.0f;      // [0..1] live QuinticSmoothstep blend weight
		bool  transitioning = false;     // true while arm distance is actively gliding
		float followDampingScale = 1.0f; // 1.0 = Medium/Far Freecam, 0.35 = Close, 0.67 = Strafe, 0.0 = Aim
	};

	class CameraFramingController
	{
	public:
		[[nodiscard]] static const char* PresetName(CameraFramingPreset a_preset) noexcept
		{
			switch (a_preset) {
			case CameraFramingPreset::kMedium: return "GASP Medium";
			case CameraFramingPreset::kFar:    return "GASP Far";
			case CameraFramingPreset::kClose:  return "GASP Close";
			case CameraFramingPreset::kOff:
			default:                           return "Off";
			}
		}

		[[nodiscard]] static const char* IniName(CameraFramingPreset a_preset) noexcept
		{
			switch (a_preset) {
			case CameraFramingPreset::kMedium: return "Medium";
			case CameraFramingPreset::kFar:    return "Far";
			case CameraFramingPreset::kClose:  return "Close";
			case CameraFramingPreset::kOff:
			default:                           return "Off";
			}
		}

		[[nodiscard]] static CameraFramingPreset NextPreset(CameraFramingPreset a_preset) noexcept
		{
			switch (a_preset) {
			case CameraFramingPreset::kOff:    return CameraFramingPreset::kMedium;
			case CameraFramingPreset::kMedium: return CameraFramingPreset::kFar;
			case CameraFramingPreset::kFar:    return CameraFramingPreset::kClose;
			case CameraFramingPreset::kClose:
			default:                           return CameraFramingPreset::kOff;
			}
		}

		// Returns exact UE 5.8 GASP rig geometry for the requested preset and combat stance.
		// Explicit presets (Close / Medium / Far) ALWAYS target exact UE 5.8 GASP distances
		// (-1.65 m / -2.20 m / -3.00 m) regardless of whether Starfield is in Close 3P (far=0, zoom=0)
		// or Far 3P (far=1, zoom=1), while scrolling mouse wheel past zoom=1.0 adds a gentle extra pull-back.
		[[nodiscard]] static CameraRigPose ResolveTargetRig(
			CameraFramingPreset a_preset,
			bool                a_weaponDrawn,
			bool                a_isAiming,
			bool                a_isFarCamera,
			float               a_currentZoom) noexcept
		{
			const float zClamped = std::clamp(a_currentZoom, 0.0f, 2.0f);
			const float extraScrollM = a_isFarCamera ? (std::max(0.0f, zClamped - 1.0f) * 0.55f) : 0.0f;

			if (a_isAiming) {
				// Exact UE 5.8 GASP Aim rigs (Close_Aim -75 cm clamped at 1.25 m Starfield fade-safe floor):
				//   Close_Aim:  BoomArm (0,0,120), Offset (-75->-125, 40, 30) -> arm 1.25 m, right 0.40 m, height 1.50 m
				//   Medium_Aim: BoomArm (0,0,100), Offset (-160, 50, 40)      -> arm 1.60 m, right 0.50 m, height 1.40 m
				//   Far_Aim:    BoomArm (0,0,100), Offset (-220, 60, 40)      -> arm 2.20 m, right 0.60 m, height 1.40 m
				switch (a_preset) {
				case CameraFramingPreset::kFar:
					return { 2.20f, 0.60f, 1.40f };
				case CameraFramingPreset::kClose:
					return { 1.25f, 0.40f, 1.50f };
				case CameraFramingPreset::kMedium:
				default:
					return { 1.60f, 0.50f, 1.40f };
				}
			}

			if (a_weaponDrawn) {
				// Exact UE 5.8 GASP Strafe rigs:
				//   Close_Strafe:  BoomArm (0,0,120), Offset (-140, 40, 30) -> arm 1.40 m, right 0.40 m, height 1.50 m
				//   Medium_Strafe: BoomArm (0,0,100), Offset (-180, 50, 40) -> arm 1.80 m, right 0.50 m, height 1.40 m
				//   Far_Strafe:    BoomArm (0,0,100), Offset (-250, 60, 40) -> arm 2.50 m, right 0.60 m, height 1.40 m
				switch (a_preset) {
				case CameraFramingPreset::kFar:
					return { 2.50f + extraScrollM * 0.5f, 0.60f, 1.40f };
				case CameraFramingPreset::kClose:
					return { 1.40f + extraScrollM * 0.5f, 0.40f, 1.50f };
				case CameraFramingPreset::kMedium:
				default:
					return { 1.80f + extraScrollM * 0.5f, 0.50f, 1.40f };
				}
			}

			// Exact UE 5.8 GASP Holstered Freecam rigs:
			//   Close_Freecam:  BoomArm (0,0,120), Offset (-165, 40, 30) -> arm 1.65 m, right 0.40 m, height 1.50 m
			//   Medium_Freecam: BoomArm (0,0,100), Offset (-220, 40, 30) -> arm 2.20 m, right 0.40 m, height 1.30 m
			//   Far_Freecam:    BoomArm (0,0,100), Offset (-300, 40, 50) -> arm 3.00 m, right 0.40 m, height 1.50 m
			switch (a_preset) {
			case CameraFramingPreset::kFar:
				return { 3.00f + extraScrollM, 0.40f, 1.50f };
			case CameraFramingPreset::kClose:
				return { 1.65f + extraScrollM, 0.40f, 1.50f };
			case CameraFramingPreset::kMedium:
			default:
				return { 2.20f + extraScrollM, 0.40f, 1.30f };
			}
		}

		// Computes Starfield's exact 0x141e9ba48 pitch-scaled far-camera distance subtraction so we can
		// neutralize it cleanly and drive the exact GASP arm distance without 4.4 m zoom blowouts.
		// Matches Creation Engine pitch sign (a_enginePitchRad < 0 when looking up toward sky).
		[[nodiscard]] static float ComputeEngineFarZoomSubtraction(
			bool  a_isFarCamera,
			float a_currentZoom,
			float a_farDistSettingM,
			float a_pitchZoomScalar,
			float a_enginePitchRad) noexcept
		{
			if (!a_isFarCamera || !std::isfinite(a_currentZoom) || !std::isfinite(a_farDistSettingM)) {
				return 0.0f;
			}
			float pitchFactor = 1.0f;
			if (a_enginePitchRad < 0.0f && std::isfinite(a_pitchZoomScalar) && a_pitchZoomScalar > 1e-4f) {
				pitchFactor = std::max(0.0f, (a_enginePitchRad + a_pitchZoomScalar) / a_pitchZoomScalar);
			}
			return pitchFactor * a_farDistSettingM * a_currentZoom;
		}

		void Reset() noexcept
		{
			_initialized = false;
			_enableAlpha = 0.0f;
			_armDist = 2.20f;
			_armVel = 0.0f;
			_rightM = 0.40f;
			_rightVel = 0.0f;
			_heightM = 1.30f;
			_heightVel = 0.0f;
			_fovDeg = 80.0f;
			_fovVel = 0.0f;
			_crouchAlpha = 0.0f;
			_crouchDebounceTimer = 0.0f;
			_debouncedCrouch = false;
			_idleAlpha = 0.0f;
			_sprintAlpha = 0.0f;
			_airAlpha = 0.0f;
			_corridorTuck = 0.0f;
			_lateralLeadM = 0.0f;
			_discreteTransitionTimer = 0.0f;
			_prevWeaponDrawn = false;
			_prevAiming = false;
			_prevLeftShoulder = false;
			_prevEvalPreset = CameraFramingPreset::kMedium;
			_lastActivePreset = CameraFramingPreset::kMedium;
			_lastOut = {};
		}

		// Clears damper velocities across pause/resume gaps without restarting the enable S-curve.
		void ClearVelocities() noexcept
		{
			_armVel = 0.0f;
			_rightVel = 0.0f;
			_heightVel = 0.0f;
			_fovVel = 0.0f;
		}

		[[nodiscard]] CameraFramingOutput Step(
			const CameraFramingInput&  a_in,
			const CameraFramingConfig& a_cfg) noexcept
		{
			const float dt = std::clamp(a_in.dt, 0.0f, 0.1f);
			const bool wantFraming = a_in.canApply && (a_cfg.preset != CameraFramingPreset::kOff);

			if (a_cfg.preset != CameraFramingPreset::kOff) {
				_lastActivePreset = a_cfg.preset;
			}
			const CameraFramingPreset evalPreset =
				(a_cfg.preset != CameraFramingPreset::kOff) ? a_cfg.preset : _lastActivePreset;

			// Compute desired GASP rig pose (with user scale overrides and Left/Right shoulder side).
			const float shoulderSign = a_cfg.leftShoulder ? -1.0f : 1.0f;
			CameraRigPose tgt = ResolveTargetRig(
				evalPreset, a_in.weaponDrawn, a_in.isAiming, a_in.isFarCamera, a_in.currentZoom);
			tgt.armDistM = std::max(a_cfg.minArmDistM, tgt.armDistM * std::clamp(a_cfg.armDistanceScale, 0.70f, 1.40f));
			tgt.rightOffsetM *= std::clamp(a_cfg.shoulderOffsetScale, 0.0f, 1.60f) * shoulderSign;
			tgt.heightM = std::max(a_cfg.minHeightM, tgt.heightM + std::clamp(a_cfg.heightBiasM, -0.30f, 0.30f));

			// Compute follow damping multiplier regardless of framing on/off:
			//   Aim = 0.0 (surgical aim ray), Strafe = 0.67 (UE 5.8 Damping 30 vs 20),
			//   Close Freecam (when framing ON) = 0.65 (still elastic, slightly tighter), Medium/Far Freecam = 1.0.
			float followScale = 1.0f;
			if (a_in.isAiming) {
				followScale = 0.0f;
			} else if (a_in.weaponDrawn) {
				followScale = 0.67f;
			} else if (wantFraming && evalPreset == CameraFramingPreset::kClose) {
				followScale = 0.65f;
			}

			if (!_initialized) {
				_armDist = tgt.armDistM;
				_rightM = tgt.rightOffsetM;
				_heightM = tgt.heightM;
				_fovDeg = std::clamp(a_cfg.worldFovDeg, 55.0f, 115.0f);
				_armVel = _rightVel = _heightVel = _fovVel = 0.0f;
				_enableAlpha = 0.0f;  // always blend smoothly from vanilla on first enable
				_debouncedCrouch = wantFraming && a_cfg.enableCrouchOffset && a_in.isCrouching;
				_crouchAlpha = _debouncedCrouch ? 1.0f : 0.0f;
				_crouchDebounceTimer = 0.0f;
				_idleAlpha = 0.0f;
				_sprintAlpha = 0.0f;
				_airAlpha = 0.0f;
				_corridorTuck = 0.0f;
				_lateralLeadM = 0.0f;
				_discreteTransitionTimer = 0.0f;
				_prevWeaponDrawn = a_in.weaponDrawn;
				_prevAiming = a_in.isAiming;
				_prevLeftShoulder = a_cfg.leftShoulder;
				_prevEvalPreset = evalPreset;
				_initialized = true;
			}

			if (dt <= 1e-5f) {
				CameraFramingOutput held = _lastOut;
				held.followDampingScale = followScale;
				return held;
			}

			// Track discrete stance/preset/shoulder switches so `transitioning` suppresses wall ease-out
			// ONLY during intentional preset/combat/ADS/shoulder/crouch transitions (never continuous sprint/pitch!).
			if (evalPreset != _prevEvalPreset || a_in.weaponDrawn != _prevWeaponDrawn ||
			    a_in.isAiming != _prevAiming || a_cfg.leftShoulder != _prevLeftShoulder) {
				_discreteTransitionTimer = a_in.isAiming ? 0.25f : 0.48f;
				_prevEvalPreset = evalPreset;
				_prevWeaponDrawn = a_in.weaponDrawn;
				_prevAiming = a_in.isAiming;
				_prevLeftShoulder = a_cfg.leftShoulder;
			} else if (_discreteTransitionTimer > 0.0f) {
				_discreteTransitionTimer = std::max(0.0f, _discreteTransitionTimer - dt);
			}

			// Step QuinticSmoothstep enable/disable blend (Off <-> Active).
			const float enableRate = dt / std::max(0.05f, a_cfg.enableBlendSec);
			const float prevEnableAlpha = _enableAlpha;
			if (wantFraming) {
				_enableAlpha = std::min(1.0f, _enableAlpha + enableRate);
			} else {
				_enableAlpha = std::max(0.0f, _enableAlpha - enableRate);
			}
			const float w = Math::QuinticSmoothstep(_enableAlpha);

			if (w <= 1e-4f && !wantFraming) {
				_armDist = tgt.armDistM;
				_rightM = tgt.rightOffsetM;
				_heightM = tgt.heightM;
				_fovDeg = std::clamp(a_cfg.worldFovDeg, 55.0f, 115.0f);
				_armVel = _rightVel = _heightVel = _fovVel = 0.0f;
				_debouncedCrouch = false;
				_crouchAlpha = 0.0f;
				_crouchDebounceTimer = 0.0f;
				_idleAlpha = 0.0f;
				_sprintAlpha = 0.0f;
				_airAlpha = 0.0f;
				_corridorTuck = 0.0f;
				_lateralLeadM = 0.0f;
				_discreteTransitionTimer = 0.0f;
				CameraFramingOutput off{};
				off.followDampingScale = followScale;
				_lastOut = off;
				return off;
			}

			// Debounced UE 5.8 SmootherStep crouch offset (pre-collision!).
			const bool wantCrouch = wantFraming && a_cfg.enableCrouchOffset && a_in.isCrouching;
			if (wantCrouch != _debouncedCrouch) {
				_crouchDebounceTimer += dt;
				if (_crouchDebounceTimer >= std::max(0.0f, a_cfg.crouchDebounceSec)) {
					_debouncedCrouch = wantCrouch;
					_crouchDebounceTimer = 0.0f;
				}
			} else {
				_crouchDebounceTimer = 0.0f;
			}
			const float crouchRate = dt / std::max(0.04f, a_cfg.crouchBlendSec);
			if (_debouncedCrouch) {
				_crouchAlpha = std::min(1.0f, _crouchAlpha + crouchRate);
			} else {
				_crouchAlpha = std::max(0.0f, _crouchAlpha - crouchRate);
			}
			const float crouchW = Math::QuinticSmoothstep(_crouchAlpha);

			// AAA Dynamic Framing Choreography (speed/sprint/airborne breathing, pitch curve, corridor shoulder tuck).
			float dynArmDeltaM = 0.0f;
			float dynHeightDeltaM = 0.0f;
			float dynRightDeltaM = 0.0f;
			float dynRightScale = 1.0f;
			float dynFovDeltaDeg = 0.0f;

			if (a_cfg.enableDynamicFraming) {
				const float speed = std::isfinite(a_in.horizontalSpeedMps) ? std::max(0.0f, a_in.horizontalSpeedMps) : 0.0f;

				// 1a. Calm Idle / Walk Intimacy (holstered, grounded, standing):
				//     Slow gentle settle into idle (0.35 s), snappy release on jog launch (0.12 s).
				const float idleTarget = (!a_in.weaponDrawn && !a_in.isAiming && !a_in.isAirborne && !_debouncedCrouch)
					? (1.0f - SmoothstepRange(1.60f, 3.30f, speed))
					: 0.0f;
				if (prevEnableAlpha <= 1e-4f && wantFraming) {
					_idleAlpha = idleTarget;
				} else {
					const float idleHl = (idleTarget > _idleAlpha) ? 0.35f : 0.12f;
					_idleAlpha += (idleTarget - _idleAlpha) * Math::ExpAlpha(dt, idleHl);
					if (_idleAlpha < 1e-4f && idleTarget <= 0.0f) _idleAlpha = 0.0f;
				}

				// 1b. Sprint Momentum (continuous speed + sprint flag, zero in ADS/crouch):
				//     Snappy launch kick (0.14 s), lush unhurried settle when dropping back to jog/stop (0.30 s).
				float sprintTarget = 0.0f;
				if (!a_in.isAiming && !_debouncedCrouch) {
					const float speedRamp = SmoothstepRange(4.55f, 6.15f, speed);
					const float flagRamp = a_in.isSprinting ? (SmoothstepRange(3.40f, 5.20f, speed) * 0.85f) : 0.0f;
					sprintTarget = std::max(speedRamp, flagRamp);
				}
				const float sprintHl = (sprintTarget > _sprintAlpha) ? 0.14f : 0.30f;
				_sprintAlpha += (sprintTarget - _sprintAlpha) * Math::ExpAlpha(dt, sprintHl);
				if (_sprintAlpha < 1e-4f && sprintTarget <= 0.0f) _sprintAlpha = 0.0f;

				// 1c. Airborne / Jump / Boostpack Open-Up (zero in ADS):
				const float airTarget = (a_in.isAirborne && !a_in.isAiming) ? 1.0f : 0.0f;
				const float airHl = (airTarget > _airAlpha) ? 0.14f : 0.26f;
				_airAlpha += (airTarget - _airAlpha) * Math::ExpAlpha(dt, airHl);
				if (_airAlpha < 1e-4f && airTarget <= 0.0f) _airAlpha = 0.0f;

				const float sprintCombatScale = a_in.weaponDrawn ? 0.58f : 1.0f;
				dynArmDeltaM -= std::max(0.0f, a_cfg.idlePullInM) * _idleAlpha;
				dynArmDeltaM += std::max(0.0f, a_cfg.sprintArmPullBackM) * _sprintAlpha * sprintCombatScale;
				dynArmDeltaM += std::max(0.0f, a_cfg.airborneArmPullBackM) * _airAlpha;
				dynHeightDeltaM += std::max(0.0f, a_cfg.sprintHeightLiftM) * _sprintAlpha * sprintCombatScale;
				dynHeightDeltaM += std::max(0.0f, a_cfg.airborneHeightLiftM) * _airAlpha;

				// Dynamic FOV choreography: tactical weapon-drawn tighten + soft-capped sprint/airborne boost.
				const float rawBoostFov =
					std::max(0.0f, a_cfg.sprintFovKickDeg) * _sprintAlpha * sprintCombatScale +
					std::max(0.0f, a_cfg.airborneFovKickDeg) * _airAlpha;
				const float maxBoostFov = std::max(0.0f, a_cfg.maxDynamicFovBoostDeg);
				const float clampedBoostFov = (maxBoostFov > 1e-3f)
					? Math::SoftClampKnee(rawBoostFov, maxBoostFov * 0.72f, maxBoostFov)
					: 0.0f;
				const float combatFocusFov = (a_in.weaponDrawn && !a_in.isAiming)
					? (a_cfg.weaponDrawnFovDeltaDeg * (1.0f - 0.55f * _sprintAlpha))
					: 0.0f;
				dynFovDeltaDeg = combatFocusFov + clampedBoostFov;

				// 2. Pitch-Aware Look-Up / Look-Down Framing Curve:
				//    Creation Engine pitch: enginePitchRad < 0 looking UP toward sky; > 0 looking DOWN toward floor.
				const float pitchScale = std::clamp(a_cfg.pitchFramingScale, 0.0f, 1.5f) *
					(a_in.isAiming ? 0.0f : (a_in.weaponDrawn ? 0.45f : 1.0f));
				if (pitchScale > 1e-4f && std::isfinite(a_in.enginePitchRad)) {
					if (a_in.enginePitchRad < -0.10f) {
						const float upT = Math::QuinticSmoothstep(
							std::clamp((-a_in.enginePitchRad - 0.10f) / 0.95f, 0.0f, 1.0f));
						dynArmDeltaM -= std::max(0.0f, a_cfg.pitchUpArmShortenM) * upT * pitchScale;
						dynHeightDeltaM += std::max(0.0f, a_cfg.pitchUpHeightLiftM) * upT * pitchScale;
						dynRightDeltaM += std::max(0.0f, a_cfg.pitchUpRightBiasM) * upT * pitchScale * shoulderSign;
					} else if (a_in.enginePitchRad > 0.10f) {
						const float downT = Math::QuinticSmoothstep(
							std::clamp((a_in.enginePitchRad - 0.10f) / 0.95f, 0.0f, 1.0f));
						dynArmDeltaM += std::max(0.0f, a_cfg.pitchDownArmExtendM) * downT * pitchScale;
						dynHeightDeltaM += std::max(0.0f, a_cfg.pitchDownHeightLiftM) * downT * pitchScale;
					}
				}

				// 3. Tight-Space / Corridor Shoulder Tuck (asymmetric hysteresis prevents doorway pumping!):
				//    Engages ONLY when Starfield's live wall collision genuinely compresses the arm below
				//    both our desired arm distance AND corridorStartDistM, so open-air Close preset stays 0% tucked.
				const float tuckScale = std::clamp(a_cfg.corridorTuckScale, 0.0f, 1.5f);
				float tuckTarget = 0.0f;
				if (tuckScale > 1e-4f && std::isfinite(a_in.prevWallArmDistM) && a_in.prevWallArmDistM > 0.25f) {
					const float wallDeficit = std::max(0.0f, (_armDist - 0.12f) - a_in.prevWallArmDistM);
					const float deficitT = SmoothstepRange(0.08f, 0.70f, wallDeficit);
					const float tightT = SmoothstepRange(
						std::max(a_cfg.corridorFullTuckDistM + 0.15f, a_cfg.corridorStartDistM),
						std::max(0.55f, a_cfg.corridorFullTuckDistM),
						a_in.prevWallArmDistM);
					tuckTarget = std::clamp(deficitT * tightT * tuckScale, 0.0f, 1.0f);
				}
				const float tuckHl = (tuckTarget > _corridorTuck) ? 0.09f : 0.32f;
				_corridorTuck += (tuckTarget - _corridorTuck) * Math::ExpAlpha(dt, tuckHl);
				if (_corridorTuck < 1e-4f && tuckTarget <= 0.0f) _corridorTuck = 0.0f;

				const float maxTuckFrac = a_in.isAiming
					? std::clamp(a_cfg.corridorAimMaxTuckFrac, 0.0f, 0.45f)
					: std::clamp(a_cfg.corridorMaxTuckFrac, 0.0f, 0.80f);
				dynRightScale = 1.0f - maxTuckFrac * _corridorTuck;

				// 4. Dynamic Lateral Framing Lead (holstered Freecam only; 0 in combat/ADS):
				//    Smoothly shifts camera framing toward horizontal travel direction so you always see
				//    into left/right turns instead of crowding the screen edge.
				const float leadScale = std::clamp(a_cfg.lateralLeadScale, 0.0f, 1.5f);
				float leadTargetM = 0.0f;
				if (!a_in.weaponDrawn && !a_in.isAiming && leadScale > 1e-4f && std::isfinite(a_in.cameraLateralSpeedMps)) {
					const float absLat = std::abs(a_in.cameraLateralSpeedMps);
					const float latT = SmoothstepRange(0.75f, 4.50f, absLat);
					const float latSign = (a_in.cameraLateralSpeedMps >= 0.0f) ? 1.0f : -1.0f;
					leadTargetM = latSign * latT * std::clamp(a_cfg.lateralLeadMaxM * leadScale, 0.0f, 0.38f);
				}
				const bool growingLead = (std::abs(leadTargetM) > std::abs(_lateralLeadM)) &&
				                         (leadTargetM * _lateralLeadM >= 0.0f);
				const float leadHl = growingLead ? 0.22f : 0.34f;
				_lateralLeadM += (leadTargetM - _lateralLeadM) * Math::ExpAlpha(dt, leadHl);
				if (std::abs(_lateralLeadM) < 1e-4f && std::abs(leadTargetM) <= 1e-4f) {
					_lateralLeadM = 0.0f;
				}
				dynRightDeltaM += _lateralLeadM;
			} else {
				_idleAlpha = 0.0f;
				_sprintAlpha = 0.0f;
				_airAlpha = 0.0f;
				_corridorTuck = 0.0f;
				_lateralLeadM = 0.0f;
			}

			// Apply UE 5.8 CameraRig_CrouchOffset (+40 cm closer, -30 cm Z) + AAA dynamic deltas before damping.
			const float desiredArm = std::max(
				a_cfg.minArmDistM, tgt.armDistM + dynArmDeltaM - a_cfg.crouchPullInM * crouchW);
			const float desiredHeight = std::max(
				a_cfg.minHeightM, tgt.heightM + dynHeightDeltaM - a_cfg.crouchDropM * crouchW);
			const float desiredRight = (tgt.rightOffsetM + dynRightDeltaM) * dynRightScale;
			const float desiredFov = std::clamp(a_cfg.worldFovDeg + dynFovDeltaDeg, 55.0f, 115.0f);

			// On the very first frame transitioning from Off (prevEnableAlpha == 0) into Active,
			// snap internal rig target to the requested preset so QuinticSmoothstep(enableAlpha)
			// performs one single clean S-curve glide from vanilla -> preset (no double-ease!).
			if (prevEnableAlpha <= 1e-4f && wantFraming) {
				_armDist = desiredArm;
				_rightM = desiredRight;
				_heightM = desiredHeight;
				_fovDeg = desiredFov;
				_armVel = _rightVel = _heightVel = _fovVel = 0.0f;
			} else {
				const float w0 = a_in.isAiming ? std::max(2.0f, a_cfg.aimDamperW0) : std::max(2.0f, a_cfg.styleDamperW0);
				StepCriticalDamper(_armDist, _armVel, desiredArm, w0, dt);
				StepCriticalDamper(_rightM, _rightVel, desiredRight, w0, dt);
				StepCriticalDamper(_heightM, _heightVel, desiredHeight, w0, dt);
				StepCriticalDamper(_fovDeg, _fovVel, desiredFov, std::max(4.0f, a_cfg.fovDamperW0), dt);
			}

			CameraFramingOutput out{};
			out.framingWeight = w;
			out.followDampingScale = followScale;
			out.transitioning =
				(std::abs(_enableAlpha - prevEnableAlpha) > 1e-4f) ||
				(_discreteTransitionTimer > 0.0f) ||
				(crouchW > 1e-3f && crouchW < 0.999f);

			// Compute pre-collision Camera3rd (+0x1f8) & Camera3rdTarget (+0x200) local.translate overrides.
			const bool vanillaNodesSafe =
				a_in.hasValidNodes &&
				std::isfinite(a_in.vanillaCamX) && std::isfinite(a_in.vanillaCamY) && std::isfinite(a_in.vanillaCamZ) &&
				std::isfinite(a_in.vanillaTgtX) && std::isfinite(a_in.vanillaTgtY) && std::isfinite(a_in.vanillaTgtZ) &&
				a_in.vanillaCamY < -0.10f &&
				a_in.vanillaTgtZ > 0.30f;

			if (vanillaNodesSafe) {
				// Infer Starfield's live eye/pivot height H added by ThirdPersonState::UpdatePositionAndCollision
				// (0x141e96827): at level pitch, worldTarget.z == uncollidedPos.z => H == vTgtZ - vCamZ.
				const float inferredPivotH = std::clamp(a_in.vanillaTgtZ - a_in.vanillaCamZ, 0.70f, 2.15f);
				const float engineZoomSubY = ComputeEngineFarZoomSubtraction(
					a_in.isFarCamera, a_in.currentZoom, a_in.farDistSettingM, a_in.pitchZoomScalar, a_in.enginePitchRad);

				// Exact GASP targets in Starfield's Camera3rd / Camera3rdTarget space:
				//   - camX = 0, tgtX = +_rightM -> lookDir dx = tgtX - (camX + tgtX) = 0 (zero crosshair yaw skew!)
				//   - camY = -_armDist + engineZoomSubY -> after Starfield subtracts engineZoomSubY, exact -_armDist!
				//   - tgtZ = _heightM, camZ = clamp(_heightM - inferredPivotH, -0.65, +0.55) -> exact level horizon!
				const float gaspCamX = 0.0f;
				const float gaspCamY = -_armDist + engineZoomSubY;
				const float gaspCamZ = std::clamp(_heightM - inferredPivotH, -0.65f, 0.55f);
				const float gaspTgtX = _rightM;
				const float gaspTgtY = 0.0f;
				const float gaspTgtZ = inferredPivotH + gaspCamZ;

				out.camX = a_in.vanillaCamX + (gaspCamX - a_in.vanillaCamX) * w;
				out.camY = a_in.vanillaCamY + (gaspCamY - a_in.vanillaCamY) * w;
				out.camZ = a_in.vanillaCamZ + (gaspCamZ - a_in.vanillaCamZ) * w;
				out.tgtX = a_in.vanillaTgtX + (gaspTgtX - a_in.vanillaTgtX) * w;
				out.tgtY = a_in.vanillaTgtY + (gaspTgtY - a_in.vanillaTgtY) * w;
				out.tgtZ = a_in.vanillaTgtZ + (gaspTgtZ - a_in.vanillaTgtZ) * w;
				out.applyNodeOverride =
					std::isfinite(out.camX) && std::isfinite(out.camY) && std::isfinite(out.camZ) &&
					std::isfinite(out.tgtX) && std::isfinite(out.tgtY) && std::isfinite(out.tgtZ);
			}

			// Smoothly blend 3P World FOV from user's vanilla baseline -> damped dynamic GASP FOV,
			// and configure Aim FOV 70 deg / 0.20 s.
			if (a_cfg.overrideFov && std::isfinite(a_in.vanillaWorldFovDeg) &&
			    a_in.vanillaWorldFovDeg >= 40.0f && a_in.vanillaWorldFovDeg <= 130.0f) {
				const float targetFov = std::clamp(_fovDeg, 55.0f, 115.0f);
				const float targetAimFov = std::clamp(a_cfg.aimFovDeg, 35.0f, std::max(55.0f, a_cfg.worldFovDeg));
				out.applyFovOverride = true;
				out.worldFovDeg = a_in.vanillaWorldFovDeg + (targetFov - a_in.vanillaWorldFovDeg) * w;
				out.aimFovDeg = targetAimFov;
				out.aimFovBlendSec = std::clamp(a_cfg.aimFovBlendSec, 0.05f, 0.60f);
			}

			_lastOut = out;
			return out;
		}

		[[nodiscard]] float EnableWeight() const noexcept
		{
			return Math::QuinticSmoothstep(_enableAlpha);
		}

		[[nodiscard]] float CurrentArmDistM() const noexcept
		{
			return _armDist;
		}

		[[nodiscard]] float ExpectedCamDist3D() const noexcept
		{
			return (_enableAlpha > 0.01f) ? std::hypot(_armDist, _rightM) : 0.0f;
		}

		[[nodiscard]] float CorridorTuckFactor() const noexcept
		{
			return _corridorTuck;
		}

		[[nodiscard]] float SprintBreathFactor() const noexcept
		{
			return _sprintAlpha;
		}

		[[nodiscard]] float LateralLeadM() const noexcept
		{
			return _lateralLeadM;
		}

	private:
		[[nodiscard]] static float SmoothstepRange(float a_edge0, float a_edge1, float a_x) noexcept
		{
			const float denom = a_edge1 - a_edge0;
			if (std::abs(denom) < 1e-5f) {
				return (a_x >= a_edge1) ? 1.0f : 0.0f;
			}
			const float t = std::clamp((a_x - a_edge0) / denom, 0.0f, 1.0f);
			return t * t * (3.0f - 2.0f * t);
		}

		static void StepCriticalDamper(float& a_val, float& a_vel, float a_target, float a_w0, float a_dt) noexcept
		{
			const float err = a_val - a_target;
			const float j1 = a_vel + err * a_w0;
			const float e = std::exp(-a_w0 * a_dt);
			a_val = a_target + e * (err + j1 * a_dt);
			a_vel = e * (a_vel - j1 * a_w0 * a_dt);
			if (std::abs(a_val - a_target) < 1e-4f && std::abs(a_vel) < 1e-3f) {
				a_val = a_target;
				a_vel = 0.0f;
			}
		}

		bool                _initialized = false;
		float               _enableAlpha = 0.0f;
		float               _armDist = 2.20f;
		float               _armVel = 0.0f;
		float               _rightM = 0.40f;
		float               _rightVel = 0.0f;
		float               _heightM = 1.30f;
		float               _heightVel = 0.0f;
		float               _fovDeg = 80.0f;
		float               _fovVel = 0.0f;
		float               _crouchAlpha = 0.0f;
		float               _crouchDebounceTimer = 0.0f;
		bool                _debouncedCrouch = false;
		float               _idleAlpha = 0.0f;
		float               _sprintAlpha = 0.0f;
		float               _airAlpha = 0.0f;
		float               _corridorTuck = 0.0f;
		float               _lateralLeadM = 0.0f;
		float               _discreteTransitionTimer = 0.0f;
		bool                _prevWeaponDrawn = false;
		bool                _prevAiming = false;
		bool                _prevLeftShoulder = false;
		CameraFramingPreset _prevEvalPreset = CameraFramingPreset::kMedium;
		CameraFramingPreset _lastActivePreset = CameraFramingPreset::kMedium;
		CameraFramingOutput _lastOut{};
	};
}
