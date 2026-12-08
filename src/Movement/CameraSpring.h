#pragma once

// Engine-free UE 5.8 GASP-style third-person camera follow & crouch offset controller
// (CameraRigPrefab_ThirdPerson DampenPositionCameraNode + CameraRig_CrouchOffset equivalent).
//
// Operates strictly on world-space camera translation (leaving mouse yaw/pitch 100% crisp
// and zero-lag!), with:
//   - Independent Forward (asymmetric pull-back vs. approach), Lateral, and Vertical exponential
//     damping with C2-continuous SoftClampKnee saturation (zero overshoot on sprint stops/180s).
//   - Pitch-invariant 3D pivot-distance wall attenuation (full feel at Starfield's ~1.85 m close
//     3P zoom and steep pitch angles; fades smoothly to 0 when walls squeeze camera in).
//   - Smooth UE 5.8 SmootherStep (quintic) crouch pull-in & vertical drop with stance-blip debounce,
//     actor-fade headroom guard, and floor-clearance guard.
//   - Smooth enable/disable fade (weapon draw, 1P, dialogue/seats, F6 OFF) and instant teleport reset.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Movement
{
	struct CameraVec3
	{
		float x = 0.0f;
		float y = 0.0f;
		float z = 0.0f;
	};

	class CameraSpringController
	{
	public:
		struct Config
		{
			// Pivot follow damping (Responsive defaults; Smooth preset aligns with UE 5.8 GASP
			// Medium/Far_Freecam DampenPositionCameraNode DampingFactor = 20 -> ~0.10 s tau).
			float forwardHalfLifeSec = 0.036f;   // Smooth = 0.068 s (~0.098 s tau)
			float lateralHalfLifeSec = 0.034f;   // Smooth = 0.066 s (~0.095 s tau)
			float verticalHalfLifeSec = 0.044f;  // Smooth = 0.072 s (~0.104 s tau)
			float maxForwardLagM = 0.30f;        // backward pull-back ceiling when moving away from camera (Smooth = 0.48 m)
			float maxApproachLagM = 0.20f;       // approach ceiling when moving toward camera (Smooth = 0.28 m)
			float maxLateralLagM = 0.22f;        // camera left/right parallax ceiling (Smooth = 0.36 m)
			float maxVerticalLagM = 0.18f;       // jump/land/stair vertical absorption ceiling (Smooth = 0.34 m)
			float softClampKneeRatio = 0.55f;    // exact 1:1 linear spring up to 55% of ceiling, C2 tanh above

			// Smooth UE 5.8 GASP CameraRig_CrouchOffset equivalent (SmootherStep blend on crouch).
			bool  enableCrouchOffset = true;
			float crouchForwardM = 0.16f;        // gentle forward pull-in on crouch (Smooth = 0.24 m)
			float crouchVerticalM = -0.10f;      // smooth vertical drop on crouch (Smooth = -0.16 m)
			float crouchBlendSec = 0.20f;        // SmootherStep blend duration (Smooth = 0.26 s)
			float crouchDebounceSec = 0.06f;     // ignores brief stance blips

			// Pitch-invariant 3D pivot wall-proximity & floor/fade safety guards.
			float pivotHeightStandM = 1.45f;     // chest/shoulder orbit pivot height above feet when standing
			float pivotHeightCrouchM = 1.05f;    // chest/shoulder orbit pivot height above feet when crouched
			float wallFadeNearM = 1.05f;         // 3D pivot distance where follow lag fades to 0 (wall squeeze)
			float wallFadeFarM = 1.65f;          // 3D pivot distance where follow lag reaches 100% (open 3P framing)
			float minSafeCamDistM = 1.15f;       // minimum 3D pivot clearance for approach/crouch pull-in (avoids actor fade)
			float minFloorClearanceM = 0.38f;    // minimum camera height above feet for downward Z offsets
			float teleportDistM = 2.5f;          // instant reset on fast-travel / cell change
			float disableFadeHalfLifeSec = 0.06f;
		};

		void Reset() noexcept
		{
			_initialized = false;
			_offX = _offY = _offZ = 0.0f;
			_prevPivot = {};
			_lastOut = {};
			_blendAlpha = 0.0f;
			_debouncedCrouch = false;
			_crouchDebounceTimer = 0.0f;
			_crouchAlpha = 0.0f;
		}

		// Steps zero-overshoot exponential camera pivot lag on `a_playerPos` in camera-local (right,
		// forward, up) axes plus SmootherStep crouch framing offset, returning the world-space offset
		// to add onto `a_rawCamPos`.
		// Because SoftClampKnee applies strictly to the output (never mutating internal damper state)
		// and there is no 2nd-order velocity term, high-speed 6.35 m/s sprint stops & 180-deg reversals
		// settle C1 monotonically with ZERO sawtooth clipping and ZERO spring-lunge overshoot.
		[[nodiscard]] CameraVec3 ComputeLagOffset(
			const CameraVec3& a_playerPos,
			const CameraVec3& a_rawCamPos,
			float             a_camWorldYawRad,
			bool              a_active,
			float             a_dt,
			const Config&     a_cfg = {},
			bool              a_crouching = false,
			float             a_camWorldPitchRad = 0.0f) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (!_initialized) {
				_prevPivot = a_playerPos;
				_offX = _offY = _offZ = 0.0f;
				_lastOut = {};
				_blendAlpha = a_active ? 1.0f : 0.0f;
				_debouncedCrouch = a_active && a_cfg.enableCrouchOffset && a_crouching;
				_crouchDebounceTimer = 0.0f;
				_crouchAlpha = 0.0f;
				_initialized = true;
				return {};
			}
			// Duplicate sub-millisecond update ticks hold the last valid offset without resetting the spring.
			if (dt <= 1e-5f) {
				return _lastOut;
			}

			const float dPivotX = a_playerPos.x - _prevPivot.x;
			const float dPivotY = a_playerPos.y - _prevPivot.y;
			const float dPivotZ = a_playerPos.z - _prevPivot.z;
			const float jumpDist = std::sqrt(dPivotX * dPivotX + dPivotY * dPivotY + dPivotZ * dPivotZ);
			_prevPivot = a_playerPos;

			if (!std::isfinite(jumpDist) || jumpDist > a_cfg.teleportDistM) {
				_offX = _offY = _offZ = 0.0f;
				_lastOut = {};
				_debouncedCrouch = a_active && a_cfg.enableCrouchOffset && a_crouching;
				_crouchDebounceTimer = 0.0f;
				_crouchAlpha = _debouncedCrouch ? 1.0f : 0.0f;
				return {};
			}

			// Smoothly fade lag & crouch offset out when disabled (drawing weapon, 1P, seats, F6 OFF) -> zero pop!
			const float targetAlpha = a_active ? 1.0f : 0.0f;
			_blendAlpha += (targetAlpha - _blendAlpha) * Math::ExpAlpha(dt, a_cfg.disableFadeHalfLifeSec, 0.02f);

			if (_blendAlpha < 1e-3f && !a_active) {
				_offX = _offY = _offZ = 0.0f;
				_lastOut = {};
				_blendAlpha = 0.0f;
				_debouncedCrouch = false;
				_crouchDebounceTimer = 0.0f;
				_crouchAlpha = 0.0f;
				return {};
			}

			// Debounced UE 5.8 SmootherStep (quintic) crouch offset progression.
			const bool wantCrouch = a_active && a_cfg.enableCrouchOffset && a_crouching;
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
			const float crouchWeight = Math::QuinticSmoothstep(_crouchAlpha);

			// Pitch-invariant 3D wall-proximity safety attenuation measured from the player's chest/shoulder pivot:
			// stays 1.0 at Starfield's default ~1.85 m close 3P framing (even when pitched steeply down to watch feet),
			// and attenuates smoothly to 0 when indoor walls squeeze the camera tight against the character.
			const float pivotZ = a_playerPos.z + a_cfg.pivotHeightStandM +
				(a_cfg.pivotHeightCrouchM - a_cfg.pivotHeightStandM) * crouchWeight;
			const float pdx = a_rawCamPos.x - a_playerPos.x;
			const float pdy = a_rawCamPos.y - a_playerPos.y;
			const float pdz = a_rawCamPos.z - pivotZ;
			const float camDist3D = std::sqrt(pdx * pdx + pdy * pdy + pdz * pdz);
			const float wallScale = std::clamp(
				(camDist3D - a_cfg.wallFadeNearM) / std::max(0.1f, a_cfg.wallFadeFarM - a_cfg.wallFadeNearM),
				0.0f, 1.0f);
			const float effScale = _blendAlpha * wallScale;

			// Maintain lag offset = dampedPivot - rawPivot in world space:
			// When player moves by dPivot, the damped pivot trails by -dPivot and decays exponentially to 0.
			_offX -= dPivotX;
			_offY -= dPivotY;
			_offZ -= dPivotZ;

			// Rotate offset into camera-local axes (Right = (cosY, -sinY), Forward = (sinY, cosY)).
			const float c = std::cos(a_camWorldYawRad);
			const float s = std::sin(a_camWorldYawRad);

			float locLat = 0.0f, locFwd = 0.0f;
			Math::WorldDeltaToActorLocal(_offX, _offY, c, s, locLat, locFwd);

			// Exact zero-overshoot exponential decay on each independent GASP camera axis.
			locLat *= Math::ExpDecay(dt, a_cfg.lateralHalfLifeSec);
			locFwd *= Math::ExpDecay(dt, a_cfg.forwardHalfLifeSec);
			_offZ *= Math::ExpDecay(dt, a_cfg.verticalHalfLifeSec);

			// Guard only against pathological wind-up far beyond steady-state sprint/fall lag.
			const float maxFwdWindup = std::max(a_cfg.maxForwardLagM, a_cfg.maxApproachLagM) * 3.0f;
			locLat = std::clamp(locLat, -a_cfg.maxLateralLagM * 3.0f, a_cfg.maxLateralLagM * 3.0f);
			locFwd = std::clamp(locFwd, -maxFwdWindup, maxFwdWindup);
			_offZ = std::clamp(_offZ, -a_cfg.maxVerticalLagM * 3.0f, a_cfg.maxVerticalLagM * 3.0f);

			// Store un-clamped internal state in world space so steady-state sprint never hits sawtooth clipping.
			_offX = locLat * c + locFwd * s;
			_offY = -locLat * s + locFwd * c;

			// Apply C2-continuous SoftClampKnee strictly on the returned output offset so normal speeds
			// track UE 5.8 GASP 1:1 while extremes saturate smoothly without clipping walls or fading the actor.
			const float knee = std::clamp(a_cfg.softClampKneeRatio, 0.0f, 0.90f);
			const float approachHeadroom = std::max(0.0f, camDist3D - a_cfg.minSafeCamDistM);
			const float effApproachMax = std::min(a_cfg.maxApproachLagM, approachHeadroom);
			const float fwdLimit = (locFwd < 0.0f) ? a_cfg.maxForwardLagM : effApproachMax;

			const float outLat = Math::SoftClampKnee(locLat, a_cfg.maxLateralLagM * knee, a_cfg.maxLateralLagM) * effScale;
			const float outFwdLag = Math::SoftClampKnee(locFwd, fwdLimit * knee, fwdLimit) * effScale;
			const float outZLag = Math::SoftClampKnee(_offZ, a_cfg.maxVerticalLagM * knee, a_cfg.maxVerticalLagM) * effScale;

			// Smooth GASP crouch offset (closer along horizontal camera forward, gently lower in Z).
			float outCrouchFwd = 0.0f;
			float outCrouchZ = 0.0f;
			if (crouchWeight > 1e-4f) {
				const float pitchCos = std::clamp(std::cos(a_camWorldPitchRad), 0.0f, 1.0f);
				const float remPullRoom = std::max(0.0f, approachHeadroom - std::max(0.0f, outFwdLag));
				outCrouchFwd = std::min(std::max(0.0f, a_cfg.crouchForwardM) * pitchCos * crouchWeight * _blendAlpha, remPullRoom);
				const float crouchZWallScale = std::clamp((camDist3D - 0.75f) / 0.45f, 0.0f, 1.0f);
				outCrouchZ = a_cfg.crouchVerticalM * crouchWeight * _blendAlpha * crouchZWallScale;
			}

			const float totalFwd = outFwdLag + outCrouchFwd;
			float totalZ = outZLag + outCrouchZ;

			// Floor-clearance guard: downward camera lag/crouch never pushes below feet + minFloorClearanceM.
			if (totalZ < 0.0f) {
				const float maxDown = std::max(0.0f, (a_rawCamPos.z - a_playerPos.z) - a_cfg.minFloorClearanceM);
				if (-totalZ > maxDown) {
					totalZ = -maxDown;
				}
			}

			const CameraVec3 result{
				outLat * c + totalFwd * s,
				-outLat * s + totalFwd * c,
				totalZ,
			};
			_lastOut = result;
			return result;
		}

		[[nodiscard]] float OffsetMagnitudeM() const noexcept
		{
			return std::sqrt(_offX * _offX + _offY * _offY + _offZ * _offZ);
		}

		[[nodiscard]] float CrouchWeight() const noexcept
		{
			return Math::QuinticSmoothstep(_crouchAlpha);
		}

	private:
		bool       _initialized = false;
		float      _offX = 0.0f, _offY = 0.0f, _offZ = 0.0f;
		CameraVec3 _prevPivot{};
		CameraVec3 _lastOut{};
		float      _blendAlpha = 0.0f;
		bool       _debouncedCrouch = false;
		float      _crouchDebounceTimer = 0.0f;
		float      _crouchAlpha = 0.0f;
	};
}
