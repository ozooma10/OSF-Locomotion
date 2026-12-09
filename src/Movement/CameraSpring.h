#pragma once

// Engine-free UE 5.8 GASP-style third-person camera follow, wall ease-out & crouch offset controller
// (CameraRigPrefab_ThirdPerson DampenPositionCameraNode + CameraRig_CollisionOffset + CameraRig_CrouchOffset).
//
// Operates strictly on world-space camera translation (leaving mouse yaw/pitch 100% crisp
// and zero-lag!), with:
//   - Independent Forward (asymmetric pull-back vs. approach), Lateral, and Vertical exponential
//     damping with C2-continuous SoftClampKnee saturation (zero overshoot on sprint stops/180s).
//   - UE 5.8 GASP CameraRig_CollisionOffset asymmetric wall-collision ease-out: instant inward
//     compliance (zero wall clipping) + critically-damped outward glide (Pull DampingFactor = 10)
//     along Starfield's collision-verified arm segment, automatically skipped during mouse-wheel zoom.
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

			// Smooth UE 5.8 GASP CameraRig_CollisionOffset outward wall-release damper
			// (instant inward compliance -> 0 wall clipping; CriticalDamper Pull = 10 outward glide).
			bool  enableWallEaseOut = true;
			float wallPullDampingFactor = 14.0f; // Responsive = 14.0 (~0.27 s), Smooth = 10.0 (UE 5.8 GASP exact ~0.39 s)
			float wallPushEngageStepM = 0.04f;   // inward single-frame squeeze >= 4 cm engages wall ease-out
			float wallPushEngageRateMps = 2.5f;  // inward wall compression >= 2.5 m/s engages wall ease-out
			float wallReleaseSnapStepM = 0.05f;  // outward single-frame snap >= 5 cm engages ease-out even from standstill
			float wallReleaseSnapRateMps = 3.2f; // outward wall release >= 3.2 m/s engages ease-out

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
			_wasActive = false;
			_offX = _offY = _offZ = 0.0f;
			_prevPivot = {};
			_lastOut = {};
			_blendAlpha = 0.0f;
			_followScaleSmooth = 1.0f;
			_debouncedCrouch = false;
			_crouchDebounceTimer = 0.0f;
			_crouchAlpha = 0.0f;
			_armDist = 0.0f;
			_armVel = 0.0f;
			_prevRawArmDist = 0.0f;
			_wallEaseActive = false;
		}

		// Steps zero-overshoot exponential camera pivot lag on `a_playerPos` in camera-local (right,
		// forward, up) axes, UE 5.8 GASP Pull=10 wall-collision ease-out along Starfield's verified
		// arm vector, and SmootherStep crouch framing offset, returning the world-space offset to add
		// onto `a_rawCamPos`.
		// `a_followScale` modulates follow lag smoothly across Freecam (1.0), Combat Strafe (0.67),
		// Close Freecam (0.35), and ADS Aim (0.0) without disarming wall ease-out.
		// `a_crouchScale` blends out post-collision crouch offset when pre-collision GASP framing owns crouch.
		// Because SoftClampKnee applies strictly to the output (never mutating internal damper state)
		// and there is no 2nd-order velocity term on follow lag, high-speed 6.35 m/s sprint stops &
		// 180-deg reversals settle C1 monotonically with ZERO sawtooth clipping and ZERO overshoot.
		[[nodiscard]] CameraVec3 ComputeLagOffset(
			const CameraVec3& a_playerPos,
			const CameraVec3& a_rawCamPos,
			float             a_camWorldYawRad,
			bool              a_active,
			float             a_dt,
			const Config&     a_cfg = {},
			bool              a_crouching = false,
			float             a_camWorldPitchRad = 0.0f,
			bool              a_userZooming = false,
			float             a_followScale = 1.0f,
			float             a_crouchScale = 1.0f) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (!_initialized) {
				const float initPivotZ = a_playerPos.z + a_cfg.pivotHeightStandM;
				const float idx = a_rawCamPos.x - a_playerPos.x;
				const float idy = a_rawCamPos.y - a_playerPos.y;
				const float idz = a_rawCamPos.z - initPivotZ;
				const float initDist = std::sqrt(idx * idx + idy * idy + idz * idz);
				_prevPivot = a_playerPos;
				_offX = _offY = _offZ = 0.0f;
				_lastOut = {};
				_blendAlpha = a_active ? 1.0f : 0.0f;
				_followScaleSmooth = std::clamp(a_followScale, 0.0f, 1.0f);
				_wasActive = a_active;
				_debouncedCrouch = a_active && a_cfg.enableCrouchOffset && a_crouching;
				_crouchDebounceTimer = 0.0f;
				_crouchAlpha = 0.0f;
				_armDist = std::isfinite(initDist) ? initDist : 0.0f;
				_prevRawArmDist = _armDist;
				_armVel = 0.0f;
				_wallEaseActive = false;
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
				const float rstPivotZ = a_playerPos.z + (a_crouching ? a_cfg.pivotHeightCrouchM : a_cfg.pivotHeightStandM);
				const float rdx = a_rawCamPos.x - a_playerPos.x;
				const float rdy = a_rawCamPos.y - a_playerPos.y;
				const float rdz = a_rawCamPos.z - rstPivotZ;
				const float rstDist = std::sqrt(rdx * rdx + rdy * rdy + rdz * rdz);
				_offX = _offY = _offZ = 0.0f;
				_lastOut = {};
				_wasActive = a_active;
				_debouncedCrouch = a_active && a_cfg.enableCrouchOffset && a_crouching;
				_crouchDebounceTimer = 0.0f;
				_crouchAlpha = _debouncedCrouch ? 1.0f : 0.0f;
				_armDist = std::isfinite(rstDist) ? rstDist : 0.0f;
				_prevRawArmDist = _armDist;
				_armVel = 0.0f;
				_wallEaseActive = false;
				return {};
			}

			// Smoothly fade lag, wall ease-out & crouch offset out when disabled (drawing weapon, 1P, seats, F6 OFF).
			const float targetAlpha = a_active ? 1.0f : 0.0f;
			_blendAlpha += (targetAlpha - _blendAlpha) * Math::ExpAlpha(dt, a_cfg.disableFadeHalfLifeSec, 0.02f);

			if (_blendAlpha < 1e-3f && !a_active) {
				const float offPivotZ = a_playerPos.z + a_cfg.pivotHeightStandM;
				const float odx = a_rawCamPos.x - a_playerPos.x;
				const float ody = a_rawCamPos.y - a_playerPos.y;
				const float odz = a_rawCamPos.z - offPivotZ;
				const float offDist = std::sqrt(odx * odx + ody * ody + odz * odz);
				_offX = _offY = _offZ = 0.0f;
				_lastOut = {};
				_blendAlpha = 0.0f;
				_wasActive = false;
				_debouncedCrouch = false;
				_crouchDebounceTimer = 0.0f;
				_crouchAlpha = 0.0f;
				_armDist = std::isfinite(offDist) ? offDist : 0.0f;
				_prevRawArmDist = _armDist;
				_armVel = 0.0f;
				_wallEaseActive = false;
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

			// Pitch-invariant 3D arm vector from player shoulder/chest pivot to Starfield's collision-verified camera.
			const float pivotZ = a_playerPos.z + a_cfg.pivotHeightStandM +
				(a_cfg.pivotHeightCrouchM - a_cfg.pivotHeightStandM) * crouchWeight;
			const float pdx = a_rawCamPos.x - a_playerPos.x;
			const float pdy = a_rawCamPos.y - a_playerPos.y;
			const float pdz = a_rawCamPos.z - pivotZ;
			const float camDist3D = std::sqrt(pdx * pdx + pdy * pdy + pdz * pdz);

			// UE 5.8 GASP CameraRig_CollisionOffset asymmetric wall-collision ease-out:
			//   - On inward wall push: snap immediately to camDist3D (0 wall clipping!).
			//   - On outward wall release: glide smoothly back out via exact FCriticalDamper (Pull = 10)
			//     along Starfield's verified [pivot -> rawCamPos] segment (guaranteed obstacle-free!).
			//   - Re-entering active mode or scrolling mouse-wheel zoom bypasses false triggers cleanly.
			const bool justActivated = a_active && !_wasActive;
			_wasActive = a_active;
			if (!a_cfg.enableWallEaseOut || !std::isfinite(camDist3D) || camDist3D <= 1e-3f || justActivated) {
				_armDist = std::isfinite(camDist3D) ? camDist3D : 0.0f;
				_prevRawArmDist = _armDist;
				_armVel = 0.0f;
				_wallEaseActive = false;
			} else {
				const float rawDelta = camDist3D - _prevRawArmDist;
				const float rawRate = rawDelta / std::max(dt, 0.004f);
				_prevRawArmDist = camDist3D;

				if (camDist3D <= _armDist) {
					// Instant inward compliance so walls never clip through the camera.
					_armDist = camDist3D;
					_armVel = 0.0f;
					if (!a_userZooming &&
					    (rawDelta < -a_cfg.wallPushEngageStepM ||
					     rawRate < -a_cfg.wallPushEngageRateMps ||
					     camDist3D < a_cfg.wallFadeFarM)) {
						_wallEaseActive = true;
					}
				} else {
					if (!_wallEaseActive && !a_userZooming &&
					    (rawDelta > a_cfg.wallReleaseSnapStepM || rawRate > a_cfg.wallReleaseSnapRateMps)) {
						_wallEaseActive = true;
					}
					if (_wallEaseActive) {
						// Exact analytical UE 5.8 FCriticalDamper: x'' + 2*W0*x' + W0^2*x = 0.
						const float w0 = std::max(1.0f, a_cfg.wallPullDampingFactor);
						float err = _armDist - camDist3D;  // negative while catching up outward
						const float j1 = _armVel + err * w0;
						const float e = std::exp(-w0 * dt);
						err = e * (err + j1 * dt);
						_armVel = e * (_armVel - j1 * w0 * dt);
						if (err >= 0.0f) {
							err = 0.0f;
							_armVel = 0.0f;
						}
						_armDist = camDist3D + err;
						if ((camDist3D - _armDist) < 0.003f && std::abs(_armVel) < 0.03f) {
							_armDist = camDist3D;
							_armVel = 0.0f;
							_wallEaseActive = false;
						}
					} else {
						_armDist = camDist3D;
						_armVel = 0.0f;
					}
				}
			}

			// Compute inward pull offset along Starfield's collision-verified arm vector while easing out.
			float wallPullX = 0.0f, wallPullY = 0.0f, wallPullZ = 0.0f;
			float effArmDist = camDist3D;
			if (_wallEaseActive && camDist3D > 1e-3f && _armDist < camDist3D) {
				const float pullDist = (camDist3D - _armDist) * _blendAlpha;
				const float invLen = 1.0f / camDist3D;
				wallPullX = -pdx * invLen * pullDist;
				wallPullY = -pdy * invLen * pullDist;
				wallPullZ = -pdz * invLen * pullDist;
				effArmDist = camDist3D - pullDist;
			}

			// Smoothly scale follow lag across Freecam (1.0), Combat Strafe (0.67), and ADS Aim (0.0)
			// so weapon draw / ADS transitions never snap existing follow lag and never disarm wall ease-out.
			const float targetFollowScale = std::clamp(a_followScale, 0.0f, 1.0f);
			_followScaleSmooth += (targetFollowScale - _followScaleSmooth) * Math::ExpAlpha(dt, 0.045f, 0.015f);
			if (_followScaleSmooth < 1e-4f && targetFollowScale <= 0.0f) {
				_followScaleSmooth = 0.0f;
			}

			// Scale follow lag & crouch clearance by the live eased arm distance so follow lag swells
			// back in smoothly in lockstep with the camera emerging from a wall instead of popping on frame 1!
			const float wallScale = std::clamp(
				(effArmDist - a_cfg.wallFadeNearM) / std::max(0.1f, a_cfg.wallFadeFarM - a_cfg.wallFadeNearM),
				0.0f, 1.0f);
			const float effScale = _blendAlpha * wallScale * _followScaleSmooth;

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
			const float approachHeadroom = std::max(0.0f, effArmDist - a_cfg.minSafeCamDistM);
			const float effApproachMax = std::min(a_cfg.maxApproachLagM, approachHeadroom);
			const float fwdLimit = (locFwd < 0.0f) ? a_cfg.maxForwardLagM : effApproachMax;

			const float outLat = Math::SoftClampKnee(locLat, a_cfg.maxLateralLagM * knee, a_cfg.maxLateralLagM) * effScale;
			const float outFwdLag = Math::SoftClampKnee(locFwd, fwdLimit * knee, fwdLimit) * effScale;
			const float outZLag = Math::SoftClampKnee(_offZ, a_cfg.maxVerticalLagM * knee, a_cfg.maxVerticalLagM) * effScale;

			// Smooth GASP crouch offset (closer along horizontal camera forward, gently lower in Z).
			// Scaled by a_crouchScale so pre-collision GASP framing can own crouch cleanly with zero double-offset.
			const float crouchScale = std::clamp(a_crouchScale, 0.0f, 1.0f);
			float outCrouchFwd = 0.0f;
			float outCrouchZ = 0.0f;
			if (crouchWeight > 1e-4f && crouchScale > 1e-4f) {
				const float pitchCos = std::clamp(std::cos(a_camWorldPitchRad), 0.0f, 1.0f);
				const float remPullRoom = std::max(0.0f, approachHeadroom - std::max(0.0f, outFwdLag));
				outCrouchFwd = std::min(std::max(0.0f, a_cfg.crouchForwardM) * pitchCos * crouchWeight * _blendAlpha * crouchScale, remPullRoom);
				const float crouchZWallScale = std::clamp((effArmDist - 0.75f) / 0.45f, 0.0f, 1.0f);
				outCrouchZ = a_cfg.crouchVerticalM * crouchWeight * _blendAlpha * crouchZWallScale * crouchScale;
			}

			const float totalFwd = outFwdLag + outCrouchFwd;
			float totalZ = wallPullZ + outZLag + outCrouchZ;

			// Floor-clearance guard: downward camera lag/crouch never pushes below feet + minFloorClearanceM.
			if (totalZ < 0.0f) {
				const float maxDown = std::max(0.0f, (a_rawCamPos.z - a_playerPos.z) - a_cfg.minFloorClearanceM);
				if (-totalZ > maxDown) {
					totalZ = -maxDown;
				}
			}

			const CameraVec3 result{
				wallPullX + outLat * c + totalFwd * s,
				wallPullY - outLat * s + totalFwd * c,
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

		[[nodiscard]] bool IsWallEasingOut() const noexcept
		{
			return _wallEaseActive;
		}

		[[nodiscard]] float EasedArmDistanceM() const noexcept
		{
			return _armDist;
		}

	private:
		bool       _initialized = false;
		bool       _wasActive = false;
		float      _offX = 0.0f, _offY = 0.0f, _offZ = 0.0f;
		CameraVec3 _prevPivot{};
		CameraVec3 _lastOut{};
		float      _blendAlpha = 0.0f;
		float      _followScaleSmooth = 1.0f;
		bool       _debouncedCrouch = false;
		float      _crouchDebounceTimer = 0.0f;
		float      _crouchAlpha = 0.0f;
		float      _armDist = 0.0f;
		float      _armVel = 0.0f;
		float      _prevRawArmDist = 0.0f;
		bool       _wallEaseActive = false;
	};
}
