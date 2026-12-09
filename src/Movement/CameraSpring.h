#pragma once

// Engine-free UE 5.8 GASP-style third-person camera follow, wall ease-out & crouch offset controller
// (CameraRigPrefab_ThirdPerson DampenPositionCameraNode + CameraRig_CollisionOffset + CameraRig_CrouchOffset).
//
// Operates strictly on world-space camera translation (leaving mouse yaw/pitch 100% crisp
// and zero-lag!), with:
//   - Exact UE 5.8 analytical 2nd-order driven FCriticalDamper (from GameplayCameras CriticalDamper.cpp)
//     on independent Forward (asymmetric pull-back vs. approach), Lateral, and Vertical camera axes:
//       * Zero initial catch-up velocity on launch -> visible elastic pull-away when accelerating!
//       * Real C1 momentum carry across 90-deg cuts, 180-deg pivots, and sprint stops -> sweeps
//         dramatically across the frame and decelerates monotonically with ZERO overshoot!
//       * Rotates damper (lag, velocity) state smoothly into live camera axes so fast mouse
//         flicks never inject phantom ForcedMovement spikes.
//       * High-knee C2 SoftClampKnee (72% pure 1:1 linear damper) protects walls & actor fade.
//   - UE 5.8 GASP CameraRig_CollisionOffset asymmetric wall-collision ease-out: instant inward
//     compliance (zero wall clipping) + critically-damped outward glide (Pull DampingFactor = 10)
//     along Starfield's collision-verified arm segment, automatically skipped during mouse-wheel zoom.
//   - Pitch-invariant 3D pivot-distance wall attenuation (100% full feel at GASP Close 1.65 m and
//     vanilla 1.62 m close 3P; fades smoothly to 0 when walls squeeze camera in).
//   - Smooth UE 5.8 SmootherStep (quintic) crouch pull-in & vertical drop with stance-blip debounce,
//     actor-fade headroom guard, and floor-clearance guard.
//   - Smooth enable/disable fade (1P, dialogue/seats, F6 OFF), Strafe/ADS follow scaling, and teleport reset.

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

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
			// Exact UE 5.8 DampenPositionCameraNode FCriticalDamper angular frequency W0 (rad/s).
			// Steady-state lag at speed v is exact 2*v / W0:
			//   - Smooth (16/15/16): Jog 4.25 m/s -> 53 cm back / 57 cm lat; Sprint 6.35 m/s -> ~76 cm back
			//     (calibrates UE 5.8 GASP W0=20 @ 5.0/7.0 m/s to Starfield's 4.25/6.35 m/s speeds!).
			//   - Responsive (26/25/24): Jog -> 33 cm; Sprint -> ~48 cm (crisp elastic feel).
			float forwardDampingFactor = 26.0f;  // Smooth = 16.0
			float lateralDampingFactor = 25.0f;  // Smooth = 15.0
			float verticalDampingFactor = 24.0f; // Smooth = 16.0

			// Legacy half-life fields retained for telemetry/logging display (synced by FeelProfile / INI).
			float forwardHalfLifeSec = 0.053f;   // Smooth = 0.087 s (~2*ln2 / 16)
			float lateralHalfLifeSec = 0.055f;   // Smooth = 0.092 s (~2*ln2 / 15)
			float verticalHalfLifeSec = 0.058f;  // Smooth = 0.087 s (~2*ln2 / 16)

			float maxForwardLagM = 0.52f;        // backward pull-back ceiling when moving away from camera (Smooth = 0.78 m)
			float maxApproachLagM = 0.28f;       // approach ceiling when moving toward camera (Smooth = 0.42 m)
			float maxLateralLagM = 0.40f;        // camera left/right sweep ceiling (Smooth = 0.62 m)
			float maxVerticalLagM = 0.30f;       // jump/land/stair vertical absorption ceiling (Smooth = 0.46 m)
			float softClampKneeRatio = 0.72f;    // exact 1:1 linear FCriticalDamper up to 72% of ceiling, C2 tanh above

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
			float wallFadeNearM = 1.02f;         // 3D pivot distance where follow lag fades to 0 (wall squeeze)
			float wallFadeFarM = 1.55f;          // 3D pivot distance where follow lag reaches 100% (full feel at Close 1.65 m!)
			float minSafeCamDistM = 1.15f;       // minimum 3D pivot clearance for approach/crouch pull-in (avoids actor fade)
			float minFloorClearanceM = 0.38f;    // minimum camera height above feet for downward Z offsets
			float teleportDistM = 2.5f;          // instant reset on fast-travel / cell change
			float disableFadeHalfLifeSec = 0.06f;

			// AAA Tactile Aerial & High-Speed Camera Feel (zero-overshoot critically damped):
			//   1. Landing impact cushion: downward dip + micro head-weight pitch nod synced to GASP knee compression (0 bounce).
			float landingDipLightM = 0.045f;     // ~4.5 cm cushioned dip on normal 1G jump landing
			float landingDipHeavyM = 0.125f;     // ~12.5 cm weighty knee-compression dip on heavy drop
			float landingLightW0 = 15.0f;        // trough @ ~67 ms, settles cleanly by ~280 ms
			float landingHeavyW0 = 11.5f;        // trough @ ~87 ms, settles cleanly by ~380 ms
			float landingSpacesuitScale = 1.18f; // extra perceived mass when wearing bulky spacesuit
			float landingPitchNodScale = 1.0f;   // [0..1.5] master multiplier for holstered landing pitch nod (0 = off)
			float landingPitchNodDegPerM = 16.0f;// ~-0.72 deg light / ~-2.00 deg heavy downward nod synced to _impactZ
			float landingPitchNodMaxDeg = 2.2f;  // hard comfort ceiling (holstered only; strictly 0 deg in combat/ADS)

			//   1b. UE 5.8 GASP CameraShake_Basic (PerlinNoiseCameraShakePattern: 0.30 s, ~15 Hz):
			//       Subtle damped rotational micro-rumble on heavy drops & Boostpack/Grav Dash ignition (0 in ADS/combat).
			float impactShakeScale = 1.0f;       // [0..1.5] master multiplier (0 = off)
			float impactShakePitchDeg = 0.65f;   // max Perlin pitch rumble amplitude on heavy slam
			float impactShakeRollDeg = 0.45f;    // max Perlin roll rumble amplitude on heavy slam
			float impactShakeFreqHz = 14.5f;     // UE 5.8 CameraShake_Basic ~15 Hz Perlin cadence
			float impactShakeDurationSec = 0.30f;// UE 5.8 CameraShake_Basic exact 0.30 s duration

			//   1c. Steadicam Curve Roll Banking (holstered curves & 180-deg pivots ONLY; 0.0 deg in combat/ADS):
			float curveRollScale = 1.0f;         // [0..1.5] master multiplier (0 = off)
			float curveRollMaxDeg = 1.45f;       // subtle tasteful ceiling (+/-1.45 deg lean into turns)
			float curveRollDamperW0 = 9.5f;      // silky ~0.35 s zero-overshoot critical damper

			//   2. High-speed carry pull-back, boost/dash thrust kick & subtle FOV surge (above sprint > 6.8 m/s):
			float carrySpeedStartMps = 6.8f;     // normal 6.35 m/s sprint stays 100% unchanged!
			float carrySpeedFullMps = 15.0f;     // full carry pull-back & FOV surge at fast Grav Dash / Boost
			float maxCarryExtraLagM = 0.36f;     // extra backward pull-back allowance at >= 15 m/s
			float maxCarryFovSurgeDeg = 6.0f;    // subtle speed-rush FOV expansion (+6 deg at >= 15 m/s)
			float thrustKickBoostM = 0.14f;      // crisp backward kick on Boostpack ignition
			float thrustKickDashM = 0.22f;       // stronger elastic pull on Grav Dash launch
			float thrustKickW0 = 12.5f;          // trough @ ~80 ms, glides smoothly back as you coast

			//   3. Blink elastic whip-glide (when NotifyTeleportCarry / kOSFLease_PreserveTeleportVel active):
			float maxBlinkGlideDistM = 18.0f;    // teleports > 18 m (fast travel) still hard-snap cleanly
			float blinkGlideW0 = 24.0f;          // glides ~90% across a 6m Blink in ~140 ms with 0 overshoot
		};

		// Exact conversion between 1st-order half-life and equivalent steady-state UE 5.8 FCriticalDamper W0:
		//   2*v / W0 == v * halfLife / ln(2)  =>  W0 = 2*ln(2) / halfLife.
		[[nodiscard]] static constexpr float HalfLifeToDampingFactor(float a_halfLifeSec) noexcept
		{
			return 1.38629436f / (a_halfLifeSec > 0.005f ? a_halfLifeSec : 0.005f);
		}

		[[nodiscard]] static constexpr float DampingFactorToHalfLife(float a_w0) noexcept
		{
			return 1.38629436f / (a_w0 > 1.0f ? a_w0 : 1.0f);
		}

		void Reset() noexcept
		{
			_initialized = false;
			_wasActive = false;
			_lagX = _lagY = _lagZ = 0.0f;
			_velX = _velY = _velZ = 0.0f;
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
			_impactZ = 0.0f;
			_impactVelZ = 0.0f;
			_impactW0 = 15.0f;
			_landingPitchNodRad = 0.0f;
			_shakeElapsed = 0.0f;
			_shakeDuration = 0.0f;
			_shakePitchAmpDeg = 0.0f;
			_shakeRollAmpDeg = 0.0f;
			_shakePitchRad = 0.0f;
			_shakeRollRad = 0.0f;
			_curveRollDeg = 0.0f;
			_curveRollVel = 0.0f;
			_curveRollRad = 0.0f;
			_prevCamYawRad = 0.0f;
			_hasPrevCamYaw = false;
			_thrustFwd = 0.0f;
			_thrustVel = 0.0f;
			_blinkX = _blinkY = _blinkZ = 0.0f;
			_blinkVelX = _blinkVelY = _blinkVelZ = 0.0f;
			_carryExtraLagM = 0.0f;
			_speedFovSurgeDeg = 0.0f;
		}

		// Triggers a zero-overshoot critically damped downward landing cushion synced to knee impact.
		// Exact impulse response: x(t) = -v0 * t * exp(-w0 * t) reaches peak dip at t = 1/w0 with 0 bounce!
		void TriggerLandingImpact(
			float         a_impactSpeedMps,
			bool          a_isHeavyLanding,
			bool          a_wearingSpacesuit = false,
			const Config& a_cfg = {}) noexcept
		{
			const float spd = std::isfinite(a_impactSpeedMps) ? std::max(0.0f, a_impactSpeedMps) : 0.0f;
			if (spd < 1.6f && !a_isHeavyLanding) {
				return;
			}
			const float norm = std::clamp((spd - 1.6f) / 8.4f, 0.0f, 1.0f);
			float peakDip = a_isHeavyLanding
				? (a_cfg.landingDipHeavyM * (0.82f + 0.18f * norm))
				: (a_cfg.landingDipLightM * (0.45f + 0.85f * norm));
			if (a_wearingSpacesuit) {
				peakDip *= a_cfg.landingSpacesuitScale;
			}
			peakDip = std::clamp(peakDip, 0.0f, 0.18f);
			const float w0 = a_isHeavyLanding ? a_cfg.landingHeavyW0 : a_cfg.landingLightW0;
			_impactW0 = std::max(4.0f, w0);
			constexpr float kEulerE = 2.71828183f;
			const float injectVel = -peakDip * kEulerE * _impactW0;
			_impactVelZ = std::min(_impactVelZ, injectVel);

			// UE 5.8 GASP CameraShake_Basic: trigger subtle Perlin micro-rumble ONLY on heavy drops / high impacts
			// so normal 1G hops stay silky calm while heavy slams feel genuinely weighty.
			if (a_isHeavyLanding || spd >= 5.5f) {
				float shakeIntensity = a_isHeavyLanding
					? (0.72f + 0.28f * norm)
					: std::clamp((spd - 5.5f) / 5.5f, 0.0f, 1.0f) * 0.55f;
				if (a_wearingSpacesuit) {
					shakeIntensity = std::min(1.15f, shakeIntensity * 1.15f);
				}
				StartImpactShake(
					a_cfg.impactShakePitchDeg * shakeIntensity,
					a_cfg.impactShakeRollDeg * shakeIntensity,
					a_cfg.impactShakeDurationSec);
			}
		}

		// Triggers a zero-overshoot backward camera thrust impulse on Boostpack ignition or Grav Dash.
		void TriggerThrustKick(bool a_isGravDash, const Config& a_cfg = {}) noexcept
		{
			const float peakBackM = a_isGravDash ? a_cfg.thrustKickDashM : a_cfg.thrustKickBoostM;
			const float w0 = std::max(4.0f, a_cfg.thrustKickW0);
			constexpr float kEulerE = 2.71828183f;
			const float injectVel = -peakBackM * kEulerE * w0;
			_thrustVel = std::min(_thrustVel, injectVel);

			const float shakeMul = a_isGravDash ? 0.90f : 0.55f;
			const float shakeDur = a_isGravDash ? 0.28f : 0.22f;
			StartImpactShake(
				a_cfg.impactShakePitchDeg * shakeMul,
				a_cfg.impactShakeRollDeg * shakeMul,
				shakeDur);
		}

		// Steps exact UE 5.8 2nd-order FCriticalDamper camera pivot lag on `a_playerPos` in camera-local
		// (right, forward, up) axes, UE 5.8 GASP Pull=10 wall-collision ease-out along Starfield's verified
		// arm vector, and SmootherStep crouch framing offset, returning the world-space offset to add
		// onto `a_rawCamPos`.
		// `a_followScale` modulates follow lag smoothly across Freecam (1.0), Combat Strafe (0.67),
		// Close Freecam (0.65), and ADS Aim (0.0) without disarming wall ease-out.
		// `a_crouchScale` blends out post-collision crouch offset when pre-collision GASP framing owns crouch.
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
			float             a_crouchScale = 1.0f,
			float             a_carrySpeedMps = 0.0f,
			bool              a_allowBlinkGlide = false,
			float             a_expectedArmDistM = 0.0f,
			bool              a_allowCurveRoll = true) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			if (!_initialized) {
				const float initPivotZ = a_playerPos.z + a_cfg.pivotHeightStandM;
				const float idx = a_rawCamPos.x - a_playerPos.x;
				const float idy = a_rawCamPos.y - a_playerPos.y;
				const float idz = a_rawCamPos.z - initPivotZ;
				const float initDist = std::sqrt(idx * idx + idy * idy + idz * idz);
				_prevPivot = a_playerPos;
				_lagX = _lagY = _lagZ = 0.0f;
				_velX = _velY = _velZ = 0.0f;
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
				_prevCamYawRad = a_camWorldYawRad;
				_hasPrevCamYaw = true;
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
				if (a_allowBlinkGlide && a_active && std::isfinite(jumpDist) && jumpDist <= a_cfg.maxBlinkGlideDistM) {
					// Intentional momentum-preserving Blink: inject the jump vector into our critically damped
					// whip-glide residual so the camera glides cleanly across the Blink in ~140 ms with 0 overshoot!
					_blinkX = std::clamp(_blinkX - dPivotX, -a_cfg.maxBlinkGlideDistM, a_cfg.maxBlinkGlideDistM);
					_blinkY = std::clamp(_blinkY - dPivotY, -a_cfg.maxBlinkGlideDistM, a_cfg.maxBlinkGlideDistM);
					_blinkZ = std::clamp(_blinkZ - dPivotZ, -a_cfg.maxBlinkGlideDistM, a_cfg.maxBlinkGlideDistM);
					_blinkVelX = 0.0f;
					_blinkVelY = 0.0f;
					_blinkVelZ = 0.0f;
				} else {
					const float rstPivotZ = a_playerPos.z + (a_crouching ? a_cfg.pivotHeightCrouchM : a_cfg.pivotHeightStandM);
					const float rdx = a_rawCamPos.x - a_playerPos.x;
					const float rdy = a_rawCamPos.y - a_playerPos.y;
					const float rdz = a_rawCamPos.z - rstPivotZ;
					const float rstDist = std::sqrt(rdx * rdx + rdy * rdy + rdz * rdz);
					_lagX = _lagY = _lagZ = 0.0f;
					_velX = _velY = _velZ = 0.0f;
					_impactZ = _impactVelZ = 0.0f;
					_landingPitchNodRad = 0.0f;
					_shakeElapsed = _shakeDuration = 0.0f;
					_shakePitchAmpDeg = _shakeRollAmpDeg = 0.0f;
					_shakePitchRad = _shakeRollRad = 0.0f;
					_curveRollDeg = _curveRollVel = _curveRollRad = 0.0f;
					_prevCamYawRad = a_camWorldYawRad;
					_hasPrevCamYaw = true;
					_thrustFwd = _thrustVel = 0.0f;
					_blinkX = _blinkY = _blinkZ = 0.0f;
					_blinkVelX = _blinkVelY = _blinkVelZ = 0.0f;
					_carryExtraLagM = 0.0f;
					_speedFovSurgeDeg = 0.0f;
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
			}

			// Smoothly fade lag, wall ease-out & crouch offset out when disabled (1P, seats, F6 OFF).
			const float targetAlpha = a_active ? 1.0f : 0.0f;
			_blendAlpha += (targetAlpha - _blendAlpha) * Math::ExpAlpha(dt, a_cfg.disableFadeHalfLifeSec, 0.02f);

			if (_blendAlpha < 1e-3f && !a_active) {
				const float offPivotZ = a_playerPos.z + a_cfg.pivotHeightStandM;
				const float odx = a_rawCamPos.x - a_playerPos.x;
				const float ody = a_rawCamPos.y - a_playerPos.y;
				const float odz = a_rawCamPos.z - offPivotZ;
				const float offDist = std::sqrt(odx * odx + ody * ody + odz * odz);
				_lagX = _lagY = _lagZ = 0.0f;
				_velX = _velY = _velZ = 0.0f;
				_impactZ = _impactVelZ = 0.0f;
				_landingPitchNodRad = 0.0f;
				_shakeElapsed = _shakeDuration = 0.0f;
				_shakePitchAmpDeg = _shakeRollAmpDeg = 0.0f;
				_shakePitchRad = _shakeRollRad = 0.0f;
				_curveRollDeg = _curveRollVel = _curveRollRad = 0.0f;
				_prevCamYawRad = a_camWorldYawRad;
				_hasPrevCamYaw = true;
				_thrustFwd = _thrustVel = 0.0f;
				_blinkX = _blinkY = _blinkZ = 0.0f;
				_blinkVelX = _blinkVelY = _blinkVelZ = 0.0f;
				_carryExtraLagM = 0.0f;
				_speedFovSurgeDeg = 0.0f;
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
			//   - Re-entering active mode, scrolling zoom, or cycling framing bypasses false triggers cleanly.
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

				const bool knownWallCompression =
					std::isfinite(a_expectedArmDistM) && (a_expectedArmDistM > 0.5f) &&
					(camDist3D < a_expectedArmDistM - 0.14f);
				const bool wasKnownWallCompressed =
					std::isfinite(a_expectedArmDistM) && (a_expectedArmDistM > 0.5f) &&
					(_armDist < a_expectedArmDistM - 0.14f);

				if (camDist3D <= _armDist) {
					// Instant inward compliance so walls never clip through the camera.
					_armDist = camDist3D;
					_armVel = 0.0f;
					if (!a_userZooming &&
					    (knownWallCompression ||
					     rawDelta < -a_cfg.wallPushEngageStepM ||
					     rawRate < -a_cfg.wallPushEngageRateMps ||
					     camDist3D < a_cfg.wallFadeFarM)) {
						_wallEaseActive = true;
					}
				} else {
					if (!_wallEaseActive && !a_userZooming &&
					    (wasKnownWallCompressed ||
					     rawDelta > a_cfg.wallReleaseSnapStepM ||
					     rawRate > a_cfg.wallReleaseSnapRateMps)) {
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

			// True UE 5.8 W0 frequency modulation across Freecam (1.0), Combat Strafe (0.67 -> 1.49x W0,
			// matching UE 5.8 GASP W0=30 vs 20 for BOTH tighter lag AND 1.5x faster stop settling!),
			// Close (0.65 -> 1.54x W0), and ADS Aim (0.0 -> 3.0x W0 + smooth output taper to exact 0.0).
			const float targetFollowScale = std::clamp(a_followScale, 0.0f, 1.0f);
			_followScaleSmooth += (targetFollowScale - _followScaleSmooth) * Math::ExpAlpha(dt, 0.045f, 0.015f);
			if (_followScaleSmooth < 1e-4f && targetFollowScale <= 0.0f) {
				_followScaleSmooth = 0.0f;
			}
			const float w0Multiplier = 1.0f / std::max(0.333f, _followScaleSmooth);
			const float adsT = std::clamp(_followScaleSmooth / 0.35f, 0.0f, 1.0f);
			const float adsFade = adsT * adsT * (3.0f - 2.0f * adsT);

			// Scale follow lag & crouch clearance by the live eased arm distance so follow lag swells
			// back in smoothly in lockstep with the camera emerging from a wall instead of popping on frame 1!
			const float wallScale = std::clamp(
				(effArmDist - a_cfg.wallFadeNearM) / std::max(0.1f, a_cfg.wallFadeFarM - a_cfg.wallFadeNearM),
				0.0f, 1.0f);
			const float effScale = _blendAlpha * wallScale * adsFade;

			// Exact UE 5.8 GameplayCameras FDampenPositionCameraNodeEvaluator (ECameraNodeSpace::CameraPose):
			// Project persistent world-space lag (_lag = rawPivot - dampedPivot), derivative (_vel), and
			// frame displacement dPivot onto the full 3D pitched camera basis (Right, Forward, Up).
			// Storing (_lag, _vel) in world space guarantees fast mouse yaw/pitch flicks inject ZERO phantom spikes!
			const float c = std::cos(a_camWorldYawRad);
			const float s = std::sin(a_camWorldYawRad);
			const float pitchClamped = std::isfinite(a_camWorldPitchRad)
				? std::clamp(a_camWorldPitchRad, -1.48f, 1.48f)
				: 0.0f;
			const float cp = std::cos(pitchClamped);
			const float sp = std::sin(pitchClamped);
			const float rx = c,       ry = -s;
			const float fx = s * cp,  fy = c * cp,  fz = sp;
			const float ux = -s * sp, uy = -c * sp, uz = cp;

			// On an intentional Blink glide frame, dPivot is already captured in _blinkX/Y/Z so do not
			// double-inject that 6m jump into the regular follow damper!
			const bool blinkFrame = a_allowBlinkGlide && a_active && std::isfinite(jumpDist) &&
			                        (jumpDist > a_cfg.teleportDistM) && (jumpDist <= a_cfg.maxBlinkGlideDistM);
			const float stepDx = blinkFrame ? 0.0f : dPivotX;
			const float stepDy = blinkFrame ? 0.0f : dPivotY;
			const float stepDz = blinkFrame ? 0.0f : dPivotZ;

			float xLat = _lagX * rx + _lagY * ry;
			float xFwd = _lagX * fx + _lagY * fy + _lagZ * fz;
			float xUp  = _lagX * ux + _lagY * uy + _lagZ * uz;
			float vLat = _velX * rx + _velY * ry;
			float vFwd = _velX * fx + _velY * fy + _velZ * fz;
			float vUp  = _velX * ux + _velY * uy + _velZ * uz;
			const float dLat = stepDx * rx + stepDy * ry;
			const float dFwd = stepDx * fx + stepDy * fy + stepDz * fz;
			const float dUp  = stepDx * ux + stepDy * uy + stepDz * uz;

			const float wFwd = std::max(2.0f, a_cfg.forwardDampingFactor * w0Multiplier);
			const float wLat = std::max(2.0f, a_cfg.lateralDampingFactor * w0Multiplier);
			const float wVert = std::max(2.0f, a_cfg.verticalDampingFactor * w0Multiplier);

			StepDrivenCriticalDamper(xLat, vLat, dLat, wLat, dt);
			StepDrivenCriticalDamper(xFwd, vFwd, dFwd, wFwd, dt);
			StepDrivenCriticalDamper(xUp, vUp, dUp, wVert, dt);

			// Advance zero-overshoot tactile dampers: landing impact dip, thrust kickback & Blink whip-glide.
			StepFreeCriticalDamper(_impactZ, _impactVelZ, _impactW0, dt);
			StepFreeCriticalDamper(_thrustFwd, _thrustVel, std::max(4.0f, a_cfg.thrustKickW0), dt);
			const float blinkW0 = std::max(6.0f, a_cfg.blinkGlideW0);
			StepFreeCriticalDamper(_blinkX, _blinkVelX, blinkW0, dt);
			StepFreeCriticalDamper(_blinkY, _blinkVelY, blinkW0, dt);
			StepFreeCriticalDamper(_blinkZ, _blinkVelZ, blinkW0, dt);

			// Smooth high-speed carry extra pull-back & FOV surge (strictly 0.0 at normal <= 6.8 m/s sprint!).
			const float carrySpd = (a_active && std::isfinite(a_carrySpeedMps)) ? a_carrySpeedMps : 0.0f;
			const float carryDenom = std::max(0.5f, a_cfg.carrySpeedFullMps - a_cfg.carrySpeedStartMps);
			const float carryNorm = std::clamp((carrySpd - a_cfg.carrySpeedStartMps) / carryDenom, 0.0f, 1.0f);
			const float carrySmooth = carryNorm * carryNorm * (3.0f - 2.0f * carryNorm);
			const float carryAlpha = Math::ExpAlpha(dt, 0.085f);
			_carryExtraLagM += (carrySmooth * std::max(0.0f, a_cfg.maxCarryExtraLagM) - _carryExtraLagM) * carryAlpha;
			if (_carryExtraLagM < 1e-4f && carrySmooth <= 0.0f) {
				_carryExtraLagM = 0.0f;
			}
			const float targetFovSurge = carrySmooth * std::max(0.0f, a_cfg.maxCarryFovSurgeDeg) * _blendAlpha * adsFade;
			_speedFovSurgeDeg += (targetFovSurge - _speedFovSurgeDeg) * carryAlpha;
			if (_speedFovSurgeDeg < 1e-3f && targetFovSurge <= 0.0f) {
				_speedFovSurgeDeg = 0.0f;
			}

			// Guard only against pathological wind-up far beyond steady-state sprint/fall lag.
			const float effMaxFwdLag = a_cfg.maxForwardLagM + _carryExtraLagM;
			const float maxFwdWindup = std::max(effMaxFwdLag, a_cfg.maxApproachLagM) * 3.0f;
			xLat = std::clamp(xLat, -a_cfg.maxLateralLagM * 3.0f, a_cfg.maxLateralLagM * 3.0f);
			xFwd = std::clamp(xFwd, -maxFwdWindup, maxFwdWindup);
			xUp  = std::clamp(xUp, -a_cfg.maxVerticalLagM * 3.0f, a_cfg.maxVerticalLagM * 3.0f);

			// Store un-clamped internal damper state in world space via exact M^T so steady-state sprint never clips.
			_lagX = xLat * rx + xFwd * fx + xUp * ux;
			_lagY = xLat * ry + xFwd * fy + xUp * uy;
			_lagZ =             xFwd * fz + xUp * uz;
			_velX = vLat * rx + vFwd * fx + vUp * ux;
			_velY = vLat * ry + vFwd * fy + vUp * uy;
			_velZ =             vFwd * fz + vUp * uz;

			// Convert UE lag (X0 = rawPivot - dampedPivot) to applied offset (dampedPivot - rawPivot = -X0).
			const float locLat = -xLat;
			const float locFwd = -xFwd;
			const float locUp  = -xUp;

			// Apply C2-continuous SoftClampKnee strictly on the returned output offset so normal speeds
			// track UE 5.8 FCriticalDamper 1:1 up to 72% of ceiling while extremes saturate smoothly.
			const float knee = std::clamp(a_cfg.softClampKneeRatio, 0.0f, 0.90f);
			const float approachHeadroom = std::max(0.0f, effArmDist - a_cfg.minSafeCamDistM);
			const float effApproachMax = std::min(a_cfg.maxApproachLagM, approachHeadroom);
			const float fwdLimit = (locFwd < 0.0f) ? effMaxFwdLag : effApproachMax;

			const float outLat = Math::SoftClampKnee(locLat, a_cfg.maxLateralLagM * knee, a_cfg.maxLateralLagM) * effScale;
			const float outFwdLag = Math::SoftClampKnee(locFwd, fwdLimit * knee, fwdLimit) * effScale;
			const float outUpLag = Math::SoftClampKnee(locUp, a_cfg.maxVerticalLagM * knee, a_cfg.maxVerticalLagM) * effScale;
			const float lagWorldX = outLat * rx + outFwdLag * fx + outUpLag * ux;
			const float lagWorldY = outLat * ry + outFwdLag * fy + outUpLag * uy;
			const float lagWorldZ =               outFwdLag * fz + outUpLag * uz;

			const float outImpactZ = _impactZ * effScale;
			const float maxNodDeg = std::max(0.0f, a_cfg.landingPitchNodMaxDeg);
			const float nodDeg = std::clamp(
				outImpactZ * std::max(0.0f, a_cfg.landingPitchNodDegPerM) * std::clamp(a_cfg.landingPitchNodScale, 0.0f, 1.5f),
				-maxNodDeg, 0.0f);
			_landingPitchNodRad = (std::abs(nodDeg) > 1e-4f) ? (nodDeg * Math::kDegToRad) : 0.0f;

			// Advance UE 5.8 CameraShake_Basic damped Perlin micro-rumble (strictly holstered / non-ADS).
			if (_shakeDuration > 0.0f && _shakeElapsed < _shakeDuration) {
				_shakeElapsed += dt;
				if (_shakeElapsed >= _shakeDuration) {
					_shakeElapsed = 0.0f;
					_shakeDuration = 0.0f;
					_shakePitchAmpDeg = 0.0f;
					_shakeRollAmpDeg = 0.0f;
					_shakePitchRad = 0.0f;
					_shakeRollRad = 0.0f;
				} else {
					const float shakeUserScale = std::clamp(a_cfg.impactShakeScale, 0.0f, 1.5f) * effScale;
					const float envIn = Math::QuinticSmoothstep(std::clamp(_shakeElapsed / 0.03f, 0.0f, 1.0f));
					const float rem = std::clamp(1.0f - (_shakeElapsed / _shakeDuration), 0.0f, 1.0f);
					const float env = envIn * rem * rem * shakeUserScale;
					const float freq = std::max(2.0f, a_cfg.impactShakeFreqHz);
					const float pNoise = PerlinNoise1D(_shakePhase + _shakeElapsed * freq, 101u);
					const float rNoise = PerlinNoise1D(_shakePhase * 1.37f + _shakeElapsed * (freq * 0.83f), 211u);
					_shakePitchRad = _shakePitchAmpDeg * env * pNoise * Math::kDegToRad;
					_shakeRollRad = _shakeRollAmpDeg * env * rNoise * Math::kDegToRad;
				}
			} else {
				_shakePitchRad = 0.0f;
				_shakeRollRad = 0.0f;
			}

			// Steadicam Curve Roll Banking (holstered curves & 180-deg pivots ONLY; 0.0 deg when standing/combat/ADS).
			const float dYaw = _hasPrevCamYaw ? Math::WrapPi(a_camWorldYawRad - _prevCamYawRad) : 0.0f;
			_prevCamYawRad = a_camWorldYawRad;
			_hasPrevCamYaw = true;
			float targetCurveRollDeg = 0.0f;
			const float rollUserScale = std::clamp(a_cfg.curveRollScale, 0.0f, 1.5f);
			if (a_active && a_allowCurveRoll && !blinkFrame && rollUserScale > 1e-4f && a_cfg.curveRollMaxDeg > 1e-3f) {
				const float horizSpd = std::hypot(stepDx, stepDy) / dt;
				const float latVel = dLat / dt;
				const float spdT = std::clamp((horizSpd - 1.60f) / 2.80f, 0.0f, 1.0f);
				const float speedWeight = spdT * spdT * (3.0f - 2.0f * spdT);
				// Ignore instant single-frame mouse snap spikes (> 34 deg in one frame).
				const float yawRate = (std::abs(dYaw) <= 0.60f) ? std::clamp(dYaw / dt, -3.0f, 3.0f) : 0.0f;
				const float latBank = std::clamp(latVel / 5.5f, -1.0f, 1.0f) * 0.72f;
				const float turnBank = std::clamp(yawRate / 2.6f, -1.0f, 1.0f) * speedWeight * 0.68f;
				const float bankNorm = Math::SoftClampKnee(latBank + turnBank, 0.72f, 1.0f);
				targetCurveRollDeg = bankNorm * a_cfg.curveRollMaxDeg * rollUserScale * effScale;
			}
			StepTargetCriticalDamper(
				_curveRollDeg, _curveRollVel, targetCurveRollDeg, std::max(3.0f, a_cfg.curveRollDamperW0), dt);
			_curveRollRad = (std::abs(_curveRollDeg) > 1e-4f) ? (_curveRollDeg * Math::kDegToRad) : 0.0f;

			const float outThrustFwd = _thrustFwd * effScale;
			const float blinkScale = _blendAlpha * wallScale;
			const float outBlinkX = _blinkX * blinkScale;
			const float outBlinkY = _blinkY * blinkScale;
			const float outBlinkZ = _blinkZ * blinkScale;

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

			const float extraHorizFwd = outThrustFwd + outCrouchFwd;
			float totalZ = wallPullZ + lagWorldZ + outImpactZ + outCrouchZ + outBlinkZ;

			// Floor-clearance guard: downward camera lag/impact/crouch never pushes below feet + minFloorClearanceM.
			if (totalZ < 0.0f) {
				const float maxDown = std::max(0.0f, (a_rawCamPos.z - a_playerPos.z) - a_cfg.minFloorClearanceM);
				if (-totalZ > maxDown) {
					totalZ = -maxDown;
				}
			}

			const CameraVec3 result{
				wallPullX + outBlinkX + lagWorldX + extraHorizFwd * s,
				wallPullY + outBlinkY + lagWorldY + extraHorizFwd * c,
				totalZ,
			};
			_lastOut = result;
			return result;
		}

		[[nodiscard]] float SpeedFovSurgeDeg() const noexcept
		{
			return _speedFovSurgeDeg;
		}

		[[nodiscard]] float LandingImpactOffsetZ() const noexcept
		{
			return _impactZ;
		}

		[[nodiscard]] float LandingPitchNodRad() const noexcept
		{
			return _landingPitchNodRad;
		}

		[[nodiscard]] float ImpactShakePitchRad() const noexcept
		{
			return _shakePitchRad;
		}

		[[nodiscard]] float ImpactShakeRollRad() const noexcept
		{
			return _shakeRollRad;
		}

		[[nodiscard]] float CurveRollRad() const noexcept
		{
			return _curveRollRad;
		}

		[[nodiscard]] float TotalPitchOffsetRad() const noexcept
		{
			return _landingPitchNodRad + _shakePitchRad;
		}

		[[nodiscard]] float TotalRollOffsetRad() const noexcept
		{
			return _curveRollRad + _shakeRollRad;
		}

		// Applies local Pitch (around Right) and Roll (around Forward) deltas (radians) to an orthonormal
		// Starfield row-vector NiMatrix3 basis (row0 = Right, row1 = Forward, row2 = Up).
		// Preserves exact SO(3) orthonormality and rejects non-unit or inverted (Zero-G) orientations.
		static bool ApplyLocalPitchAndRoll(
			CameraVec3& a_right,
			CameraVec3& a_fwd,
			CameraVec3& a_up,
			float       a_pitchDeltaRad,
			float       a_rollDeltaRad) noexcept
		{
			const bool hasPitch = std::isfinite(a_pitchDeltaRad) && (std::abs(a_pitchDeltaRad) >= 1e-5f);
			const bool hasRoll = std::isfinite(a_rollDeltaRad) && (std::abs(a_rollDeltaRad) >= 1e-5f);
			if (!hasPitch && !hasRoll) {
				return false;
			}
			const float rightLenSq = a_right.x * a_right.x + a_right.y * a_right.y + a_right.z * a_right.z;
			const float fwdLenSq = a_fwd.x * a_fwd.x + a_fwd.y * a_fwd.y + a_fwd.z * a_fwd.z;
			const float upLenSq = a_up.x * a_up.x + a_up.y * a_up.y + a_up.z * a_up.z;
			if (!std::isfinite(rightLenSq) || !std::isfinite(fwdLenSq) || !std::isfinite(upLenSq) ||
			    rightLenSq < 0.90f || rightLenSq > 1.10f ||
			    fwdLenSq < 0.90f || fwdLenSq > 1.10f ||
			    upLenSq < 0.90f || upLenSq > 1.10f ||
			    a_up.z <= 0.10f) {
				return false;
			}
			CameraVec3 r = a_right;
			CameraVec3 f = a_fwd;
			CameraVec3 u = a_up;
			if (hasPitch) {
				const float cp = std::cos(a_pitchDeltaRad);
				const float sp = std::sin(a_pitchDeltaRad);
				const CameraVec3 nf{ cp * f.x + sp * u.x, cp * f.y + sp * u.y, cp * f.z + sp * u.z };
				const CameraVec3 nu{ -sp * f.x + cp * u.x, -sp * f.y + cp * u.y, -sp * f.z + cp * u.z };
				f = nf;
				u = nu;
			}
			if (hasRoll) {
				const float cr = std::cos(a_rollDeltaRad);
				const float sr = std::sin(a_rollDeltaRad);
				const CameraVec3 nr{ cr * r.x - sr * u.x, cr * r.y - sr * u.y, cr * r.z - sr * u.z };
				const CameraVec3 nu{ sr * r.x + cr * u.x, sr * r.y + cr * u.y, sr * r.z + cr * u.z };
				r = nr;
				u = nu;
			}
			a_right = r;
			a_fwd = f;
			a_up = u;
			return true;
		}

		// Applies a local-Right-axis pitch delta (radians; < 0 dips camera nose downward) to an
		// orthonormal Starfield row-vector NiMatrix3 basis (row1 = Forward, row2 = Up; row0 = Right invariant).
		// Rejects non-unit or inverted (Zero-G) bases so orientation stays strictly rigid SO(3).
		static bool ApplyLocalPitchNod(
			CameraVec3& a_fwd,
			CameraVec3& a_up,
			float       a_pitchDeltaRad) noexcept
		{
			CameraVec3 dummyRight{ 1.0f, 0.0f, 0.0f };
			return ApplyLocalPitchAndRoll(dummyRight, a_fwd, a_up, a_pitchDeltaRad, 0.0f);
		}

		[[nodiscard]] float CarryExtraLagM() const noexcept
		{
			return _carryExtraLagM;
		}

		[[nodiscard]] bool IsBlinkGliding() const noexcept
		{
			return (_blinkX * _blinkX + _blinkY * _blinkY + _blinkZ * _blinkZ) > 1e-4f;
		}

		[[nodiscard]] float OffsetMagnitudeM() const noexcept
		{
			return std::sqrt(_lagX * _lagX + _lagY * _lagY + _lagZ * _lagZ);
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
		// Exact analytical UE 5.8 GameplayCameras FCriticalDamper::InternalUpdate (CriticalDamper.cpp):
		// Solves the driven non-homogeneous critically damped ODE:
		//   x'' + 2*w0*x' + w0^2*x = -w0^2 * Dv * t,  where Dv = ForcedMovement / dt.
		// Steady-state lag behind constant speed v is exact P0 = 2*v / w0 with x' = -v,
		// and stopping to Dv = 0 settles strictly monotonically with ZERO overshoot!
		static void StepDrivenCriticalDamper(
			float& a_x0, float& a_v0, float a_forcedMovement, float a_w0, float a_dt) noexcept
		{
			const float dv = (a_forcedMovement != 0.0f) ? (a_forcedMovement / a_dt) : 0.0f;
			const float p0 = 2.0f * dv / a_w0;
			const float p1 = -dv;
			const float expW0Dt = std::exp(-a_w0 * a_dt);
			const float A = a_x0 - p0;
			const float B = a_v0 + a_w0 * A - p1;
			const float xt = (A + B * a_dt) * expW0Dt + p0 + p1 * a_dt;
			const float vt = (-a_w0 * A + B - a_w0 * B * a_dt) * expW0Dt + p1;
			a_x0 = xt + a_forcedMovement;
			a_v0 = vt;
			if (std::abs(a_x0) <= 1e-5f && std::abs(a_v0) <= 1e-5f) {
				a_x0 = 0.0f;
				a_v0 = 0.0f;
			}
		}

		static void StepTargetCriticalDamper(
			float& a_val, float& a_vel, float a_target, float a_w0, float a_dt) noexcept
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

		static void StepFreeCriticalDamper(float& a_x0, float& a_v0, float a_w0, float a_dt) noexcept
		{
			if (std::abs(a_x0) <= 1e-5f && std::abs(a_v0) <= 1e-5f) {
				a_x0 = 0.0f;
				a_v0 = 0.0f;
				return;
			}
			const float expW0Dt = std::exp(-a_w0 * a_dt);
			const float B = a_v0 + a_w0 * a_x0;
			a_x0 = (a_x0 + B * a_dt) * expW0Dt;
			a_v0 = (-a_w0 * a_x0 + B * expW0Dt);
			if (std::abs(a_x0) <= 1e-5f && std::abs(a_v0) <= 1e-5f) {
				a_x0 = 0.0f;
				a_v0 = 0.0f;
			}
		}

		void StartImpactShake(float a_pitchDeg, float a_rollDeg, float a_durationSec) noexcept
		{
			const float p = std::clamp(a_pitchDeg, 0.0f, 1.8f);
			const float r = std::clamp(a_rollDeg, 0.0f, 1.4f);
			if (p < 0.02f && r < 0.02f) {
				return;
			}
			const float dur = std::clamp(a_durationSec, 0.08f, 0.60f);
			// Only override an active shake if the new impact is stronger (prevents tiny bounces cutting a heavy slam).
			const float curRem = (_shakeDuration > 0.0f) ? std::max(0.0f, 1.0f - (_shakeElapsed / _shakeDuration)) : 0.0f;
			if (p >= _shakePitchAmpDeg * curRem * curRem) {
				_shakePitchAmpDeg = p;
				_shakeRollAmpDeg = r;
				_shakeDuration = dur;
				_shakeElapsed = 0.0f;
				_shakePhase += 3.71f;
				if (_shakePhase > 1000.0f) {
					_shakePhase = 0.0f;
				}
			}
		}

		// Deterministic C2-continuous 1D Perlin gradient noise in [-1, +1] (zero RNG jitter).
		[[nodiscard]] static float PerlinNoise1D(float a_x, std::uint32_t a_seed) noexcept
		{
			const int xi = static_cast<int>(std::floor(a_x));
			const float xf = a_x - static_cast<float>(xi);
			auto hashGrad = [a_seed](int a_i) noexcept -> float {
				std::uint32_t h = static_cast<std::uint32_t>(a_i) * 374761393u + a_seed * 668265263u;
				h = (h ^ (h >> 13)) * 1274126177u;
				h ^= (h >> 16);
				const float sign = ((h & 1u) != 0u) ? 1.0f : -1.0f;
				const float mag = 0.75f + 0.25f * (static_cast<float>((h >> 1) & 0x7FFFu) / 32767.0f);
				return sign * mag;
			};
			const float g0 = hashGrad(xi);
			const float g1 = hashGrad(xi + 1);
			const float d0 = g0 * xf;
			const float d1 = g1 * (xf - 1.0f);
			const float u = Math::QuinticSmoothstep(xf);
			return std::clamp((d0 + (d1 - d0) * u) * 2.4f, -1.0f, 1.0f);
		}

		bool       _initialized = false;
		bool       _wasActive = false;
		float      _lagX = 0.0f, _lagY = 0.0f, _lagZ = 0.0f;  // UE X0 = rawPivot - dampedPivot (world space)
		float      _velX = 0.0f, _velY = 0.0f, _velZ = 0.0f;  // UE X0Derivative (world space)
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
		// Zero-overshoot tactile impulses & Blink glide residual:
		float      _impactZ = 0.0f;
		float      _impactVelZ = 0.0f;
		float      _impactW0 = 15.0f;
		float      _landingPitchNodRad = 0.0f;
		float      _shakeElapsed = 0.0f;
		float      _shakeDuration = 0.0f;
		float      _shakePitchAmpDeg = 0.0f;
		float      _shakeRollAmpDeg = 0.0f;
		float      _shakePitchRad = 0.0f;
		float      _shakeRollRad = 0.0f;
		float      _shakePhase = 1.3f;
		float      _curveRollDeg = 0.0f;
		float      _curveRollVel = 0.0f;
		float      _curveRollRad = 0.0f;
		float      _prevCamYawRad = 0.0f;
		bool       _hasPrevCamYaw = false;
		float      _thrustFwd = 0.0f;
		float      _thrustVel = 0.0f;
		float      _blinkX = 0.0f, _blinkY = 0.0f, _blinkZ = 0.0f;
		float      _blinkVelX = 0.0f, _blinkVelY = 0.0f, _blinkVelZ = 0.0f;
		float      _carryExtraLagM = 0.0f;
		float      _speedFovSurgeDeg = 0.0f;
	};
}
