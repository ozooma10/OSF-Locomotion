#pragma once

// Engine-free rolling capsule history & future trajectory predictor in Starfield RH Z-up space.
// Starfield heading H: forward = (sin H, cos H), right = (cos H, -sin H).
// World delta (dx, dy) -> actor-local: lx = dx*cosH - dy*sinH, ly = dx*sinH + dy*cosH.

#include "Matching/MotionDatabase.h"
#include "Matching/StopDistanceMatcher.h"
#include "Matching/StopFacing.h"
#include "Math/LocomotionMath.h"
#include "Movement/SmoothMover.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace OSF::Locomotion::Matching
{
	inline constexpr float kTrajOffsetsSec[kMmdbTrajSamples] = { -0.2f, 0.2f, 0.4f, 0.6f, 1.0f };

	struct QueryFeatures
	{
		float lFootLocal[3]{};
		float rFootLocal[3]{};
		float lFootVel[3]{};
		float rFootVel[3]{};
		float hipsVel[3]{};
		float trajPosXY[kMmdbTrajSamples][2]{};
		float trajDirXY[kMmdbTrajSamples][2]{};
		float smoothedSpeedXY = 0.0f;  // mocap-space speed for database matching
		float actualSpeedXY = 0.0f;    // true physical Starfield capsule speed (m/s)
		float desiredSpeedXY = 0.0f;   // mocap-space desired speed
		float speedScale = 1.0f;       // live Starfield SpeedMult ratio (1.0 normal, >1.0 Amp, <1.0 slowed)
		float turnAngleRad = 0.0f;     // unsigned angle between live velocity dir and desired move dir [0..pi]
		bool  sustainedCut90 = false;  // true after a deliberate sharp cut is sustained (blocks brief A/D taps & gentle weaves)
		bool  preparingWalkCut = false;  // keep the stance while a sharp walking cut is being confirmed
		bool  cameraSteering = false;    // keep stride corrections below the steering torso
		bool  steerSprint = false;       // keep steering through a sprint turn even if the gait changes
		bool  sprintHeld = false;
		bool  brakingFromSprint = false;
		bool  walkMode = false;
		int   walkSupport = -1;       // planted ankle carried from the last displayed walking pose
		bool  isCrouching = false;
		bool  inReversal = false;
		// UE 5.8 Trj_CirclingTime: true during sustained continuous tight circling (suppresses false pivots).
		bool  isCircling = false;
		// Sustained continuous curve direction (-1 left, +1 right, 0 none) held >= 0.20s at >= 0.65 rad/s
		// (gates curved _Arc_ loops cleanly without triggering on 100ms A/D micro-taps or ramp-up chatter).
		std::int8_t sustainedCurveDir = 0;
		// UE 5.8 IsMoving (hysteresis-filtered movement intent: suppresses accidental 1-2 frame micro-taps from Idle).
		bool  isMoving = false;
		// Hysteresis-filtered terrain slope along travel direction: +1 = uphill, -1 = downhill, 0 = flat.
		std::int8_t slopeState = 0;
		// Committed 180-deg reversal turn sign synced with SmoothMover: -1 = left (_L_), +1 = right (_R_), 0 = auto.
		std::int8_t turnDirHint = 0;
		// Live capsule turn direction from SmoothMover (including low-speed Reface_Start turns): -1 = left, +1 = right, 0 = straight/auto.
		std::int8_t capsuleTurnDir = 0;
		// Snappy keeps upright jog stops. Responsive can use full running plants.
		bool  springStops = false;
		bool  crispStops = false;
		// Active speed-profile endpoints (Matched / Fast Sprint / Vanilla) so matcher
		// stop and gait-transition thresholds adapt cleanly at runtime.
		float profileWalkSpeedMps = Movement::kWalkSpeedMps;
		float profileJogSpeedMps = Movement::kJogSpeedMps;
		float profileSprintSpeedMps = Movement::kSprintSpeedMps;
		// Active bank's authored forward clip speeds.
		float walkClipSpeedMps = 1.69f;
		float jogClipSpeedMps = 3.83f;
		// Closed-form predicted remaining stopping distance (m) & time (s) while decelerating to rest
		// (< 0 when actively moving or not populated).
		float predictedStopDistM = -1.0f;
		float predictedStopTimeSec = -1.0f;
		StopFacing stopFacing{};
		// Weapon-drawn / combat 8-way camera-facing strafe mode fields:
		bool  strafeMode = false;
		bool  strafeReversal = false;  // abrupt >120 deg strafe direction flip (A->D, W->S, diag->opp)
		bool  strafeCut90 = false;     // sharp ~70..120 deg 90-deg strafe cut (W->A/D, A/D->W/S -> Box_*)
		float headingYawRateCw = 0.0f;   // smoothed actor heading angular velocity (CW rad/s: +right, -left)
		float camYawRateCw = 0.0f;       // smoothed camera yaw angular velocity (CW rad/s: +right, -left)
		float steerYawRateCw = 0.0f;     // sustained continuous camera/analog steering angular velocity (CW rad/s)
		float intentVolatility = 0.0f;   // [0..1] spikes on abrupt cuts / steering reversals to soften distant trajectory weight
		float camErrCw = 0.0f;           // WrapPi(camYaw - visualWorldHeading): true waist twist CW rad (+right, -left)
		float turnInPlaceDeltaCw = 0.0f; // predicted CW Stand_Turn target angle when camErr crosses threshold (rad)
		float moveLocalX = 0.0f;         // desired movement unit vector in actor-local X (+right, -left)
		float moveLocalY = 0.0f;         // desired movement unit vector in actor-local Y (+forward, -back)
	};

	class TrajectoryPredictor
	{
	public:
		// Predict in physical metres, then map into the animation bank's gait space.
		struct Config
		{
			float walkSpeedMps = Movement::kWalkSpeedMps;
			float crouchSpeedMps = 2.00f;
			float crouchWalkSpeedMps = 1.35f;
			float jogSpeedMps = Movement::kJogSpeedMps;
			float sprintSpeedMps = Movement::kSprintSpeedMps;
			float walkClipSpeedMps = 1.69f;
			float crouchClipSpeedMps = 1.69f;
			float jogClipSpeedMps = 3.83f;
			float sprintClipSpeedMps = 5.98f;
			float velWindowSec = 0.055f;  // crisp low-lag rolling velocity window on smooth capsule motion

			// Physics parameters synced 1:1 to SmoothMover::Config (defaults match SmoothMover::Config).
			float accelRate = 5.5f;
			float walkAccelMps2 = 6.2f;
			float maxStartAccelMps2 = 9.5f;
			float sprintAccelMps2 = 5.0f;
			float maxExitAccelMps2 = 11.0f;
			float gaitChangeDecelMps2 = 4.2f;
			float lateralFrictionRate = 8.5f;
			float maxLateralDecelMps2 = 16.5f;
			float sprintLateralFrictionRate = 5.8f;
			float sprintMaxLateralDecelMps2 = 13.0f;
			float reversalBrakeDecelMps2 = 19.5f;
			float stopDragRate = 1.9f;
			float brakeSmoothingSec = 0.0f;
			SurfaceMotion surface{};
			float stopLinearDecelMps2 = 5.0f;
			float stopSnapSpeedMps = 0.06f;
			bool  crispStops = false;
			float brakeTurnRateRadS = 3.6f;
			float exitTurnRateRadS = 7.6f;
			float startTurnRateRadS = 7.2f;
			float jogTurnRateRadS = 6.2f;
			float sprintTurnRateRadS = 5.4f;
			float yawGain = 8.0f;
			float aimDesiredBias = 0.25f;
			float yawSmoothHalfLifeSec = 0.0f;
			float accelSmoothHalfLifeSec = 0.0f;
			float inputDirHalfLifeSec = 0.0f;
			std::optional<Movement::SmoothMover::Steering> jogCurve;
			bool smoothCamera = false;
			bool resolveReversalSide = false;
			std::optional<Movement::SmoothMover::Launch> straightLaunch;
			// UE 5.8 IsMoving micro-tap hysteresis from standstill Idle (0 ms lag once already moving):
			float startTapDebounceSec = 0.025f;   // Responsive=25ms, Smooth=40ms accidental graze filter
			float idleInputExitThresh = Movement::kMoveInputDeadzone; // Matches SmoothMover/GaitSpeedResolver (0.08f) so analog sticks never slide in Stop

			[[nodiscard]] Movement::SmoothMover::Config ToMoverConfig() const noexcept
			{
				Movement::SmoothMover::Config m{};
				m.walkSpeedMps = walkSpeedMps;
				m.crouchSpeedMps = crouchSpeedMps;
				m.crouchWalkSpeedMps = crouchWalkSpeedMps;
				m.jogSpeedMps = jogSpeedMps;
				m.sprintSpeedMps = sprintSpeedMps;
				m.accelRate = accelRate;
				m.walkAccelMps2 = walkAccelMps2;
				m.maxStartAccelMps2 = maxStartAccelMps2;
				m.sprintAccelMps2 = sprintAccelMps2;
				m.maxExitAccelMps2 = maxExitAccelMps2;
				m.gaitChangeDecelMps2 = gaitChangeDecelMps2;
				m.lateralFrictionRate = lateralFrictionRate;
				m.maxLateralDecelMps2 = maxLateralDecelMps2;
				m.sprintLateralFrictionRate = sprintLateralFrictionRate;
				m.sprintMaxLateralDecelMps2 = sprintMaxLateralDecelMps2;
				m.reversalBrakeDecelMps2 = reversalBrakeDecelMps2;
				m.stopDragRate = stopDragRate;
				m.brakeSmoothingSec = brakeSmoothingSec;
				m.surface = surface;
				m.stopLinearDecelMps2 = stopLinearDecelMps2;
				m.stopSnapSpeedMps = stopSnapSpeedMps;
				m.brakeTurnRateRadS = brakeTurnRateRadS;
				m.exitTurnRateRadS = exitTurnRateRadS;
				m.startTurnRateRadS = startTurnRateRadS;
				m.jogTurnRateRadS = jogTurnRateRadS;
				m.sprintTurnRateRadS = sprintTurnRateRadS;
				m.yawGain = yawGain;
				m.aimDesiredBias = aimDesiredBias;
				m.yawSmoothHalfLifeSec = yawSmoothHalfLifeSec;
				m.jogCurve = jogCurve;
				m.smoothCamera = smoothCamera;
				m.resolveReversalSide = resolveReversalSide;
				m.straightLaunch = straightLaunch;
				m.accelSmoothHalfLifeSec = accelSmoothHalfLifeSec;
				m.inputDirHalfLifeSec = inputDirHalfLifeSec;
				return m;
			}
		};

		void Reset() noexcept
		{
			_count = 0;
			_head = 0;
			_velX = 0.0f;
			_velY = 0.0f;
			_speedXY = 0.0f;
			_lastTurnSign = -1.0f;
			_wasReversing = false;
			_sprintApproach = false;
			_walkApproach = false;
			_cameraApproach = false;
			_steerSprint = false;
			_stopFacing = {};
			_releaseTimeSec = -1.0;
			_lastPivotSec = -1.0;
			_sharpCutSinceSec = -1.0;
			_sharpCutSign = 0.0f;
			_sharpCutPeakRad = 0.0f;
			_circlingTimeSec = 0.0f;
			_circlingSign = 0.0f;
			_curveHoldSec = 0.0f;
			_discreteJogTurn = false;
			_curveHoldSign = 0;
			_wasStationaryIdle = false;
			_moveInputHeldSec = 0.0f;
			_smoothedHeadingYawRateCw = 0.0f;
			_prevCamYawRad = 0.0f;
			_hasPrevCamYaw = false;
			_smoothedCamYawRateCw = 0.0f;
			_prevLocalInputYaw = 0.0f;
			_hasPrevLocalInput = false;
			_prevDesiredYaw = 0.0f;
			_hasPrevDesiredYaw = false;
			_steerYawRateCw = 0.0f;
			_steerHoldSec = 0.0f;
			_steerGapSec = 0.0f;
			_intentVolatility = 0.0f;
			_fallbackSmoothedDirYaw = 0.0f;
			_hasFallbackSmoothedDir = false;
			_fallbackAccelX = 0.0f;
			_fallbackAccelY = 0.0f;
			_fallbackPrevVelX = 0.0f;
			_fallbackPrevVelY = 0.0f;
			_hasFallbackPrevVel = false;
			_pendingRollout = {};
			_pendingStrafeRollout = {};
		}

		// Updates capsule history, smoothed velocity, sustained 90-deg cut latch, and scalar query fields
		// (runs every frame at low cost). Call PredictFuture() afterward only when a motion-matching search
		// or Turn_180 cancellation check actually needs the 36-substep future trajectory rollout.
		void UpdateHistory(
			double         a_timeSec,
			float          a_capX,
			float          a_capY,
			float          a_headingRad,
			float          a_camYawRad,
			float          a_moveX,
			float          a_moveY,
			bool           a_sprintHeld,
			bool           a_walkMode,
			QueryFeatures& a_ioQuery,
			const Config&  a_cfg = {},
			bool           a_inReversalHint = false,
			bool           a_isCrouching = false,
			float          a_committedTurnSign = 0.0f,
			bool           a_hasAuthVel = false,
			float          a_authVelX = 0.0f,
			float          a_authVelY = 0.0f,
			float          a_speedScale = 1.0f,
			float          a_desiredPhysSpeedMps = -1.0f,
			float          a_capsuleTurnSign = 0.0f,
			float          a_simDtSec = -1.0f,
			const Movement::SmoothMover::PredictionState* a_moverState = nullptr,
			const ClipEntry* a_outgoing = nullptr) noexcept
		{
			// Reset history on large time jump or teleport.
			if (_count > 0) {
				const auto& prev = At(0);
				const double dt = a_timeSec - prev.t;
				const float  dist = FastHypot(a_capX - prev.x, a_capY - prev.y);
				if (dt < -0.05 || dt > 1.0 || dist > 2.5f) {
					Reset();
				}
			}

			const float approachX = _velX, approachY = _velY;
			Push({ a_timeSec, a_capX, a_capY, a_headingRad });

			// Compute physical capsule velocity over rolling ~55ms window, then prefer SmoothMover's
			// noiseless 0ms-lag analytical velocity when active and consistent with unobstructed capsule motion.
			Sample pastVel = SamplePast(a_timeSec - a_cfg.velWindowSec);
			const double velDt = a_timeSec - pastVel.t;
			float rawVelX = 0.0f;
			float rawVelY = 0.0f;
			float rawSpd = 0.0f;
			if (velDt > 0.01) {
				rawVelX = static_cast<float>((a_capX - pastVel.x) / velDt);
				rawVelY = static_cast<float>((a_capY - pastVel.y) / velDt);
				rawSpd = FastHypot(rawVelX, rawVelY);
			}
			if (a_hasAuthVel && std::isfinite(a_authVelX) && std::isfinite(a_authVelY)) {
				const float authSpd = FastHypot(a_authVelX, a_authVelY);
				if (velDt > 0.03 && rawSpd < authSpd * 0.50f && (authSpd - rawSpd) > 1.50f) {
					// Wall/elevator collision override: blend toward measured physical displacement so feet never skate.
					_velX = 0.5f * (a_authVelX + rawVelX);
					_velY = 0.5f * (a_authVelY + rawVelY);
				} else {
					_velX = a_authVelX;
					_velY = a_authVelY;
				}
				_speedXY = FastHypot(_velX, _velY);
			} else {
				_velX = rawVelX;
				_velY = rawVelY;
				_speedXY = rawSpd;
			}

			const bool effSprint = a_sprintHeld && !a_isCrouching;
			const float effSpeedScale = (std::isfinite(a_speedScale) && a_speedScale > 0.01f)
				? std::clamp(a_speedScale, 0.30f, 2.25f)
				: 1.0f;
			const float sprintScale = a_cfg.sprintClipSpeedMps / std::max(a_cfg.sprintSpeedMps * effSpeedScale, 0.1f);
			const float jogScale = a_cfg.jogClipSpeedMps / std::max(a_cfg.jogSpeedMps * effSpeedScale, 0.1f);
			const float walkScale = a_cfg.walkClipSpeedMps / std::max(a_cfg.walkSpeedMps * effSpeedScale, 0.1f);
			const float crouchScale = a_cfg.crouchClipSpeedMps / std::max(a_cfg.crouchSpeedMps * effSpeedScale, 0.1f);
			float mocapScale = jogScale;
			if (a_isCrouching) {
				mocapScale = crouchScale;
			} else if (effSprint) {
				mocapScale = sprintScale;
			} else if (a_walkMode) {
				mocapScale = walkScale;
			} else if (_speedXY > a_cfg.jogSpeedMps * effSpeedScale) {
				const float tSpr = std::clamp(
					(_speedXY - a_cfg.jogSpeedMps * effSpeedScale) /
					std::max(0.25f, (a_cfg.sprintSpeedMps - a_cfg.jogSpeedMps) * effSpeedScale),
					0.0f, 1.0f);
				mocapScale = jogScale + (sprintScale - jogScale) * tSpr;
			}

			float frameDt = 0.0f;
			if (a_simDtSec > 1e-4f && std::isfinite(a_simDtSec)) {
				frameDt = std::clamp(a_simDtSec, 0.004f, 0.1f);
			} else if (_count >= 2) {
				frameDt = std::clamp(static_cast<float>(At(0).t - At(1).t), 0.0f, 0.1f);
			}

			// UE 5.8 IsMoving micro-tap hysteresis: when standing still in Idle, require sustained
			// intentional input (startTapDebounceSec + shared kMoveInputDeadzone / custom exit threshold)
			// or active input with physical capsule speed >= 0.22 m/s before declaring IsMoving = true.
			// Once moving, direction flips / cuts / stops respond with 0 ms latency.
			const float mag = std::min(1.0f, FastHypot(a_moveX, a_moveY));
			const bool hasMoveInput = Movement::HasActiveMoveInput(mag);
			const float heldBeforeRelease = _moveInputHeldSec;
			bool isMoving = false;
			if (_wasStationaryIdle) {
				const bool meetsExitThresh = (a_cfg.idleInputExitThresh <= Movement::kMoveInputDeadzone)
					? hasMoveInput
					: (mag >= a_cfg.idleInputExitThresh);
				const bool movingWithInput = hasMoveInput && (_speedXY >= Movement::kMoveInputActiveSpeedMps || a_inReversalHint);
				if (meetsExitThresh || movingWithInput) {
					_moveInputHeldSec = std::min(1.0f, _moveInputHeldSec + frameDt);
					if (_moveInputHeldSec >= a_cfg.startTapDebounceSec || movingWithInput) {
						_wasStationaryIdle = false;
						isMoving = true;
					}
				} else {
					_moveInputHeldSec = 0.0f;
				}
			} else {
				if (hasMoveInput) {
					isMoving = true;
					_moveInputHeldSec = std::min(1.0f, _moveInputHeldSec + frameDt);
				} else {
					_moveInputHeldSec = 0.0f;
					if (_speedXY < 0.25f) {
						_wasStationaryIdle = true;
					}
				}
			}

			// Desired world velocity (mocap-space) from hysteresis-filtered input + camera yaw.
			float targetClipSpeed = 0.0f;
			if (isMoving) {
				if (a_desiredPhysSpeedMps >= 0.0f && std::isfinite(a_desiredPhysSpeedMps)) {
					targetClipSpeed = a_desiredPhysSpeedMps * mocapScale;
				} else {
					const float maxClipSpd = a_isCrouching ? a_cfg.crouchClipSpeedMps :
					                         (effSprint ? a_cfg.sprintClipSpeedMps :
					                         (a_walkMode ? a_cfg.walkClipSpeedMps : a_cfg.jogClipSpeedMps));
					targetClipSpeed = maxClipSpd * mag;
				}
			}
			const float cosC = std::cos(a_camYawRad);
			const float sinC = std::sin(a_camYawRad);
			float desDirX = 0.0f;
			float desDirY = 0.0f;
			float desiredWorldYaw = a_headingRad;
			if (isMoving) {
				const float invMag = 1.0f / mag;
				const float nx = a_moveX * invMag;
				const float ny = a_moveY * invMag;
				desDirX = nx * cosC + ny * sinC;
				desDirY = -nx * sinC + ny * cosC;
				desiredWorldYaw = std::atan2(desDirX, desDirY);
			}

			const float curClipSpeed = _speedXY * mocapScale;
			float velDot = 1.0f;
			float turnAngleRad = 0.0f;
			if (_speedXY > 0.45f && isMoving) {
				velDot = std::clamp((_velX * desDirX + _velY * desDirY) / _speedXY, -1.0f, 1.0f);
				turnAngleRad = std::acos(velDot);
			}
			// UE 5.8 Trj_CirclingTime equivalent: detect sustained continuous turning in one direction
			// over the last ~0.22s so fast 240-360 deg/s mouse circles stay smoothly in Loop_F without
			// false-tripping Turn_090 or Turn_180 pivots (abrupt 180/240 flicks start from straight runs).
			const Sample pastCirc = SamplePast(a_timeSec - 0.12);
			const double circDt = a_timeSec - pastCirc.t;
			const float recentAngVelCw = (circDt > 0.03)
				? std::clamp(Math::WrapPi(a_headingRad - pastCirc.heading) / static_cast<float>(circDt), -8.0f, 8.0f)
				: 0.0f;
			const float headYawAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.050f) : 1.0f;
			_smoothedHeadingYawRateCw += (recentAngVelCw - _smoothedHeadingYawRateCw) * headYawAlpha;
			if (isMoving && _speedXY > 1.20f && !a_inReversalHint && std::abs(recentAngVelCw) >= 1.80f) {
				const float cSign = (recentAngVelCw >= 0.0f) ? 1.0f : -1.0f;
				if (_circlingSign == cSign) {
					_circlingTimeSec = std::min(2.0f, _circlingTimeSec + frameDt);
				} else {
					_circlingSign = cSign;
					_circlingTimeSec = frameDt;
				}
			} else if (frameDt > 0.0f) {
				_circlingTimeSec = std::max(0.0f, _circlingTimeSec - frameDt * 3.5f);
				if (_circlingTimeSec <= 0.0f) {
					_circlingSign = 0.0f;
				}
			}
			const bool isCircling = (_circlingTimeSec >= 0.26f);

			// Sustained curve direction latch for curved-arc locomotion loops (Walk_Arc / Run_Arc):
			// requires cruising along heading (turnAngle < 43 deg, speed above curve floor) and turning
			// consistently in one direction (>= 0.65 rad/s for >= 0.20s, releasing < 0.28 rad/s) so
			// low-speed Reface_Start spinning never charges _curveHoldSec into 1-3 frame Run_Arc flickers.
			const float minCurveSpd = (a_walkMode || a_isCrouching) ? 0.85f : 1.75f;
			const float maxCurveTurnRad = isCircling ? 1.25f : 0.75f;
			if (isMoving && _speedXY > minCurveSpd && !a_inReversalHint && turnAngleRad < maxCurveTurnRad &&
			    std::abs(_smoothedHeadingYawRateCw) >= 0.65f) {
				const std::int8_t cDir = (_smoothedHeadingYawRateCw >= 0.0f) ? 1 : -1;
				if (_curveHoldSign == cDir) {
					_curveHoldSec = std::min(2.0f, _curveHoldSec + frameDt);
				} else {
					_curveHoldSign = cDir;
					_curveHoldSec = frameDt;
				}
			} else if (isMoving && _speedXY > minCurveSpd * 0.85f && turnAngleRad < maxCurveTurnRad &&
			           _curveHoldSign != 0 &&
			           (_smoothedHeadingYawRateCw * static_cast<float>(_curveHoldSign)) >= 0.28f &&
			           _curveHoldSec >= 0.20f) {
				// Hysteresis hold while curve eases gently down from 0.65 -> 0.28 rad/s.
			} else {
				_curveHoldSec = 0.0f;
				_curveHoldSign = 0;
			}
			const std::int8_t sustainedCurveDir = (_curveHoldSec >= 0.20f) ? _curveHoldSign : 0;

			const float minRevSpd = (a_isCrouching || a_walkMode) ? 1.20f : 2.30f;
			const float revDotThresh = isCircling ? -0.78f : -0.45f;
			const bool reversingNow = a_inReversalHint || (isMoving && _speedXY > minRevSpd && velDot < revDotThresh);

			const float extTurnSign = (std::abs(a_committedTurnSign) > 0.5f)
				? a_committedTurnSign
				: ((std::abs(a_capsuleTurnSign) > 0.5f) ? a_capsuleTurnSign : 0.0f);
			if (std::abs(extTurnSign) > 0.5f) {
				_lastTurnSign = (extTurnSign >= 0.0f) ? 1.0f : -1.0f;
			} else if (isMoving) {
				const float initErr = Math::WrapPi(desiredWorldYaw - a_headingRad);
				const bool keepCommittedSign =
					_wasReversing &&
					a_inReversalHint &&
					(initErr * _lastTurnSign < 0.0f) &&
					(std::abs(initErr) > 1.35f);
				if (!keepCommittedSign && std::abs(initErr) > 0.15f && std::abs(initErr) < Math::kPi - 0.12f) {
					_lastTurnSign = (initErr >= 0.0f) ? 1.0f : -1.0f;
				}
			}

			bool sustainedCut90 = false;
			const bool slowGait = a_walkMode || a_isCrouching;
			const bool responsiveCut = a_cfg.brakeSmoothingSec > 0.0f && !a_isCrouching && !effSprint;
			const bool pivot = responsiveCut && a_outgoing && a_outgoing->isTurn &&
				(a_outgoing->gait == ClipGait::kWalk || a_outgoing->gait == ClipGait::kRunTurn);
			if (pivot) _lastPivotSec = a_timeSec;
			const float minCutSpeed = slowGait ? (responsiveCut ? 0.60f : 0.85f) : 1.0f;
			if (isMoving && !reversingNow && !isCircling && _speedXY > minCutSpeed) {
				const float velYaw = std::atan2(_velX, _velY);
				const float signedTurnCw = Math::WrapPi(desiredWorldYaw - velYaw);
				const float turnSign = (signedTurnCw >= 0.0f) ? 1.0f : -1.0f;
				const float startAngle = effSprint ? 1.08f : 1.40f;
				const float keepAngle = slowGait ? 0.70f : 0.85f;
				const float minEntrySpeed = slowGait ? 0.90f : 1.40f;
				if (_sharpCutSinceSec < 0.0) {
					if (_speedXY > minEntrySpeed && turnAngleRad >= startAngle) {
						_sharpCutSinceSec = a_timeSec;
						_sharpCutSign = turnSign;
						_sharpCutPeakRad = turnAngleRad;
						// A turn out of a brake already has a debounced stop.
						// Search for the pivot before a forward loop can flash.
						sustainedCut90 = responsiveCut && a_outgoing && a_outgoing->isStop;
					}
				} else {
					if (turnSign != _sharpCutSign || turnAngleRad < keepAngle) {
						_sharpCutSinceSec = -1.0;
						_sharpCutPeakRad = 0.0f;
					} else {
						_sharpCutPeakRad = std::max(_sharpCutPeakRad, turnAngleRad);
						const double reqHoldSec = effSprint
							? ((_sharpCutPeakRad >= 1.36f) ? 0.065 : 0.105)
							: (responsiveCut ? 0.032 : 0.075);
						if ((a_timeSec - _sharpCutSinceSec) >= reqHoldSec) {
							sustainedCut90 = true;
						}
					}
				}
			} else {
				_sharpCutSinceSec = -1.0;
				_sharpCutPeakRad = 0.0f;
			}

			// Track continuous steering angular velocity (camera mouse/right-stick yaw rate + smooth
			// analog stick rotation, explicitly excluding >=20 deg discrete keyboard WASD step jumps)
			// and intent volatility (abrupt direction cuts or steering reversals).
			float steerDelta = (_hasPrevCamYaw && frameDt > 1e-4f)
				? Math::WrapPi(a_camYawRad - _prevCamYawRad) : 0.0f;
			const float rawCamStepRate = frameDt > 1e-4f ? std::clamp(steerDelta / frameDt, -6.5f, 6.5f) : 0.0f;
			_prevCamYawRad = a_camYawRad;
			_hasPrevCamYaw = true;
			const float camRateAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.045f) : 1.0f;
			_smoothedCamYawRateCw += (rawCamStepRate - _smoothedCamYawRateCw) * camRateAlpha;

			bool discreteInputJump = false;
			if (isMoving) {
				const float localInputYaw = std::atan2(a_moveX, a_moveY);
				if (_hasPrevLocalInput && frameDt > 1e-4f) {
					const float dLocal = Math::WrapPi(localInputYaw - _prevLocalInputYaw);
					if (std::abs(dLocal) > 0.35f) {
						discreteInputJump = true;
					} else {
						steerDelta += dLocal;
					}
				}
				_prevLocalInputYaw = localInputYaw;
				_hasPrevLocalInput = true;
			} else {
				_hasPrevLocalInput = false;
			}

			if (frameDt > 1e-4f) {
				_intentVolatility *= Math::ExpDecay(frameDt, 0.16f);
				if (_intentVolatility < 1e-3f) {
					_intentVolatility = 0.0f;
				}
			}
			// Free 360 movement faces the last requested travel direction. S
			// points away from the view, so a steady S release has no turn left.
			const float releaseFacing = _hasPrevDesiredYaw ? _prevDesiredYaw : a_headingRad;
			if (isMoving) {
				if (_hasPrevDesiredYaw) {
					const float dDes = std::abs(Math::WrapPi(desiredWorldYaw - _prevDesiredYaw));
					if (dDes > 0.45f) {
						const float bump = std::clamp((dDes - 0.30f) / 1.25f, 0.35f, 1.0f);
						_intentVolatility = std::min(1.0f, std::max(_intentVolatility, bump));
					}
				}
				_prevDesiredYaw = desiredWorldYaw;
				_hasPrevDesiredYaw = true;
			} else {
				_hasPrevDesiredYaw = false;
			}

			// Input can arrive less frequently than simulation ticks. Group repeated
			// yaw samples with the next delta before clamping its rate. Keep the raw
			// sign for immediate reversal detection and never defer discrete cuts.
			constexpr float kMaxSteerGapSec = 0.034f;
			const float rawSteerRate = frameDt > 1e-4f ? steerDelta / frameDt : 0.0f;
			const bool reversingSteering = (rawSteerRate * _steerYawRateCw < -0.10f) && (std::abs(rawSteerRate) >= 0.25f);
			if (!isMoving || reversingNow || discreteInputJump) {
				_steerYawRateCw = 0.0f;
				_steerHoldSec = 0.0f;
				_steerGapSec = 0.0f;
			} else if (std::abs(rawSteerRate) < 0.20f) {
				_steerGapSec = std::min(0.080f, _steerGapSec + frameDt);
				if (_steerGapSec > kMaxSteerGapSec && _steerYawRateCw != 0.0f) {
					// After the short grace period, settle within the existing 80 ms stop budget.
					const float decayDt = std::min(frameDt, _steerGapSec - kMaxSteerGapSec);
					_steerYawRateCw *= Math::ExpDecay(decayDt, 0.012f);
					_steerHoldSec = std::max(0.0f, _steerHoldSec - decayDt * 6.0f);
					if (std::abs(_steerYawRateCw) < 0.10f || _steerGapSec >= 0.080f) {
						_steerYawRateCw = 0.0f;
						_steerHoldSec = 0.0f;
					}
				}
			} else {
				const float sampleDt = frameDt + (_steerHoldSec > 0.0f && _steerGapSec <= kMaxSteerGapSec ? _steerGapSec : 0.0f);
				const float steerRate = std::clamp(steerDelta / sampleDt, -6.5f, 6.5f);
				_steerGapSec = 0.0f;
				if (reversingSteering) {
					_steerYawRateCw = steerRate * 0.50f;
					_steerHoldSec = frameDt;
					_intentVolatility = std::min(1.0f, std::max(_intentVolatility, 0.65f));
				} else {
					_steerYawRateCw += (steerRate - _steerYawRateCw) * Math::ExpAlpha(sampleDt, 0.040f);
					_steerHoldSec = std::min(2.0f, _steerHoldSec + sampleDt);
				}
			}
			const float steerConf = Math::Smoothstep(0.03f, 0.11f, _steerHoldSec);
			const float extrapSteerRateCw = std::clamp(_steerYawRateCw, -4.0f, 4.0f) * steerConf;

			// A series of discrete jog turns can sustain body yaw even when the
			// mover needs its fast response. Keep the running stride and procedural
			// lean until actual continuous camera or stick steering resumes.
			if (!a_cfg.jogCurve || !isMoving || effSprint || a_walkMode || a_isCrouching || _steerHoldSec >= 0.16f) {
				_discreteJogTurn = false;
			} else if (discreteInputJump) {
				_discreteJogTurn = true;
			}

			// Also unlock sustainedCurveDir briskly (~0.20-0.24s instead of waiting ~0.47s for the
			// 120ms heading-window + 50ms EMA + 200ms hold stack) once active continuous camera/stick
			// steering and live heading rotation agree in sign and have settled near steady curve rate
			// (avoids Wide -> Small arc ramp-up hopping on fast 150-340 deg/s curves).
			std::int8_t effSustainedCurveDir = _discreteJogTurn ? 0 : sustainedCurveDir;
			const float maxSteerCurveTurnRad =
				(isCircling || (_steerHoldSec >= 0.14f && std::abs(_steerYawRateCw) >= 1.80f)) ? 1.25f : 0.75f;
			if (effSustainedCurveDir == 0 &&
			    isMoving && _speedXY > minCurveSpd && !a_inReversalHint && turnAngleRad < maxSteerCurveTurnRad &&
			    _steerHoldSec >= 0.16f && std::abs(_steerYawRateCw) >= 0.65f) {
				const std::int8_t steerSign = (_steerYawRateCw >= 0.0f) ? 1 : -1;
				// During a camera pan, heading intentionally trails the bend of
				// the path. Still require actual rotation toward the requested arc.
				const bool cameraPan = a_cfg.smoothCamera && !effSprint &&
					_smoothedCamYawRateCw * steerSign > 0.5f;
				const float minSteadyHeadRate = std::max(0.55f,
					(cameraPan ? 0.42f : 0.70f) * std::min(std::abs(_steerYawRateCw), 2.5f));
				if ((_smoothedHeadingYawRateCw * static_cast<float>(steerSign)) >= minSteadyHeadRate) {
					effSustainedCurveDir = steerSign;
				}
			}

			// Maintain lightweight fallback C1/C2 kinematic state when no live SmoothMover snapshot is supplied.
			if (frameDt > 1e-4f && _hasFallbackPrevVel) {
				const float rawAx = std::clamp((_velX - _fallbackPrevVelX) / frameDt, -40.0f, 40.0f);
				const float rawAy = std::clamp((_velY - _fallbackPrevVelY) / frameDt, -40.0f, 40.0f);
				if (a_cfg.accelSmoothHalfLifeSec > 1e-4f) {
					const float aa = Math::ExpAlpha(frameDt, a_cfg.accelSmoothHalfLifeSec, 1e-4f);
					_fallbackAccelX += (rawAx - _fallbackAccelX) * aa;
					_fallbackAccelY += (rawAy - _fallbackAccelY) * aa;
				} else {
					_fallbackAccelX = rawAx;
					_fallbackAccelY = rawAy;
				}
			} else {
				_fallbackAccelX = 0.0f;
				_fallbackAccelY = 0.0f;
			}
			_fallbackPrevVelX = _velX;
			_fallbackPrevVelY = _velY;
			_hasFallbackPrevVel = true;

			if (isMoving) {
				if (a_cfg.inputDirHalfLifeSec > 1e-4f && _speedXY > 1.0f && !reversingNow && _hasFallbackSmoothedDir && frameDt > 1e-4f) {
					const float dYaw = Math::WrapPi(desiredWorldYaw - _fallbackSmoothedDirYaw);
					if (std::abs(dYaw) < 2.00f) {
						_fallbackSmoothedDirYaw = Math::Wrap2Pi(
							_fallbackSmoothedDirYaw + dYaw * Math::ExpAlpha(frameDt, a_cfg.inputDirHalfLifeSec, 1e-4f));
					} else {
						_fallbackSmoothedDirYaw = desiredWorldYaw;
					}
				} else {
					_fallbackSmoothedDirYaw = desiredWorldYaw;
					_hasFallbackSmoothedDir = true;
				}
			} else {
				_hasFallbackSmoothedDir = false;
			}

			Movement::SmoothMover::PredictionState rolloutMoverState{};
			if (a_moverState && a_moverState->valid) {
				rolloutMoverState = *a_moverState;
			} else {
				rolloutMoverState.valid = true;
				rolloutMoverState.smoothedAccelX = _fallbackAccelX;
				rolloutMoverState.smoothedAccelY = _fallbackAccelY;
				rolloutMoverState.hasSmoothedDir = _hasFallbackSmoothedDir;
				rolloutMoverState.previousDesiredYaw = desiredWorldYaw;
				rolloutMoverState.smoothedDirYaw = _fallbackSmoothedDirYaw;
				rolloutMoverState.turnSign = _lastTurnSign;
				rolloutMoverState.activeTurnSign = extTurnSign;
				rolloutMoverState.prevYawVel = _smoothedHeadingYawRateCw;
				rolloutMoverState.smoothedYawVel = _smoothedHeadingYawRateCw;
				rolloutMoverState.circlingTimeSec = _circlingTimeSec;
				rolloutMoverState.circlingSign = _circlingSign;
				rolloutMoverState.inReversalPivot = reversingNow;
				rolloutMoverState.reversalTargetYaw = desiredWorldYaw;
				rolloutMoverState.reversalPivotElapsed = 0.0f;
			}

			// Cache lightweight parameters for deferred PredictFuture() rollout (shared SmoothMover physics).
			_pendingRollout = {
				.timeSec = a_timeSec,
				.capX = a_capX,
				.capY = a_capY,
				.headingRad = a_headingRad,
				.camYawRad = a_camYawRad,
				.moveX = isMoving ? a_moveX : 0.0f,
				.moveY = isMoving ? a_moveY : 0.0f,
				.mocapScale = mocapScale,
				.speedScale = effSpeedScale,
				.desiredPhysSpeedMps = a_desiredPhysSpeedMps,
				.extrapSteerRateCw = extrapSteerRateCw,
				// Once heading and steering agree, a short decay underpredicts the
				// bend enough to alternate between a straight stride and a bank.
				.steerHalfLifeSec = 0.65f + (effSustainedCurveDir * extrapSteerRateCw > 0.0f
					? 1.35f * Math::Smoothstep(0.16f, 0.40f, _steerHoldSec) * (1.0f - _intentVolatility)
					: 0.0f),
				.effSprint = effSprint,
				.walkMode = a_walkMode,
				.isCrouching = a_isCrouching,
				.isMoving = isMoving,
				.reversingNow = reversingNow,
				.moverState = rolloutMoverState,
				.cfg = a_cfg,
				.valid = true,
			};

			a_ioQuery.smoothedSpeedXY = curClipSpeed;
			a_ioQuery.actualSpeedXY = _speedXY;
			a_ioQuery.desiredSpeedXY = targetClipSpeed;
			a_ioQuery.speedScale = effSpeedScale;
			a_ioQuery.turnAngleRad = turnAngleRad;
			a_ioQuery.sustainedCut90 = sustainedCut90;
			a_ioQuery.preparingWalkCut = responsiveCut && a_walkMode && _sharpCutSinceSec >= 0.0 && !sustainedCut90;
			// Neutral input clears the mover's camera lag immediately. Keep
			// the braking stride on the hips until its orientation warp fades,
			// or the residual correction swings the torso past the stop.
			_cameraApproach = a_cfg.smoothCamera && !effSprint && !a_isCrouching &&
				(hasMoveInput ? std::abs(rolloutMoverState.camera.facingLag) > 1e-4f :
					_cameraApproach && _speedXY > 0.25f);
			// The game can drop sprint near the plant. Keep steering until
			// the turn hands off, without forcing sprint speed or filtering input.
			_steerSprint = a_cfg.smoothCamera && hasMoveInput && !a_isCrouching && !a_walkMode &&
				(effSprint || (_steerSprint && a_outgoing && a_outgoing->isTurn));
			a_ioQuery.steerSprint = _steerSprint;
			a_ioQuery.cameraSteering = _cameraApproach || _steerSprint;
			a_ioQuery.sprintHeld = effSprint;
			// Stop matching runs after the release debounce. A sprint can be
			// down to jogging speed by then, even with both keys released.
			if (hasMoveInput || (_speedXY < 0.25f && heldBeforeRelease == 0.0f)) {
				_sprintApproach = hasMoveInput && effSprint && _speedXY > a_cfg.jogSpeedMps * effSpeedScale;
			}
			a_ioQuery.brakingFromSprint = !hasMoveInput && _sprintApproach;
			if (hasMoveInput || a_isCrouching || effSprint || _sprintApproach) {
				_stopFacing = {};
			} else if (heldBeforeRelease >= 0.16f) {
				// Capture once, before the release debounce loses the approach speed
				// and turn rate. A key swap or short tap must not launch a long turn.
				_releaseTimeSec = a_timeSec;
				const bool useApproach = _speedXY < 0.45f * effSpeedScale;
				const float vx = useApproach ? approachX : _velX, vy = useApproach ? approachY : _velY;
				// A reversal can already have advanced the capsule on this release
				// tick. Choose the brake from the last held pose. StopRotation then
				// subtracts the heading already covered before the new clip starts.
				const float approachHeading = pivot && a_outgoing->isTurn180 && _count > 1 ?
					At(1).heading : a_headingRad;
				_stopFacing = (pivot || FastHypot(vx, vy) >= 0.45f * effSpeedScale) ?
					StopFacing::Predict(approachHeading, releaseFacing, vx, vy,
						_smoothedHeadingYawRateCw, _smoothedCamYawRateCw,
						_wasReversing ? _lastTurnSign : 0.0f, pivot ? a_outgoing : nullptr) : StopFacing{};
				// Once the camera has stopped, finish the remaining angle toward
				// the last movement vector. A new pan during braking cannot steer it.
				const float remaining = Math::WrapPi(releaseFacing - approachHeading);
				if (_cameraApproach && !pivot && _stopFacing.style == StopStyle::kForward &&
				    std::abs(_smoothedCamYawRateCw) < 0.20f && std::abs(remaining) < 0.60f &&
				    remaining * _smoothedHeadingYawRateCw > 0.0f) {
					_stopFacing = { .coastCw = remaining, .turnCw = remaining,
						.releaseHeading = approachHeading, .cameraBrake = true };
				}
				// The first loop can still carry the pivot's yaw. Finish at the
				// requested heading instead of coasting past it on release.
				if (responsiveCut && _lastPivotSec >= 0.0 && a_timeSec - _lastPivotSec <= 0.15 &&
				    a_outgoing && (pivot || (a_outgoing->isLoop && !a_outgoing->isArcLoop)) &&
				    _stopFacing.style == StopStyle::kForward && std::abs(_smoothedCamYawRateCw) < 0.20f &&
				    std::abs(Math::WrapPi(releaseFacing - a_headingRad)) < 0.45f) {
					_stopFacing = { .turnCw = Math::WrapPi(releaseFacing - a_headingRad),
						.releaseHeading = a_headingRad, .fromTurn = true };
				}
				_lastPivotSec = -1.0;
			} else if (_speedXY < 0.25f * effSpeedScale && a_timeSec - _releaseTimeSec > 0.12) {
				// A Snappy walk can reach rest before release confirmation.
				// Expire this request well before the selected clip settles.
				_stopFacing = {};
			} else if (_stopFacing.coastCw != 0.0f) {
				// The driver has already carried this part of the angular momentum
				// through the neutral-input debounce. Do not apply it twice on entry.
				_stopFacing.coastCw -= _stopFacing.Coast(frameDt);
			}
			a_ioQuery.stopFacing = _stopFacing;
			// Both an upright jog brake and an ordinary walk can select the
			// same Walk_Stop asset. Keep the approach gait through the entire
			// stop, including releases between foot plants at zero native speed.
			if (hasMoveInput || a_isCrouching)
				_walkApproach = hasMoveInput && a_walkMode && !a_isCrouching && !effSprint;
			a_ioQuery.walkMode = a_walkMode || _walkApproach;
			a_ioQuery.walkSupport = -1;
			a_ioQuery.isCrouching = a_isCrouching;
			a_ioQuery.inReversal = reversingNow;
			a_ioQuery.isCircling = isCircling;
			a_ioQuery.sustainedCurveDir = effSustainedCurveDir;
			a_ioQuery.isMoving = isMoving;
			a_ioQuery.headingYawRateCw = _smoothedHeadingYawRateCw;
			a_ioQuery.camYawRateCw = _smoothedCamYawRateCw;
			a_ioQuery.steerYawRateCw = extrapSteerRateCw;
			a_ioQuery.intentVolatility = _intentVolatility;
			a_ioQuery.turnDirHint = reversingNow ? ((_lastTurnSign >= 0.0f) ? 1 : -1) : 0;
			a_ioQuery.capsuleTurnDir = (std::abs(extTurnSign) > 0.5f) ? ((extTurnSign >= 0.0f) ? 1 : -1) : 0;
			// Walking can select Turn_180 below the mover's jog pivot threshold.
			if (!reversingNow && a_cfg.resolveReversalSide && a_walkMode && !a_isCrouching &&
			    isMoving && turnAngleRad >= 1.85f)
				a_ioQuery.turnDirHint = a_ioQuery.capsuleTurnDir;
			a_ioQuery.crispStops = a_cfg.crispStops;
			a_ioQuery.springStops = a_cfg.brakeSmoothingSec > 0.0f && !a_isCrouching;
			a_ioQuery.profileWalkSpeedMps = a_cfg.walkSpeedMps;
			a_ioQuery.profileJogSpeedMps = a_cfg.jogSpeedMps;
			a_ioQuery.profileSprintSpeedMps = a_cfg.sprintSpeedMps;
			a_ioQuery.walkClipSpeedMps = a_cfg.walkClipSpeedMps;
			a_ioQuery.jogClipSpeedMps = a_cfg.jogClipSpeedMps;
			if (a_ioQuery.springStops && !isMoving && targetClipSpeed < 0.15f) {
				const auto brake = rolloutMoverState.brake.tau > 0.0f ? rolloutMoverState.brake :
					Movement::BrakeSpring::Begin(
						_speedXY, std::clamp(effSpeedScale, 0.55f, 1.65f), a_cfg.brakeSmoothingSec,
						a_cfg.jogSpeedMps, a_cfg.sprintSpeedMps, a_cfg.surface.brake);
				a_ioQuery.predictedStopDistM = brake.DistanceLeft();
				a_ioQuery.predictedStopTimeSec = brake.TimeLeft();
			} else if (!isMoving && targetClipSpeed < 0.15f) {
				const StopBrakingParams bp{
					.speedMps = _speedXY,
					.speedScale = effSpeedScale,
					.stopDragRate = a_cfg.stopDragRate,
					.stopLinearDecelMps2 = a_cfg.stopLinearDecelMps2,
					.combatStrafeMode = false,
					.isCrouching = a_isCrouching,
					.discreteDtSec = (frameDt > 1e-4f) ? std::clamp(frameDt, 0.004f, 0.050f) : (1.0f / 60.0f),
				};
				a_ioQuery.predictedStopDistM = StopDistanceMatcher::PredictRemainingStopDistM(bp);
				a_ioQuery.predictedStopTimeSec = StopDistanceMatcher::PredictRemainingStopTimeSec(bp);
			} else {
				a_ioQuery.predictedStopDistM = -1.0f;
				a_ioQuery.predictedStopTimeSec = -1.0f;
			}
			_wasReversing = reversingNow;
		}

		// Populates past (-0.2s) and future (+0.2s, +0.4s, +0.6s, +1.0s) trajectory points on a_ioQuery
		// by simulating a cloned SmoothMover with hoisted exp() factors and decay-guarded steering-rate
		// curve extrapolation, guaranteeing 1:1 agreement with live movement physics.
		void PredictFuture(QueryFeatures& a_ioQuery) const noexcept
		{
			if (!_pendingRollout.valid) {
				return;
			}
			const auto& p = _pendingRollout;
			const float cosH = std::cos(p.headingRad);
			const float sinH = std::sin(p.headingRad);

			// 1. Past trajectory point (-0.2s) from recorded capsule history (in mocap-speed scale).
			const Sample past02 = SamplePast(p.timeSec + kTrajOffsetsSec[0]);
			Math::WorldDeltaToActorLocal(
				(past02.x - p.capX) * p.mocapScale,
				(past02.y - p.capY) * p.mocapScale,
				cosH, sinH,
				a_ioQuery.trajPosXY[0][0],
				a_ioQuery.trajPosXY[0][1]);
			Math::WorldDeltaToActorLocal(
				std::sin(past02.heading), std::cos(past02.heading),
				cosH, sinH,
				a_ioQuery.trajDirXY[0][0], a_ioQuery.trajDirXY[0][1]);

			// 2. Simulate future trajectory (+0.2s, +0.4s, +0.6s, +1.0s) using exact SmoothMover
			//    physics at 60 Hz substeps with loop-invariant exp() factors hoisted outside the loop.
			constexpr float kStep = 1.0f / 60.0f;
			auto moverCfg = p.cfg.ToMoverConfig();
			// The rollout rotates the camera for both input sources. A stick
			// turning against a fixed view must keep its direct steering response.
			if (!p.effSprint && std::abs(p.moverState.camera.travelLag) < 1e-5f &&
			    std::abs(p.moverState.camera.facingLag) < 1e-5f)
				moverCfg.smoothCamera = false;
			const Movement::SmoothMover::StepExpFactors preExp =
				Movement::SmoothMover::StepExpFactors::Make(kStep, moverCfg);

			Movement::SmoothMover sim;
			sim.RestorePredictionState(_velX, _velY, p.moverState);

			const bool  extrapCurve = p.isMoving && !p.reversingNow && (std::abs(p.extrapSteerRateCw) > 0.12f);
			const float steerDecayStep = extrapCurve ? Math::ExpDecay(kStep, p.steerHalfLifeSec) : 1.0f;
			float       curSteerRate = extrapCurve ? p.extrapSteerRateCw : 0.0f;

			float simX = 0.0f;
			float simY = 0.0f;
			float simHeading = p.headingRad;
			float simCamYaw = p.camYawRad;
			const float simMoveX = p.isMoving ? p.moveX : 0.0f;
			const float simMoveY = p.isMoving ? p.moveY : 0.0f;

			float simT = 0.0f;
			for (std::uint32_t s = 1; s < kMmdbTrajSamples; ++s) {
				const float targetT = kTrajOffsetsSec[s];
				while (simT + 1e-4f < targetT) {
					const float dt = std::min(kStep, targetT - simT);
					if (extrapCurve) {
						simCamYaw = Math::Wrap2Pi(simCamYaw + curSteerRate * dt);
						curSteerRate *= steerDecayStep;
					}
					const auto stepOut = sim.StepPrecomputed(
						simMoveX, simMoveY,
						p.effSprint, p.walkMode,
						simCamYaw, simHeading,
						dt, &preExp, moverCfg,
						p.isCrouching, {},
						p.speedScale, p.desiredPhysSpeedMps);
					simX += stepOut.velX * dt;
					simY += stepOut.velY * dt;
					simHeading = Math::Wrap2Pi(simHeading + stepOut.yawVelRadS * dt);
					simT += dt;
				}
				Math::WorldDeltaToActorLocal(
					simX * p.mocapScale, simY * p.mocapScale,
					cosH, sinH,
					a_ioQuery.trajPosXY[s][0], a_ioQuery.trajPosXY[s][1]);
				// Before a clip is chosen, estimate its facing curve. Travel
				// still follows the independent physical braking rollout.
				const auto& facing = a_ioQuery.stopFacing;
				float predictedHeading = simHeading;
				if (facing.turnCw != 0.0f || facing.coastCw != 0.0f) {
					const float fraction = facing.turnCw == 0.0f ? 0.0f :
						Math::Smoothstep(0.06f, std::abs(facing.turnCw) > 2.35f ? 0.92f : 0.60f, targetT);
					predictedHeading += facing.AngleAt(targetT, fraction);
				}
				Math::WorldDeltaToActorLocal(
					std::sin(predictedHeading), std::cos(predictedHeading),
					cosH, sinH,
					a_ioQuery.trajDirXY[s][0], a_ioQuery.trajDirXY[s][1]);
			}
		}

		// Exact retargeted UE 5.8 GASP M_Neutral directional speeds (m/s) for 8-way combat strafing.
		[[nodiscard]] static float StrafeClipSpeedForDir(
			bool  a_isCrouching,
			bool  a_effSprint,
			bool  a_walkOrAds,
			float a_moveLocalY) noexcept
		{
			if (a_effSprint && !a_isCrouching && a_moveLocalY > 0.25f) {
				return 7.16f;
			}
			const float fwd = a_isCrouching ? 2.30f : (a_walkOrAds ? 2.05f : 5.11f);
			const float side = a_isCrouching ? 2.05f : (a_walkOrAds ? 1.84f : 3.58f);
			const float back = a_isCrouching ? 1.84f : (a_walkOrAds ? 1.53f : 3.07f);
			const float y = std::clamp(a_moveLocalY, -1.0f, 1.0f);
			if (y >= 0.0f) {
				const float t = std::clamp(y / 0.7071f, 0.0f, 1.0f);
				return side + (fwd - side) * t;
			}
			const float t = std::clamp(-y / 0.7071f, 0.0f, 1.0f);
			return side + (back - side) * t;
		}

		// Updates capsule history, heading turn rate, and 8-way camera-facing strafe query features
		// for Weapon-Drawn / Combat Lower-Body mode. Call PredictFutureStrafe() when searching.
		void UpdateHistoryStrafe(
			double         a_timeSec,
			float          a_capX,
			float          a_capY,
			float          a_headingRad,
			float          a_camYawRad,
			float          a_moveX,
			float          a_moveY,
			bool           a_sprintHeld,
			bool           a_walkMode,
			QueryFeatures& a_ioQuery,
			const Config&  a_cfg = {},
			bool           a_isCrouching = false,
			bool           a_hasNativeSpeed = false,
			float          a_nativeSpeedMps = 0.0f,
			float          a_offsetRootYawCw = 0.0f,
			bool           a_hasAuthVel = false,
			float          a_authVelX = 0.0f,
			float          a_authVelY = 0.0f,
			float          a_simDtSec = -1.0f) noexcept
		{
			if (_count > 0) {
				const auto& prev = At(0);
				const double dt = a_timeSec - prev.t;
				const float  dist = FastHypot(a_capX - prev.x, a_capY - prev.y);
				if (dt < -0.05 || dt > 1.0 || dist > 2.5f) {
					Reset();
				}
			}

			const float visualHeadingRad = Math::Wrap2Pi(a_headingRad + a_offsetRootYawCw);
			Push({ a_timeSec, a_capX, a_capY, visualHeadingRad });

			const Sample pastVel = SamplePast(a_timeSec - a_cfg.velWindowSec);
			const double velDt = a_timeSec - pastVel.t;
			float rawVelX = 0.0f;
			float rawVelY = 0.0f;
			float rawSpd = 0.0f;
			if (velDt > 0.01) {
				rawVelX = static_cast<float>((a_capX - pastVel.x) / velDt);
				rawVelY = static_cast<float>((a_capY - pastVel.y) / velDt);
				rawSpd = FastHypot(rawVelX, rawVelY);
			}
			if (a_hasAuthVel && std::isfinite(a_authVelX) && std::isfinite(a_authVelY)) {
				const float authSpd = FastHypot(a_authVelX, a_authVelY);
				if (velDt > 0.03 && rawSpd < authSpd * 0.50f && (authSpd - rawSpd) > 1.50f) {
					_velX = 0.5f * (a_authVelX + rawVelX);
					_velY = 0.5f * (a_authVelY + rawVelY);
				} else {
					_velX = a_authVelX;
					_velY = a_authVelY;
				}
				_speedXY = FastHypot(_velX, _velY);
			} else {
				_velX = rawVelX;
				_velY = rawVelY;
				_speedXY = rawSpd;
			}

			float frameDt = 0.0f;
			if (a_simDtSec > 1e-4f && std::isfinite(a_simDtSec)) {
				frameDt = std::clamp(a_simDtSec, 0.004f, 0.1f);
			} else if (_count >= 2) {
				frameDt = std::clamp(static_cast<float>(At(0).t - At(1).t), 0.0f, 0.1f);
			}

			// Measure smoothed clockwise visual heading yaw rate AND live camera yaw rate.
			const Sample pastYaw = SamplePast(a_timeSec - 0.09);
			const double yawDt = a_timeSec - pastYaw.t;
			float rawYawRateCw = 0.0f;
			if (yawDt > 0.02) {
				rawYawRateCw = Math::WrapPi(visualHeadingRad - pastYaw.heading) / static_cast<float>(yawDt);
				rawYawRateCw = std::clamp(rawYawRateCw, -8.0f, 8.0f);
			}
			const float yawAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.05f) : 1.0f;
			_smoothedHeadingYawRateCw += (rawYawRateCw - _smoothedHeadingYawRateCw) * yawAlpha;

			float rawCamRateCw = 0.0f;
			if (_hasPrevCamYaw && frameDt > 1e-4f) {
				rawCamRateCw = std::clamp(Math::WrapPi(a_camYawRad - _prevCamYawRad) / frameDt, -10.0f, 10.0f);
			}
			_prevCamYawRad = a_camYawRad;
			_hasPrevCamYaw = true;
			const float camAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.045f) : 1.0f;
			_smoothedCamYawRateCw += (rawCamRateCw - _smoothedCamYawRateCw) * camAlpha;

			// Micro-tap hysteresis from standstill Idle (0 ms latency once already moving).
			const float mag = std::min(1.0f, FastHypot(a_moveX, a_moveY));
			const bool hasMoveInput = Movement::HasActiveMoveInput(mag);
			bool isMoving = false;
			if (_wasStationaryIdle) {
				const bool meetsExitThresh = (a_cfg.idleInputExitThresh <= Movement::kMoveInputDeadzone)
					? hasMoveInput
					: (mag >= a_cfg.idleInputExitThresh);
				const bool movingWithInput = hasMoveInput && (_speedXY >= Movement::kMoveInputActiveSpeedMps);
				if (meetsExitThresh || movingWithInput) {
					_moveInputHeldSec = std::min(1.0f, _moveInputHeldSec + frameDt);
					if (_moveInputHeldSec >= a_cfg.startTapDebounceSec || movingWithInput) {
						_wasStationaryIdle = false;
						isMoving = true;
					}
				} else {
					_moveInputHeldSec = 0.0f;
				}
			} else {
				if (hasMoveInput) {
					isMoving = true;
					_moveInputHeldSec = std::min(1.0f, _moveInputHeldSec + frameDt);
				} else {
					_moveInputHeldSec = 0.0f;
					if (_speedXY < 0.25f) {
						_wasStationaryIdle = true;
					}
				}
			}

			const float cosC = std::cos(a_camYawRad);
			const float sinC = std::sin(a_camYawRad);
			const float cosH = std::cos(visualHeadingRad);
			const float sinH = std::sin(visualHeadingRad);
			float desDirX = 0.0f;
			float desDirY = 0.0f;
			float moveLocalX = 0.0f;
			float moveLocalY = 0.0f;
			if (isMoving) {
				const float invMag = 1.0f / mag;
				const float nx = a_moveX * invMag;
				const float ny = a_moveY * invMag;
				desDirX = nx * cosC + ny * sinC;
				desDirY = -nx * sinC + ny * cosC;
				Math::WorldDeltaToActorLocal(desDirX, desDirY, cosH, sinH, moveLocalX, moveLocalY);
			}

			// Detect ADS / Walk vs Hipfire Run vs Forward Sprint.
			// Starfield's live `Speed` graph var drops immediately to ~1.5-2.2 m/s on ADS / heavy walk,
			// scaled proportionally when a slower conditional pack is active.
			const float jogRatio = std::clamp(a_cfg.jogClipSpeedMps / 3.83f, 0.35f, 1.50f);
			const float walkRatio = std::clamp(a_cfg.walkClipSpeedMps / 1.69f, 0.35f, 1.50f);
			const float crouchRatio = std::clamp(a_cfg.crouchClipSpeedMps / 1.69f, 0.35f, 1.50f);
			const float sprintRatio = std::clamp(a_cfg.sprintClipSpeedMps / 5.98f, 0.35f, 1.50f);
			const bool effSprint = !a_isCrouching && a_sprintHeld && isMoving && (moveLocalY > 0.25f);
			const bool nativeSlow = a_hasNativeSpeed && (a_nativeSpeedMps > 0.10f) && (a_nativeSpeedMps <= 2.45f * jogRatio);
			const bool walkOrAds = !a_isCrouching && !effSprint &&
			                       (a_walkMode || (isMoving && mag < 0.55f) || nativeSlow);

			float refDirY = 1.0f;
			if (isMoving) {
				refDirY = moveLocalY;
			} else if (_speedXY > 0.25f) {
				float velLocalX = 0.0f;
				float velLocalY = 0.0f;
				Math::WorldDeltaToActorLocal(_velX / _speedXY, _velY / _speedXY, cosH, sinH, velLocalX, velLocalY);
				refDirY = velLocalY;
			}

			const float strafeRatio = a_isCrouching ? crouchRatio : (effSprint ? sprintRatio : (walkOrAds ? walkRatio : jogRatio));
			const float dirClipSpeed = StrafeClipSpeedForDir(a_isCrouching, effSprint, walkOrAds, refDirY) * strafeRatio;
			const float defaultPhysFwd = (a_isCrouching ? 2.05f : (effSprint ? 6.35f : (walkOrAds ? 1.80f : 4.55f))) * strafeRatio;
			const float defaultPhysDir = defaultPhysFwd * (dirClipSpeed / std::max(0.5f, StrafeClipSpeedForDir(a_isCrouching, effSprint, walkOrAds, 1.0f) * strafeRatio));
			const float physRefSpeed = (isMoving && a_hasNativeSpeed && a_nativeSpeedMps >= 0.65f)
				? a_nativeSpeedMps
				: defaultPhysDir;
			const float mocapScale = std::clamp(dirClipSpeed / std::max(0.45f, physRefSpeed), 0.80f, 1.35f);

			const float targetClipSpeed = isMoving ? (dirClipSpeed * (walkOrAds && mag < 0.55f ? std::max(0.65f, mag / 0.55f) : mag)) : 0.0f;
			const float curClipSpeed = _speedXY * mocapScale;

			float velDot = 1.0f;
			float turnAngleRad = 0.0f;
			if (_speedXY > 0.45f && isMoving) {
				velDot = std::clamp((_velX * desDirX + _velY * desDirY) / _speedXY, -1.0f, 1.0f);
				turnAngleRad = std::acos(velDot);
			}
			const float minPivotSpd = (a_isCrouching || walkOrAds) ? 1.05f : 1.45f;
			const bool strafeReversal = isMoving && (_speedXY >= minPivotSpd) && (velDot < -0.50f);
			const float minCutSpd = (a_isCrouching || walkOrAds) ? 1.00f : 1.45f;
			const bool strafeCut90 = isMoving && !strafeReversal && (_speedXY >= minCutSpd) &&
			                         (velDot >= -0.50f && velDot <= 0.35f);

			// Stationary Turn-In-Place target: driven strictly by true world-space yaw gap between
			// where our feet face (`visualHeadingRad`) and where the camera aims (`a_camYawRad`),
			// plus a forward lead from live mouse velocity `_smoothedCamYawRateCw`.
			// Completely immune to Starfield's -27 deg capsule counter-windup AND zero-lag on stop.
			// Also respects OffsetRootBoneController::kMaxCombatComFromCapRad (+-52 deg around
			// capsule heading): once visual feet are already pinned against the +-52 deg capsule
			// envelope with < 17 deg of reachable headroom remaining, never re-trigger Stand_Turn
			// in an infinite stepping-in-place loop against a stationary off-axis capsule.
			constexpr float kMaxComFromCap = 0.91f;
			constexpr float kMinTurnHeadroom = 0.30f;
			const float offsetWrapped = Math::WrapPi(a_offsetRootYawCw);
			const float capCamErrCw = Math::WrapPi(a_camYawRad - a_headingRad);
			const float camErrCw = Math::WrapPi(a_camYawRad - visualHeadingRad);
			const float camErrSign = (camErrCw >= 0.0f) ? 1.0f : -1.0f;
			const float wallRoomRad = kMaxComFromCap - (offsetWrapped * camErrSign);
			const bool  capsuleTurningTowardCam = (_smoothedHeadingYawRateCw * camErrSign) >= 0.35f;
			float turnInPlaceDeltaCw = 0.0f;
			if (!isMoving && _speedXY < 0.30f) {
				const bool hasReachableHeadroom = capsuleTurningTowardCam || (wallRoomRad >= kMinTurnHeadroom);
				const bool sameDirSpin = (camErrCw * _smoothedCamYawRateCw > 0.0f);
				// Also trigger a clean Stand_Turn_045 when Starfield's capsule has already rotated >= 26 deg
				// past our planted visual feet toward cameraYaw (e.g. a slow 28-31 deg lowered-weapon turn
				// past Starfield's ~25 deg native Turn-In-Place threshold) so feet step instead of gliding.
				const bool capsuleRotatedPastFeet =
					(std::abs(offsetWrapped) >= 0.45f) &&
					(camErrCw * offsetWrapped < 0.0f) &&
					(std::abs(camErrCw) >= 0.45f);
				const bool triggerTurn = hasReachableHeadroom && (
					(std::abs(camErrCw) >= 0.56f) ||
					capsuleRotatedPastFeet ||
					(sameDirSpin && std::abs(camErrCw) >= 0.45f && std::abs(_smoothedCamYawRateCw) >= 1.50f) ||
					(sameDirSpin && std::abs(camErrCw) >= 0.15f && std::abs(_smoothedCamYawRateCw) >= 3.20f));
				if (triggerTurn) {
					const float sameDirLead = sameDirSpin ? (_smoothedCamYawRateCw * 0.28f) : 0.0f;
					float desiredDelta = camErrCw + sameDirLead;
					if (!capsuleTurningTowardCam &&
					    std::abs(capCamErrCw) > kMaxComFromCap &&
					    std::abs(_smoothedCamYawRateCw) < 0.50f) {
						desiredDelta = std::copysign(std::min(std::abs(desiredDelta), std::max(0.0f, wallRoomRad)), camErrCw);
					}
					turnInPlaceDeltaCw = std::clamp(desiredDelta, -3.05f, 3.05f);
				}
			}

			_pendingStrafeRollout = {
				.timeSec = a_timeSec,
				.capX = a_capX,
				.capY = a_capY,
				.headingRad = visualHeadingRad,
				.headingYawRateCw = _smoothedHeadingYawRateCw,
				.turnInPlaceDeltaCw = turnInPlaceDeltaCw,
				.mocapScale = mocapScale,
				.targetClipSpeed = targetClipSpeed,
				.desDirX = desDirX,
				.desDirY = desDirY,
				.isMoving = isMoving,
				.strafeReversal = strafeReversal,
				.cfg = a_cfg,
				.valid = true,
			};

			a_ioQuery.smoothedSpeedXY = curClipSpeed;
			a_ioQuery.actualSpeedXY = _speedXY;
			a_ioQuery.desiredSpeedXY = targetClipSpeed;
			a_ioQuery.speedScale = 1.0f;
			a_ioQuery.turnAngleRad = turnAngleRad;
			a_ioQuery.sustainedCut90 = false;
			a_ioQuery.preparingWalkCut = false;
			a_ioQuery.cameraSteering = false;
			a_ioQuery.steerSprint = _steerSprint = false;
			_cameraApproach = false;
			a_ioQuery.sprintHeld = effSprint;
			a_ioQuery.brakingFromSprint = false;
			_sprintApproach = false;
			_walkApproach = false;
			a_ioQuery.walkSupport = -1;
			_stopFacing = {};
			a_ioQuery.stopFacing = {};
			a_ioQuery.walkMode = walkOrAds;
			a_ioQuery.isCrouching = a_isCrouching;
			a_ioQuery.inReversal = strafeReversal;
			a_ioQuery.isCircling = false;
			a_ioQuery.isMoving = isMoving;
			const float turnRef = (std::abs(turnInPlaceDeltaCw) >= 0.25f) ? turnInPlaceDeltaCw : camErrCw;
			a_ioQuery.turnDirHint = (turnRef >= 0.0f) ? 1 : -1;
			a_ioQuery.crispStops = a_cfg.crispStops;
			a_ioQuery.springStops = false;
			a_ioQuery.profileWalkSpeedMps = a_cfg.walkSpeedMps;
			a_ioQuery.profileJogSpeedMps = a_cfg.jogSpeedMps;
			a_ioQuery.profileSprintSpeedMps = a_cfg.sprintSpeedMps;
			a_ioQuery.walkClipSpeedMps = a_cfg.walkClipSpeedMps;
			a_ioQuery.jogClipSpeedMps = a_cfg.jogClipSpeedMps;
			if (!isMoving && targetClipSpeed < 0.15f) {
				const StopBrakingParams bp{
					.speedMps = _speedXY,
					.speedScale = 1.0f,
					.stopDragRate = a_cfg.stopDragRate,
					.stopLinearDecelMps2 = a_cfg.stopLinearDecelMps2,
					.combatStrafeMode = true,
					.isCrouching = a_isCrouching,
					.discreteDtSec = (frameDt > 1e-4f) ? std::clamp(frameDt, 0.004f, 0.050f) : (1.0f / 60.0f),
				};
				a_ioQuery.predictedStopDistM = StopDistanceMatcher::PredictRemainingStopDistM(bp);
				a_ioQuery.predictedStopTimeSec = StopDistanceMatcher::PredictRemainingStopTimeSec(bp);
			} else {
				a_ioQuery.predictedStopDistM = -1.0f;
				a_ioQuery.predictedStopTimeSec = -1.0f;
			}
			a_ioQuery.strafeMode = true;
			a_ioQuery.strafeReversal = strafeReversal;
			a_ioQuery.strafeCut90 = strafeCut90;
			a_ioQuery.headingYawRateCw = _smoothedHeadingYawRateCw;
			a_ioQuery.camYawRateCw = _smoothedCamYawRateCw;
			a_ioQuery.camErrCw = camErrCw;
			a_ioQuery.turnInPlaceDeltaCw = turnInPlaceDeltaCw;
			a_ioQuery.moveLocalX = moveLocalX;
			a_ioQuery.moveLocalY = moveLocalY;
		}

		// Populates past (-0.2s) and future (+0.2, +0.4, +0.6, +1.0s) actor-local 8-way strafe
		// trajectory (constant forward facing during strafe; yaw rotation during stationary Turn-In-Place).
		void PredictFutureStrafe(QueryFeatures& a_ioQuery) const noexcept
		{
			if (!_pendingStrafeRollout.valid) {
				return;
			}
			const auto& p = _pendingStrafeRollout;
			const float cosH = std::cos(p.headingRad);
			const float sinH = std::sin(p.headingRad);

			// 1. Past trajectory point (-0.2s) from capsule history.
			const Sample past02 = SamplePast(p.timeSec + kTrajOffsetsSec[0]);
			Math::WorldDeltaToActorLocal(
				(past02.x - p.capX) * p.mocapScale,
				(past02.y - p.capY) * p.mocapScale,
				cosH, sinH,
				a_ioQuery.trajPosXY[0][0],
				a_ioQuery.trajPosXY[0][1]);
			Math::WorldDeltaToActorLocal(
				std::sin(past02.heading), std::cos(past02.heading),
				cosH, sinH,
				a_ioQuery.trajDirXY[0][0], a_ioQuery.trajDirXY[0][1]);

			// 2. Stationary Turn-In-Place vs 8-way camera-facing strafe rollout.
			// Read turnInPlaceDeltaCw from a_ioQuery (kept in sync with UpdateHistoryStrafe and
			// honors any caller-side stalled-turn suppression on the exact settle frame).
			const float tipDeltaCw = a_ioQuery.turnInPlaceDeltaCw;
			const bool stationaryTurn = !p.isMoving && (_speedXY < 0.30f) &&
			                            (std::abs(tipDeltaCw) >= 0.45f);
			if (stationaryTurn) {
				// Past direction at Stand_Turn entry f=0 is straight ahead (0, +1); future curve matches
				// GASP's authored 045/090/135/180 root rotation (~0.16s exponential rise).
				a_ioQuery.trajPosXY[0][0] = 0.0f;
				a_ioQuery.trajPosXY[0][1] = 0.0f;
				a_ioQuery.trajDirXY[0][0] = 0.0f;
				a_ioQuery.trajDirXY[0][1] = 1.0f;
				const float targetTurnCw = std::clamp(tipDeltaCw, -3.05f, 3.05f);
				for (std::uint32_t s = 1; s < kMmdbTrajSamples; ++s) {
					const float t = kTrajOffsetsSec[s];
					a_ioQuery.trajPosXY[s][0] = 0.0f;
					a_ioQuery.trajPosXY[s][1] = 0.0f;
					const float frac = std::clamp(1.0f - std::exp(-t / 0.16f), 0.0f, 1.0f);
					const float dHeadingCw = std::clamp(targetTurnCw * frac, -Math::kPi + 0.05f, Math::kPi - 0.05f);
					a_ioQuery.trajDirXY[s][0] = std::sin(dHeadingCw);
					a_ioQuery.trajDirXY[s][1] = std::cos(dHeadingCw);
				}
				return;
			}

			constexpr float kStep = 1.0f / 60.0f;
			const float stopLinDecel = std::max(5.5f * p.cfg.surface.brake, p.cfg.stopLinearDecelMps2) * p.mocapScale;
			const float stopDrag = std::max(2.2f * p.cfg.surface.brake, p.cfg.stopDragRate);
			const float revBrakeDecel = std::max(16.0f, p.cfg.reversalBrakeDecelMps2) * p.mocapScale;
			const float accelMax = std::max(10.5f * p.cfg.surface.accel, p.cfg.maxStartAccelMps2) * p.mocapScale;
			const float accRate = std::max(6.5f, p.cfg.accelRate);
			const float gaitDecel = std::max(4.5f, p.cfg.gaitChangeDecelMps2) * p.mocapScale;
			const float latFriction = std::max(9.0f * p.cfg.surface.turn, p.cfg.lateralFrictionRate);
			const float latExpFull = 1.0f - std::exp(-latFriction * kStep);
			const float accExpFull = 1.0f - std::exp(-accRate * kStep);

			float simX = 0.0f;
			float simY = 0.0f;
			float simVx = _velX * p.mocapScale;
			float simVy = _velY * p.mocapScale;
			float simT = 0.0f;

			for (std::uint32_t s = 1; s < kMmdbTrajSamples; ++s) {
				const float targetT = kTrajOffsetsSec[s];
				while (simT + 1e-4f < targetT) {
					const float dt = std::min(kStep, targetT - simT);
					const bool fullStep = (std::abs(dt - kStep) < 1e-5f);
					if (p.targetClipSpeed <= 0.10f) {
						const float sp = FastHypot(simVx, simVy);
						if (sp > 0.05f) {
							const float decel = sp * stopDrag + stopLinDecel;
							const float newSp = std::max(0.0f, sp - decel * dt);
							const float sc = newSp / sp;
							simVx *= sc;
							simVy *= sc;
						} else {
							simVx = 0.0f;
							simVy = 0.0f;
						}
					} else {
						float vFwd = simVx * p.desDirX + simVy * p.desDirY;
						float vLatX = simVx - p.desDirX * vFwd;
						float vLatY = simVy - p.desDirY * vFwd;
						const float vLatMag = FastHypot(vLatX, vLatY);
						if (vLatMag > 1e-4f) {
							const float latExp = fullStep ? latExpFull : (1.0f - std::exp(-latFriction * dt));
							const float newLat = std::max(0.0f, vLatMag * (1.0f - latExp));
							const float sc = newLat / vLatMag;
							vLatX *= sc;
							vLatY *= sc;
						} else {
							vLatX = 0.0f;
							vLatY = 0.0f;
						}

						if (vFwd < -0.05f) {
							vFwd = std::min(0.0f, vFwd + revBrakeDecel * dt);
						} else if (vFwd < p.targetClipSpeed) {
							const float accExp = fullStep ? accExpFull : (1.0f - std::exp(-accRate * dt));
							const float dv = std::min((p.targetClipSpeed - vFwd) * accExp, accelMax * dt);
							vFwd = std::min(p.targetClipSpeed, vFwd + dv);
						} else if (vFwd > p.targetClipSpeed) {
							const float decel = (vFwd - p.targetClipSpeed) * 2.0f + gaitDecel;
							vFwd = std::max(p.targetClipSpeed, vFwd - decel * dt);
						}
						simVx = p.desDirX * vFwd + vLatX;
						simVy = p.desDirY * vFwd + vLatY;
					}
					simX += simVx * dt;
					simY += simVy * dt;
					simT += dt;
				}
				Math::WorldDeltaToActorLocal(simX, simY, cosH, sinH,
					a_ioQuery.trajPosXY[s][0], a_ioQuery.trajPosXY[s][1]);
				// In camera-facing strafe, future facing stays aligned with actor forward (0, +1).
				a_ioQuery.trajDirXY[s][0] = 0.0f;
				a_ioQuery.trajDirXY[s][1] = 1.0f;
			}
		}

		void UpdateAndPredictStrafe(
			double         a_timeSec,
			float          a_capX,
			float          a_capY,
			float          a_headingRad,
			float          a_camYawRad,
			float          a_moveX,
			float          a_moveY,
			bool           a_sprintHeld,
			bool           a_walkMode,
			QueryFeatures& a_ioQuery,
			const Config&  a_cfg = {},
			bool           a_isCrouching = false,
			bool           a_hasNativeSpeed = false,
			float          a_nativeSpeedMps = 0.0f,
			float          a_offsetRootYawCw = 0.0f,
			bool           a_hasAuthVel = false,
			float          a_authVelX = 0.0f,
			float          a_authVelY = 0.0f,
			float          a_simDtSec = -1.0f) noexcept
		{
			UpdateHistoryStrafe(
				a_timeSec, a_capX, a_capY, a_headingRad, a_camYawRad,
				a_moveX, a_moveY, a_sprintHeld, a_walkMode, a_ioQuery,
				a_cfg, a_isCrouching, a_hasNativeSpeed, a_nativeSpeedMps, a_offsetRootYawCw,
				a_hasAuthVel, a_authVelX, a_authVelY, a_simDtSec);
			PredictFutureStrafe(a_ioQuery);
		}

		// Record current frame's capsule world position & visual heading (OffsetRootBone world heading),
		// and build actor-local trajectory aligned with UE 5.8 GASP's straight-line Mover dynamics.
		void UpdateAndPredict(
			double         a_timeSec,
			float          a_capX,
			float          a_capY,
			float          a_headingRad,
			float          a_camYawRad,
			float          a_moveX,
			float          a_moveY,
			bool           a_sprintHeld,
			bool           a_walkMode,
			QueryFeatures& a_ioQuery,
			const Config&  a_cfg = {},
			bool           a_inReversalHint = false,
			bool           a_isCrouching = false,
			float          a_committedTurnSign = 0.0f,
			bool           a_hasAuthVel = false,
			float          a_authVelX = 0.0f,
			float          a_authVelY = 0.0f,
			float          a_capsuleTurnSign = 0.0f,
			float          a_simDtSec = -1.0f,
			const Movement::SmoothMover::PredictionState* a_moverState = nullptr) noexcept
		{
			UpdateHistory(
				a_timeSec, a_capX, a_capY, a_headingRad, a_camYawRad,
				a_moveX, a_moveY, a_sprintHeld, a_walkMode, a_ioQuery,
				a_cfg, a_inReversalHint, a_isCrouching, a_committedTurnSign,
				a_hasAuthVel, a_authVelX, a_authVelY, 1.0f, -1.0f, a_capsuleTurnSign, a_simDtSec, a_moverState);
			PredictFuture(a_ioQuery);
		}

		[[nodiscard]] float SmoothedVelX() const noexcept { return _velX; }
		[[nodiscard]] float SmoothedVelY() const noexcept { return _velY; }
		[[nodiscard]] float SmoothedSpeedXY() const noexcept { return _speedXY; }

	private:
		[[nodiscard]] static float FastHypot(float a_x, float a_y) noexcept
		{
			return Math::FastHypot(a_x, a_y);
		}

		struct PendingRollout
		{
			double                                 timeSec = 0.0;
			float                                  capX = 0.0f;
			float                                  capY = 0.0f;
			float                                  headingRad = 0.0f;
			float                                  camYawRad = 0.0f;
			float                                  moveX = 0.0f;
			float                                  moveY = 0.0f;
			float                                  mocapScale = 1.0f;
			float                                  speedScale = 1.0f;
			float                                  desiredPhysSpeedMps = -1.0f;
			float                                  extrapSteerRateCw = 0.0f;
			float                                  steerHalfLifeSec = 0.65f;
			bool                                   effSprint = false;
			bool                                   walkMode = false;
			bool                                   isCrouching = false;
			bool                                   isMoving = false;
			bool                                   reversingNow = false;
			Movement::SmoothMover::PredictionState moverState{};
			Config                                 cfg{};
			bool                                   valid = false;
		};

		struct PendingStrafeRollout
		{
			double timeSec = 0.0;
			float  capX = 0.0f;
			float  capY = 0.0f;
			float  headingRad = 0.0f;
			float  headingYawRateCw = 0.0f;
			float  turnInPlaceDeltaCw = 0.0f;
			float  mocapScale = 1.0f;
			float  targetClipSpeed = 0.0f;
			float  desDirX = 0.0f;
			float  desDirY = 0.0f;
			bool   isMoving = false;
			bool   strafeReversal = false;
			Config cfg{};
			bool   valid = false;
		};

		struct Sample
		{
			double t = 0.0;
			float  x = 0.0f;
			float  y = 0.0f;
			float  heading = 0.0f;
		};

		static constexpr std::size_t kCapacity = 128;

		void Push(const Sample& a_s) noexcept
		{
			_ring[_head] = a_s;
			_head = (_head + 1) % kCapacity;
			if (_count < kCapacity) ++_count;
		}

		// Index 0 = most recent, _count - 1 = oldest.
		[[nodiscard]] const Sample& At(std::size_t a_ageIdx) const noexcept
		{
			const std::size_t idx = (_head + kCapacity - 1 - a_ageIdx) % kCapacity;
			return _ring[idx];
		}

		[[nodiscard]] Sample SamplePast(double a_targetTime) const noexcept
		{
			if (_count == 0) return {};
			if (_count == 1 || a_targetTime >= At(0).t) return At(0);
			for (std::size_t i = 1; i < _count; ++i) {
				const auto& older = At(i);
				const auto& newer = At(i - 1);
				if (older.t <= a_targetTime) {
					const double span = newer.t - older.t;
					const float  a = span > 1e-6 ? static_cast<float>((a_targetTime - older.t) / span) : 0.0f;
					// Shortest-arc heading interpolation
					const float dh = Math::WrapPi(newer.heading - older.heading);
					return {
						a_targetTime,
						older.x + (newer.x - older.x) * a,
						older.y + (newer.y - older.y) * a,
						older.heading + dh * a,
					};
				}
			}
			return At(_count - 1);
		}

		std::array<Sample, kCapacity> _ring{};
		std::size_t                   _head = 0;
		std::size_t                   _count = 0;
		float                         _velX = 0.0f;
		float                         _velY = 0.0f;
		float                         _speedXY = 0.0f;
		float                         _lastTurnSign = -1.0f;
		bool                          _wasReversing = false;
		bool                          _sprintApproach = false;
		bool                          _walkApproach = false;
		bool                          _cameraApproach = false;
		bool                          _steerSprint = false;
		StopFacing                    _stopFacing{};
		double                        _releaseTimeSec = -1.0;
		double                        _lastPivotSec = -1.0;
		double                        _sharpCutSinceSec = -1.0;
		float                         _sharpCutSign = 0.0f;
		float                         _sharpCutPeakRad = 0.0f;
		float                         _circlingTimeSec = 0.0f;
		float                         _circlingSign = 0.0f;
		float                         _curveHoldSec = 0.0f;
		bool                          _discreteJogTurn = false;
		std::int8_t                   _curveHoldSign = 0;
		bool                          _wasStationaryIdle = false;
		float                         _moveInputHeldSec = 0.0f;
		float                         _smoothedHeadingYawRateCw = 0.0f;
		float                         _prevCamYawRad = 0.0f;
		bool                          _hasPrevCamYaw = false;
		float                         _smoothedCamYawRateCw = 0.0f;
		float                         _prevLocalInputYaw = 0.0f;
		bool                          _hasPrevLocalInput = false;
		float                         _prevDesiredYaw = 0.0f;
		bool                          _hasPrevDesiredYaw = false;
		float                         _steerYawRateCw = 0.0f;
		float                         _steerHoldSec = 0.0f;
		float                         _steerGapSec = 0.0f;
		float                         _intentVolatility = 0.0f;
		float                         _fallbackSmoothedDirYaw = 0.0f;
		bool                          _hasFallbackSmoothedDir = false;
		float                         _fallbackAccelX = 0.0f;
		float                         _fallbackAccelY = 0.0f;
		float                         _fallbackPrevVelX = 0.0f;
		float                         _fallbackPrevVelY = 0.0f;
		bool                          _hasFallbackPrevVel = false;
		PendingRollout                _pendingRollout{};
		PendingStrafeRollout          _pendingStrafeRollout{};
	};
}
