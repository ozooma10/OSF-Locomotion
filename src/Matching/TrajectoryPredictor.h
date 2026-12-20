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
		bool  matchPivotTiming = false;
		std::optional<float> crouchPivotHeading{};
		float desiredFacingDeltaCw = 0.0f; // still meaningful when travel speed falls to zero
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
		bool  pendingWalkStart = false;  // walk input inside the stationary tap filter
		// Hysteresis-filtered terrain slope along travel direction: +1 = uphill, -1 = downhill, 0 = flat.
		std::int8_t slopeState = 0;
		// Committed 180-deg reversal turn sign synced with SmoothMover: -1 = left (_L_), +1 = right (_R_), 0 = auto.
		std::int8_t turnDirHint = 0;
		// Live capsule turn direction from SmoothMover (including low-speed Reface_Start turns): -1 = left, +1 = right, 0 = straight/auto.
		std::int8_t capsuleTurnDir = 0;
		// Snappy keeps upright jog stops. Responsive can use full running plants.
		bool  springStops = false;
		bool  crispStops = false;
		bool  earlyJogStop = false;  // the short brake matched just before the debounce deadline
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

		[[nodiscard]] bool SprintPlant(const ClipEntry& clip) const noexcept
		{
			return matchPivotTiming && steerSprint && !strafeMode && !slopeState && clip.isTurn && clip.isTurn180 &&
				clip.gait == ClipGait::kSprint && std::abs(camYawRateCw) < 1.0f && turnAngleRad > 2.75f;
		}
	};

	class TrajectoryPredictor
	{
	public:
		// Predict in physical metres, then map into the animation bank's gait space.
		struct Config
		{
			Movement::SmoothMover::Response response{};
			float stopMinDecelMps2 = 1.8f;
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
			bool matchPivotTiming = false;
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
				m.response = response;
				m.stopMinDecelMps2 = stopMinDecelMps2;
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
				m.matchPivotTiming = matchPivotTiming;
				m.straightLaunch = straightLaunch;
				m.accelSmoothHalfLifeSec = accelSmoothHalfLifeSec;
				m.inputDirHalfLifeSec = inputDirHalfLifeSec;
				return m;
			}
		};

		void Reset() noexcept
		{
			m_count = 0;
			m_head = 0;
			m_velX = 0.0f;
			m_velY = 0.0f;
			m_speedXY = 0.0f;
			m_lastTurnSign = -1.0f;
			m_wasReversing = false;
			m_sprintApproach = false;
			m_walkApproach = false;
			m_cameraApproach = false;
			m_steerSprint = false;
			m_stopFacing = {};
			m_releaseTimeSec = -1.0;
			m_lastPivotSec = -1.0;
			m_sharpCutSinceSec = -1.0;
			m_sharpCutSign = 0.0f;
			m_sharpCutPeakRad = 0.0f;
			m_circlingTimeSec = 0.0f;
			m_circlingSign = 0.0f;
			m_curveHoldSec = 0.0f;
			m_discreteJogTurn = false;
			m_curveHoldSign = 0;
			m_wasStationaryIdle = false;
			m_moveInputHeldSec = 0.0f;
			m_smoothedHeadingYawRateCw = 0.0f;
			m_prevCamYawRad = 0.0f;
			m_hasPrevCamYaw = false;
			m_smoothedCamYawRateCw = 0.0f;
			m_prevLocalInputYaw = 0.0f;
			m_hasPrevLocalInput = false;
			m_prevDesiredYaw = 0.0f;
			m_hasPrevDesiredYaw = false;
			m_steerYawRateCw = 0.0f;
			m_steerHoldSec = 0.0f;
			m_steerGapSec = 0.0f;
			m_intentVolatility = 0.0f;
			m_fallbackSmoothedDirYaw = 0.0f;
			m_hasFallbackSmoothedDir = false;
			m_fallbackAccelX = 0.0f;
			m_fallbackAccelY = 0.0f;
			m_fallbackPrevVelX = 0.0f;
			m_fallbackPrevVelY = 0.0f;
			m_hasFallbackPrevVel = false;
			m_pendingRollout = {};
			m_pendingStrafeRollout = {};
		}

		// Updates capsule history, smoothed velocity, sustained 90-deg cut latch, and scalar query fields
		// (runs every frame at low cost). Call PredictFuture() afterward only when a motion-matching search
		// or Turn_180 cancellation check actually needs the 36-substep future trajectory rollout.
		void UpdateHistory(
			double         timeSec,
			float          capX,
			float          capY,
			float          headingRad,
			float          camYawRad,
			float          moveX,
			float          moveY,
			bool           sprintHeld,
			bool           walkMode,
			QueryFeatures& ioQuery,
			const Config&  cfg = {},
			bool           inReversalHint = false,
			bool           isCrouching = false,
			float          committedTurnSign = 0.0f,
			bool           hasAuthVel = false,
			float          authVelX = 0.0f,
			float          authVelY = 0.0f,
			float          speedScale = 1.0f,
			float          desiredPhysSpeedMps = -1.0f,
			float          capsuleTurnSign = 0.0f,
			float          simDtSec = -1.0f,
			const Movement::SmoothMover::PredictionState* moverState = nullptr,
			const ClipEntry* outgoing = nullptr) noexcept
		{
			// Reset history on large time jump or teleport.
			if (m_count > 0) {
				const auto& prev = At(0);
				const double dt = timeSec - prev.t;
				const float  dist = FastHypot(capX - prev.x, capY - prev.y);
				if (dt < -0.05 || dt > 1.0 || dist > 2.5f) {
					Reset();
				}
			}

			const float approachX = m_velX, approachY = m_velY;
			Push({ timeSec, capX, capY, headingRad });

			// Compute physical capsule velocity over rolling ~55ms window, then prefer SmoothMover's
			// noiseless 0ms-lag analytical velocity when active and consistent with unobstructed capsule motion.
			Sample pastVel = SamplePast(timeSec - cfg.velWindowSec);
			const double velDt = timeSec - pastVel.t;
			float rawVelX = 0.0f;
			float rawVelY = 0.0f;
			float rawSpd = 0.0f;
			if (velDt > 0.01) {
				rawVelX = static_cast<float>((capX - pastVel.x) / velDt);
				rawVelY = static_cast<float>((capY - pastVel.y) / velDt);
				rawSpd = FastHypot(rawVelX, rawVelY);
			}
			if (hasAuthVel && std::isfinite(authVelX) && std::isfinite(authVelY)) {
				const float authSpd = FastHypot(authVelX, authVelY);
				if (velDt > 0.03 && rawSpd < authSpd * 0.50f && (authSpd - rawSpd) > 1.50f) {
					// Wall/elevator collision override: blend toward measured physical displacement so feet never skate.
					m_velX = 0.5f * (authVelX + rawVelX);
					m_velY = 0.5f * (authVelY + rawVelY);
				} else {
					m_velX = authVelX;
					m_velY = authVelY;
				}
				m_speedXY = FastHypot(m_velX, m_velY);
			} else {
				m_velX = rawVelX;
				m_velY = rawVelY;
				m_speedXY = rawSpd;
			}

			const bool effSprint = sprintHeld && !isCrouching;
			const float effSpeedScale = (std::isfinite(speedScale) && speedScale > 0.01f)
				? std::clamp(speedScale, 0.30f, 2.25f)
				: 1.0f;
			const float sprintScale = cfg.sprintClipSpeedMps / std::max(cfg.sprintSpeedMps * effSpeedScale, 0.1f);
			const float jogScale = cfg.jogClipSpeedMps / std::max(cfg.jogSpeedMps * effSpeedScale, 0.1f);
			const float walkScale = cfg.walkClipSpeedMps / std::max(cfg.walkSpeedMps * effSpeedScale, 0.1f);
			const float crouchScale = cfg.crouchClipSpeedMps / std::max(cfg.crouchSpeedMps * effSpeedScale, 0.1f);
			float mocapScale = jogScale;
			if (isCrouching) {
				mocapScale = crouchScale;
			} else if (effSprint) {
				mocapScale = sprintScale;
			} else if (walkMode) {
				mocapScale = walkScale;
			} else if (m_speedXY > cfg.jogSpeedMps * effSpeedScale) {
				const float tSpr = std::clamp(
					(m_speedXY - cfg.jogSpeedMps * effSpeedScale) /
					std::max(0.25f, (cfg.sprintSpeedMps - cfg.jogSpeedMps) * effSpeedScale),
					0.0f, 1.0f);
				mocapScale = jogScale + (sprintScale - jogScale) * tSpr;
			}

			float frameDt = 0.0f;
			if (simDtSec > 1e-4f && std::isfinite(simDtSec)) {
				frameDt = std::clamp(simDtSec, 0.004f, 0.1f);
			} else if (m_count >= 2) {
				frameDt = std::clamp(static_cast<float>(At(0).t - At(1).t), 0.0f, 0.1f);
			}

			// UE 5.8 IsMoving micro-tap hysteresis: when standing still in Idle, require sustained
			// intentional input (startTapDebounceSec + shared kMoveInputDeadzone / custom exit threshold)
			// or active input with physical capsule speed >= 0.22 m/s before declaring IsMoving = true.
			// Once moving, direction flips / cuts / stops respond with 0 ms latency.
			const float mag = std::min(1.0f, FastHypot(moveX, moveY));
			const bool hasMoveInput = Movement::HasActiveMoveInput(mag);
			const float heldBeforeRelease = m_moveInputHeldSec;
			bool isMoving = false;
			if (m_wasStationaryIdle) {
				const bool meetsExitThresh = (cfg.idleInputExitThresh <= Movement::kMoveInputDeadzone)
					? hasMoveInput
					: (mag >= cfg.idleInputExitThresh);
				const bool movingWithInput = hasMoveInput && (m_speedXY >= Movement::kMoveInputActiveSpeedMps || inReversalHint);
				if (meetsExitThresh || movingWithInput) {
					m_moveInputHeldSec = std::min(1.0f, m_moveInputHeldSec + frameDt);
					if (m_moveInputHeldSec >= cfg.startTapDebounceSec || movingWithInput) {
						m_wasStationaryIdle = false;
						isMoving = true;
					}
				} else {
					m_moveInputHeldSec = 0.0f;
				}
			} else {
				if (hasMoveInput) {
					isMoving = true;
					m_moveInputHeldSec = std::min(1.0f, m_moveInputHeldSec + frameDt);
				} else {
					m_moveInputHeldSec = 0.0f;
					if (m_speedXY < 0.25f) {
						m_wasStationaryIdle = true;
					}
				}
			}

			// Desired world velocity (mocap-space) from hysteresis-filtered input + camera yaw.
			float targetClipSpeed = 0.0f;
			if (isMoving) {
				if (desiredPhysSpeedMps >= 0.0f && std::isfinite(desiredPhysSpeedMps)) {
					targetClipSpeed = desiredPhysSpeedMps * mocapScale;
				} else {
					const float maxClipSpd = isCrouching ? cfg.crouchClipSpeedMps :
					                         (effSprint ? cfg.sprintClipSpeedMps :
					                         (walkMode ? cfg.walkClipSpeedMps : cfg.jogClipSpeedMps));
					targetClipSpeed = maxClipSpd * mag;
				}
			}
			const float cosC = std::cos(camYawRad);
			const float sinC = std::sin(camYawRad);
			float desDirX = 0.0f;
			float desDirY = 0.0f;
			float desiredWorldYaw = headingRad;
			if (isMoving) {
				const float invMag = 1.0f / mag;
				const float nx = moveX * invMag;
				const float ny = moveY * invMag;
				desDirX = nx * cosC + ny * sinC;
				desDirY = -nx * sinC + ny * cosC;
				desiredWorldYaw = std::atan2(desDirX, desDirY);
			}

			const float curClipSpeed = m_speedXY * mocapScale;
			float velDot = 1.0f;
			float turnAngleRad = 0.0f;
			if (m_speedXY > 0.45f && isMoving) {
				velDot = std::clamp((m_velX * desDirX + m_velY * desDirY) / m_speedXY, -1.0f, 1.0f);
				turnAngleRad = std::acos(velDot);
			}
			// UE 5.8 Trj_CirclingTime equivalent: detect sustained continuous turning in one direction
			// over the last ~0.22s so fast 240-360 deg/s mouse circles stay smoothly in Loop_F without
			// false-tripping Turn_090 or Turn_180 pivots (abrupt 180/240 flicks start from straight runs).
			const Sample pastCirc = SamplePast(timeSec - 0.12);
			const double circDt = timeSec - pastCirc.t;
			const float recentAngVelCw = (circDt > 0.03)
				? std::clamp(Math::WrapPi(headingRad - pastCirc.heading) / static_cast<float>(circDt), -8.0f, 8.0f)
				: 0.0f;
			const float headYawAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.050f) : 1.0f;
			m_smoothedHeadingYawRateCw += (recentAngVelCw - m_smoothedHeadingYawRateCw) * headYawAlpha;
			if (isMoving && m_speedXY > 1.20f && !inReversalHint && std::abs(recentAngVelCw) >= 1.80f) {
				const float cSign = (recentAngVelCw >= 0.0f) ? 1.0f : -1.0f;
				if (m_circlingSign == cSign) {
					m_circlingTimeSec = std::min(2.0f, m_circlingTimeSec + frameDt);
				} else {
					m_circlingSign = cSign;
					m_circlingTimeSec = frameDt;
				}
			} else if (frameDt > 0.0f) {
				m_circlingTimeSec = std::max(0.0f, m_circlingTimeSec - frameDt * 3.5f);
				if (m_circlingTimeSec <= 0.0f) {
					m_circlingSign = 0.0f;
				}
			}
			const bool isCircling = (m_circlingTimeSec >= 0.26f);

			// Sustained curve direction latch for curved-arc locomotion loops (Walk_Arc / Run_Arc):
			// requires cruising along heading (turnAngle < 43 deg, speed above curve floor) and turning
			// consistently in one direction (>= 0.65 rad/s for >= 0.20s, releasing < 0.28 rad/s) so
			// low-speed Reface_Start spinning never charges m_curveHoldSec into 1-3 frame Run_Arc flickers.
			const float minCurveSpd = (walkMode || isCrouching) ? 0.85f : 1.75f;
			const float maxCurveTurnRad = isCircling ? 1.25f : 0.75f;
			if (isMoving && m_speedXY > minCurveSpd && !inReversalHint && turnAngleRad < maxCurveTurnRad &&
			    std::abs(m_smoothedHeadingYawRateCw) >= 0.65f) {
				const std::int8_t cDir = (m_smoothedHeadingYawRateCw >= 0.0f) ? 1 : -1;
				if (m_curveHoldSign == cDir) {
					m_curveHoldSec = std::min(2.0f, m_curveHoldSec + frameDt);
				} else {
					m_curveHoldSign = cDir;
					m_curveHoldSec = frameDt;
				}
			} else if (isMoving && m_speedXY > minCurveSpd * 0.85f && turnAngleRad < maxCurveTurnRad &&
			           m_curveHoldSign != 0 &&
			           (m_smoothedHeadingYawRateCw * static_cast<float>(m_curveHoldSign)) >= 0.28f &&
			           m_curveHoldSec >= 0.20f) {
				// Hysteresis hold while curve eases gently down from 0.65 -> 0.28 rad/s.
			} else {
				m_curveHoldSec = 0.0f;
				m_curveHoldSign = 0;
			}
			const std::int8_t sustainedCurveDir = (m_curveHoldSec >= 0.20f) ? m_curveHoldSign : 0;

			const float minRevSpd = (isCrouching || walkMode) ? 1.20f : 2.30f;
			const float revDotThresh = isCircling ? -0.78f : -0.45f;
			const bool reversingNow = inReversalHint || (isMoving && m_speedXY > minRevSpd && velDot < revDotThresh);

			const float extTurnSign = (std::abs(committedTurnSign) > 0.5f)
				? committedTurnSign
				: ((std::abs(capsuleTurnSign) > 0.5f) ? capsuleTurnSign : 0.0f);
			if (std::abs(extTurnSign) > 0.5f) {
				m_lastTurnSign = (extTurnSign >= 0.0f) ? 1.0f : -1.0f;
			} else if (isMoving) {
				const float initErr = Math::WrapPi(desiredWorldYaw - headingRad);
				const bool keepCommittedSign =
					m_wasReversing &&
					inReversalHint &&
					(initErr * m_lastTurnSign < 0.0f) &&
					(std::abs(initErr) > 1.35f);
				if (!keepCommittedSign && std::abs(initErr) > 0.15f && std::abs(initErr) < Math::kPi - 0.12f) {
					m_lastTurnSign = (initErr >= 0.0f) ? 1.0f : -1.0f;
				}
			}

			bool sustainedCut90 = false;
			const bool slowGait = walkMode || isCrouching;
			const bool responsiveCut = cfg.brakeSmoothingSec > 0.0f && !isCrouching && !effSprint;
			const bool sprintPivot = cfg.matchPivotTiming && !isCrouching && outgoing && outgoing->isTurn && outgoing->isTurn180 &&
				outgoing->gait == ClipGait::kSprint;
			const bool pivot = sprintPivot || (responsiveCut && outgoing && outgoing->isTurn &&
				(outgoing->gait == ClipGait::kWalk || outgoing->gait == ClipGait::kRunTurn));
			if (pivot) m_lastPivotSec = timeSec;
			const float minCutSpeed = slowGait ? (responsiveCut ? 0.60f : 0.85f) : 1.0f;
			if (isMoving && !reversingNow && !isCircling && m_speedXY > minCutSpeed) {
				const float velYaw = std::atan2(m_velX, m_velY);
				const float signedTurnCw = Math::WrapPi(desiredWorldYaw - velYaw);
				const float turnSign = (signedTurnCw >= 0.0f) ? 1.0f : -1.0f;
				const float startAngle = effSprint ? 1.08f : 1.40f;
				const float keepAngle = slowGait ? 0.70f : 0.85f;
				const float minEntrySpeed = slowGait ? 0.90f : 1.40f;
				if (m_sharpCutSinceSec < 0.0) {
					if (m_speedXY > minEntrySpeed && turnAngleRad >= startAngle) {
						m_sharpCutSinceSec = timeSec;
						m_sharpCutSign = turnSign;
						m_sharpCutPeakRad = turnAngleRad;
						// A turn out of a brake already has a debounced stop.
						// Search for the pivot before a forward loop can flash.
						sustainedCut90 = responsiveCut && outgoing && outgoing->isStop;
					}
				} else {
					if (turnSign != m_sharpCutSign || turnAngleRad < keepAngle) {
						m_sharpCutSinceSec = -1.0;
						m_sharpCutPeakRad = 0.0f;
					} else {
						m_sharpCutPeakRad = std::max(m_sharpCutPeakRad, turnAngleRad);
						const double reqHoldSec = effSprint
							? ((m_sharpCutPeakRad >= 1.36f) ? 0.065 : 0.105)
							: (responsiveCut ? 0.032 : 0.075);
						if ((timeSec - m_sharpCutSinceSec) >= reqHoldSec) {
							sustainedCut90 = true;
						}
					}
				}
			} else {
				m_sharpCutSinceSec = -1.0;
				m_sharpCutPeakRad = 0.0f;
			}

			// Track continuous steering angular velocity (camera mouse/right-stick yaw rate + smooth
			// analog stick rotation, explicitly excluding >=20 deg discrete keyboard WASD step jumps)
			// and intent volatility (abrupt direction cuts or steering reversals).
			float steerDelta = (m_hasPrevCamYaw && frameDt > 1e-4f)
				? Math::WrapPi(camYawRad - m_prevCamYawRad) : 0.0f;
			const float rawCamStepRate = frameDt > 1e-4f ? std::clamp(steerDelta / frameDt, -6.5f, 6.5f) : 0.0f;
			m_prevCamYawRad = camYawRad;
			m_hasPrevCamYaw = true;
			const float camRateAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.045f) : 1.0f;
			m_smoothedCamYawRateCw += (rawCamStepRate - m_smoothedCamYawRateCw) * camRateAlpha;

			bool discreteInputJump = false;
			if (isMoving) {
				const float localInputYaw = std::atan2(moveX, moveY);
				if (m_hasPrevLocalInput && frameDt > 1e-4f) {
					const float dLocal = Math::WrapPi(localInputYaw - m_prevLocalInputYaw);
					if (std::abs(dLocal) > 0.35f) {
						discreteInputJump = true;
					} else {
						steerDelta += dLocal;
					}
				}
				m_prevLocalInputYaw = localInputYaw;
				m_hasPrevLocalInput = true;
			} else {
				m_hasPrevLocalInput = false;
			}

			if (frameDt > 1e-4f) {
				m_intentVolatility *= Math::ExpDecay(frameDt, 0.16f);
				if (m_intentVolatility < 1e-3f) {
					m_intentVolatility = 0.0f;
				}
			}
			// Free 360 movement faces the last requested travel direction. S
			// points away from the view, so a steady S release has no turn left.
			const float releaseFacing = m_hasPrevDesiredYaw ? m_prevDesiredYaw : headingRad;
			// The holstered crouch bank has no turn-to-stop. Keep the last
			// requested heading only while that same planted turn is playing.
			ioQuery.crouchPivotHeading.reset();
			if (isMoving) {
				if (m_hasPrevDesiredYaw) {
					const float dDes = std::abs(Math::WrapPi(desiredWorldYaw - m_prevDesiredYaw));
					if (dDes > 0.45f) {
						const float bump = std::clamp((dDes - 0.30f) / 1.25f, 0.35f, 1.0f);
						m_intentVolatility = std::min(1.0f, std::max(m_intentVolatility, bump));
					}
				}
				m_prevDesiredYaw = desiredWorldYaw;
				m_hasPrevDesiredYaw = true;
			} else if (!hasMoveInput && cfg.matchPivotTiming && isCrouching && m_hasPrevDesiredYaw &&
			           outgoing && outgoing->isTurn && outgoing->isTurn180 && outgoing->gait == ClipGait::kCrouch) {
				ioQuery.crouchPivotHeading = releaseFacing;
			} else {
				m_hasPrevDesiredYaw = false;
			}

			// Input can arrive less frequently than simulation ticks. Group repeated
			// yaw samples with the next delta before clamping its rate. Keep the raw
			// sign for immediate reversal detection and never defer discrete cuts.
			constexpr float kMaxSteerGapSec = 0.034f;
			const float rawSteerRate = frameDt > 1e-4f ? steerDelta / frameDt : 0.0f;
			const bool reversingSteering = (rawSteerRate * m_steerYawRateCw < -0.10f) && (std::abs(rawSteerRate) >= 0.25f);
			if (!isMoving || reversingNow || discreteInputJump) {
				m_steerYawRateCw = 0.0f;
				m_steerHoldSec = 0.0f;
				m_steerGapSec = 0.0f;
			} else if (std::abs(rawSteerRate) < 0.20f) {
				m_steerGapSec = std::min(0.080f, m_steerGapSec + frameDt);
				if (m_steerGapSec > kMaxSteerGapSec && m_steerYawRateCw != 0.0f) {
					// After the short grace period, settle within the existing 80 ms stop budget.
					const float decayDt = std::min(frameDt, m_steerGapSec - kMaxSteerGapSec);
					m_steerYawRateCw *= Math::ExpDecay(decayDt, 0.012f);
					m_steerHoldSec = std::max(0.0f, m_steerHoldSec - decayDt * 6.0f);
					if (std::abs(m_steerYawRateCw) < 0.10f || m_steerGapSec >= 0.080f) {
						m_steerYawRateCw = 0.0f;
						m_steerHoldSec = 0.0f;
					}
				}
			} else {
				const float sampleDt = frameDt + (m_steerHoldSec > 0.0f && m_steerGapSec <= kMaxSteerGapSec ? m_steerGapSec : 0.0f);
				const float steerRate = std::clamp(steerDelta / sampleDt, -6.5f, 6.5f);
				m_steerGapSec = 0.0f;
				if (reversingSteering) {
					m_steerYawRateCw = steerRate * 0.50f;
					m_steerHoldSec = frameDt;
					m_intentVolatility = std::min(1.0f, std::max(m_intentVolatility, 0.65f));
				} else {
					m_steerYawRateCw += (steerRate - m_steerYawRateCw) * Math::ExpAlpha(sampleDt, 0.040f);
					m_steerHoldSec = std::min(2.0f, m_steerHoldSec + sampleDt);
				}
			}
			const float steerConf = Math::Smoothstep(0.03f, 0.11f, m_steerHoldSec);
			const float extrapSteerRateCw = std::clamp(m_steerYawRateCw, -4.0f, 4.0f) * steerConf;

			// A series of discrete jog turns can sustain body yaw even when the
			// mover needs its fast response. Keep the running stride and procedural
			// lean until actual continuous camera or stick steering resumes.
			if (!cfg.jogCurve || !isMoving || effSprint || walkMode || isCrouching || m_steerHoldSec >= 0.16f) {
				m_discreteJogTurn = false;
			} else if (discreteInputJump) {
				m_discreteJogTurn = true;
			}

			// Also unlock sustainedCurveDir briskly (~0.20-0.24s instead of waiting ~0.47s for the
			// 120ms heading-window + 50ms EMA + 200ms hold stack) once active continuous camera/stick
			// steering and live heading rotation agree in sign and have settled near steady curve rate
			// (avoids Wide -> Small arc ramp-up hopping on fast 150-340 deg/s curves).
			std::int8_t effSustainedCurveDir = m_discreteJogTurn ? 0 : sustainedCurveDir;
			const float maxSteerCurveTurnRad =
				(isCircling || (m_steerHoldSec >= 0.14f && std::abs(m_steerYawRateCw) >= 1.80f)) ? 1.25f : 0.75f;
			if (effSustainedCurveDir == 0 &&
			    isMoving && m_speedXY > minCurveSpd && !inReversalHint && turnAngleRad < maxSteerCurveTurnRad &&
			    m_steerHoldSec >= 0.16f && std::abs(m_steerYawRateCw) >= 0.65f) {
				const std::int8_t steerSign = (m_steerYawRateCw >= 0.0f) ? 1 : -1;
				// During a camera pan, heading intentionally trails the bend of
				// the path. Still require actual rotation toward the requested arc.
				const bool cameraPan = cfg.smoothCamera && !effSprint &&
					m_smoothedCamYawRateCw * steerSign > 0.5f;
				const float minSteadyHeadRate = std::max(0.55f,
					(cameraPan ? 0.42f : 0.70f) * std::min(std::abs(m_steerYawRateCw), 2.5f));
				if ((m_smoothedHeadingYawRateCw * static_cast<float>(steerSign)) >= minSteadyHeadRate) {
					effSustainedCurveDir = steerSign;
				}
			}

			// Maintain lightweight fallback C1/C2 kinematic state when no live SmoothMover snapshot is supplied.
			if (frameDt > 1e-4f && m_hasFallbackPrevVel) {
				const float rawAx = std::clamp((m_velX - m_fallbackPrevVelX) / frameDt, -40.0f, 40.0f);
				const float rawAy = std::clamp((m_velY - m_fallbackPrevVelY) / frameDt, -40.0f, 40.0f);
				if (cfg.accelSmoothHalfLifeSec > 1e-4f) {
					const float aa = Math::ExpAlpha(frameDt, cfg.accelSmoothHalfLifeSec, 1e-4f);
					m_fallbackAccelX += (rawAx - m_fallbackAccelX) * aa;
					m_fallbackAccelY += (rawAy - m_fallbackAccelY) * aa;
				} else {
					m_fallbackAccelX = rawAx;
					m_fallbackAccelY = rawAy;
				}
			} else {
				m_fallbackAccelX = 0.0f;
				m_fallbackAccelY = 0.0f;
			}
			m_fallbackPrevVelX = m_velX;
			m_fallbackPrevVelY = m_velY;
			m_hasFallbackPrevVel = true;

			if (isMoving) {
				if (cfg.inputDirHalfLifeSec > 1e-4f && m_speedXY > 1.0f && !reversingNow && m_hasFallbackSmoothedDir && frameDt > 1e-4f) {
					const float dYaw = Math::WrapPi(desiredWorldYaw - m_fallbackSmoothedDirYaw);
					if (std::abs(dYaw) < 2.00f) {
						m_fallbackSmoothedDirYaw = Math::Wrap2Pi(
							m_fallbackSmoothedDirYaw + dYaw * Math::ExpAlpha(frameDt, cfg.inputDirHalfLifeSec, 1e-4f));
					} else {
						m_fallbackSmoothedDirYaw = desiredWorldYaw;
					}
				} else {
					m_fallbackSmoothedDirYaw = desiredWorldYaw;
					m_hasFallbackSmoothedDir = true;
				}
			} else {
				m_hasFallbackSmoothedDir = false;
			}

			Movement::SmoothMover::PredictionState rolloutMoverState{};
			if (moverState && moverState->valid) {
				rolloutMoverState = *moverState;
			} else {
				rolloutMoverState.valid = true;
				rolloutMoverState.smoothedAccelX = m_fallbackAccelX;
				rolloutMoverState.smoothedAccelY = m_fallbackAccelY;
				rolloutMoverState.hasSmoothedDir = m_hasFallbackSmoothedDir;
				rolloutMoverState.previousDesiredYaw = desiredWorldYaw;
				rolloutMoverState.smoothedDirYaw = m_fallbackSmoothedDirYaw;
				rolloutMoverState.turnSign = m_lastTurnSign;
				rolloutMoverState.activeTurnSign = extTurnSign;
				rolloutMoverState.prevYawVel = m_smoothedHeadingYawRateCw;
				rolloutMoverState.smoothedYawVel = m_smoothedHeadingYawRateCw;
				rolloutMoverState.circlingTimeSec = m_circlingTimeSec;
				rolloutMoverState.circlingSign = m_circlingSign;
				rolloutMoverState.inReversalPivot = reversingNow;
				rolloutMoverState.reversalTargetYaw = desiredWorldYaw;
				rolloutMoverState.reversalPivotElapsed = 0.0f;
			}

			// Cache lightweight parameters for deferred PredictFuture() rollout (shared SmoothMover physics).
			m_pendingRollout = {
				.timeSec = timeSec,
				.capX = capX,
				.capY = capY,
				.headingRad = headingRad,
				.camYawRad = camYawRad,
				.moveX = isMoving ? moveX : 0.0f,
				.moveY = isMoving ? moveY : 0.0f,
				.mocapScale = mocapScale,
				.speedScale = effSpeedScale,
				.desiredPhysSpeedMps = desiredPhysSpeedMps,
				.extrapSteerRateCw = extrapSteerRateCw,
				// Once heading and steering agree, a short decay underpredicts the
				// bend enough to alternate between a straight stride and a bank.
				.steerHalfLifeSec = 0.65f + (effSustainedCurveDir * extrapSteerRateCw > 0.0f
					? 1.35f * Math::Smoothstep(0.16f, 0.40f, m_steerHoldSec) * (1.0f - m_intentVolatility)
					: 0.0f),
				.effSprint = effSprint,
				.walkMode = walkMode,
				.isCrouching = isCrouching,
				.isMoving = isMoving,
				.reversingNow = reversingNow,
				.moverState = rolloutMoverState,
				.cfg = cfg,
				.valid = true,
			};

			ioQuery.smoothedSpeedXY = curClipSpeed;
			ioQuery.actualSpeedXY = m_speedXY;
			ioQuery.desiredSpeedXY = targetClipSpeed;
			ioQuery.speedScale = effSpeedScale;
			ioQuery.turnAngleRad = turnAngleRad;
			ioQuery.sustainedCut90 = sustainedCut90;
			ioQuery.preparingWalkCut = responsiveCut && walkMode && m_sharpCutSinceSec >= 0.0 && !sustainedCut90;
			// Neutral input clears the mover's camera lag immediately. Keep
			// the braking stride on the hips until its orientation warp fades,
			// or the residual correction swings the torso past the stop.
			m_cameraApproach = cfg.smoothCamera && !effSprint && !isCrouching &&
				(hasMoveInput ? std::abs(rolloutMoverState.camera.facingLag) > 1e-4f :
					m_cameraApproach && m_speedXY > 0.25f);
			// The game can drop sprint near the plant. Keep steering until
			// the turn hands off, without forcing sprint speed or filtering input.
			m_steerSprint = cfg.smoothCamera && hasMoveInput && !isCrouching && !walkMode &&
				(effSprint || (m_steerSprint && outgoing && outgoing->isTurn));
			ioQuery.steerSprint = m_steerSprint;
			ioQuery.matchPivotTiming = cfg.matchPivotTiming;
			ioQuery.desiredFacingDeltaCw = Math::WrapPi(desiredWorldYaw - headingRad);
			ioQuery.cameraSteering = m_cameraApproach || m_steerSprint;
			ioQuery.sprintHeld = effSprint;
			// Stop matching runs after the release debounce. A sprint can be
			// down to jogging speed by then, even with both keys released.
			if (hasMoveInput || (m_speedXY < 0.25f && heldBeforeRelease == 0.0f)) {
				m_sprintApproach = hasMoveInput && effSprint && m_speedXY > cfg.jogSpeedMps * effSpeedScale;
			}
			ioQuery.brakingFromSprint = !hasMoveInput && m_sprintApproach;
			if (hasMoveInput || isCrouching || (!sprintPivot && (effSprint || m_sprintApproach))) {
				m_stopFacing = {};
			} else if (heldBeforeRelease >= 0.16f) {
				// Capture once, before the release debounce loses the approach speed
				// and turn rate. A key swap or short tap must not launch a long turn.
				m_releaseTimeSec = timeSec;
				const bool useApproach = m_speedXY < 0.45f * effSpeedScale;
				const float vx = useApproach ? approachX : m_velX, vy = useApproach ? approachY : m_velY;
				// A reversal can already have advanced the capsule on this release
				// tick. Choose the brake from the last held pose. StopRotation then
				// subtracts the heading already covered before the new clip starts.
				const float approachHeading = pivot && outgoing->isTurn180 && m_count > 1 ?
					At(1).heading : headingRad;
				m_stopFacing = (pivot || FastHypot(vx, vy) >= 0.45f * effSpeedScale) ?
					StopFacing::Predict(approachHeading, releaseFacing, vx, vy,
						m_smoothedHeadingYawRateCw, m_smoothedCamYawRateCw,
						m_wasReversing ? m_lastTurnSign : 0.0f, pivot ? outgoing : nullptr) : StopFacing{};
				if (cfg.matchPivotTiming && pivot && m_stopFacing.fromTurn) {
					m_stopFacing.pivotGait = outgoing->gait;
					// The capsule already leads the sprint plant. Adding
					// its yaw momentum here would rotate the brake twice.
					if (sprintPivot) {
						m_stopFacing.coastCw = 0.0f;
						m_stopFacing.turnsAfterPlant = outgoing->turnsAfterPlant;
						m_stopFacing.approachSpeed = -(vx * std::sin(releaseFacing) + vy * std::cos(releaseFacing)) / effSpeedScale;
						// On a late plant the mesh still needs a half-turn when
						// the capsule has already covered the first quarter.
						if (outgoing->turnsAfterPlant && m_stopFacing.approachSpeed < 0.f &&
						    std::abs(m_stopFacing.turnCw) > 80.f * Math::kDegToRad)
							m_stopFacing.style = m_stopFacing.turnCw < 0.f ? StopStyle::kLeft180 : StopStyle::kRight180;
					}
				}
				// Once the camera has stopped, finish the remaining angle toward
				// the last movement vector. A new pan during braking cannot steer it.
				const float remaining = Math::WrapPi(releaseFacing - approachHeading);
				if (m_cameraApproach && !pivot && m_stopFacing.style == StopStyle::kForward &&
				    std::abs(m_smoothedCamYawRateCw) < 0.20f && std::abs(remaining) < 0.60f &&
				    remaining * m_smoothedHeadingYawRateCw > 0.0f) {
					m_stopFacing = { .coastCw = remaining, .turnCw = remaining,
						.releaseHeading = approachHeading, .cameraBrake = true };
				}
				// The first loop can still carry the pivot's yaw. Finish at the
				// requested heading instead of coasting past it on release.
				if (responsiveCut && m_lastPivotSec >= 0.0 && timeSec - m_lastPivotSec <= 0.15 &&
				    outgoing && (pivot || (outgoing->isLoop && !outgoing->isArcLoop)) &&
				    m_stopFacing.style == StopStyle::kForward && std::abs(m_smoothedCamYawRateCw) < 0.20f &&
				    std::abs(Math::WrapPi(releaseFacing - headingRad)) < 0.45f) {
					m_stopFacing = { .turnCw = Math::WrapPi(releaseFacing - headingRad),
						.releaseHeading = headingRad, .fromTurn = true };
				}
				m_lastPivotSec = -1.0;
			} else if (m_speedXY < 0.25f * effSpeedScale && timeSec - m_releaseTimeSec > 0.12) {
				// A Snappy walk can reach rest before release confirmation.
				// Expire this request well before the selected clip settles.
				m_stopFacing = {};
			} else if (m_stopFacing.coastCw != 0.0f) {
				// The driver has already carried this part of the angular momentum
				// through the neutral-input debounce. Do not apply it twice on entry.
				m_stopFacing.coastCw -= m_stopFacing.Coast(frameDt);
			}
			ioQuery.stopFacing = m_stopFacing;
			// Both an upright jog brake and an ordinary walk can select the
			// same Walk_Stop asset. Keep the approach gait through the entire
			// stop, including releases between foot plants at zero native speed.
			if (hasMoveInput || isCrouching)
				m_walkApproach = hasMoveInput && walkMode && !isCrouching && !effSprint;
			ioQuery.walkMode = walkMode || m_walkApproach;
			ioQuery.pendingWalkStart = walkMode && !isMoving && m_moveInputHeldSec > 0.0f;
			ioQuery.walkSupport = -1;
			ioQuery.isCrouching = isCrouching;
			ioQuery.inReversal = reversingNow;
			ioQuery.isCircling = isCircling;
			ioQuery.sustainedCurveDir = effSustainedCurveDir;
			ioQuery.isMoving = isMoving;
			ioQuery.headingYawRateCw = m_smoothedHeadingYawRateCw;
			ioQuery.camYawRateCw = m_smoothedCamYawRateCw;
			ioQuery.steerYawRateCw = extrapSteerRateCw;
			ioQuery.intentVolatility = m_intentVolatility;
			ioQuery.turnDirHint = reversingNow ? ((m_lastTurnSign >= 0.0f) ? 1 : -1) : 0;
			ioQuery.capsuleTurnDir = (std::abs(extTurnSign) > 0.5f) ? ((extTurnSign >= 0.0f) ? 1 : -1) : 0;
			// Walking can select Turn_180 below the mover's jog pivot threshold.
			if (!reversingNow && cfg.resolveReversalSide && walkMode && !isCrouching &&
			    isMoving && turnAngleRad >= 1.85f)
				ioQuery.turnDirHint = ioQuery.capsuleTurnDir;
			ioQuery.crispStops = cfg.crispStops;
			ioQuery.springStops = cfg.brakeSmoothingSec > 0.0f && (!isCrouching || cfg.matchPivotTiming);
			ioQuery.profileWalkSpeedMps = cfg.walkSpeedMps;
			ioQuery.profileJogSpeedMps = cfg.jogSpeedMps;
			ioQuery.profileSprintSpeedMps = cfg.sprintSpeedMps;
			ioQuery.walkClipSpeedMps = cfg.walkClipSpeedMps;
			ioQuery.jogClipSpeedMps = cfg.jogClipSpeedMps;
			if (ioQuery.springStops && !isMoving && targetClipSpeed < 0.15f) {
				const auto brake = rolloutMoverState.brake.tau > 0.0f ? rolloutMoverState.brake :
					Movement::BrakeSpring::Begin(
						m_speedXY, std::clamp(effSpeedScale, 0.55f, 1.65f), cfg.brakeSmoothingSec,
						cfg.jogSpeedMps, cfg.sprintSpeedMps, cfg.surface.brake, isCrouching ? 1.0f : cfg.response.stopDistance);
				ioQuery.predictedStopDistM = brake.DistanceLeft();
				ioQuery.predictedStopTimeSec = brake.TimeLeft();
			} else if (!isMoving && targetClipSpeed < 0.15f) {
				const float brakeRate = isCrouching ? 1.0f : 1.0f / cfg.response.stopDistance;
				const StopBrakingParams bp{
					.speedMps = m_speedXY,
					.speedScale = effSpeedScale,
					.stopDragRate = cfg.stopDragRate * brakeRate,
					.stopLinearDecelMps2 = cfg.stopLinearDecelMps2 * brakeRate,
					.combatStrafeMode = false,
					.isCrouching = isCrouching,
					.discreteDtSec = (frameDt > 1e-4f) ? std::clamp(frameDt, 0.004f, 0.050f) : (1.0f / 60.0f),
				};
				ioQuery.predictedStopDistM = StopDistanceMatcher::PredictRemainingStopDistM(bp);
				ioQuery.predictedStopTimeSec = StopDistanceMatcher::PredictRemainingStopTimeSec(bp);
			} else {
				ioQuery.predictedStopDistM = -1.0f;
				ioQuery.predictedStopTimeSec = -1.0f;
			}
			m_wasReversing = reversingNow;
		}

		// Populates past (-0.2s) and future (+0.2s, +0.4s, +0.6s, +1.0s) trajectory points on ioQuery
		// by simulating a cloned SmoothMover with hoisted exp() factors and decay-guarded steering-rate
		// curve extrapolation, guaranteeing 1:1 agreement with live movement physics.
		void PredictFuture(QueryFeatures& ioQuery) const noexcept
		{
			if (!m_pendingRollout.valid) {
				return;
			}
			const auto& p = m_pendingRollout;
			const float cosH = std::cos(p.headingRad);
			const float sinH = std::sin(p.headingRad);

			// 1. Past trajectory point (-0.2s) from recorded capsule history (in mocap-speed scale).
			const Sample past02 = SamplePast(p.timeSec + kTrajOffsetsSec[0]);
			Math::WorldDeltaToActorLocal(
				(past02.x - p.capX) * p.mocapScale,
				(past02.y - p.capY) * p.mocapScale,
				cosH, sinH,
				ioQuery.trajPosXY[0][0],
				ioQuery.trajPosXY[0][1]);
			Math::WorldDeltaToActorLocal(
				std::sin(past02.heading), std::cos(past02.heading),
				cosH, sinH,
				ioQuery.trajDirXY[0][0], ioQuery.trajDirXY[0][1]);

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
			sim.RestorePredictionState(m_velX, m_velY, p.moverState);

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
					ioQuery.trajPosXY[s][0], ioQuery.trajPosXY[s][1]);
				// Before a clip is chosen, estimate its facing curve. Travel
				// still follows the independent physical braking rollout.
				const auto& facing = ioQuery.stopFacing;
				float predictedHeading = simHeading;
				if (facing.turnCw != 0.0f || facing.coastCw != 0.0f) {
					const float fraction = facing.turnCw == 0.0f ? 0.0f :
						Math::Smoothstep(0.06f, std::abs(facing.turnCw) > 2.35f ? 0.92f : 0.60f, targetT);
					predictedHeading += facing.AngleAt(targetT, fraction);
				}
				Math::WorldDeltaToActorLocal(
					std::sin(predictedHeading), std::cos(predictedHeading),
					cosH, sinH,
					ioQuery.trajDirXY[s][0], ioQuery.trajDirXY[s][1]);
			}
		}

		// Exact retargeted UE 5.8 GASP M_Neutral directional speeds (m/s) for 8-way combat strafing.
		[[nodiscard]] static float StrafeClipSpeedForDir(
			bool  isCrouching,
			bool  effSprint,
			bool  walkOrAds,
			float moveLocalY) noexcept
		{
			if (effSprint && !isCrouching && moveLocalY > 0.25f) {
				return 7.16f;
			}
			const float fwd = isCrouching ? 2.30f : (walkOrAds ? 2.05f : 5.11f);
			const float side = isCrouching ? 2.05f : (walkOrAds ? 1.84f : 3.58f);
			const float back = isCrouching ? 1.84f : (walkOrAds ? 1.53f : 3.07f);
			const float y = std::clamp(moveLocalY, -1.0f, 1.0f);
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
			double         timeSec,
			float          capX,
			float          capY,
			float          headingRad,
			float          camYawRad,
			float          moveX,
			float          moveY,
			bool           sprintHeld,
			bool           walkMode,
			QueryFeatures& ioQuery,
			const Config&  cfg = {},
			bool           isCrouching = false,
			bool           hasNativeSpeed = false,
			float          nativeSpeedMps = 0.0f,
			float          offsetRootYawCw = 0.0f,
			bool           hasAuthVel = false,
			float          authVelX = 0.0f,
			float          authVelY = 0.0f,
			float          simDtSec = -1.0f) noexcept
		{
			if (m_count > 0) {
				const auto& prev = At(0);
				const double dt = timeSec - prev.t;
				const float  dist = FastHypot(capX - prev.x, capY - prev.y);
				if (dt < -0.05 || dt > 1.0 || dist > 2.5f) {
					Reset();
				}
			}

			const float visualHeadingRad = Math::Wrap2Pi(headingRad + offsetRootYawCw);
			Push({ timeSec, capX, capY, visualHeadingRad });

			const Sample pastVel = SamplePast(timeSec - cfg.velWindowSec);
			const double velDt = timeSec - pastVel.t;
			float rawVelX = 0.0f;
			float rawVelY = 0.0f;
			float rawSpd = 0.0f;
			if (velDt > 0.01) {
				rawVelX = static_cast<float>((capX - pastVel.x) / velDt);
				rawVelY = static_cast<float>((capY - pastVel.y) / velDt);
				rawSpd = FastHypot(rawVelX, rawVelY);
			}
			if (hasAuthVel && std::isfinite(authVelX) && std::isfinite(authVelY)) {
				const float authSpd = FastHypot(authVelX, authVelY);
				if (velDt > 0.03 && rawSpd < authSpd * 0.50f && (authSpd - rawSpd) > 1.50f) {
					m_velX = 0.5f * (authVelX + rawVelX);
					m_velY = 0.5f * (authVelY + rawVelY);
				} else {
					m_velX = authVelX;
					m_velY = authVelY;
				}
				m_speedXY = FastHypot(m_velX, m_velY);
			} else {
				m_velX = rawVelX;
				m_velY = rawVelY;
				m_speedXY = rawSpd;
			}

			float frameDt = 0.0f;
			if (simDtSec > 1e-4f && std::isfinite(simDtSec)) {
				frameDt = std::clamp(simDtSec, 0.004f, 0.1f);
			} else if (m_count >= 2) {
				frameDt = std::clamp(static_cast<float>(At(0).t - At(1).t), 0.0f, 0.1f);
			}

			// Measure smoothed clockwise visual heading yaw rate AND live camera yaw rate.
			const Sample pastYaw = SamplePast(timeSec - 0.09);
			const double yawDt = timeSec - pastYaw.t;
			float rawYawRateCw = 0.0f;
			if (yawDt > 0.02) {
				rawYawRateCw = Math::WrapPi(visualHeadingRad - pastYaw.heading) / static_cast<float>(yawDt);
				rawYawRateCw = std::clamp(rawYawRateCw, -8.0f, 8.0f);
			}
			const float yawAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.05f) : 1.0f;
			m_smoothedHeadingYawRateCw += (rawYawRateCw - m_smoothedHeadingYawRateCw) * yawAlpha;

			float rawCamRateCw = 0.0f;
			if (m_hasPrevCamYaw && frameDt > 1e-4f) {
				rawCamRateCw = std::clamp(Math::WrapPi(camYawRad - m_prevCamYawRad) / frameDt, -10.0f, 10.0f);
			}
			m_prevCamYawRad = camYawRad;
			m_hasPrevCamYaw = true;
			const float camAlpha = (frameDt > 1e-4f) ? Math::ExpAlpha(frameDt, 0.045f) : 1.0f;
			m_smoothedCamYawRateCw += (rawCamRateCw - m_smoothedCamYawRateCw) * camAlpha;

			// Micro-tap hysteresis from standstill Idle (0 ms latency once already moving).
			const float mag = std::min(1.0f, FastHypot(moveX, moveY));
			const bool hasMoveInput = Movement::HasActiveMoveInput(mag);
			bool isMoving = false;
			if (m_wasStationaryIdle) {
				const bool meetsExitThresh = (cfg.idleInputExitThresh <= Movement::kMoveInputDeadzone)
					? hasMoveInput
					: (mag >= cfg.idleInputExitThresh);
				const bool movingWithInput = hasMoveInput && (m_speedXY >= Movement::kMoveInputActiveSpeedMps);
				if (meetsExitThresh || movingWithInput) {
					m_moveInputHeldSec = std::min(1.0f, m_moveInputHeldSec + frameDt);
					if (m_moveInputHeldSec >= cfg.startTapDebounceSec || movingWithInput) {
						m_wasStationaryIdle = false;
						isMoving = true;
					}
				} else {
					m_moveInputHeldSec = 0.0f;
				}
			} else {
				if (hasMoveInput) {
					isMoving = true;
					m_moveInputHeldSec = std::min(1.0f, m_moveInputHeldSec + frameDt);
				} else {
					m_moveInputHeldSec = 0.0f;
					if (m_speedXY < 0.25f) {
						m_wasStationaryIdle = true;
					}
				}
			}

			const float cosC = std::cos(camYawRad);
			const float sinC = std::sin(camYawRad);
			const float cosH = std::cos(visualHeadingRad);
			const float sinH = std::sin(visualHeadingRad);
			float desDirX = 0.0f;
			float desDirY = 0.0f;
			float moveLocalX = 0.0f;
			float moveLocalY = 0.0f;
			if (isMoving) {
				const float invMag = 1.0f / mag;
				const float nx = moveX * invMag;
				const float ny = moveY * invMag;
				desDirX = nx * cosC + ny * sinC;
				desDirY = -nx * sinC + ny * cosC;
				Math::WorldDeltaToActorLocal(desDirX, desDirY, cosH, sinH, moveLocalX, moveLocalY);
			}

			// Detect ADS / Walk vs Hipfire Run vs Forward Sprint.
			// Starfield's live `Speed` graph var drops immediately to ~1.5-2.2 m/s on ADS / heavy walk,
			// scaled proportionally when a slower conditional pack is active.
			const float jogRatio = std::clamp(cfg.jogClipSpeedMps / 3.83f, 0.35f, 1.50f);
			const float walkRatio = std::clamp(cfg.walkClipSpeedMps / 1.69f, 0.35f, 1.50f);
			const float crouchRatio = std::clamp(cfg.crouchClipSpeedMps / 1.69f, 0.35f, 1.50f);
			const float sprintRatio = std::clamp(cfg.sprintClipSpeedMps / 5.98f, 0.35f, 1.50f);
			const bool effSprint = !isCrouching && sprintHeld && isMoving && (moveLocalY > 0.25f);
			const bool nativeSlow = hasNativeSpeed && (nativeSpeedMps > 0.10f) && (nativeSpeedMps <= 2.45f * jogRatio);
			const bool walkOrAds = !isCrouching && !effSprint &&
			                       (walkMode || (isMoving && mag < 0.55f) || nativeSlow);

			float refDirY = 1.0f;
			if (isMoving) {
				refDirY = moveLocalY;
			} else if (m_speedXY > 0.25f) {
				float velLocalX = 0.0f;
				float velLocalY = 0.0f;
				Math::WorldDeltaToActorLocal(m_velX / m_speedXY, m_velY / m_speedXY, cosH, sinH, velLocalX, velLocalY);
				refDirY = velLocalY;
			}

			const float strafeRatio = isCrouching ? crouchRatio : (effSprint ? sprintRatio : (walkOrAds ? walkRatio : jogRatio));
			const float dirClipSpeed = StrafeClipSpeedForDir(isCrouching, effSprint, walkOrAds, refDirY) * strafeRatio;
			const float defaultPhysFwd = (isCrouching ? 2.05f : (effSprint ? 6.35f : (walkOrAds ? 1.80f : 4.55f))) * strafeRatio;
			const float defaultPhysDir = defaultPhysFwd * (dirClipSpeed / std::max(0.5f, StrafeClipSpeedForDir(isCrouching, effSprint, walkOrAds, 1.0f) * strafeRatio));
			const float physRefSpeed = (isMoving && hasNativeSpeed && nativeSpeedMps >= 0.65f)
				? nativeSpeedMps
				: defaultPhysDir;
			const float mocapScale = std::clamp(dirClipSpeed / std::max(0.45f, physRefSpeed), 0.80f, 1.35f);

			const float targetClipSpeed = isMoving ? (dirClipSpeed * (walkOrAds && mag < 0.55f ? std::max(0.65f, mag / 0.55f) : mag)) : 0.0f;
			const float curClipSpeed = m_speedXY * mocapScale;

			float velDot = 1.0f;
			float turnAngleRad = 0.0f;
			if (m_speedXY > 0.45f && isMoving) {
				velDot = std::clamp((m_velX * desDirX + m_velY * desDirY) / m_speedXY, -1.0f, 1.0f);
				turnAngleRad = std::acos(velDot);
			}
			const float minPivotSpd = (isCrouching || walkOrAds) ? 1.05f : 1.45f;
			const bool strafeReversal = isMoving && (m_speedXY >= minPivotSpd) && (velDot < -0.50f);
			const float minCutSpd = (isCrouching || walkOrAds) ? 1.00f : 1.45f;
			const bool strafeCut90 = isMoving && !strafeReversal && (m_speedXY >= minCutSpd) &&
			                         (velDot >= -0.50f && velDot <= 0.35f);

			// Stationary Turn-In-Place target: driven strictly by true world-space yaw gap between
			// where our feet face (`visualHeadingRad`) and where the camera aims (`camYawRad`),
			// plus a forward lead from live mouse velocity `m_smoothedCamYawRateCw`.
			// Completely immune to Starfield's -27 deg capsule counter-windup AND zero-lag on stop.
			// Also respects OffsetRootBoneController::kMaxCombatComFromCapRad (+-52 deg around
			// capsule heading): once visual feet are already pinned against the +-52 deg capsule
			// envelope with < 17 deg of reachable headroom remaining, never re-trigger Stand_Turn
			// in an infinite stepping-in-place loop against a stationary off-axis capsule.
			constexpr float kMaxComFromCap = 0.91f;
			constexpr float kMinTurnHeadroom = 0.30f;
			const float offsetWrapped = Math::WrapPi(offsetRootYawCw);
			const float capCamErrCw = Math::WrapPi(camYawRad - headingRad);
			const float camErrCw = Math::WrapPi(camYawRad - visualHeadingRad);
			const float camErrSign = (camErrCw >= 0.0f) ? 1.0f : -1.0f;
			const float wallRoomRad = kMaxComFromCap - (offsetWrapped * camErrSign);
			const bool  capsuleTurningTowardCam = (m_smoothedHeadingYawRateCw * camErrSign) >= 0.35f;
			float turnInPlaceDeltaCw = 0.0f;
			if (!isMoving && m_speedXY < 0.30f) {
				const bool hasReachableHeadroom = capsuleTurningTowardCam || (wallRoomRad >= kMinTurnHeadroom);
				const bool sameDirSpin = (camErrCw * m_smoothedCamYawRateCw > 0.0f);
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
					(sameDirSpin && std::abs(camErrCw) >= 0.45f && std::abs(m_smoothedCamYawRateCw) >= 1.50f) ||
					(sameDirSpin && std::abs(camErrCw) >= 0.15f && std::abs(m_smoothedCamYawRateCw) >= 3.20f));
				if (triggerTurn) {
					const float sameDirLead = sameDirSpin ? (m_smoothedCamYawRateCw * 0.28f) : 0.0f;
					float desiredDelta = camErrCw + sameDirLead;
					if (!capsuleTurningTowardCam &&
					    std::abs(capCamErrCw) > kMaxComFromCap &&
					    std::abs(m_smoothedCamYawRateCw) < 0.50f) {
						desiredDelta = std::copysign(std::min(std::abs(desiredDelta), std::max(0.0f, wallRoomRad)), camErrCw);
					}
					turnInPlaceDeltaCw = std::clamp(desiredDelta, -3.05f, 3.05f);
				}
			}

			m_pendingStrafeRollout = {
				.timeSec = timeSec,
				.capX = capX,
				.capY = capY,
				.headingRad = visualHeadingRad,
				.headingYawRateCw = m_smoothedHeadingYawRateCw,
				.turnInPlaceDeltaCw = turnInPlaceDeltaCw,
				.mocapScale = mocapScale,
				.targetClipSpeed = targetClipSpeed,
				.desDirX = desDirX,
				.desDirY = desDirY,
				.isMoving = isMoving,
				.strafeReversal = strafeReversal,
				.cfg = cfg,
				.valid = true,
			};

			ioQuery.smoothedSpeedXY = curClipSpeed;
			ioQuery.actualSpeedXY = m_speedXY;
			ioQuery.desiredSpeedXY = targetClipSpeed;
			ioQuery.speedScale = 1.0f;
			ioQuery.turnAngleRad = turnAngleRad;
			ioQuery.sustainedCut90 = false;
			ioQuery.preparingWalkCut = false;
			ioQuery.cameraSteering = false;
			ioQuery.steerSprint = m_steerSprint = false;
			ioQuery.matchPivotTiming = false;
			ioQuery.crouchPivotHeading.reset();
			ioQuery.desiredFacingDeltaCw = 0.0f;
			m_cameraApproach = false;
			ioQuery.sprintHeld = effSprint;
			ioQuery.brakingFromSprint = false;
			m_sprintApproach = false;
			m_walkApproach = false;
			ioQuery.walkSupport = -1;
			m_stopFacing = {};
			ioQuery.stopFacing = {};
			ioQuery.walkMode = walkOrAds;
			ioQuery.isCrouching = isCrouching;
			ioQuery.inReversal = strafeReversal;
			ioQuery.isCircling = false;
			ioQuery.isMoving = isMoving;
			const float turnRef = (std::abs(turnInPlaceDeltaCw) >= 0.25f) ? turnInPlaceDeltaCw : camErrCw;
			ioQuery.turnDirHint = (turnRef >= 0.0f) ? 1 : -1;
			ioQuery.crispStops = cfg.crispStops;
			ioQuery.springStops = false;
			ioQuery.pendingWalkStart = false;
			ioQuery.profileWalkSpeedMps = cfg.walkSpeedMps;
			ioQuery.profileJogSpeedMps = cfg.jogSpeedMps;
			ioQuery.profileSprintSpeedMps = cfg.sprintSpeedMps;
			ioQuery.walkClipSpeedMps = cfg.walkClipSpeedMps;
			ioQuery.jogClipSpeedMps = cfg.jogClipSpeedMps;
			if (!isMoving && targetClipSpeed < 0.15f) {
				const StopBrakingParams bp{
					.speedMps = m_speedXY,
					.speedScale = 1.0f,
					.stopDragRate = cfg.stopDragRate,
					.stopLinearDecelMps2 = cfg.stopLinearDecelMps2,
					.combatStrafeMode = true,
					.isCrouching = isCrouching,
					.discreteDtSec = (frameDt > 1e-4f) ? std::clamp(frameDt, 0.004f, 0.050f) : (1.0f / 60.0f),
				};
				ioQuery.predictedStopDistM = StopDistanceMatcher::PredictRemainingStopDistM(bp);
				ioQuery.predictedStopTimeSec = StopDistanceMatcher::PredictRemainingStopTimeSec(bp);
			} else {
				ioQuery.predictedStopDistM = -1.0f;
				ioQuery.predictedStopTimeSec = -1.0f;
			}
			ioQuery.strafeMode = true;
			ioQuery.strafeReversal = strafeReversal;
			ioQuery.strafeCut90 = strafeCut90;
			ioQuery.headingYawRateCw = m_smoothedHeadingYawRateCw;
			ioQuery.camYawRateCw = m_smoothedCamYawRateCw;
			ioQuery.camErrCw = camErrCw;
			ioQuery.turnInPlaceDeltaCw = turnInPlaceDeltaCw;
			ioQuery.moveLocalX = moveLocalX;
			ioQuery.moveLocalY = moveLocalY;
		}

		// Populates past (-0.2s) and future (+0.2, +0.4, +0.6, +1.0s) actor-local 8-way strafe
		// trajectory (constant forward facing during strafe; yaw rotation during stationary Turn-In-Place).
		void PredictFutureStrafe(QueryFeatures& ioQuery) const noexcept
		{
			if (!m_pendingStrafeRollout.valid) {
				return;
			}
			const auto& p = m_pendingStrafeRollout;
			const float cosH = std::cos(p.headingRad);
			const float sinH = std::sin(p.headingRad);

			// 1. Past trajectory point (-0.2s) from capsule history.
			const Sample past02 = SamplePast(p.timeSec + kTrajOffsetsSec[0]);
			Math::WorldDeltaToActorLocal(
				(past02.x - p.capX) * p.mocapScale,
				(past02.y - p.capY) * p.mocapScale,
				cosH, sinH,
				ioQuery.trajPosXY[0][0],
				ioQuery.trajPosXY[0][1]);
			Math::WorldDeltaToActorLocal(
				std::sin(past02.heading), std::cos(past02.heading),
				cosH, sinH,
				ioQuery.trajDirXY[0][0], ioQuery.trajDirXY[0][1]);

			// 2. Stationary Turn-In-Place vs 8-way camera-facing strafe rollout.
			// Read turnInPlaceDeltaCw from ioQuery (kept in sync with UpdateHistoryStrafe and
			// honors any caller-side stalled-turn suppression on the exact settle frame).
			const float tipDeltaCw = ioQuery.turnInPlaceDeltaCw;
			const bool stationaryTurn = !p.isMoving && (m_speedXY < 0.30f) &&
			                            (std::abs(tipDeltaCw) >= 0.45f);
			if (stationaryTurn) {
				// Past direction at Stand_Turn entry f=0 is straight ahead (0, +1); future curve matches
				// GASP's authored 045/090/135/180 root rotation (~0.16s exponential rise).
				ioQuery.trajPosXY[0][0] = 0.0f;
				ioQuery.trajPosXY[0][1] = 0.0f;
				ioQuery.trajDirXY[0][0] = 0.0f;
				ioQuery.trajDirXY[0][1] = 1.0f;
				const float targetTurnCw = std::clamp(tipDeltaCw, -3.05f, 3.05f);
				for (std::uint32_t s = 1; s < kMmdbTrajSamples; ++s) {
					const float t = kTrajOffsetsSec[s];
					ioQuery.trajPosXY[s][0] = 0.0f;
					ioQuery.trajPosXY[s][1] = 0.0f;
					const float frac = std::clamp(1.0f - std::exp(-t / 0.16f), 0.0f, 1.0f);
					const float dHeadingCw = std::clamp(targetTurnCw * frac, -Math::kPi + 0.05f, Math::kPi - 0.05f);
					ioQuery.trajDirXY[s][0] = std::sin(dHeadingCw);
					ioQuery.trajDirXY[s][1] = std::cos(dHeadingCw);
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
			float simVx = m_velX * p.mocapScale;
			float simVy = m_velY * p.mocapScale;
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
					ioQuery.trajPosXY[s][0], ioQuery.trajPosXY[s][1]);
				// In camera-facing strafe, future facing stays aligned with actor forward (0, +1).
				ioQuery.trajDirXY[s][0] = 0.0f;
				ioQuery.trajDirXY[s][1] = 1.0f;
			}
		}

		void UpdateAndPredictStrafe(
			double         timeSec,
			float          capX,
			float          capY,
			float          headingRad,
			float          camYawRad,
			float          moveX,
			float          moveY,
			bool           sprintHeld,
			bool           walkMode,
			QueryFeatures& ioQuery,
			const Config&  cfg = {},
			bool           isCrouching = false,
			bool           hasNativeSpeed = false,
			float          nativeSpeedMps = 0.0f,
			float          offsetRootYawCw = 0.0f,
			bool           hasAuthVel = false,
			float          authVelX = 0.0f,
			float          authVelY = 0.0f,
			float          simDtSec = -1.0f) noexcept
		{
			UpdateHistoryStrafe(
				timeSec, capX, capY, headingRad, camYawRad,
				moveX, moveY, sprintHeld, walkMode, ioQuery,
				cfg, isCrouching, hasNativeSpeed, nativeSpeedMps, offsetRootYawCw,
				hasAuthVel, authVelX, authVelY, simDtSec);
			PredictFutureStrafe(ioQuery);
		}

		// Record current frame's capsule world position & visual heading (OffsetRootBone world heading),
		// and build actor-local trajectory aligned with UE 5.8 GASP's straight-line Mover dynamics.
		void UpdateAndPredict(
			double         timeSec,
			float          capX,
			float          capY,
			float          headingRad,
			float          camYawRad,
			float          moveX,
			float          moveY,
			bool           sprintHeld,
			bool           walkMode,
			QueryFeatures& ioQuery,
			const Config&  cfg = {},
			bool           inReversalHint = false,
			bool           isCrouching = false,
			float          committedTurnSign = 0.0f,
			bool           hasAuthVel = false,
			float          authVelX = 0.0f,
			float          authVelY = 0.0f,
			float          capsuleTurnSign = 0.0f,
			float          simDtSec = -1.0f,
			const Movement::SmoothMover::PredictionState* moverState = nullptr) noexcept
		{
			UpdateHistory(
				timeSec, capX, capY, headingRad, camYawRad,
				moveX, moveY, sprintHeld, walkMode, ioQuery,
				cfg, inReversalHint, isCrouching, committedTurnSign,
				hasAuthVel, authVelX, authVelY, 1.0f, -1.0f, capsuleTurnSign, simDtSec, moverState);
			PredictFuture(ioQuery);
		}

		[[nodiscard]] float SmoothedVelX() const noexcept { return m_velX; }
		[[nodiscard]] float SmoothedVelY() const noexcept { return m_velY; }
		[[nodiscard]] float SmoothedSpeedXY() const noexcept { return m_speedXY; }

	private:
		[[nodiscard]] static float FastHypot(float x, float y) noexcept
		{
			return Math::FastHypot(x, y);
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

		void Push(const Sample& s) noexcept
		{
			m_ring[m_head] = s;
			m_head = (m_head + 1) % kCapacity;
			if (m_count < kCapacity) ++m_count;
		}

		// Index 0 = most recent, m_count - 1 = oldest.
		[[nodiscard]] const Sample& At(std::size_t ageIdx) const noexcept
		{
			const std::size_t idx = (m_head + kCapacity - 1 - ageIdx) % kCapacity;
			return m_ring[idx];
		}

		[[nodiscard]] Sample SamplePast(double targetTime) const noexcept
		{
			if (m_count == 0) return {};
			if (m_count == 1 || targetTime >= At(0).t) return At(0);
			for (std::size_t i = 1; i < m_count; ++i) {
				const auto& older = At(i);
				const auto& newer = At(i - 1);
				if (older.t <= targetTime) {
					const double span = newer.t - older.t;
					const float  a = span > 1e-6 ? static_cast<float>((targetTime - older.t) / span) : 0.0f;
					// Shortest-arc heading interpolation
					const float dh = Math::WrapPi(newer.heading - older.heading);
					return {
						targetTime,
						older.x + (newer.x - older.x) * a,
						older.y + (newer.y - older.y) * a,
						older.heading + dh * a,
					};
				}
			}
			return At(m_count - 1);
		}

		std::array<Sample, kCapacity> m_ring{};
		std::size_t                   m_head = 0;
		std::size_t                   m_count = 0;
		float                         m_velX = 0.0f;
		float                         m_velY = 0.0f;
		float                         m_speedXY = 0.0f;
		float                         m_lastTurnSign = -1.0f;
		bool                          m_wasReversing = false;
		bool                          m_sprintApproach = false;
		bool                          m_walkApproach = false;
		bool                          m_cameraApproach = false;
		bool                          m_steerSprint = false;
		StopFacing                    m_stopFacing{};
		double                        m_releaseTimeSec = -1.0;
		double                        m_lastPivotSec = -1.0;
		double                        m_sharpCutSinceSec = -1.0;
		float                         m_sharpCutSign = 0.0f;
		float                         m_sharpCutPeakRad = 0.0f;
		float                         m_circlingTimeSec = 0.0f;
		float                         m_circlingSign = 0.0f;
		float                         m_curveHoldSec = 0.0f;
		bool                          m_discreteJogTurn = false;
		std::int8_t                   m_curveHoldSign = 0;
		bool                          m_wasStationaryIdle = false;
		float                         m_moveInputHeldSec = 0.0f;
		float                         m_smoothedHeadingYawRateCw = 0.0f;
		float                         m_prevCamYawRad = 0.0f;
		bool                          m_hasPrevCamYaw = false;
		float                         m_smoothedCamYawRateCw = 0.0f;
		float                         m_prevLocalInputYaw = 0.0f;
		bool                          m_hasPrevLocalInput = false;
		float                         m_prevDesiredYaw = 0.0f;
		bool                          m_hasPrevDesiredYaw = false;
		float                         m_steerYawRateCw = 0.0f;
		float                         m_steerHoldSec = 0.0f;
		float                         m_steerGapSec = 0.0f;
		float                         m_intentVolatility = 0.0f;
		float                         m_fallbackSmoothedDirYaw = 0.0f;
		bool                          m_hasFallbackSmoothedDir = false;
		float                         m_fallbackAccelX = 0.0f;
		float                         m_fallbackAccelY = 0.0f;
		float                         m_fallbackPrevVelX = 0.0f;
		float                         m_fallbackPrevVelY = 0.0f;
		bool                          m_hasFallbackPrevVel = false;
		PendingRollout                m_pendingRollout{};
		PendingStrafeRollout          m_pendingStrafeRollout{};
	};
}
