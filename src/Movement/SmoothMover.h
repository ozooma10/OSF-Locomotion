#pragma once

// Integrate horizontal velocity and facing. Use the clip's root motion for
// committed pivots and feed predicted braking distance to stop matching.
// Collision feedback limits momentum when the capsule hits a wall.
//
// Coordinate conventions (Starfield RH Z-up):
//   - Heading H is CLOCKWISE from +Y: forward(H) = (sin H, cos H), right(H) = (cos H, -sin H).
//   - World delta (dx, dy) -> actor-local dPos (+X right, +Y forward):
//       dPos[0] = dx * cos(H) - dy * sin(H)
//       dPos[1] = dx * sin(H) + dy * cos(H)

#include "Movement/DirectionalMath.h"
#include "Movement/BrakeSpring.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace OSF::Locomotion::Movement
{
	enum class RootMotionMode : std::uint8_t
	{
		kNone = 0,
		kStop = 1,
		kTurn180 = 2,
		kLandHold = 3,
		kStopFacing = 4,  // Track the authored heading without feeding speed back into braking.
		kSteeredTurn180 = 5, // Follow the plant and push-off, with yaw supplied by steering.
		kCrouchStopFacing = 6, // Finish a planted crouch turn in place.
		kSprintPlant = 7, // Matched sprint reversal with a distinct braking stride.
	};

	struct RootMotionDrive
	{
		RootMotionMode mode = RootMotionMode::kNone;
		float          speedMps = 0.0f;    // blended clip rootSpeedXY * playRate (m/s)
		bool           postApex = false;   // true once Turn_180 clip has reached/passed its braking apex
		float          yawRateCw = 0.0f;   // Turn_180 only: TurnPhaseMatcher-scaled clip CW rad/s
		bool           hasYawRate = false; // Turn_180 only: true while clip has remaining authored turn yaw
		float          stopHeadingRad = 0.0f;

		[[nodiscard]] static RootMotionMode TurnMode(bool steerSprint, bool sprintPlant) noexcept
		{
			if (sprintPlant) return RootMotionMode::kSprintPlant;
			return steerSprint ? RootMotionMode::kSteeredTurn180 : RootMotionMode::kTurn180;
		}

		[[nodiscard]] bool SteeredTurn() const noexcept
		{
			return mode == RootMotionMode::kSteeredTurn180 || mode == RootMotionMode::kSprintPlant;
		}

		[[nodiscard]] bool IsTurn180() const noexcept
		{
			return mode == RootMotionMode::kTurn180 || SteeredTurn();
		}
	};

	// A bounded absolute target survives the gap between the movement filter
	// and the final delta. Never add it to an already integrated native yaw.
	struct StopHeading
	{
		static constexpr float kMaxRate = 9.0f;
		float target = -1.0f;
		bool crouching = false;

		[[nodiscard]] bool Active() const noexcept { return target >= 0.0f && target <= kTwoPi; }

		[[nodiscard]] bool Resolve(float heading, float dt, float inputMag, float& yawDelta) const noexcept
		{
			if (!Active() || !std::isfinite(heading) || !(dt > 0.0f && dt <= 0.1f) ||
			    !std::isfinite(inputMag) || HasActiveMoveInput(inputMag)) return false;
			yawDelta = std::clamp(WrapPi(target - heading), -kMaxRate * dt, kMaxRate * dt);
			return true;
		}

		void Commit(float heading, float dt, float inputMag, float& yawDelta,
			bool hasLocalXY, float& localX, float& localY) const noexcept
		{
			float turn{};
			if (Resolve(heading, dt, inputMag, turn))
				CommitHeadingDelta(turn, yawDelta, hasLocalXY, localX, localY);
		}
	};

	class SmoothMover
	{
	public:
		struct Launch
		{
			float halfLifeSec;
			float walkAccel;
			float jogAccel;
		};

		struct Steering
		{
			float lateralFrictionRate;
			float maxLateralDecelMps2;
			float yawGain;
			float yawSmoothHalfLifeSec;
		};

		// Integrate just the camera component of a moving turn. Travel leads
		// facing. Local stick motion and key changes retain their own response.
		struct CameraSteering
		{
			float previousYaw = 0.0f;
			float travelLag = 0.0f;
			float facingLag = 0.0f;

			void Step(float yaw, float desiredStep, float dt, bool enabled) noexcept
			{
				const float delta = WrapPi(yaw - previousYaw);
				previousYaw = yaw;
				if (!enabled || std::abs(delta) > 0.35f || std::abs(WrapPi(desiredStep - delta)) > 0.35f) {
					travelLag = facingLag = 0.0f;
					return;
				}
				// Trapezoidal integration of lag' = input rate - lag / tau.
				// Bound the accumulated offset on fast spins and camera flicks.
				const auto follow = [dt](float lag, float step, float tau, float limit) {
					const float next = ((tau - 0.5f * dt) * lag + tau * step) / (tau + 0.5f * dt);
					return std::clamp(next, -limit, limit);
				};
				travelLag = follow(travelLag, delta, 0.11f, 0.35f);
				facingLag = follow(facingLag, delta, 0.30f, 0.90f);
			}
		};

		struct Response
		{
			float acceleration = 1.0f;
			float stopDistance = 1.0f;
			float turn = 1.0f;
			float sprintTurn = 1.0f;
		};

		struct Momentum
		{
			float walkStop = 1.0f;
			float jogStop = 1.0f;
			float sprintStop = 1.0f;
			float pivotTime = 0.0f;  // multiple of the source plant duration, zero uses direct braking
		};

		// Fit to 60 Hz Mover reversals. Sprint takes 160 ms to reach full
		// braking, the other gaits 120 ms. Ratios of consecutive samples
		// keep the remaining speed independent of the frame cadence.
		[[nodiscard]] static float PivotMomentum(float elapsed, float duration, float timeScale) noexcept
		{
			// Stretch both phases together so a longer jog keeps its jog ramp.
			const float ramp = (duration > 0.30f * timeScale ? 0.16f : 0.12f) * timeScale;
			const float t = elapsed < ramp ? 0.5f * elapsed * elapsed / ramp : elapsed - 0.5f * ramp;
			const float u = std::min(t / (duration - 0.5f * ramp), 1.0f);
			return (1.0f - u) * (1.0f - 0.38f * u);
		}

		struct Config
		{
			Response response{};
			Momentum momentum{};
			float walkSpeedMps = kWalkSpeedMps;
			float crouchSpeedMps = 2.00f;
			float crouchWalkSpeedMps = 1.35f;
			float jogSpeedMps = kJogSpeedMps;
			float sprintSpeedMps = kSprintSpeedMps;

			// Forward acceleration (clamped exponential approach -> C1 smooth start & gait transitions, zero kink).
			// Gait-differentiated to match UE 5.8 BP_MovementMode_Walking (Walk 5.0, Run 8.0, Sprint ramp 3.6, GaitDecel 3.2 m/s^2).
			float accelRate = 5.5f;             // exponential convergence rate (1/s)
			float walkAccelMps2 = 6.2f;         // Walk/Crouch launch ceiling
			float maxStartAccelMps2 = 9.5f;     // Run/Sprint initial launch (matches M_Relaxed_Run_Start_F)
			float sprintAccelMps2 = 5.0f;       // Run -> Sprint top-end ramp above jog speed (Smooth = 3.6 m/s^2)
			float maxExitAccelMps2 = 11.0f;     // crisp athletic push-off out of turns & 180-deg plant apex
			float gaitChangeDecelMps2 = 4.2f;   // gentle Sprint -> Run / Run -> Walk coast-down (Smooth = 3.2 m/s^2)

			// Ground-traction lateral decay on mouse curves & 45/90-deg turns (UE 5.8 Walk/Run=8 vs Sprint=4 TurnStrength).
			float lateralFrictionRate = 8.5f;         // Walk/Run athletic carving on mouse turns
			float maxLateralDecelMps2 = 16.5f;        // Walk/Run lateral traction ceiling (~1.7G)
			float sprintLateralFrictionRate = 5.8f;   // wider, weightier Sprint carving arcs (Smooth = 4.0)
			float sprintMaxLateralDecelMps2 = 13.0f;  // Sprint lateral traction ceiling (Smooth = 9.5 m/s^2)

			// Straight-line 180-deg reversal braking to exact 0.00 m/s plant apex.
			float reversalBrakeDecelMps2 = 19.5f;

			// Zero smoothing keeps the linear + viscous release model.
			float brakeSmoothingSec = 0.0f;
			SurfaceMotion surface{};
			float stopDragRate = 1.9f;
			float stopLinearDecelMps2 = 5.0f;
			float stopMinDecelMps2 = 1.8f;      // min decel floor during kStop root-motion coupling
			float stopSnapSpeedMps = 0.06f;

			// UE 5.8 athletic character facing turn rates (rad/s).
			float brakeTurnRateRadS = 3.6f;     // ~206 deg/s pre-apex hip commitment
			float exitTurnRateRadS = 7.6f;      // ~435 deg/s athletic apex pivot matching GASP Turn_180 (420-460 deg/s)
			float startTurnRateRadS = 7.2f;     // ~412 deg/s crisp reface start from rest
			float jogTurnRateRadS = 6.2f;       // ~355 deg/s fluid UE5 velocity-aligned curve steering
			float sprintTurnRateRadS = 5.4f;    // ~309 deg/s athletic high-speed carving
			float yawGain = 8.0f;
			float aimDesiredBias = 0.25f;         // velocity->desired facing blend on curves (0.25=Smooth/Resp, 0.60=Snappy)
			float yawSmoothHalfLifeSec = 0.0f;    // 0 = crisp responsive; ~0.048s = smooth UE5 C1 angular inertia
			float accelSmoothHalfLifeSec = 0.0f;  // 0 = instant accel; ~0.032s = UE5 Mover C2 S-curve jerk-limited accel
			float inputDirHalfLifeSec = 0.0f;     // 0 = instant WASD steps; ~0.022s = analog-like keyboard turn slew
			bool smoothCamera = false;
			bool resolveReversalSide = false;
			bool matchPivotTiming = false;
			std::optional<Steering> jogCurve;
			std::optional<Launch> straightLaunch;

			// Release can clear the gait flags before the first braking step.
			// Blend by physical entry speed, then keep the chosen spring until rest.
			[[nodiscard]] BrakeSpring BeginStop(float speed, float scale, bool crouching = false,
				BrakeSpring::Phase phase = BrakeSpring::Phase::kCruise) const noexcept
			{
				if (!(scale > 0.0f)) return {};
				const float pace = speed / scale;
				const float carry = pace < jogSpeedMps ?
					std::lerp(momentum.walkStop, momentum.jogStop, Math::Smoothstep(walkSpeedMps, jogSpeedMps, pace)) :
					std::lerp(momentum.jogStop, momentum.sprintStop, Math::Smoothstep(jogSpeedMps, sprintSpeedMps, pace));
				return BrakeSpring::Begin(speed, scale, brakeSmoothingSec, jogSpeedMps, sprintSpeedMps,
					surface.brake, crouching ? 1.0f : carry * response.stopDistance, phase);
			}
		};

		struct StepOutput
		{
			float velX = 0.0f;
			float velY = 0.0f;
			float speed = 0.0f;
			float targetSpeed = 0.0f;
			float yawVelRadS = 0.0f;
			StopHeading stopHeading{};
			bool  inReversalBrake = false;
			bool  inReversalPivot = false;
			float committedTurnSign = 0.0f; // +1 right (CW), -1 left (CCW) while inReversalPivot, 0 otherwise
			float activeTurnSign = 0.0f;    // +1 right (CW), -1 left (CCW) whenever turning or reversing, 0 when straight/idle
			float strideScale = 1.0f;
		};

		// Lightweight snapshot of SmoothMover's internal kinematic & smoothing state so
		// TrajectoryPredictor can run an exact cloned SmoothMover future rollout with zero drift.
		struct PredictionState
		{
			BrakeSpring brake{};
			bool  valid = false;
			float smoothedAccelX = 0.0f;
			float smoothedAccelY = 0.0f;
			bool  hasSmoothedDir = false;
			CameraSteering camera{};
			bool  jogCurveActive = false;
			bool  launching = false;
			float previousDesiredYaw = 0.0f;
			float smoothedDirYaw = 0.0f;
			float turnSign = -1.0f;
			float activeTurnSign = 0.0f;
			float prevYawVel = 0.0f;
			float smoothedYawVel = 0.0f;
			float circlingTimeSec = 0.0f;
			float circlingSign = 0.0f;
			bool  inReversalPivot = false;
			float reversalTargetYaw = 0.0f;
			float reversalPivotElapsed = 0.0f;
			float pivotBrakeSec = 0.0f;
		};

		// Loop-invariant exponential & trig factors for fixed-dt rollouts (eliminates ~240 exp/trig calls per rollout).
		struct StepExpFactors
		{
			float dt = 0.0f;
			float dirAlpha = 1.0f;
			float latExpNormal = 0.0f;
			float latExpSprint = 0.0f;
			float latExpCurve = 0.0f;
			float latExpNormalTurn = 0.0f;
			float latExpSprintTurn = 0.0f;
			float latExpCurveTurn = 0.0f;
			float yawAlphaCurve = 1.0f;
			float yawAlphaCurveTurn = 1.0f;
			float accExp = 0.0f;
			float accExpResp = 0.0f;
			float accExpTurn = 0.0f;
			float accExpSprintTurn = 0.0f;
			float accSmoothAlpha = 1.0f;
			float launchAlpha = 1.0f;
			float launchAlphaResp = 1.0f;
			float yawSmoothAlpha = 1.0f;
			float yawSmoothAlphaTurn = 1.0f;
			float yawSmoothAlphaSprintTurn = 1.0f;
			float responseTurn = 1.0f;
			float responseSprintTurn = 1.0f;
			float responseAccel = 1.0f;
			float inputMag = 0.0f;
			float inputLocalYaw = 0.0f;
			float fixedDesYaw = 0.0f;
			float fixedDesSin = 0.0f;
			float fixedDesCos = 1.0f;
			bool  crouchMode = false;
			bool  hasInputTrig = false;
			bool  hasFixedDesTrig = false;
			bool  valid = false;

			[[nodiscard]] static StepExpFactors Make(
				float         deltaTime,
				const Config& cfg,
				bool          crouch = false,
				bool          withInput = false,
				float         moveX = 0.0f,
				float         moveY = 0.0f,
				bool          fixedCam = false,
				float         camYawRad = 0.0f) noexcept
			{
				StepExpFactors f{};
				f.dt = std::clamp(deltaTime, 0.0f, 0.1f);
				if (f.dt <= 1e-5f) {
					return f;
				}
				f.crouchMode = crouch;
				const auto resp = crouch ? Response{} : cfg.response;
				f.responseTurn = resp.turn;
				f.responseSprintTurn = resp.sprintTurn;
				f.responseAccel = resp.acceleration;
				f.dirAlpha = (cfg.inputDirHalfLifeSec > 1e-4f)
					? Math::ExpAlpha(f.dt, cfg.inputDirHalfLifeSec, 1e-4f)
					: 1.0f;
				f.latExpNormal = 1.0f - std::exp(-cfg.lateralFrictionRate * f.dt);
				f.latExpSprint = 1.0f - std::exp(-cfg.sprintLateralFrictionRate * f.dt);
				f.latExpNormalTurn = (resp.turn == 1.0f)
					? f.latExpNormal
					: (1.0f - std::exp(-cfg.lateralFrictionRate * resp.turn * f.dt));
				f.latExpSprintTurn = (resp.sprintTurn == 1.0f)
					? f.latExpSprint
					: (1.0f - std::exp(-cfg.sprintLateralFrictionRate * resp.sprintTurn * f.dt));
				if (const auto& curve = cfg.jogCurve) {
					f.latExpCurve = 1.0f - std::exp(-curve->lateralFrictionRate * f.dt);
					f.latExpCurveTurn = (resp.turn == 1.0f)
						? f.latExpCurve
						: (1.0f - std::exp(-curve->lateralFrictionRate * resp.turn * f.dt));
					if (curve->yawSmoothHalfLifeSec > 1e-4f) {
						f.yawAlphaCurve = Math::ExpAlpha(f.dt, curve->yawSmoothHalfLifeSec, 1e-4f);
						f.yawAlphaCurveTurn = (resp.turn == 1.0f)
							? f.yawAlphaCurve
							: Math::ExpAlpha(f.dt, curve->yawSmoothHalfLifeSec / resp.turn, 1e-4f);
					}
				}
				f.accExp = 1.0f - std::exp(-cfg.accelRate * f.dt);
				f.accExpResp = (resp.acceleration == 1.0f)
					? f.accExp
					: (1.0f - std::exp(-cfg.accelRate * resp.acceleration * f.dt));
				f.accExpTurn = (resp.turn == 1.0f)
					? f.accExp
					: (1.0f - std::exp(-cfg.accelRate * resp.turn * f.dt));
				f.accExpSprintTurn = (resp.sprintTurn == 1.0f)
					? f.accExp
					: (resp.sprintTurn == resp.turn ? f.accExpTurn : (1.0f - std::exp(-cfg.accelRate * resp.sprintTurn * f.dt)));
				if (cfg.straightLaunch) {
					f.launchAlpha = Math::ExpAlpha(f.dt, cfg.straightLaunch->halfLifeSec, 1e-4f);
					f.launchAlphaResp = (resp.acceleration == 1.0f)
						? f.launchAlpha
						: Math::ExpAlpha(f.dt, cfg.straightLaunch->halfLifeSec / resp.acceleration, 1e-4f);
				}
				f.accSmoothAlpha = (cfg.accelSmoothHalfLifeSec > 1e-4f)
					? Math::ExpAlpha(f.dt, cfg.accelSmoothHalfLifeSec, 1e-4f)
					: 1.0f;
				if (cfg.yawSmoothHalfLifeSec > 1e-4f) {
					f.yawSmoothAlpha = Math::ExpAlpha(f.dt, cfg.yawSmoothHalfLifeSec, 1e-4f);
					f.yawSmoothAlphaTurn = (resp.turn == 1.0f)
						? f.yawSmoothAlpha
						: Math::ExpAlpha(f.dt, cfg.yawSmoothHalfLifeSec / resp.turn, 1e-4f);
					f.yawSmoothAlphaSprintTurn = (resp.sprintTurn == 1.0f)
						? f.yawSmoothAlpha
						: (resp.sprintTurn == resp.turn
							? f.yawSmoothAlphaTurn
							: Math::ExpAlpha(f.dt, cfg.yawSmoothHalfLifeSec / resp.sprintTurn, 1e-4f));
				}
				if (withInput) {
					f.inputMag = std::min(1.0f, FastHypot2D(moveX, moveY));
					f.inputLocalYaw = HasActiveMoveInput(f.inputMag) ? std::atan2(moveX, moveY) : 0.0f;
					f.hasInputTrig = true;
					if (fixedCam && HasActiveMoveInput(f.inputMag)) {
						f.fixedDesYaw = Wrap2Pi(camYawRad + f.inputLocalYaw);
						f.fixedDesSin = std::sin(f.fixedDesYaw);
						f.fixedDesCos = std::cos(f.fixedDesYaw);
						f.hasFixedDesTrig = true;
					}
				}
				f.valid = true;
				return f;
			}
		};

		[[nodiscard]] PredictionState CapturePredictionState() const noexcept
		{
			return {
				.brake = m_brake,
				.valid = true,
				.smoothedAccelX = m_smoothedAccelX,
				.smoothedAccelY = m_smoothedAccelY,
				.hasSmoothedDir = m_hasSmoothedDir,
				.camera = m_camera,
				.jogCurveActive = m_jogCurveActive,
				.launching = m_launching,
				.previousDesiredYaw = m_previousDesiredYaw,
				.smoothedDirYaw = m_smoothedDirYaw,
				.turnSign = m_turnSign,
				.activeTurnSign = m_activeTurnSign,
				.prevYawVel = m_prevYawVel,
				.smoothedYawVel = m_smoothedYawVel,
				.circlingTimeSec = m_circlingTimeSec,
				.circlingSign = m_circlingSign,
				.inReversalPivot = m_inReversalPivot,
				.reversalTargetYaw = m_reversalTargetYaw,
				.reversalPivotElapsed = m_reversalPivotElapsed,
				.pivotBrakeSec = m_inReversalPivot ? m_pivotBrakeSec : 0.0f,
			};
		}

		void RestorePredictionState(float velX, float velY, const PredictionState& state) noexcept
		{
			Reset();
			m_vx = std::isfinite(velX) ? std::clamp(velX, -28.0f, 28.0f) : 0.0f;
			m_vy = std::isfinite(velY) ? std::clamp(velY, -28.0f, 28.0f) : 0.0f;
			if (!state.valid) {
				return;
			}
			m_brake = state.brake;
			m_smoothedAccelX = std::isfinite(state.smoothedAccelX) ? state.smoothedAccelX : 0.0f;
			m_smoothedAccelY = std::isfinite(state.smoothedAccelY) ? state.smoothedAccelY : 0.0f;
			m_hasSmoothedDir = state.hasSmoothedDir;
			if (std::isfinite(state.camera.previousYaw) && std::isfinite(state.camera.travelLag) &&
			    std::isfinite(state.camera.facingLag))
				m_camera = state.camera;
			m_jogCurveActive = state.jogCurveActive;
			m_launching = state.launching;
			m_previousDesiredYaw = std::isfinite(state.previousDesiredYaw) ? state.previousDesiredYaw : 0.0f;
			m_smoothedDirYaw = std::isfinite(state.smoothedDirYaw) ? state.smoothedDirYaw : 0.0f;
			m_turnSign = (state.turnSign >= 0.0f) ? 1.0f : -1.0f;
			m_activeTurnSign = std::isfinite(state.activeTurnSign) ? state.activeTurnSign : 0.0f;
			m_prevYawVel = std::isfinite(state.prevYawVel) ? state.prevYawVel : 0.0f;
			m_smoothedYawVel = std::isfinite(state.smoothedYawVel) ? state.smoothedYawVel : 0.0f;
			m_circlingTimeSec = std::isfinite(state.circlingTimeSec) ? std::clamp(state.circlingTimeSec, 0.0f, 2.0f) : 0.0f;
			m_circlingSign = std::isfinite(state.circlingSign) ? state.circlingSign : 0.0f;
			m_inReversalPivot = state.inReversalPivot;
			// A Weighted sprint plant lasts 1.15 times the 417 ms Mover plant.
			m_pivotBrakeSec = state.pivotBrakeSec >= 0.12f && state.pivotBrakeSec <= 0.50f ? state.pivotBrakeSec : 0.0f;
			m_reversalTargetYaw = std::isfinite(state.reversalTargetYaw) ? state.reversalTargetYaw : 0.0f;
			m_reversalPivotElapsed = std::isfinite(state.reversalPivotElapsed) ? std::max(0.0f, state.reversalPivotElapsed) : 0.0f;
		}

		void Reset() noexcept
		{
			*this = {};
		}

		// Syncs internal velocity smoothly to live capsule velocity while yielded (airborne, crouched, drawn, 1P, F6 OFF).
		// Allows up to +/-28 m/s per axis so high-speed Grav Dash / boost landings carry smoothly into grounded coastdown.
		void SyncFromActual(float capX, float capY, float velX, float velY) noexcept
		{
			ClearTransientMotion();
			m_vx = std::isfinite(velX) ? std::clamp(velX, -28.0f, 28.0f) : 0.0f;
			m_vy = std::isfinite(velY) ? std::clamp(velY, -28.0f, 28.0f) : 0.0f;
			m_prevCapX = capX;
			m_prevCapY = capY;
			m_hasPrevCap = true;
			m_prevYawVel = 0.0f;
			m_smoothedYawVel = 0.0f;
			m_activeTurnSign = 0.0f;
			m_circlingTimeSec = 0.0f;
			m_circlingSign = 0.0f;
		}

		// Explicitly seeds 2D world velocity (e.g. from an external momentum-preserving Blink carry notification).
		void SeedVelocity(float velX, float velY) noexcept
		{
			if (std::isfinite(velX) && std::isfinite(velY)) {
				ClearTransientMotion();
				m_vx = std::clamp(velX, -28.0f, 28.0f);
				m_vy = std::clamp(velY, -28.0f, 28.0f);
			}
		}

		// One-way wall-collision bleed: compares actual post-Havok capsule displacement against
		// our previous commanded velocity and smoothly clamps momentum if blocked by solid geometry,
		// without injecting Havok frame-pacing chatter on open ground or slopes.
		// When preserveTeleportVelocity is true (e.g. momentum-preserving Blink), a >2.0m single-frame
		// displacement updates the tracked capsule position without zeroing m_vx/m_vy.
		void ObserveCapsulePosition(
			float capX,
			float capY,
			float deltaTime,
			bool  preserveTeleportVelocity = false) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.002f, 0.1f);
			if (!m_hasPrevCap) {
				m_prevCapX = capX;
				m_prevCapY = capY;
				m_hasPrevCap = true;
				return;
			}
			const float dx = capX - m_prevCapX;
			const float dy = capY - m_prevCapY;
			m_prevCapX = capX;
			m_prevCapY = capY;

			const float dist = FastHypot2D(dx, dy);
			if (!std::isfinite(dist) || dist > 2.0f) {
				if (preserveTeleportVelocity && std::isfinite(dist)) {
					// Intentional momentum-preserving teleport (e.g. Blink): preserve m_vx/m_vy.
					m_emaProjRatio = 1.0f;
					m_inReversalPivot = false;
					return;
				}
				// Teleport / cell transition -> zero momentum cleanly.
				m_brake = {};
				m_vx = 0.0f;
				m_vy = 0.0f;
				m_emaProjRatio = 1.0f;
				m_inReversalPivot = false;
				return;
			}

			const float cmdSpd = FastHypot2D(m_vx, m_vy);
			if (cmdSpd > 0.65f) {
				const float actVx = dx / dt;
				const float actVy = dy / dt;
				const float projSpd = (actVx * m_vx + actVy * m_vy) / cmdSpd;
				const float ratio = std::clamp(projSpd / cmdSpd, 0.0f, 1.2f);
				const float alpha = 1.0f - std::exp(-dt / 0.055f);
				m_emaProjRatio += (ratio - m_emaProjRatio) * alpha;

				// Only bleed when genuinely obstructed (< 55% of commanded speed — slopes/stairs stay > 75%).
				if (m_emaProjRatio < 0.55f) {
					m_brake = {};
					const float clampAlpha = std::min(1.0f, dt * 16.0f);
					const float actSpd = FastHypot2D(actVx, actVy);
					const float targetVx = (actSpd < cmdSpd) ? actVx : m_vx;
					const float targetVy = (actSpd < cmdSpd) ? actVy : m_vy;
					m_vx += (targetVx - m_vx) * clampAlpha;
					m_vy += (targetVy - m_vy) * clampAlpha;
				}
			} else {
				m_emaProjRatio = 1.0f;
			}
		}

		// Advances unified 2D world velocity and athletic facing turn rate by deltaTime.
		//   walkMode               : true if walk toggle / analog walk band is active
		//   rm                     : optional live clip root-motion speed target for 1:1 Turn_180 & Stop coupling
		//   speedScale             : live Starfield SpeedMult ratio (1.0 normal, >1.0 Amp, <1.0 slowed)
		//   targetSpeedOverrideMps : optional explicit target speed (>= 0) from GaitSpeedResolver (eliminates gamepad double-scaling)
		[[nodiscard]] StepOutput Step(
			float                  moveX,
			float                  moveY,
			bool                   sprintHeld,
			bool                   walkMode,
			float                  camWorldYawRad,
			float                  actorHeadingRad,
			float                  deltaTime,
			const Config&          cfg = {},
			bool                   crouchMode = false,
			const RootMotionDrive& rm = {},
			float                  speedScale = 1.0f,
			float                  targetSpeedOverrideMps = -1.0f) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			return StepPrecomputed(
				moveX, moveY, sprintHeld, walkMode,
				camWorldYawRad, actorHeadingRad, dt, nullptr,
				cfg, crouchMode, rm, speedScale, targetSpeedOverrideMps);
		}

		// Identical physics to Step() using optional precomputed StepExpFactors for zero-exp()
		// fixed-dt future trajectory rollouts inside TrajectoryPredictor.
		[[nodiscard]] StepOutput StepPrecomputed(
			float                  moveX,
			float                  moveY,
			bool                   sprintHeld,
			bool                   walkMode,
			float                  camWorldYawRad,
			float                  actorHeadingRad,
			float                  deltaTime,
			const StepExpFactors*  preExp,
			const Config&          cfg = {},
			bool                   crouchMode = false,
			const RootMotionDrive& rm = {},
			float                  speedScale = 1.0f,
			float                  targetSpeedOverrideMps = -1.0f) noexcept
		{
			StepOutput out{};
			m_strafeScale = 1.f;
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const bool usePreExp = (preExp != nullptr) && preExp->valid && (std::abs(preExp->dt - dt) < 1e-5f) &&
			                       (preExp->crouchMode == crouchMode);
			const float inputMag = (preExp != nullptr && preExp->hasInputTrig)
				? preExp->inputMag
				: std::min(1.0f, FastHypot2D(moveX, moveY));
			// A zero target with input means the engine denied the move. A release still brakes.
			const bool zeroTarget = targetSpeedOverrideMps >= 0.0f && targetSpeedOverrideMps <= 0.01f;
			if ((zeroTarget && HasActiveMoveInput(inputMag)) || speedScale <= 0.01f) {
				Reset();
				return out;
			}
			const auto response = crouchMode ? Response{} : cfg.response;
			const float brakeRate = 1.0f / response.stopDistance;
			const float speedBefore = FastHypot2D(m_vx, m_vy);

			if (dt <= 1e-5f) {
				out.velX = m_vx;
				out.velY = m_vy;
				out.speed = speedBefore;
				out.inReversalPivot = m_inReversalPivot;
				return out;
			}

			const float effScale = std::isfinite(speedScale)
				? std::clamp(speedScale, 0.0f, 2.25f)
				: 1.0f;
			const float accelScale = std::clamp(effScale, 0.55f, 1.65f);
			if (!HasActiveMoveInput(inputMag)) {
				// Brake from the first input edge, including the clip debounce.
				const bool releasingPivot = m_hasSmoothedDir && cfg.brakeSmoothingSec > 0.0f && rm.IsTurn180() &&
					rm.hasYawRate && !zeroTarget && !crouchMode && !sprintHeld;
				auto phase = BrakeSpring::Phase::kCruise;
				if (cfg.matchPivotTiming && m_hasSmoothedDir && !zeroTarget && !crouchMode &&
				    rm.mode == RootMotionMode::kSprintPlant) {
					phase = m_pivotBrakeSec > 0.0f ? BrakeSpring::Phase::kApproach : BrakeSpring::Phase::kPushOff;
				}
				m_inReversalPivot = false;
				m_reversalPivotElapsed = 0.0f;
				m_hasSmoothedDir = false;
				m_camera = {};
				m_jogCurveActive = false;
				m_launching = false;
				const float prevVx = m_vx;
				const float prevVy = m_vy;
				const bool rootStop = !zeroTarget && rm.mode == RootMotionMode::kStop && std::isfinite(rm.speedMps);
				const bool springStop = cfg.brakeSmoothingSec > 0.0f && (!crouchMode || cfg.matchPivotTiming);
				if (rootStop || !springStop) m_brake = {};
				if (speedBefore > 0.0f && (speedBefore > cfg.stopSnapSpeedMps || m_brake.tau > 0.0f)) {
					float newSpeed = 0.0f;
					if (rootStop) {
						// Strictly non-increasing tracking toward clip rootSpeedXY * playRate so stopping
						// never surges forward, with a preset-aware deceleration floor so flat prefix frames never stall.
						const float rmSpd = std::clamp(rm.speedMps, 0.0f, 12.0f);
						const float targetSpd = std::min(speedBefore, rmSpd);
						const float trackAlpha = Math::ExpAlpha(dt, 0.015f);
						const float rawDrop = (speedBefore - targetSpd) * trackAlpha;
						const bool crispStopFloor = (cfg.stopMinDecelMps2 > 2.5f);
						const float minDrop = crispStopFloor
							? ((speedBefore * cfg.stopDragRate + cfg.stopMinDecelMps2 * accelScale) * brakeRate * dt)
							: (((speedBefore > 0.15f) ? (std::max(1.8f, cfg.stopMinDecelMps2) * accelScale) : 3.0f) * dt);
						const float maxDrop = 32.0f * dt;
						const float drop = std::clamp(std::max(rawDrop, minDrop), 0.0f, maxDrop);
						newSpeed = std::max(0.0f, speedBefore - drop);
						if (rmSpd <= cfg.stopSnapSpeedMps && newSpeed <= 0.14f) {
							newSpeed = 0.0f;
						}
					} else if (springStop) {
						if (m_brake.tau == 0.0f)
							m_brake = cfg.BeginStop(speedBefore, accelScale, crouchMode, phase);
						newSpeed = std::clamp(m_brake.Advance(dt), 0.0f, speedBefore);
						if (newSpeed <= 0.0f) m_brake = {};
					} else {
						const float decel = speedBefore * (cfg.stopDragRate * brakeRate) + (cfg.stopLinearDecelMps2 * brakeRate) * accelScale;
						newSpeed = std::max(0.0f, speedBefore - decel * dt);
					}
					const float scale = newSpeed / speedBefore;
					m_vx *= scale;
					m_vy *= scale;
				} else {
					m_vx = 0.0f;
					m_vy = 0.0f;
				}
				m_smoothedAccelX = (m_vx - prevVx) / dt;
				m_smoothedAccelY = (m_vy - prevVy) / dt;

				out.velX = m_vx;
				out.velY = m_vy;
				out.speed = FastHypot2D(m_vx, m_vy);
				out.targetSpeed = 0.0f;
				// The stop selected on release publishes its heading on the next
				// pose update. Bridge just that first step of an authored reversal.
				// A neutral key gap without a pivot still cannot turn the actor.
				float delta = 0.0f;
				if (rm.mode == RootMotionMode::kStopFacing && !zeroTarget && !crouchMode &&
				    StopHeading{ Wrap2Pi(rm.stopHeadingRad) }.Resolve(actorHeadingRad, dt, inputMag, delta)) {
					out.yawVelRadS = delta / dt;
					out.stopHeading.target = Wrap2Pi(actorHeadingRad + delta);
				} else if (cfg.matchPivotTiming && !zeroTarget && crouchMode &&
				           rm.mode == RootMotionMode::kCrouchStopFacing && rm.hasYawRate) {
					// Keep the plant side at the wrap seam. Follow the clip, with
					// a bounded catch-up rate as the authored yaw fades to zero.
					float remaining = WrapPi(rm.stopHeadingRad - actorHeadingRad);
					if (remaining * m_turnSign < -3.0f) remaining += m_turnSign * kTwoPi;
					if (remaining * m_turnSign > 0.0f) {
						const float rate = std::clamp(rm.yawRateCw * m_turnSign, 2.7f, 4.5f);
						out.yawVelRadS = m_turnSign * std::min(rate, std::abs(remaining) / dt);
						out.stopHeading = { Wrap2Pi(actorHeadingRad + out.yawVelRadS * dt), true };
					}
				} else if (releasingPivot) {
					const float remaining = WrapPi(m_previousDesiredYaw - actorHeadingRad);
					if (remaining * m_prevYawVel > 0.0f) {
						const float rate = std::min({ std::abs(m_prevYawVel), std::abs(remaining) / dt, StopHeading::kMaxRate });
						out.yawVelRadS = std::copysign(rate, remaining);
						out.stopHeading.target = Wrap2Pi(actorHeadingRad + out.yawVelRadS * dt);
					}
				}
				m_prevYawVel = out.yawVelRadS;
				m_smoothedYawVel = out.yawVelRadS;
				m_activeTurnSign = 0.0f;
				m_circlingTimeSec = 0.0f;
				m_circlingSign = 0.0f;
				out.inReversalBrake = false;
				out.inReversalPivot = false;
				return out;
			}

			const bool restarting = m_brake.tau > 0.0f;
			m_brake = {};
			// Desired world direction & target gait speed.
			// Optional subtle keyboard WASD slew softens binary 45/90-deg key jumps
			// into analog-like arcs while bypassing standstill launches and >115-deg 180-reversals for 0ms snap.
			const float rawDesiredYaw = (preExp != nullptr && preExp->hasFixedDesTrig)
				? preExp->fixedDesYaw
				: Wrap2Pi(camWorldYawRad + ((preExp != nullptr && preExp->hasInputTrig) ? preExp->inputLocalYaw : std::atan2(moveX, moveY)));
			const float desiredStep = WrapPi(rawDesiredYaw - m_previousDesiredYaw);
			const bool freshReverse = cfg.resolveReversalSide && m_hasSmoothedDir &&
				!sprintHeld && !crouchMode && rm.mode == RootMotionMode::kNone &&
				std::abs(desiredStep) > kPi - 0.12f && speedBefore > 0.60f;
			// Only carry momentum on successive medium-sized steps in the same
			// direction. A first press, continuous camera input and sharp cuts keep
			// their original response. Measure before input smoothing so a 90-degree
			// command cannot look like a 45-degree step on the following frame.
			if (cfg.jogCurve && m_hasSmoothedDir && !sprintHeld && !walkMode && !crouchMode &&
			    speedBefore >= 2.3f && !m_inReversalPivot && rm.mode == RootMotionMode::kNone) {
				// Enter within ~55 degrees. Allow ~72 once carving, since carrying
				// momentum increases the remaining angle at the next key change.
				// A single threshold alternated fast and smooth turns at 240-300 ms.
				const float errorLimit = m_jogCurveActive ? 1.25f : 0.96f;
				if (std::abs(desiredStep) > 0.001f) {
					const float turnRate = desiredStep > 0.0f ? m_prevYawVel : -m_prevYawVel;
					m_jogCurveActive = std::abs(desiredStep) >= kPi / 6 && std::abs(desiredStep) <= kPi / 3 && turnRate > 0.15f;
				}
				if (m_jogCurveActive) {
					const float error = std::abs(WrapPi(rawDesiredYaw - actorHeadingRad));
					m_jogCurveActive = error > 0.035f && error < errorLimit;
				}
			} else {
				m_jogCurveActive = false;
			}
			m_camera.Step(camWorldYawRad, desiredStep, dt,
				cfg.smoothCamera && m_hasSmoothedDir && speedBefore > 0.60f && !sprintHeld &&
				!crouchMode && !m_inReversalPivot && rm.mode == RootMotionMode::kNone);
			m_previousDesiredYaw = rawDesiredYaw;
			float desiredWorldYaw = Wrap2Pi(rawDesiredYaw - m_camera.travelLag);
			if (cfg.inputDirHalfLifeSec > 1e-4f && speedBefore > 1.0f && !m_inReversalPivot && m_hasSmoothedDir) {
				const float dYaw = WrapPi(desiredWorldYaw - m_smoothedDirYaw);
				if (std::abs(dYaw) < 2.00f) {
					const float dirAlpha = usePreExp
						? preExp->dirAlpha
						: Math::ExpAlpha(dt, cfg.inputDirHalfLifeSec, 1e-4f);
					m_smoothedDirYaw = Wrap2Pi(m_smoothedDirYaw + dYaw * dirAlpha);
					desiredWorldYaw = m_smoothedDirYaw;
				} else {
					m_smoothedDirYaw = desiredWorldYaw;
				}
			} else {
				m_smoothedDirYaw = desiredWorldYaw;
				m_hasSmoothedDir = true;
			}
			const bool useFixedDesSinCos = (preExp != nullptr && preExp->hasFixedDesTrig && desiredWorldYaw == preExp->fixedDesYaw);
			const float desX = useFixedDesSinCos ? preExp->fixedDesSin : std::sin(desiredWorldYaw);
			const float desY = useFixedDesSinCos ? preExp->fixedDesCos : std::cos(desiredWorldYaw);
			const float maxGaitSpeed = (crouchMode
				? (walkMode ? cfg.crouchWalkSpeedMps : cfg.crouchSpeedMps)
				: (sprintHeld
					? cfg.sprintSpeedMps
					: (walkMode ? cfg.walkSpeedMps : cfg.jogSpeedMps))) * effScale;
			const float targetSpeed = (targetSpeedOverrideMps >= 0.0f && std::isfinite(targetSpeedOverrideMps))
				? std::clamp(targetSpeedOverrideMps, 0.0f, std::max(16.0f, cfg.sprintSpeedMps * 2.25f))
				: (maxGaitSpeed * inputMag);

			// Decompose current 2D velocity into along-desired (vFwd) and perpendicular (vLat) components.
			float vFwd = m_vx * desX + m_vy * desY;
			float vLatX = m_vx - desX * vFwd;
			float vLatY = m_vy - desY * vFwd;
			const float vLatMag = FastHypot2D(vLatX, vLatY);

			// Detect straight-line 180-deg reversal (opposing momentum > ~117 deg at running/crouch speed).
			// While sustained continuous circling is active (UE 5.8 Trj_CirclingTime >= 0.26s), require a much
			// deeper reversal (velDot < -0.78, > 141 deg) so fast tight mouse circles never false-trip a 180 pivot.
			const float velDot = (speedBefore > 0.25f) ? (vFwd / speedBefore) : 1.0f;
			const bool isCircling = (m_circlingTimeSec >= 0.26f);
			const float revDotThresh = isCircling ? -0.78f : -0.45f;
			constexpr float settledAngle = 0.005f;
			float headingErr = WrapPi(desiredWorldYaw - actorHeadingRad);
			if (!m_inReversalPivot) {
				const bool wrappingOpposite =
					(std::abs(m_prevYawVel) > 2.5f) &&
					(headingErr * m_turnSign < 0.0f) &&
					(std::abs(headingErr) > 2.25f);
				const bool timedPlant = cfg.momentum.pivotTime > 0.0f && (!crouchMode || cfg.matchPivotTiming);
				const float slowThreshold = timedPlant && walkMode && !crouchMode ?
					std::min(1.25f, 0.8f * cfg.walkSpeedMps) : 1.25f;
				const float minRevSpeed = ((crouchMode || walkMode) ? slowThreshold : 2.35f) * std::clamp(effScale, 0.55f, 1.45f);
				// A fresh about-face from straight travel must not inherit a turn
				// from several strides ago. Keep real angular momentum, otherwise
				// take the shorter arc. Inside the same tolerance used for
				// arrival, resolve the tie in camera space. Use the dominant
				// axis so stick noise near straight travel cannot swap sides.
				if (freshReverse && velDot < -0.9f && std::abs(headingErr) >= kPi - 0.12f) {
					if (std::abs(m_prevYawVel) > 0.25f)
						m_turnSign = std::copysign(1.0f, m_prevYawVel);
					else if (std::abs(headingErr) < kPi - settledAngle)
						m_turnSign = std::copysign(1.0f, headingErr);
					else
						m_turnSign = std::copysign(1.0f, std::abs(moveX) > std::abs(moveY) ? moveX : moveY);
				}
				if (speedBefore >= minRevSpeed && velDot < revDotThresh) {
					m_inReversalPivot = true;
					// Freeze the braking gait at entry, even if Shift is lifted.
					m_pivotBrakeSec = 0.0f;
					if (timedPlant && velDot < -0.90f) {
						// Custom can put sprint just 0.25 m/s above jog. Keep
						// the plant threshold inside the gap at those speeds.
						const float sprintMargin = std::min(0.25f, 0.5f * (cfg.sprintSpeedMps - cfg.jogSpeedMps));
						if (crouchMode) m_pivotBrakeSec = 0.22f;
						else if (restarting && sprintHeld) {
							// Credit the momentum already lost in a neutral key gap.
							const float fraction = std::clamp(speedBefore / (cfg.sprintSpeedMps * accelScale), 0.0f, 1.0f);
							m_pivotBrakeSec = std::lerp(0.12f, 0.417f, fraction);
						} else if (speedBefore > (cfg.jogSpeedMps + sprintMargin) * effScale)
							m_pivotBrakeSec = 0.417f;
						else if (!sprintHeld) m_pivotBrakeSec = walkMode ? 0.267f : 0.30f;
						m_pivotBrakeSec *= cfg.momentum.pivotTime;
					}
					m_reversalTargetYaw = desiredWorldYaw;
					m_reversalPivotElapsed = 0.0f;
					if (!wrappingOpposite && std::abs(headingErr) < kPi - 0.12f) {
						m_turnSign = (headingErr >= 0.0f) ? 1.0f : -1.0f;
					}
				} else if (!wrappingOpposite && std::abs(headingErr) > 0.18f && std::abs(headingErr) < kPi - 0.12f) {
					m_turnSign = (headingErr >= 0.0f) ? 1.0f : -1.0f;
				}
			} else {
				// Follow continued mouse sweep in the committed turn direction so sweeping slightly
				// past +-180 deg never prematurely cancels or flips the active Turn_180 pivot.
				const float dTarget = WrapPi(desiredWorldYaw - m_reversalTargetYaw);
				if (dTarget * m_turnSign > 0.0f && std::abs(dTarget) < 1.35f) {
					m_reversalTargetYaw = desiredWorldYaw;
				}
				const float targetShift = std::abs(WrapPi(desiredWorldYaw - m_reversalTargetYaw));
				const bool  rmTurnActive = rm.IsTurn180() && std::isfinite(rm.speedMps);
				const bool  allowNormalExit = !rmTurnActive || (rm.postApex && !rm.hasYawRate);
				if ((targetShift > 1.80f && m_reversalPivotElapsed > 0.04f) ||
				    (targetShift > 1.40f && m_reversalPivotElapsed > 0.12f) ||
				    (allowNormalExit && vFwd >= 1.2f && std::abs(headingErr) < 0.22f) ||
				    (allowNormalExit && vFwd >= 1.8f && std::abs(headingErr) < 0.85f) ||
				    m_reversalPivotElapsed >= 1.15f) {
					m_inReversalPivot = false;
				}
			}

			const bool landHoldActive = (rm.mode == RootMotionMode::kLandHold);
			const bool rmTurnCoupled =
				!landHoldActive &&
				rm.IsTurn180() &&
				std::isfinite(rm.speedMps) &&
				(m_inReversalPivot || (rm.postApex && vFwd >= 0.0f && std::abs(headingErr) < 0.85f));

			const Steering* curve = m_jogCurveActive && !m_inReversalPivot ? &*cfg.jogCurve : nullptr;

			// Use the same speed blend on sprint entry and release. Leave planted
			// reversals and locked landing steps on their authored timing.
			const float sprintFraction = walkMode || crouchMode ? 0.0f :
				Math::Smoothstep(cfg.jogSpeedMps * effScale, cfg.sprintSpeedMps * effScale, speedBefore);
			const float steering = m_inReversalPivot || landHoldActive || rmTurnCoupled ? 1.0f :
				std::lerp(response.turn, response.sprintTurn, sprintFraction);

			// 1. Decay perpendicular (lateral) momentum via smooth ground traction:
			//    - For exact 180-deg reversals, vLatMag == 0 -> guaranteed 0.000 m sideways drift.
			//    - For 45-deg / 90-deg turns, carves an organic tight arc with natural athletic speed cushion.
			//    - During pre-apex root-motion-coupled Turn_180 or standing-land absorption, firm traction plants cleanly.
			if (vLatMag > 1e-4f) {
				const bool useSprintLat = sprintHeld && !crouchMode && !walkMode && !m_inReversalPivot;
				const float baseLatRate = curve ? curve->lateralFrictionRate : (useSprintLat ? cfg.sprintLateralFrictionRate : cfg.lateralFrictionRate);
				// Following the same angular sweep at higher speed needs proportionally
				// more lateral acceleration. Otherwise a boosted sprint can slide all
				// the way into a reversal despite steady steering.
				const float baseLatMax = curve ? curve->maxLateralDecelMps2 : (useSprintLat
					? cfg.sprintMaxLateralDecelMps2 * std::max(1.0f, effScale)
					: cfg.maxLateralDecelMps2);
				const float latRate = landHoldActive ? 14.0f : ((rmTurnCoupled && !rm.postApex) ? 11.5f : baseLatRate * steering);
				const float latMaxDecel = landHoldActive ? 22.0f : ((rmTurnCoupled && !rm.postApex) ? 20.0f : baseLatMax * steering);
				const bool canUsePreLat = usePreExp && !landHoldActive && !(rmTurnCoupled && !rm.postApex);
				float latExp = 0.0f;
				if (canUsePreLat && steering == 1.0f) {
					latExp = curve ? preExp->latExpCurve : (useSprintLat ? preExp->latExpSprint : preExp->latExpNormal);
				} else if (canUsePreLat && !useSprintLat && steering == preExp->responseTurn) {
					latExp = curve ? preExp->latExpCurveTurn : preExp->latExpNormalTurn;
				} else if (canUsePreLat && useSprintLat && steering == preExp->responseSprintTurn) {
					latExp = preExp->latExpSprintTurn;
				} else {
					latExp = 1.0f - std::exp(-latRate * dt);
				}
				const float expDrop = vLatMag * latExp;
				const float maxDrop = latMaxDecel * dt;
				const float newLat = std::max(0.0f, vLatMag - std::min(expDrop, maxDrop));
				const float latScale = newLat / vLatMag;
				vLatX *= latScale;
				vLatY *= latScale;
			} else {
				vLatX = 0.0f;
				vLatY = 0.0f;
			}

			// 2. Advance along-desired velocity component (vFwd):
			//    - During standing landing absorption (kLandHold): absorb residual drift cleanly onto planted
			//      feet without accelerating across the 0 m/s Land_Stand squat while WASD is held.
			//    - When root-motion-coupled during Turn_180: track the clip's exact rootSpeedXY * playRate
			//      through pre-apex braking -> planted pivot apex -> post-apex push-off (1:1 foot/capsule lock).
			//    - Otherwise: C1-smooth fallback braking / clamped-exponential acceleration / sprint-to-jog drag.
			const bool brakingOpposing = (vFwd < -0.05f);
			// Only enter the launch ramp from rest or a brake. Regaining
			// speed as a cut straightens out is still part of the turn.
			m_launching = (m_launching || restarting || speedBefore < 0.01f) &&
				cfg.straightLaunch && !sprintHeld && !crouchMode && !rmTurnCoupled && !landHoldActive &&
				!m_inReversalPivot && !curve && vFwd >= 0.0f && vFwd < targetSpeed &&
				vLatMag < 0.10f && std::abs(headingErr) < 0.20f;
			const Launch* launch = m_launching ? &*cfg.straightLaunch : nullptr;
			// Carry the approach stride into a head-on reversal. The outgoing
			// loop can be much faster or slower than the plant, so its blend
			// weight must not dictate when the capsule changes direction.
			const bool plant = m_pivotBrakeSec > 0.0f && m_inReversalPivot && !landHoldActive &&
				vFwd < 0.0f && (velDot < -0.90f || speedBefore <= 0.25f);
			if (plant) {
				const float before = PivotMomentum(m_reversalPivotElapsed, m_pivotBrakeSec, cfg.momentum.pivotTime);
				const float after = PivotMomentum(m_reversalPivotElapsed + dt, m_pivotBrakeSec, cfg.momentum.pivotTime);
				vFwd *= before > 0.0f ? after / before : 0.0f;
			} else if (landHoldActive) {
				const float absFwd = std::abs(vFwd);
				if (absFwd > cfg.stopSnapSpeedMps) {
					const float decel = absFwd * 4.0f + 12.0f;
					const float nextAbs = std::max(0.0f, absFwd - decel * dt);
					vFwd = std::copysign(nextAbs, vFwd);
				} else {
					vFwd = 0.0f;
				}
			} else if (rmTurnCoupled) {
				const float rmSpd = std::clamp(rm.speedMps, 0.0f, 10.0f);
				const float trackAlpha = Math::ExpAlpha(dt, 0.012f);
				if (!rm.postApex) {
					if (vFwd < 0.0f) {
						// Monotonic pre-apex deceleration matched to clip's braking curve (never accelerates backwards).
						// Higher catch-up ceiling (34 m/s^2) closes the initial Sprint 6.35 -> 4.17 m/s entry gap
						// in ~2-3 frames while tracking 1:1 once matched.
						const float targetVFwd = std::max(vFwd, -rmSpd);
						float dv = (targetVFwd - vFwd) * trackAlpha;
						dv = std::clamp(std::max(dv, 7.5f * dt), 0.0f, 34.0f * dt);
						vFwd = std::min(0.0f, vFwd + dv);
					} else {
						// Diagonal turn crossed vFwd == 0 before the clip's plant apex: hold near 0 until apex.
						const float holdCap = 0.15f;
						if (vFwd > holdCap) {
							vFwd = std::max(holdCap, vFwd - 12.0f * dt);
						}
					}
				} else {
					if (vFwd < -0.05f) {
						// Bleed any residual opposing momentum briskly once the clip enters post-apex push-off.
						vFwd = std::min(0.0f, vFwd + 26.0f * dt);
					} else {
						// Keep the authored push-off speed for a timed pivot,
						// including when steering supplies the turn itself.
						float faceAlign = 1.0f;
						if (!rm.hasYawRate) {
							const float absFaceErr = std::abs(headingErr);
							faceAlign = std::clamp(1.0f - (absFaceErr - 0.70f) / 1.05f, 0.30f, 1.0f);
						}
						const float targetExit = std::min(targetSpeed, rmSpd * faceAlign);
						const float maxExitRate = std::max(18.0f, cfg.maxExitAccelMps2 + 4.0f);
						const float dv = std::clamp((targetExit - vFwd) * trackAlpha, -maxExitRate * dt, maxExitRate * dt);
						vFwd = std::clamp(vFwd + dv, 0.0f, targetSpeed);
					}
				}
			} else if (brakingOpposing) {
				// Shed the extra sprint speed before the authored pivot plant.
				// Near the apex only the preset's reversal deceleration remains.
				// A walking half-turn needs a braking step before the push-off.
				// Use the walk acceleration scale for this change of direction.
				const bool walkPivot = walkMode && !crouchMode && cfg.straightLaunch &&
					velDot < revDotThresh && speedBefore < (cfg.walkSpeedMps + 0.16f) * effScale;
				const float brakeDecel = walkPivot
					? cfg.straightLaunch->walkAccel * std::max(1.0f, cfg.walkSpeedMps / 1.09f) * accelScale
					: cfg.reversalBrakeDecelMps2 + std::max(0.0f, -vFwd - 3.6f) * 6.0f;
				vFwd = std::min(0.0f, vFwd + brakeDecel * dt);
			} else if (vFwd < targetSpeed) {
				const float gain = m_inReversalPivot ? 1.0f : (vLatMag > 0.5f ? steering : response.acceleration);
				float accExp = 0.0f;
				if (usePreExp && gain == 1.0f) {
					accExp = preExp->accExp;
				} else if (usePreExp && gain == preExp->responseAccel) {
					accExp = preExp->accExpResp;
				} else if (usePreExp && gain == preExp->responseTurn) {
					accExp = preExp->accExpTurn;
				} else if (usePreExp && gain == preExp->responseSprintTurn) {
					accExp = preExp->accExpSprintTurn;
				} else {
					accExp = 1.0f - std::exp(-cfg.accelRate * gain * dt);
				}
				float rawDv = (targetSpeed - vFwd) * accExp;
				float maxAccel = cfg.maxStartAccelMps2 * accelScale;
				if (m_inReversalPivot || vLatMag > 0.5f) {
					maxAccel = cfg.maxExitAccelMps2 * accelScale;
				} else if (walkMode || crouchMode) {
					maxAccel = cfg.walkAccelMps2 * accelScale;
				} else if (sprintHeld && vFwd >= cfg.jogSpeedMps * effScale * 0.90f) {
					maxAccel = cfg.sprintAccelMps2 * accelScale;
				}
				// Ease into the first stride without softening steering, reversals
				// or the transition into sprint. Preserve custom acceleration tuning.
				if (launch) {
					maxAccel = (walkMode ? launch->walkAccel : launch->jogAccel) * accelScale;
					if (walkMode) rawDv *= 1.18f;
				}
				const float absFaceErr = std::abs(headingErr);
				if (m_inReversalPivot) {
					// Keep post-apex push-off aligned with body facing so the character pivots around
					// the planted foot before driving hard out, instead of skating sideways at 90-115 deg.
					const float faceAlign = std::clamp(1.0f - (absFaceErr - 0.65f) / 1.40f, 0.22f, 1.0f);
					rawDv *= faceAlign;
					maxAccel *= faceAlign;
				} else if (absFaceErr > 0.95f) {
					// Outside a 180-deg pivot (e.g. tight low-speed WASD circles or 110-180 deg reface
					// starts), keep forward acceleration coupled to body facing so velocity never outruns
					// capsule yaw by 130-145 deg and triggers backwards Stop/Reface skating.
					const float faceAlign = std::clamp(1.0f - (absFaceErr - 0.95f) / 1.25f, 0.18f, 1.0f);
					rawDv *= faceAlign;
					maxAccel *= faceAlign;
				}
				const float maxDv = maxAccel * gain * dt;
				vFwd = std::min(targetSpeed, vFwd + std::min(rawDv, maxDv));
			} else if (vFwd > targetSpeed) {
				const float decel = (vFwd - targetSpeed) * (cfg.stopDragRate * 0.5f) + cfg.gaitChangeDecelMps2 * accelScale;
				vFwd = std::max(targetSpeed, vFwd - decel * dt);
			}

			if (!plant || vFwd >= 0.0f) m_pivotBrakeSec = 0.0f;
			float nextVx = desX * vFwd + vLatX;
			float nextVy = desY * vFwd + vLatY;
			if (cfg.accelSmoothHalfLifeSec > 1e-4f && !plant && !rmTurnCoupled && !landHoldActive) {
				// UE 5.8 Mover C2 jerk-limited S-curve acceleration ramp: eliminates infinite-jerk acceleration
				// steps at keyboard start edges, gait changes, and curve transitions while preserving zero-drift 180s.
				const float rawAx = (nextVx - m_vx) / dt;
				const float rawAy = (nextVy - m_vy) / dt;
				const float accAlpha = usePreExp
					? (launch ? preExp->launchAlphaResp : preExp->accSmoothAlpha)
					: Math::ExpAlpha(dt, launch ? launch->halfLifeSec / response.acceleration : cfg.accelSmoothHalfLifeSec, 1e-4f);
				if (restarting && (launch || !cfg.straightLaunch)) {
					// Keep current velocity, but don't integrate the previous
					// stop's negative acceleration under the new first step.
					m_smoothedAccelX = m_smoothedAccelY = 0.0f;
				}
				m_smoothedAccelX += (rawAx - m_smoothedAccelX) * accAlpha;
				m_smoothedAccelY += (rawAy - m_smoothedAccelY) * accAlpha;
				nextVx = m_vx + m_smoothedAccelX * dt;
				nextVy = m_vy + m_smoothedAccelY * dt;
			}
			const float speedAfter = LimitTurnSpeed(nextVx, nextVy, speedBefore, targetSpeed);
			// Feed only the applied acceleration into the next tick and predicted trajectory.
			m_smoothedAccelX = (nextVx - m_vx) / dt;
			m_smoothedAccelY = (nextVy - m_vy) / dt;
			m_vx = nextVx;
			m_vy = nextVy;

			// Commit to a turn sign near 180 degrees. On shallower turns, blend
			// current velocity with input so the body follows the travel arc.
			float aimWorldYaw = desiredWorldYaw;
			// At sprint speed the input can pass perpendicular to travel
			// before a pivot. Keep the same aim blend across that boundary.
			const bool steerSprint = cfg.smoothCamera && !crouchMode && !walkMode &&
				(sprintHeld || rm.SteeredTurn());
			if (!m_inReversalPivot && speedAfter > 1.2f && (vFwd > 0.1f || steerSprint)) {
				// Skip atan2 when velocity is already collinear with desiredWorldYaw (straight cruise).
				const float crossVelDes = m_vx * desY - m_vy * desX;
				const float dotVelDes = m_vx * desX + m_vy * desY;
				if (std::abs(crossVelDes) > 1e-5f * speedAfter || dotVelDes <= 0.0f) {
					const float velYaw = Wrap2Pi(std::atan2(m_vx, m_vy));
					const float velToDes = WrapPi(desiredWorldYaw - velYaw);
					// Follow actual velocity arc cleanly like UE 5.8 bOrientRotationToMovement (default 75% actual
					// velocity + 25% desired anticipation; raised on Snappy for immediate input-aligned facing).
					const float desBias = std::clamp(cfg.aimDesiredBias, 0.0f, 1.0f);
					aimWorldYaw = Wrap2Pi(velYaw + velToDes * desBias);
				}
			}

			if (!m_inReversalPivot && m_camera.facingLag != 0.0f) {
				// Aim from the same camera sample as travel. Applying the camera
				// lag to an already delayed velocity can briefly turn backwards.
				const float weight = Math::Smoothstep(0.0f, 0.06f, std::abs(m_camera.facingLag));
				aimWorldYaw += weight * WrapPi(rawDesiredYaw - m_camera.facingLag - aimWorldYaw);
			}
			float aimErr = WrapPi(aimWorldYaw - actorHeadingRad);
			if (m_inReversalPivot) {
				if (std::abs(aimErr) > kPi - 0.12f) {
					aimErr = std::copysign(std::abs(aimErr), m_turnSign);
				} else if (aimErr * m_turnSign < 0.0f && std::abs(aimErr) > 1.35f) {
					// Mouselook swept past +-180 deg in the committed turn direction: stay committed to
					// m_turnSign so the capsule never flips opposite to the locked Turn_180 clip.
					aimErr += m_turnSign * kTwoPi;
				}
			} else if (std::abs(aimErr) > kPi - 0.12f) {
				aimErr = std::copysign(std::abs(aimErr), m_turnSign);
			} else if (std::abs(m_prevYawVel) > 2.5f && aimErr * m_turnSign < 0.0f && std::abs(aimErr) > 2.25f) {
				// Fast mouse sweep crossed +-180 deg mid-turn outside reversal: keep turning smoothly
				// in the active turn direction instead of snapping +370 -> -450 deg/s.
				aimErr += m_turnSign * kTwoPi;
			}
			const float absAimErr = std::abs(aimErr);

			const bool inRevBrake = m_inReversalPivot && (vFwd < -0.45f);
			float maxTurnRate = cfg.jogTurnRateRadS;
			if (landHoldActive) {
				maxTurnRate = cfg.startTurnRateRadS * 0.65f;
			} else if (m_inReversalPivot && steerSprint) {
				// Ease into the faster exit rate across the planted step.
				maxTurnRate = std::lerp(cfg.brakeTurnRateRadS, cfg.exitTurnRateRadS,
					Math::Smoothstep(-2.1f, 1.0f, vFwd));
			} else if (inRevBrake) {
				maxTurnRate = cfg.brakeTurnRateRadS;
			} else if (m_inReversalPivot) {
				maxTurnRate = cfg.exitTurnRateRadS;
			} else if (speedAfter < 1.0f || (speedAfter < 2.2f && absAimErr > 1.25f)) {
				maxTurnRate = cfg.startTurnRateRadS;
			} else if (sprintHeld && speedAfter >= 2.2f) {
				maxTurnRate = cfg.sprintTurnRateRadS;
			}

			out.velX = m_vx;
			out.velY = m_vy;
			out.speed = speedAfter;
			out.targetSpeed = targetSpeed;
			// Only couple capsule yaw to clip rootYawRate when the clip is actively turning toward aimErr
			// (or still in pre-apex straight braking). Never freeze heading at 0 rad/s when TurnPhaseMatcher
			// clamps yawScale to 0 after a mid-turn A<->D direction flip.
			const bool rmYawMatchesAim =
				(rm.yawRateCw * aimErr > 1e-3f) ||
				(!rm.postApex && std::abs(rm.yawRateCw) < 0.25f && aimErr * m_turnSign >= -0.05f);
			// A sprint turn can have a straight braking stride followed by a
			// late whip, and walking reversals share rotation between the clip
			// and capsule steering. Keep matching their speed without locking yaw.
			const bool useRmYaw =
				!steerSprint && !walkMode && rmTurnCoupled &&
				rm.hasYawRate &&
				std::isfinite(rm.yawRateCw) &&
				rmYawMatchesAim;
			float rawYawVel = 0.0f;
			if (absAimErr < settledAngle) {
				rawYawVel = 0.0f;
			} else if (useRmYaw) {
				// Follow clip's exact TurnPhaseMatcher-scaled rootYawRate (up to 9.5 rad/s = 544 deg/s for
				// Sprint_Turn_180_L_Lfoot's late whip), clamped so the capsule never overshoots aimWorldYaw.
				// If an abrupt mouse flick swept past 180 deg (absAimErr > pi), enforce at least
				// brakeTurnRateRadS (3.6 rad/s) so the capsule never stalls during slow pre-apex frames.
				const float maxRmYaw = std::max(9.5f, cfg.exitTurnRateRadS + 1.5f);
				const float maxStepRate = absAimErr / std::max(dt, 0.016f);
				const float arriveRate = (absAimErr < 0.30f) ? (absAimErr * cfg.yawGain) : maxRmYaw;
				const float capRate = std::min({ maxRmYaw, maxStepRate, arriveRate });
				float rmYaw = rm.yawRateCw;
				if (absAimErr > kPi) {
					const float minCatchUp = std::min(cfg.brakeTurnRateRadS, capRate);
					if (std::abs(rmYaw) < minCatchUp) {
						rmYaw = std::copysign(minCatchUp, aimErr);
					}
				} else if (rm.postApex && vFwd > 2.5f && absAimErr > 2.45f) {
					// If still > 140 deg backwards while already running > 2.5 m/s post-apex
					// (e.g. > 240 deg abrupt mouse flick), boost turn rate so the character never runs backwards.
					const float minExitCatchUp = std::min(5.8f, capRate);
					if (std::abs(rmYaw) < minExitCatchUp) {
						rmYaw = std::copysign(minExitCatchUp, aimErr);
					}
				}
				rawYawVel = std::clamp(rmYaw, -capRate, capRate);
			} else {
				const float yawGain = curve ? curve->yawGain : cfg.yawGain;
				rawYawVel = std::clamp(aimErr * yawGain, -maxTurnRate, maxTurnRate) * steering;
			}

			const float yawHalfLife = (curve ? curve->yawSmoothHalfLifeSec : cfg.yawSmoothHalfLifeSec) / steering;
			if (!useRmYaw && yawHalfLife > 1e-4f) {
				// C1 angular acceleration inertia (UE 5.8 Smooth feel): prevents 1-frame 0 -> 355 deg/s
				// snaps on keyboard WASD edges while clamping arrival so heading never overshoots.
				float yawAlpha = 1.0f;
				if (usePreExp && steering == 1.0f) {
					yawAlpha = curve ? preExp->yawAlphaCurve : preExp->yawSmoothAlpha;
				} else if (usePreExp && steering == preExp->responseTurn) {
					yawAlpha = curve ? preExp->yawAlphaCurveTurn : preExp->yawSmoothAlphaTurn;
				} else if (usePreExp && !curve && steering == preExp->responseSprintTurn) {
					yawAlpha = preExp->yawSmoothAlphaSprintTurn;
				} else {
					yawAlpha = Math::ExpAlpha(dt, yawHalfLife, 1e-4f);
				}
				m_smoothedYawVel += (rawYawVel - m_smoothedYawVel) * yawAlpha;
				if (absAimErr < 0.20f) {
					const float maxArrive = absAimErr / std::max(dt, 0.016f);
					m_smoothedYawVel = std::clamp(m_smoothedYawVel, -maxArrive, maxArrive);
				}
				out.yawVelRadS = m_smoothedYawVel;
			} else {
				m_smoothedYawVel = rawYawVel;
				out.yawVelRadS = rawYawVel;
			}
			m_prevYawVel = out.yawVelRadS;
			// Track sustained continuous circling (UE 5.8 Trj_CirclingTime equivalent).
			if (!m_inReversalPivot && speedAfter > 1.2f && std::abs(out.yawVelRadS) >= 1.80f) {
				const float sgn = (out.yawVelRadS >= 0.0f) ? 1.0f : -1.0f;
				if (m_circlingSign == sgn) {
					m_circlingTimeSec = std::min(2.0f, m_circlingTimeSec + dt);
				} else {
					m_circlingSign = sgn;
					m_circlingTimeSec = dt;
				}
			} else {
				m_circlingTimeSec = std::max(0.0f, m_circlingTimeSec - dt * 3.5f);
				if (m_circlingTimeSec <= 0.0f) {
					m_circlingSign = 0.0f;
				}
			}
			if (m_inReversalPivot) {
				m_reversalPivotElapsed += dt;
				m_activeTurnSign = m_turnSign;
			} else if (std::abs(out.yawVelRadS) > 0.65f || absAimErr > 0.45f) {
				m_activeTurnSign = (aimErr >= 0.0f) ? 1.0f : -1.0f;
			} else {
				m_activeTurnSign = 0.0f;
			}
			out.inReversalBrake = inRevBrake;
			out.inReversalPivot = m_inReversalPivot;
			out.committedTurnSign = m_inReversalPivot ? m_turnSign : 0.0f;
			out.activeTurnSign = m_activeTurnSign;
			return out;
		}

		// In strafe mode, integrate velocity while Starfield controls facing.
		// Use the game's speed target, including stance, aim and encumbrance.
		[[nodiscard]] StepOutput StepStrafe(
			float                  moveX,
			float                  moveY,
			float                  nativeTargetSpeedMps,
			float                  camWorldYawRad,
			float                  deltaTime,
			const Config&          cfg = {},
			bool                   crouchMode = false,
			const RootMotionDrive& rm = {},
			float                  strideScale = 1.f) noexcept
		{
			StepOutput out{};
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			const float inputMag = std::min(1.0f, FastHypot2D(moveX, moveY));
			m_brake = {};
			// Strafe uses native speed directly. Zero without input is an ordinary stop.
			if (HasActiveMoveInput(inputMag) && NativeSpeedBlocksMovement(nativeTargetSpeedMps)) {
				Reset();
				return out;
			}
			// Wall feedback and releases use last tick's physical speed.
			// Steer at the underlying gait so a plant cannot compound into
			// a stall or slow a change of direction.
			if (m_strafeScale != 1.f && HasActiveMoveInput(inputMag) && nativeTargetSpeedMps > .05f &&
				rm.mode == RootMotionMode::kNone && dt > 1e-5f) {
				m_vx /= m_strafeScale;
				m_vy /= m_strafeScale;
			}
			m_strafeScale = 1.f;
			const float speedBefore = FastHypot2D(m_vx, m_vy);

			m_inReversalPivot = false;
			m_jogCurveActive = false;
			m_launching = false;
			m_reversalPivotElapsed = 0.0f;
			m_prevYawVel = 0.0f;
			m_smoothedYawVel = 0.0f;
			m_activeTurnSign = 0.0f;
			m_circlingTimeSec = 0.0f;
			m_circlingSign = 0.0f;

			if (dt <= 1e-5f) {
				out.velX = m_vx;
				out.velY = m_vy;
				out.speed = speedBefore;
				return out;
			}

			const float clampedTarget = std::isfinite(nativeTargetSpeedMps)
				? std::clamp(nativeTargetSpeedMps, 0.0f, 9.0f)
				: 0.0f;
			const bool landHoldActive = (rm.mode == RootMotionMode::kLandHold);

			if (!HasActiveMoveInput(inputMag) || clampedTarget <= 0.05f || landHoldActive) {
				if (speedBefore > cfg.stopSnapSpeedMps) {
					float newSpeed = 0.0f;
					if (landHoldActive) {
						const float decel = speedBefore * 8.0f + 16.0f;
						newSpeed = std::max(0.0f, speedBefore - decel * dt);
						if (newSpeed <= 0.10f) newSpeed = 0.0f;
					} else if (rm.mode == RootMotionMode::kStop && std::isfinite(rm.speedMps)) {
						const float rmSpd = std::clamp(rm.speedMps, 0.0f, 10.0f);
						const float targetSpd = std::min(speedBefore, rmSpd);
						const float trackAlpha = Math::ExpAlpha(dt, 0.015f);
						const float rawDrop = (speedBefore - targetSpd) * trackAlpha;
						const float minDrop = (speedBefore > 0.15f) ? (2.2f * dt) : (3.4f * dt);
						const float drop = std::clamp(std::max(rawDrop, minDrop), 0.0f, 28.0f * dt);
						newSpeed = std::max(0.0f, speedBefore - drop);
						if (rmSpd <= cfg.stopSnapSpeedMps && newSpeed <= 0.14f) {
							newSpeed = 0.0f;
						}
					} else {
						const bool crispStop = crouchMode || (speedBefore <= 2.35f);
						const float linDecel = crispStop
							? std::max(6.8f * cfg.surface.brake, cfg.stopLinearDecelMps2)
							: (cfg.stopLinearDecelMps2 + 0.8f);
						const float drag = crispStop
							? std::max(2.6f * cfg.surface.brake, cfg.stopDragRate)
							: (cfg.stopDragRate + 0.3f);
						newSpeed = std::max(0.0f, speedBefore - (speedBefore * drag + linDecel) * dt);
					}
					const float scale = newSpeed / speedBefore;
					m_vx *= scale;
					m_vy *= scale;
				} else {
					m_vx = 0.0f;
					m_vy = 0.0f;
				}
				out.velX = m_vx;
				out.velY = m_vy;
				out.speed = FastHypot2D(m_vx, m_vy);
				out.targetSpeed = 0.0f;
				return out;
			}

			const float desiredWorldYaw = Wrap2Pi(camWorldYawRad + std::atan2(moveX, moveY));
			const float desX = std::sin(desiredWorldYaw);
			const float desY = std::cos(desiredWorldYaw);
			const float targetSpeed = clampedTarget;
			const bool isSlowOrAds = crouchMode || (targetSpeed <= 2.45f);

			float vFwd = m_vx * desX + m_vy * desY;
			float vLatX = m_vx - desX * vFwd;
			float vLatY = m_vy - desY * vFwd;
			const float vLatMag = FastHypot2D(vLatX, vLatY);

			const bool inRevBrake = (vFwd < -0.10f) && (speedBefore >= (isSlowOrAds ? 0.90f : 1.30f));

			// 1. Crisp athletic ground-traction decay on perpendicular strafe velocity (90-deg Box Cuts).
			if (vLatMag > 1e-4f) {
				const float latRate = std::max((isSlowOrAds ? 12.5f : 10.0f) * cfg.surface.turn, cfg.lateralFrictionRate);
				const float latMaxDecel = std::max(isSlowOrAds ? 20.0f : 18.0f, cfg.maxLateralDecelMps2);
				const float expDrop = vLatMag * (1.0f - std::exp(-latRate * dt));
				const float newLat = std::max(0.0f, vLatMag - std::min(expDrop, latMaxDecel * dt));
				const float sc = newLat / vLatMag;
				vLatX *= sc;
				vLatY *= sc;
			} else {
				vLatX = 0.0f;
				vLatY = 0.0f;
			}

			// 2. Longitudinal acceleration, 180-deg pivot braking through 0 m/s, & ADS/gait coast-down.
			if (vFwd < -0.05f) {
				const float brakeDecel = std::max(isSlowOrAds ? 18.0f : 17.5f, cfg.reversalBrakeDecelMps2) +
				                         std::max(0.0f, -vFwd - 3.6f) * 1.4f;
				vFwd = std::min(0.0f, vFwd + brakeDecel * dt);
			} else if (vFwd < targetSpeed) {
				const float expRate = std::max(isSlowOrAds ? 7.2f : 6.0f, cfg.accelRate);
				const float rawDv = (targetSpeed - vFwd) * (1.0f - std::exp(-expRate * dt));
				float maxA = isSlowOrAds
					? std::max(7.8f * cfg.surface.accel, cfg.walkAccelMps2)
					: std::max(10.0f * cfg.surface.accel, cfg.maxStartAccelMps2);
				if (vLatMag > 0.45f) {
					maxA = std::max({ maxA, 12.0f * cfg.surface.accel, cfg.maxExitAccelMps2 });
				} else if (targetSpeed > 5.2f && vFwd >= 4.2f) {
					maxA = std::max(5.5f * cfg.surface.accel, cfg.sprintAccelMps2);
				}
				const float dv = std::min(rawDv, maxA * dt);
				vFwd = std::min(targetSpeed, vFwd + dv);
			} else if (vFwd > targetSpeed) {
				// Entering ADS mid-run or dropping out of Sprint -> smooth gait coast-down.
				const float coastDecel = (vFwd - targetSpeed) * 2.5f +
				                         std::max(isSlowOrAds ? 7.5f : 4.8f, cfg.gaitChangeDecelMps2);
				vFwd = std::max(targetSpeed, vFwd - coastDecel * dt);
			}

			m_vx = desX * vFwd + vLatX;
			m_vy = desY * vFwd + vLatY;

			out.speed = LimitTurnSpeed(m_vx, m_vy, speedBefore, targetSpeed);
			if (strideScale != 1.f && strideScale >= .2f && strideScale <= 1.3f && rm.mode == RootMotionMode::kNone) {
				out.strideScale = m_strafeScale = strideScale;
				m_vx *= strideScale;
				m_vy *= strideScale;
				out.speed *= strideScale;
			}
			out.velX = m_vx;
			out.velY = m_vy;
			out.targetSpeed = targetSpeed;
			out.inReversalBrake = inRevBrake;
			out.inReversalPivot = inRevBrake;
			return out;
		}

		// Converts world displacement (vx * dt, vy * dt) into Starfield actor-local dPos (+X right, +Y forward).
		static void WorldDeltaToActorLocal(
			float  worldDx,
			float  worldDy,
			float  actorHeadingRad,
			float& outLocalX,
			float& outLocalY) noexcept
		{
			Math::WorldDeltaToActorLocal(worldDx, worldDy, actorHeadingRad, outLocalX, outLocalY);
		}

		[[nodiscard]] float VelX() const noexcept { return m_vx; }
		[[nodiscard]] float VelY() const noexcept { return m_vy; }
		[[nodiscard]] float Speed() const noexcept { return FastHypot2D(m_vx, m_vy); }
		[[nodiscard]] float CommittedTurnSign() const noexcept { return m_inReversalPivot ? m_turnSign : 0.0f; }

		// True when a zero-input rollout has reached complete rest and will remain motionless.
		[[nodiscard]] bool IsStoppedSteady() const noexcept
		{
			return m_vx == 0.0f && m_vy == 0.0f && m_brake.tau == 0.0f;
		}

		// True when a fixed-direction rollout has converged to constant-velocity, aligned straight cruise
		// so remaining trajectory samples can be extrapolated analytically with zero substeps.
		[[nodiscard]] bool IsCruiseSteady(
			float         fixedDesYaw,
			float         fixedDesSin,
			float         fixedDesCos,
			float         headingRad,
			float         targetSpeedMps) const noexcept
		{
			if (!m_hasSmoothedDir || m_inReversalPivot || m_launching || m_jogCurveActive ||
			    m_brake.tau != 0.0f || targetSpeedMps <= 0.01f) {
				return false;
			}
			if (std::abs(m_camera.travelLag) > 1e-6f || std::abs(m_camera.facingLag) > 1e-6f) {
				return false;
			}
			if (std::abs(WrapPi(fixedDesYaw - m_previousDesiredYaw)) > 1e-5f ||
			    std::abs(WrapPi(fixedDesYaw - m_smoothedDirYaw)) > 1e-5f ||
			    std::abs(WrapPi(fixedDesYaw - headingRad)) >= 0.005f) {
				return false;
			}
			if (std::abs(m_smoothedYawVel) > 1e-4f || std::abs(m_prevYawVel) > 1e-4f ||
			    std::abs(m_smoothedAccelX) > 1e-4f || std::abs(m_smoothedAccelY) > 1e-4f) {
				return false;
			}
			const float vFwd = m_vx * fixedDesSin + m_vy * fixedDesCos;
			const float vLatX = m_vx - fixedDesSin * vFwd;
			const float vLatY = m_vy - fixedDesCos * vFwd;
			return (vLatX * vLatX + vLatY * vLatY) < 1e-8f && std::abs(vFwd - targetSpeedMps) < 1e-4f;
		}

	private:
		void ClearTransientMotion() noexcept
		{
			m_strafeScale = 1.f;
			m_brake = {};
			m_smoothedAccelX = 0.0f;
			m_smoothedAccelY = 0.0f;
			m_hasSmoothedDir = false;
			m_jogCurveActive = false;
			m_launching = false;
			m_emaProjRatio = 1.0f;
			m_inReversalPivot = false;
			m_reversalPivotElapsed = 0.0f;
		}

		// Traction leaves sideways velocity during a turn. Limit the combined
		// vector after smoothing, preserving its direction and allowing excess
		// speed from a faster gait or external handoff to coast down naturally.
		static float LimitTurnSpeed(float& vx, float& vy, float prior, float target) noexcept
		{
			const float speed = FastHypot2D(vx, vy);
			const float limit = std::max(prior, target);
			if (speed <= limit) {
				return speed;
			}
			const float scale = limit / speed;
			vx *= scale;
			vy *= scale;
			return limit;
		}

		float m_vx = 0.0f;
		float m_vy = 0.0f;
		float m_strafeScale = 1.f;
		BrakeSpring m_brake{};
		float m_smoothedAccelX = 0.0f;
		float m_smoothedAccelY = 0.0f;
		bool  m_hasSmoothedDir = false;
		CameraSteering m_camera{};
		bool  m_jogCurveActive = false;
		bool  m_launching = false;
		float m_previousDesiredYaw = 0.0f;
		float m_smoothedDirYaw = 0.0f;
		float m_turnSign = -1.0f;
		float m_activeTurnSign = 0.0f;
		float m_prevYawVel = 0.0f;
		float m_smoothedYawVel = 0.0f;
		float m_circlingTimeSec = 0.0f;
		float m_circlingSign = 0.0f;
		bool  m_inReversalPivot = false;
		float m_reversalTargetYaw = 0.0f;
		float m_reversalPivotElapsed = 0.0f;
		float m_pivotBrakeSec = 0.0f;
		bool  m_hasPrevCap = false;
		float m_prevCapX = 0.0f;
		float m_prevCapY = 0.0f;
		float m_emaProjRatio = 1.0f;
	};
}
