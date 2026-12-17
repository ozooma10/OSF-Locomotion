#pragma once

// Integrate horizontal velocity and facing. Use the clip's root motion for
// committed pivots and feed predicted braking distance to stop matching.
// Collision feedback limits momentum when the capsule hits a wall.
//
// Coordinate conventions (Starfield RH Z-up):
//   - Heading H is CLOCKWISE from +Y: forward(H) = (sin H, cos H), right(H) = (cos H, -sin H).
//   - World delta (dx, dy) -> actor-local a_dPos (+X right, +Y forward):
//       a_dPos[0] = dx * cos(H) - dy * sin(H)
//       a_dPos[1] = dx * sin(H) + dy * cos(H)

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
	};

	struct RootMotionDrive
	{
		RootMotionMode mode = RootMotionMode::kNone;
		float          speedMps = 0.0f;    // blended clip rootSpeedXY * playRate (m/s)
		bool           postApex = false;   // true once Turn_180 clip has reached/passed its braking apex
		float          yawRateCw = 0.0f;   // Turn_180 only: TurnPhaseMatcher-scaled clip CW rad/s
		bool           hasYawRate = false; // Turn_180 only: true while clip has remaining authored turn yaw
		float          stopHeadingRad = 0.0f;

		[[nodiscard]] bool IsTurn180() const noexcept
		{
			return mode == RootMotionMode::kTurn180 || mode == RootMotionMode::kSteeredTurn180;
		}
	};

	// A bounded absolute target survives the gap between the movement filter
	// and the final delta. Never add it to an already integrated native yaw.
	struct StopHeading
	{
		static constexpr float kMaxRate = 9.0f;
		float target = -1.0f;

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
			const float oldYaw = yawDelta;
			if (!Resolve(heading, dt, inputMag, yawDelta)) return;
			// The arbiter already expressed XY relative to oldYaw. Change
			// basis so correcting yaw cannot bend the braking trajectory.
			if (hasLocalXY && yawDelta != oldYaw)
				Math::WorldDeltaToActorLocal(localX, localY, yawDelta - oldYaw, localX, localY);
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

		struct Config
		{
			float walkSpeedMps = kWalkSpeedMps;
			float crouchSpeedMps = 2.00f;
			float crouchWalkSpeedMps = 1.35f;
			float jogSpeedMps = kJogSpeedMps;
			float sprintSpeedMps = kSprintSpeedMps;

			// Forward acceleration (clamped exponential approach -> C1 smooth start & gait transitions, zero kink).
			// Gait-differentiated to match UE 5.8 BP_MovementMode_Walking (Walk 5.0, Run 8.0, Sprint ramp 3.6, GaitDecel 3.2 m/s^2).
			float accelRate = 5.5f;             // exponential convergence rate (1/s)
			float walkAccelMps2 = 6.2f;         // Walk/Crouch launch ceiling (Smooth preset = 5.0 m/s^2 UE5 exact)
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
			std::optional<Steering> jogCurve;
			std::optional<Launch> straightLaunch;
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
		};

		// Loop-invariant exponential factors for fixed-dt rollouts (eliminates ~240 exp() calls per rollout).
		struct StepExpFactors
		{
			float dt = 0.0f;
			float dirAlpha = 1.0f;
			float latExpNormal = 0.0f;
			float latExpSprint = 0.0f;
			float latExpCurve = 0.0f;
			float yawAlphaCurve = 1.0f;
			float accExp = 0.0f;
			float accSmoothAlpha = 1.0f;
			float launchAlpha = 1.0f;
			float yawSmoothAlpha = 1.0f;
			bool  valid = false;

			[[nodiscard]] static StepExpFactors Make(float a_dt, const Config& a_cfg) noexcept
			{
				StepExpFactors f{};
				f.dt = std::clamp(a_dt, 0.0f, 0.1f);
				if (f.dt <= 1e-5f) {
					return f;
				}
				f.dirAlpha = (a_cfg.inputDirHalfLifeSec > 1e-4f)
					? Math::ExpAlpha(f.dt, a_cfg.inputDirHalfLifeSec, 1e-4f)
					: 1.0f;
				f.latExpNormal = 1.0f - std::exp(-a_cfg.lateralFrictionRate * f.dt);
				f.latExpSprint = 1.0f - std::exp(-a_cfg.sprintLateralFrictionRate * f.dt);
				if (const auto& curve = a_cfg.jogCurve) {
					f.latExpCurve = 1.0f - std::exp(-curve->lateralFrictionRate * f.dt);
					if (curve->yawSmoothHalfLifeSec > 1e-4f) {
						f.yawAlphaCurve = Math::ExpAlpha(f.dt, curve->yawSmoothHalfLifeSec, 1e-4f);
					}
				}
				f.accExp = 1.0f - std::exp(-a_cfg.accelRate * f.dt);
				if (a_cfg.straightLaunch)
					f.launchAlpha = Math::ExpAlpha(f.dt, a_cfg.straightLaunch->halfLifeSec, 1e-4f);
				f.accSmoothAlpha = (a_cfg.accelSmoothHalfLifeSec > 1e-4f)
					? Math::ExpAlpha(f.dt, a_cfg.accelSmoothHalfLifeSec, 1e-4f)
					: 1.0f;
				f.yawSmoothAlpha = (a_cfg.yawSmoothHalfLifeSec > 1e-4f)
					? Math::ExpAlpha(f.dt, a_cfg.yawSmoothHalfLifeSec, 1e-4f)
					: 1.0f;
				f.valid = true;
				return f;
			}
		};

		[[nodiscard]] PredictionState CapturePredictionState() const noexcept
		{
			return {
				.brake = _brake,
				.valid = true,
				.smoothedAccelX = _smoothedAccelX,
				.smoothedAccelY = _smoothedAccelY,
				.hasSmoothedDir = _hasSmoothedDir,
				.camera = _camera,
				.jogCurveActive = _jogCurveActive,
				.launching = _launching,
				.previousDesiredYaw = _previousDesiredYaw,
				.smoothedDirYaw = _smoothedDirYaw,
				.turnSign = _turnSign,
				.activeTurnSign = _activeTurnSign,
				.prevYawVel = _prevYawVel,
				.smoothedYawVel = _smoothedYawVel,
				.circlingTimeSec = _circlingTimeSec,
				.circlingSign = _circlingSign,
				.inReversalPivot = _inReversalPivot,
				.reversalTargetYaw = _reversalTargetYaw,
				.reversalPivotElapsed = _reversalPivotElapsed,
			};
		}

		void RestorePredictionState(float a_velX, float a_velY, const PredictionState& a_state) noexcept
		{
			Reset();
			_vx = std::isfinite(a_velX) ? std::clamp(a_velX, -28.0f, 28.0f) : 0.0f;
			_vy = std::isfinite(a_velY) ? std::clamp(a_velY, -28.0f, 28.0f) : 0.0f;
			if (!a_state.valid) {
				return;
			}
			_brake = a_state.brake;
			_smoothedAccelX = std::isfinite(a_state.smoothedAccelX) ? a_state.smoothedAccelX : 0.0f;
			_smoothedAccelY = std::isfinite(a_state.smoothedAccelY) ? a_state.smoothedAccelY : 0.0f;
			_hasSmoothedDir = a_state.hasSmoothedDir;
			if (std::isfinite(a_state.camera.previousYaw) && std::isfinite(a_state.camera.travelLag) &&
			    std::isfinite(a_state.camera.facingLag))
				_camera = a_state.camera;
			_jogCurveActive = a_state.jogCurveActive;
			_launching = a_state.launching;
			_previousDesiredYaw = std::isfinite(a_state.previousDesiredYaw) ? a_state.previousDesiredYaw : 0.0f;
			_smoothedDirYaw = std::isfinite(a_state.smoothedDirYaw) ? a_state.smoothedDirYaw : 0.0f;
			_turnSign = (a_state.turnSign >= 0.0f) ? 1.0f : -1.0f;
			_activeTurnSign = std::isfinite(a_state.activeTurnSign) ? a_state.activeTurnSign : 0.0f;
			_prevYawVel = std::isfinite(a_state.prevYawVel) ? a_state.prevYawVel : 0.0f;
			_smoothedYawVel = std::isfinite(a_state.smoothedYawVel) ? a_state.smoothedYawVel : 0.0f;
			_circlingTimeSec = std::isfinite(a_state.circlingTimeSec) ? std::clamp(a_state.circlingTimeSec, 0.0f, 2.0f) : 0.0f;
			_circlingSign = std::isfinite(a_state.circlingSign) ? a_state.circlingSign : 0.0f;
			_inReversalPivot = a_state.inReversalPivot;
			_reversalTargetYaw = std::isfinite(a_state.reversalTargetYaw) ? a_state.reversalTargetYaw : 0.0f;
			_reversalPivotElapsed = std::isfinite(a_state.reversalPivotElapsed) ? std::max(0.0f, a_state.reversalPivotElapsed) : 0.0f;
		}

		void Reset() noexcept
		{
			_vx = 0.0f;
			_vy = 0.0f;
			_brake = {};
			_smoothedAccelX = 0.0f;
			_smoothedAccelY = 0.0f;
			_hasSmoothedDir = false;
			_camera = {};
			_jogCurveActive = false;
			_launching = false;
			_smoothedDirYaw = 0.0f;
			_turnSign = -1.0f;
			_activeTurnSign = 0.0f;
			_prevYawVel = 0.0f;
			_smoothedYawVel = 0.0f;
			_circlingTimeSec = 0.0f;
			_circlingSign = 0.0f;
			_inReversalPivot = false;
			_reversalTargetYaw = 0.0f;
			_reversalPivotElapsed = 0.0f;
			_hasPrevCap = false;
			_prevCapX = 0.0f;
			_prevCapY = 0.0f;
			_emaProjRatio = 1.0f;
		}

		// Syncs internal velocity smoothly to live capsule velocity while yielded (airborne, crouched, drawn, 1P, F6 OFF).
		// Allows up to +/-28 m/s per axis so high-speed Grav Dash / boost landings carry smoothly into grounded coastdown.
		void SyncFromActual(float a_capX, float a_capY, float a_velX, float a_velY) noexcept
		{
			_vx = std::isfinite(a_velX) ? std::clamp(a_velX, -28.0f, 28.0f) : 0.0f;
			_vy = std::isfinite(a_velY) ? std::clamp(a_velY, -28.0f, 28.0f) : 0.0f;
			_brake = {};
			_smoothedAccelX = 0.0f;
			_smoothedAccelY = 0.0f;
			_hasSmoothedDir = false;
			_jogCurveActive = false;
			_launching = false;
			_prevCapX = a_capX;
			_prevCapY = a_capY;
			_hasPrevCap = true;
			_emaProjRatio = 1.0f;
			_prevYawVel = 0.0f;
			_smoothedYawVel = 0.0f;
			_activeTurnSign = 0.0f;
			_circlingTimeSec = 0.0f;
			_circlingSign = 0.0f;
			_inReversalPivot = false;
			_reversalPivotElapsed = 0.0f;
		}

		// Explicitly seeds 2D world velocity (e.g. from an external momentum-preserving Blink carry notification).
		void SeedVelocity(float a_velX, float a_velY) noexcept
		{
			if (std::isfinite(a_velX) && std::isfinite(a_velY)) {
				_vx = std::clamp(a_velX, -28.0f, 28.0f);
				_vy = std::clamp(a_velY, -28.0f, 28.0f);
				_brake = {};
				_smoothedAccelX = 0.0f;
				_smoothedAccelY = 0.0f;
				_hasSmoothedDir = false;
				_jogCurveActive = false;
				_launching = false;
				_emaProjRatio = 1.0f;
				_inReversalPivot = false;
				_reversalPivotElapsed = 0.0f;
			}
		}

		// One-way wall-collision bleed: compares actual post-Havok capsule displacement against
		// our previous commanded velocity and smoothly clamps momentum if blocked by solid geometry,
		// without injecting Havok frame-pacing chatter on open ground or slopes.
		// When a_preserveTeleportVelocity is true (e.g. momentum-preserving Blink), a >2.0m single-frame
		// displacement updates the tracked capsule position without zeroing _vx/_vy.
		void ObserveCapsulePosition(
			float a_capX,
			float a_capY,
			float a_dt,
			bool  a_preserveTeleportVelocity = false) noexcept
		{
			const float dt = std::clamp(a_dt, 0.002f, 0.1f);
			if (!_hasPrevCap) {
				_prevCapX = a_capX;
				_prevCapY = a_capY;
				_hasPrevCap = true;
				return;
			}
			const float dx = a_capX - _prevCapX;
			const float dy = a_capY - _prevCapY;
			_prevCapX = a_capX;
			_prevCapY = a_capY;

			const float dist = FastHypot2D(dx, dy);
			if (!std::isfinite(dist) || dist > 2.0f) {
				if (a_preserveTeleportVelocity && std::isfinite(dist)) {
					// Intentional momentum-preserving teleport (e.g. Blink): preserve _vx/_vy.
					_emaProjRatio = 1.0f;
					_inReversalPivot = false;
					return;
				}
				// Teleport / cell transition -> zero momentum cleanly.
				_brake = {};
				_vx = 0.0f;
				_vy = 0.0f;
				_emaProjRatio = 1.0f;
				_inReversalPivot = false;
				return;
			}

			const float cmdSpd = FastHypot2D(_vx, _vy);
			if (cmdSpd > 0.65f) {
				const float actVx = dx / dt;
				const float actVy = dy / dt;
				const float projSpd = (actVx * _vx + actVy * _vy) / cmdSpd;
				const float ratio = std::clamp(projSpd / cmdSpd, 0.0f, 1.2f);
				const float alpha = 1.0f - std::exp(-dt / 0.055f);
				_emaProjRatio += (ratio - _emaProjRatio) * alpha;

				// Only bleed when genuinely obstructed (< 55% of commanded speed — slopes/stairs stay > 75%).
				if (_emaProjRatio < 0.55f) {
					_brake = {};
					const float clampAlpha = std::min(1.0f, dt * 16.0f);
					const float actSpd = FastHypot2D(actVx, actVy);
					const float targetVx = (actSpd < cmdSpd) ? actVx : _vx;
					const float targetVy = (actSpd < cmdSpd) ? actVy : _vy;
					_vx += (targetVx - _vx) * clampAlpha;
					_vy += (targetVy - _vy) * clampAlpha;
				}
			} else {
				_emaProjRatio = 1.0f;
			}
		}

		// Advances unified 2D world velocity and athletic facing turn rate by a_dt.
		//   a_walkMode               : true if walk toggle / analog walk band is active
		//   a_rm                     : optional live clip root-motion speed target for 1:1 Turn_180 & Stop coupling
		//   a_speedScale             : live Starfield SpeedMult ratio (1.0 normal, >1.0 Amp, <1.0 slowed)
		//   a_targetSpeedOverrideMps : optional explicit target speed (>= 0) from GaitSpeedResolver (eliminates gamepad double-scaling)
		[[nodiscard]] StepOutput Step(
			float                  a_moveX,
			float                  a_moveY,
			bool                   a_sprintHeld,
			bool                   a_walkMode,
			float                  a_camWorldYawRad,
			float                  a_actorHeadingRad,
			float                  a_dt,
			const Config&          a_cfg = {},
			bool                   a_crouchMode = false,
			const RootMotionDrive& a_rm = {},
			float                  a_speedScale = 1.0f,
			float                  a_targetSpeedOverrideMps = -1.0f) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			return StepPrecomputed(
				a_moveX, a_moveY, a_sprintHeld, a_walkMode,
				a_camWorldYawRad, a_actorHeadingRad, dt, nullptr,
				a_cfg, a_crouchMode, a_rm, a_speedScale, a_targetSpeedOverrideMps);
		}

		// Identical physics to Step() using optional precomputed StepExpFactors for zero-exp()
		// fixed-dt future trajectory rollouts inside TrajectoryPredictor.
		[[nodiscard]] StepOutput StepPrecomputed(
			float                  a_moveX,
			float                  a_moveY,
			bool                   a_sprintHeld,
			bool                   a_walkMode,
			float                  a_camWorldYawRad,
			float                  a_actorHeadingRad,
			float                  a_dt,
			const StepExpFactors*  a_preExp,
			const Config&          a_cfg = {},
			bool                   a_crouchMode = false,
			const RootMotionDrive& a_rm = {},
			float                  a_speedScale = 1.0f,
			float                  a_targetSpeedOverrideMps = -1.0f) noexcept
		{
			StepOutput out{};
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float inputMag = std::min(1.0f, FastHypot2D(a_moveX, a_moveY));
			// A zero target with input means the engine denied the move. A release still brakes.
			const bool zeroTarget = a_targetSpeedOverrideMps >= 0.0f && a_targetSpeedOverrideMps <= 0.01f;
			if ((zeroTarget && HasActiveMoveInput(inputMag)) || a_speedScale <= 0.01f) {
				Reset();
				return out;
			}
			const bool usePreExp = (a_preExp != nullptr) && a_preExp->valid && (std::abs(a_preExp->dt - dt) < 1e-5f);
			const float speedBefore = FastHypot2D(_vx, _vy);

			if (dt <= 1e-5f) {
				out.velX = _vx;
				out.velY = _vy;
				out.speed = speedBefore;
				out.inReversalPivot = _inReversalPivot;
				return out;
			}

			const float effScale = std::isfinite(a_speedScale)
				? std::clamp(a_speedScale, 0.0f, 2.25f)
				: 1.0f;
			const float accelScale = std::clamp(effScale, 0.55f, 1.65f);
			if (!HasActiveMoveInput(inputMag)) {
				// Brake from the first input edge, including the clip debounce.
				const bool releasingPivot = _hasSmoothedDir && a_cfg.brakeSmoothingSec > 0.0f && a_rm.IsTurn180() &&
					a_rm.hasYawRate && !zeroTarget && !a_crouchMode && !a_sprintHeld;
				_inReversalPivot = false;
				_reversalPivotElapsed = 0.0f;
				_hasSmoothedDir = false;
				_camera = {};
				_jogCurveActive = false;
				_launching = false;
				const float prevVx = _vx;
				const float prevVy = _vy;
				const bool rootStop = !zeroTarget && a_rm.mode == RootMotionMode::kStop && std::isfinite(a_rm.speedMps);
				if (rootStop || a_crouchMode || a_cfg.brakeSmoothingSec <= 0.0f) _brake = {};
				if (speedBefore > 0.0f && (speedBefore > a_cfg.stopSnapSpeedMps || _brake.tau > 0.0f)) {
					float newSpeed = 0.0f;
					if (rootStop) {
						// Strictly non-increasing tracking toward clip rootSpeedXY * playRate so stopping
						// never surges forward, with a preset-aware deceleration floor so flat prefix frames never stall.
						const float rmSpd = std::clamp(a_rm.speedMps, 0.0f, 12.0f);
						const float targetSpd = std::min(speedBefore, rmSpd);
						const float trackAlpha = Math::ExpAlpha(dt, 0.015f);
						const float rawDrop = (speedBefore - targetSpd) * trackAlpha;
						const bool crispStopFloor = (a_cfg.stopMinDecelMps2 > 2.5f);
						const float minDrop = crispStopFloor
							? ((speedBefore * a_cfg.stopDragRate + a_cfg.stopMinDecelMps2 * accelScale) * dt)
							: (((speedBefore > 0.15f) ? (std::max(1.8f, a_cfg.stopMinDecelMps2) * accelScale) : 3.0f) * dt);
						const float maxDrop = 32.0f * dt;
						const float drop = std::clamp(std::max(rawDrop, minDrop), 0.0f, maxDrop);
						newSpeed = std::max(0.0f, speedBefore - drop);
						if (rmSpd <= a_cfg.stopSnapSpeedMps && newSpeed <= 0.14f) {
							newSpeed = 0.0f;
						}
					} else if (a_cfg.brakeSmoothingSec > 0.0f && !a_crouchMode) {
						if (_brake.tau == 0.0f) {
							_brake = BrakeSpring::Begin(
								speedBefore, accelScale, a_cfg.brakeSmoothingSec,
								a_cfg.jogSpeedMps, a_cfg.sprintSpeedMps, a_cfg.surface.brake);
						}
						newSpeed = std::clamp(_brake.Advance(dt), 0.0f, speedBefore);
						if (newSpeed <= 0.0f) _brake = {};
					} else {
						const float decel = speedBefore * a_cfg.stopDragRate + a_cfg.stopLinearDecelMps2 * accelScale;
						newSpeed = std::max(0.0f, speedBefore - decel * dt);
					}
					const float scale = newSpeed / speedBefore;
					_vx *= scale;
					_vy *= scale;
				} else {
					_vx = 0.0f;
					_vy = 0.0f;
				}
				_smoothedAccelX = (_vx - prevVx) / dt;
				_smoothedAccelY = (_vy - prevVy) / dt;

				out.velX = _vx;
				out.velY = _vy;
				out.speed = FastHypot2D(_vx, _vy);
				out.targetSpeed = 0.0f;
				// The stop selected on release publishes its heading on the next
				// pose update. Bridge just that first step of an authored reversal.
				// A neutral key gap without a pivot still cannot turn the actor.
				float delta = 0.0f;
				if (a_rm.mode == RootMotionMode::kStopFacing && !zeroTarget && !a_crouchMode &&
				    StopHeading{ Wrap2Pi(a_rm.stopHeadingRad) }.Resolve(a_actorHeadingRad, dt, inputMag, delta)) {
					out.yawVelRadS = delta / dt;
					out.stopHeading.target = Wrap2Pi(a_actorHeadingRad + delta);
				} else if (releasingPivot) {
					const float remaining = WrapPi(_previousDesiredYaw - a_actorHeadingRad);
					if (remaining * _prevYawVel > 0.0f) {
						const float rate = std::min({ std::abs(_prevYawVel), std::abs(remaining) / dt, StopHeading::kMaxRate });
						out.yawVelRadS = std::copysign(rate, remaining);
						out.stopHeading.target = Wrap2Pi(a_actorHeadingRad + out.yawVelRadS * dt);
					}
				}
				_prevYawVel = out.yawVelRadS;
				_smoothedYawVel = out.yawVelRadS;
				_activeTurnSign = 0.0f;
				_circlingTimeSec = 0.0f;
				_circlingSign = 0.0f;
				out.inReversalBrake = false;
				out.inReversalPivot = false;
				return out;
			}

			const bool restarting = _brake.tau > 0.0f;
			_brake = {};
			// Desired world direction & target gait speed.
			// Optional subtle keyboard WASD slew softens binary 45/90-deg key jumps
			// into analog-like arcs while bypassing standstill launches and >115-deg 180-reversals for 0ms snap.
			const float rawDesiredYaw = Wrap2Pi(a_camWorldYawRad + std::atan2(a_moveX, a_moveY));
			const float desiredStep = WrapPi(rawDesiredYaw - _previousDesiredYaw);
			const bool freshReverse = a_cfg.resolveReversalSide && _hasSmoothedDir &&
				!a_sprintHeld && !a_crouchMode && a_rm.mode == RootMotionMode::kNone &&
				std::abs(desiredStep) > kPi - 0.12f && speedBefore > 0.60f;
			// Only carry momentum on successive medium-sized steps in the same
			// direction. A first press, continuous camera input and sharp cuts keep
			// their original response. Measure before input smoothing so a 90-degree
			// command cannot look like a 45-degree step on the following frame.
			if (a_cfg.jogCurve && _hasSmoothedDir && !a_sprintHeld && !a_walkMode && !a_crouchMode &&
			    speedBefore >= 2.3f && !_inReversalPivot && a_rm.mode == RootMotionMode::kNone) {
				// Enter within ~55 degrees. Allow ~72 once carving, since carrying
				// momentum increases the remaining angle at the next key change.
				// A single threshold alternated fast and smooth turns at 240-300 ms.
				const float errorLimit = _jogCurveActive ? 1.25f : 0.96f;
				if (std::abs(desiredStep) > 0.001f) {
					const float turnRate = desiredStep > 0.0f ? _prevYawVel : -_prevYawVel;
					_jogCurveActive = std::abs(desiredStep) >= kPi / 6 && std::abs(desiredStep) <= kPi / 3 && turnRate > 0.15f;
				}
				if (_jogCurveActive) {
					const float error = std::abs(WrapPi(rawDesiredYaw - a_actorHeadingRad));
					_jogCurveActive = error > 0.035f && error < errorLimit;
				}
			} else {
				_jogCurveActive = false;
			}
			_camera.Step(a_camWorldYawRad, desiredStep, dt,
				a_cfg.smoothCamera && _hasSmoothedDir && speedBefore > 0.60f && !a_sprintHeld &&
				!a_crouchMode && !_inReversalPivot && a_rm.mode == RootMotionMode::kNone);
			_previousDesiredYaw = rawDesiredYaw;
			float desiredWorldYaw = Wrap2Pi(rawDesiredYaw - _camera.travelLag);
			if (a_cfg.inputDirHalfLifeSec > 1e-4f && speedBefore > 1.0f && !_inReversalPivot && _hasSmoothedDir) {
				const float dYaw = WrapPi(desiredWorldYaw - _smoothedDirYaw);
				if (std::abs(dYaw) < 2.00f) {
					const float dirAlpha = usePreExp
						? a_preExp->dirAlpha
						: Math::ExpAlpha(dt, a_cfg.inputDirHalfLifeSec, 1e-4f);
					_smoothedDirYaw = Wrap2Pi(_smoothedDirYaw + dYaw * dirAlpha);
					desiredWorldYaw = _smoothedDirYaw;
				} else {
					_smoothedDirYaw = desiredWorldYaw;
				}
			} else {
				_smoothedDirYaw = desiredWorldYaw;
				_hasSmoothedDir = true;
			}
			const float desX = std::sin(desiredWorldYaw);
			const float desY = std::cos(desiredWorldYaw);
			const float maxGaitSpeed = (a_crouchMode
				? (a_walkMode ? a_cfg.crouchWalkSpeedMps : a_cfg.crouchSpeedMps)
				: (a_sprintHeld
					? a_cfg.sprintSpeedMps
					: (a_walkMode ? a_cfg.walkSpeedMps : a_cfg.jogSpeedMps))) * effScale;
			const float targetSpeed = (a_targetSpeedOverrideMps >= 0.0f && std::isfinite(a_targetSpeedOverrideMps))
				? std::clamp(a_targetSpeedOverrideMps, 0.0f, std::max(16.0f, a_cfg.sprintSpeedMps * 2.25f))
				: (maxGaitSpeed * inputMag);

			// Decompose current 2D velocity into along-desired (vFwd) and perpendicular (vLat) components.
			float vFwd = _vx * desX + _vy * desY;
			float vLatX = _vx - desX * vFwd;
			float vLatY = _vy - desY * vFwd;
			const float vLatMag = FastHypot2D(vLatX, vLatY);

			// Detect straight-line 180-deg reversal (opposing momentum > ~117 deg at running/crouch speed).
			// While sustained continuous circling is active (UE 5.8 Trj_CirclingTime >= 0.26s), require a much
			// deeper reversal (velDot < -0.78, > 141 deg) so fast tight mouse circles never false-trip a 180 pivot.
			const float velDot = (speedBefore > 0.25f) ? (vFwd / speedBefore) : 1.0f;
			const bool isCircling = (_circlingTimeSec >= 0.26f);
			const float revDotThresh = isCircling ? -0.78f : -0.45f;
			constexpr float settledAngle = 0.005f;
			float headingErr = WrapPi(desiredWorldYaw - a_actorHeadingRad);
			if (!_inReversalPivot) {
				const bool wrappingOpposite =
					(std::abs(_prevYawVel) > 2.5f) &&
					(headingErr * _turnSign < 0.0f) &&
					(std::abs(headingErr) > 2.25f);
				const float minRevSpeed = ((a_crouchMode || a_walkMode) ? 1.25f : 2.35f) * std::clamp(effScale, 0.55f, 1.45f);
				// A fresh about-face from straight travel must not inherit a turn
				// from several strides ago. Keep real angular momentum, otherwise
				// take the shorter arc. Inside the same tolerance used for
				// arrival, resolve the tie in camera space. Use the dominant
				// axis so stick noise near straight travel cannot swap sides.
				if (freshReverse && velDot < -0.9f && std::abs(headingErr) >= kPi - 0.12f) {
					if (std::abs(_prevYawVel) > 0.25f)
						_turnSign = std::copysign(1.0f, _prevYawVel);
					else if (std::abs(headingErr) < kPi - settledAngle)
						_turnSign = std::copysign(1.0f, headingErr);
					else
						_turnSign = std::copysign(1.0f, std::abs(a_moveX) > std::abs(a_moveY) ? a_moveX : a_moveY);
				}
				if (speedBefore >= minRevSpeed && velDot < revDotThresh) {
					_inReversalPivot = true;
					_reversalTargetYaw = desiredWorldYaw;
					_reversalPivotElapsed = 0.0f;
					if (!wrappingOpposite && std::abs(headingErr) < kPi - 0.12f) {
						_turnSign = (headingErr >= 0.0f) ? 1.0f : -1.0f;
					}
				} else if (!wrappingOpposite && std::abs(headingErr) > 0.18f && std::abs(headingErr) < kPi - 0.12f) {
					_turnSign = (headingErr >= 0.0f) ? 1.0f : -1.0f;
				}
			} else {
				_reversalPivotElapsed += dt;
				// Follow continued mouse sweep in the committed turn direction so sweeping slightly
				// past +-180 deg never prematurely cancels or flips the active Turn_180 pivot.
				const float dTarget = WrapPi(desiredWorldYaw - _reversalTargetYaw);
				if (dTarget * _turnSign > 0.0f && std::abs(dTarget) < 1.35f) {
					_reversalTargetYaw = desiredWorldYaw;
				}
				const float targetShift = std::abs(WrapPi(desiredWorldYaw - _reversalTargetYaw));
				const bool  rmTurnActive = a_rm.IsTurn180() && std::isfinite(a_rm.speedMps);
				const bool  allowNormalExit = !rmTurnActive || (a_rm.postApex && !a_rm.hasYawRate);
				if ((targetShift > 1.80f && _reversalPivotElapsed > 0.04f) ||
				    (targetShift > 1.40f && _reversalPivotElapsed > 0.12f) ||
				    (allowNormalExit && vFwd >= 1.2f && std::abs(headingErr) < 0.22f) ||
				    (allowNormalExit && vFwd >= 1.8f && std::abs(headingErr) < 0.85f) ||
				    _reversalPivotElapsed >= 1.15f) {
					_inReversalPivot = false;
				}
			}

			const bool landHoldActive = (a_rm.mode == RootMotionMode::kLandHold);
			const bool rmTurnCoupled =
				!landHoldActive &&
				a_rm.IsTurn180() &&
				std::isfinite(a_rm.speedMps) &&
				(_inReversalPivot || (a_rm.postApex && vFwd >= 0.0f && std::abs(headingErr) < 0.85f));

			const Steering* curve = _jogCurveActive && !_inReversalPivot ? &*a_cfg.jogCurve : nullptr;

			// 1. Decay perpendicular (lateral) momentum via smooth ground traction:
			//    - For exact 180-deg reversals, vLatMag == 0 -> guaranteed 0.000 m sideways drift.
			//    - For 45-deg / 90-deg turns, carves an organic tight arc with natural athletic speed cushion.
			//    - During pre-apex root-motion-coupled Turn_180 or standing-land absorption, firm traction plants cleanly.
			if (vLatMag > 1e-4f) {
				const bool useSprintLat = a_sprintHeld && !a_crouchMode && !a_walkMode && !_inReversalPivot;
				const float baseLatRate = curve ? curve->lateralFrictionRate : (useSprintLat ? a_cfg.sprintLateralFrictionRate : a_cfg.lateralFrictionRate);
				// Following the same angular sweep at higher speed needs proportionally
				// more lateral acceleration. Otherwise a boosted sprint can slide all
				// the way into a reversal despite steady steering.
				const float baseLatMax = curve ? curve->maxLateralDecelMps2 : (useSprintLat
					? a_cfg.sprintMaxLateralDecelMps2 * std::max(1.0f, effScale)
					: a_cfg.maxLateralDecelMps2);
				const float latRate = landHoldActive ? 14.0f : ((rmTurnCoupled && !a_rm.postApex) ? 11.5f : baseLatRate);
				const float latMaxDecel = landHoldActive ? 22.0f : ((rmTurnCoupled && !a_rm.postApex) ? 20.0f : baseLatMax);
				const bool usePreLat = usePreExp && !landHoldActive && !(rmTurnCoupled && !a_rm.postApex);
				const float latExp = usePreLat
					? (curve ? a_preExp->latExpCurve : (useSprintLat ? a_preExp->latExpSprint : a_preExp->latExpNormal))
					: (1.0f - std::exp(-latRate * dt));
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
			_launching = (_launching || restarting || speedBefore < 0.01f) &&
				a_cfg.straightLaunch && !a_sprintHeld && !a_crouchMode && !rmTurnCoupled && !landHoldActive &&
				!_inReversalPivot && !curve && vFwd >= 0.0f && vFwd < targetSpeed &&
				vLatMag < 0.10f && std::abs(headingErr) < 0.20f;
			const Launch* launch = _launching ? &*a_cfg.straightLaunch : nullptr;
			if (landHoldActive) {
				const float absFwd = std::abs(vFwd);
				if (absFwd > a_cfg.stopSnapSpeedMps) {
					const float decel = absFwd * 4.0f + 12.0f;
					const float nextAbs = std::max(0.0f, absFwd - decel * dt);
					vFwd = std::copysign(nextAbs, vFwd);
				} else {
					vFwd = 0.0f;
				}
			} else if (rmTurnCoupled) {
				const float rmSpd = std::clamp(a_rm.speedMps, 0.0f, 10.0f);
				const float trackAlpha = Math::ExpAlpha(dt, 0.012f);
				if (!a_rm.postApex) {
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
						if (!a_rm.hasYawRate) {
							const float absFaceErr = std::abs(headingErr);
							faceAlign = std::clamp(1.0f - (absFaceErr - 0.70f) / 1.05f, 0.30f, 1.0f);
						}
						const float targetExit = std::min(targetSpeed, rmSpd * faceAlign);
						const float maxExitRate = std::max(18.0f, a_cfg.maxExitAccelMps2 + 4.0f);
						const float dv = std::clamp((targetExit - vFwd) * trackAlpha, -maxExitRate * dt, maxExitRate * dt);
						vFwd = std::clamp(vFwd + dv, 0.0f, targetSpeed);
					}
				}
			} else if (brakingOpposing) {
				// Shed the extra sprint speed before the authored pivot plant.
				// Near the apex only the preset's reversal deceleration remains.
				// A walking half-turn needs a braking step before the push-off.
				// Use the walk acceleration scale for this change of direction.
				const bool walkPivot = a_walkMode && !a_crouchMode && a_cfg.straightLaunch &&
					velDot < revDotThresh && speedBefore < (a_cfg.walkSpeedMps + 0.16f) * effScale;
				const float brakeDecel = walkPivot
					? a_cfg.straightLaunch->walkAccel * std::max(1.0f, a_cfg.walkSpeedMps / 1.09f) * accelScale
					: a_cfg.reversalBrakeDecelMps2 + std::max(0.0f, -vFwd - 3.6f) * 6.0f;
				vFwd = std::min(0.0f, vFwd + brakeDecel * dt);
			} else if (vFwd < targetSpeed) {
				const float accExp = usePreExp ? a_preExp->accExp : (1.0f - std::exp(-a_cfg.accelRate * dt));
				float rawDv = (targetSpeed - vFwd) * accExp;
				float maxAccel = a_cfg.maxStartAccelMps2 * accelScale;
				if (_inReversalPivot || vLatMag > 0.5f) {
					maxAccel = a_cfg.maxExitAccelMps2 * accelScale;
				} else if (a_walkMode || a_crouchMode) {
					maxAccel = a_cfg.walkAccelMps2 * accelScale;
				} else if (a_sprintHeld && vFwd >= a_cfg.jogSpeedMps * effScale * 0.90f) {
					maxAccel = a_cfg.sprintAccelMps2 * accelScale;
				}
				// Ease into the first stride without softening steering, reversals
				// or the transition into sprint. Preserve custom acceleration tuning.
				if (launch) {
					maxAccel = (a_walkMode ? launch->walkAccel : launch->jogAccel) * accelScale;
					if (a_walkMode) rawDv *= 1.18f;
				}
				const float absFaceErr = std::abs(headingErr);
				if (_inReversalPivot) {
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
				const float maxDv = maxAccel * dt;
				vFwd = std::min(targetSpeed, vFwd + std::min(rawDv, maxDv));
			} else if (vFwd > targetSpeed) {
				const float decel = (vFwd - targetSpeed) * (a_cfg.stopDragRate * 0.5f) + a_cfg.gaitChangeDecelMps2 * accelScale;
				vFwd = std::max(targetSpeed, vFwd - decel * dt);
			}

			float nextVx = desX * vFwd + vLatX;
			float nextVy = desY * vFwd + vLatY;
			if (a_cfg.accelSmoothHalfLifeSec > 1e-4f && !rmTurnCoupled && !landHoldActive) {
				// UE 5.8 Mover C2 jerk-limited S-curve acceleration ramp: eliminates infinite-jerk acceleration
				// steps at keyboard start edges, gait changes, and curve transitions while preserving zero-drift 180s.
				const float rawAx = (nextVx - _vx) / dt;
				const float rawAy = (nextVy - _vy) / dt;
				const float accAlpha = usePreExp
					? (launch ? a_preExp->launchAlpha : a_preExp->accSmoothAlpha)
					: Math::ExpAlpha(dt, launch ? launch->halfLifeSec : a_cfg.accelSmoothHalfLifeSec, 1e-4f);
				if (launch && restarting) {
					// Keep current velocity, but don't integrate the previous
					// stop's negative acceleration under the new first step.
					_smoothedAccelX = _smoothedAccelY = 0.0f;
				}
				_smoothedAccelX += (rawAx - _smoothedAccelX) * accAlpha;
				_smoothedAccelY += (rawAy - _smoothedAccelY) * accAlpha;
				nextVx = _vx + _smoothedAccelX * dt;
				nextVy = _vy + _smoothedAccelY * dt;
			}
			const float speedAfter = LimitTurnSpeed(nextVx, nextVy, speedBefore, targetSpeed);
			// Feed only the applied acceleration into the next tick and predicted trajectory.
			_smoothedAccelX = (nextVx - _vx) / dt;
			_smoothedAccelY = (nextVy - _vy) / dt;
			_vx = nextVx;
			_vy = nextVy;

			// Commit to a turn sign near 180 degrees. On shallower turns, blend
			// current velocity with input so the body follows the travel arc.
			float aimWorldYaw = desiredWorldYaw;
			// At sprint speed the input can pass perpendicular to travel
			// before a pivot. Keep the same aim blend across that boundary.
			const bool steerSprint = a_cfg.smoothCamera && !a_crouchMode && !a_walkMode &&
				(a_sprintHeld || a_rm.mode == RootMotionMode::kSteeredTurn180);
			if (!_inReversalPivot && speedAfter > 1.2f && (vFwd > 0.1f || steerSprint)) {
				const float velYaw = Wrap2Pi(std::atan2(_vx, _vy));
				const float velToDes = WrapPi(desiredWorldYaw - velYaw);
				// Follow actual velocity arc cleanly like UE 5.8 bOrientRotationToMovement (default 75% actual
				// velocity + 25% desired anticipation; raised on Snappy for immediate input-aligned facing).
				const float desBias = std::clamp(a_cfg.aimDesiredBias, 0.0f, 1.0f);
				aimWorldYaw = Wrap2Pi(velYaw + velToDes * desBias);
			}

			if (!_inReversalPivot && _camera.facingLag != 0.0f) {
				// Aim from the same camera sample as travel. Applying the camera
				// lag to an already delayed velocity can briefly turn backwards.
				const float weight = Math::Smoothstep(0.0f, 0.06f, std::abs(_camera.facingLag));
				aimWorldYaw += weight * WrapPi(rawDesiredYaw - _camera.facingLag - aimWorldYaw);
			}
			float aimErr = WrapPi(aimWorldYaw - a_actorHeadingRad);
			if (_inReversalPivot) {
				if (std::abs(aimErr) > kPi - 0.12f) {
					aimErr = std::copysign(std::abs(aimErr), _turnSign);
				} else if (aimErr * _turnSign < 0.0f && std::abs(aimErr) > 1.35f) {
					// Mouselook swept past +-180 deg in the committed turn direction: stay committed to
					// _turnSign so the capsule never flips opposite to the locked Turn_180 clip.
					aimErr += _turnSign * kTwoPi;
				}
			} else if (std::abs(aimErr) > kPi - 0.12f) {
				aimErr = std::copysign(std::abs(aimErr), _turnSign);
			} else if (std::abs(_prevYawVel) > 2.5f && aimErr * _turnSign < 0.0f && std::abs(aimErr) > 2.25f) {
				// Fast mouse sweep crossed +-180 deg mid-turn outside reversal: keep turning smoothly
				// in the active turn direction instead of snapping +370 -> -450 deg/s.
				aimErr += _turnSign * kTwoPi;
			}
			const float absAimErr = std::abs(aimErr);

			const bool inRevBrake = _inReversalPivot && (vFwd < -0.45f);
			float maxTurnRate = a_cfg.jogTurnRateRadS;
			if (landHoldActive) {
				maxTurnRate = a_cfg.startTurnRateRadS * 0.65f;
			} else if (_inReversalPivot && steerSprint) {
				// Ease into the faster exit rate across the planted step.
				maxTurnRate = std::lerp(a_cfg.brakeTurnRateRadS, a_cfg.exitTurnRateRadS,
					Math::Smoothstep(-1.5f, 1.0f, vFwd));
			} else if (inRevBrake) {
				maxTurnRate = a_cfg.brakeTurnRateRadS;
			} else if (_inReversalPivot) {
				maxTurnRate = a_cfg.exitTurnRateRadS;
			} else if (speedAfter < 1.0f || (speedAfter < 2.2f && absAimErr > 1.25f)) {
				maxTurnRate = a_cfg.startTurnRateRadS;
			} else if (a_sprintHeld && speedAfter >= 2.2f) {
				maxTurnRate = a_cfg.sprintTurnRateRadS;
			}

			out.velX = _vx;
			out.velY = _vy;
			out.speed = speedAfter;
			out.targetSpeed = targetSpeed;
			// Only couple capsule yaw to clip rootYawRate when the clip is actively turning toward aimErr
			// (or still in pre-apex straight braking). Never freeze heading at 0 rad/s when TurnPhaseMatcher
			// clamps yawScale to 0 after a mid-turn A<->D direction flip.
			const bool rmYawMatchesAim =
				(a_rm.yawRateCw * aimErr > 1e-3f) ||
				(!a_rm.postApex && std::abs(a_rm.yawRateCw) < 0.25f && aimErr * _turnSign >= -0.05f);
			// A sprint turn can have a straight braking stride followed by a
			// late whip, and walking reversals share rotation between the clip
			// and capsule steering. Keep matching their speed without locking yaw.
			const bool useRmYaw =
				!steerSprint && !a_walkMode && rmTurnCoupled &&
				a_rm.hasYawRate &&
				std::isfinite(a_rm.yawRateCw) &&
				rmYawMatchesAim;
			float rawYawVel = 0.0f;
			if (absAimErr < settledAngle) {
				rawYawVel = 0.0f;
			} else if (useRmYaw) {
				// Follow clip's exact TurnPhaseMatcher-scaled rootYawRate (up to 9.5 rad/s = 544 deg/s for
				// Sprint_Turn_180_L_Lfoot's late whip), clamped so the capsule never overshoots aimWorldYaw.
				// If an abrupt mouse flick swept past 180 deg (absAimErr > pi), enforce at least
				// brakeTurnRateRadS (3.6 rad/s) so the capsule never stalls during slow pre-apex frames.
				const float maxRmYaw = std::max(9.5f, a_cfg.exitTurnRateRadS + 1.5f);
				const float maxStepRate = absAimErr / std::max(dt, 0.016f);
				const float arriveRate = (absAimErr < 0.30f) ? (absAimErr * a_cfg.yawGain) : maxRmYaw;
				const float capRate = std::min({ maxRmYaw, maxStepRate, arriveRate });
				float rmYaw = a_rm.yawRateCw;
				if (absAimErr > kPi) {
					const float minCatchUp = std::min(a_cfg.brakeTurnRateRadS, capRate);
					if (std::abs(rmYaw) < minCatchUp) {
						rmYaw = std::copysign(minCatchUp, aimErr);
					}
				} else if (a_rm.postApex && vFwd > 2.5f && absAimErr > 2.45f) {
					// If still > 140 deg backwards while already running > 2.5 m/s post-apex
					// (e.g. > 240 deg abrupt mouse flick), boost turn rate so the character never runs backwards.
					const float minExitCatchUp = std::min(5.8f, capRate);
					if (std::abs(rmYaw) < minExitCatchUp) {
						rmYaw = std::copysign(minExitCatchUp, aimErr);
					}
				}
				rawYawVel = std::clamp(rmYaw, -capRate, capRate);
			} else {
				const float yawGain = curve ? curve->yawGain : a_cfg.yawGain;
				rawYawVel = std::clamp(aimErr * yawGain, -maxTurnRate, maxTurnRate);
			}

			const float yawHalfLife = curve ? curve->yawSmoothHalfLifeSec : a_cfg.yawSmoothHalfLifeSec;
			if (!useRmYaw && yawHalfLife > 1e-4f) {
				// C1 angular acceleration inertia (UE 5.8 Smooth feel): prevents 1-frame 0 -> 355 deg/s
				// snaps on keyboard WASD edges while clamping arrival so heading never overshoots.
				const float yawAlpha = usePreExp
					? (curve ? a_preExp->yawAlphaCurve : a_preExp->yawSmoothAlpha)
					: Math::ExpAlpha(dt, yawHalfLife, 1e-4f);
				_smoothedYawVel += (rawYawVel - _smoothedYawVel) * yawAlpha;
				if (absAimErr < 0.20f) {
					const float maxArrive = absAimErr / std::max(dt, 0.016f);
					_smoothedYawVel = std::clamp(_smoothedYawVel, -maxArrive, maxArrive);
				}
				out.yawVelRadS = _smoothedYawVel;
			} else {
				_smoothedYawVel = rawYawVel;
				out.yawVelRadS = rawYawVel;
			}
			_prevYawVel = out.yawVelRadS;
			// Track sustained continuous circling (UE 5.8 Trj_CirclingTime equivalent).
			if (!_inReversalPivot && speedAfter > 1.2f && std::abs(out.yawVelRadS) >= 1.80f) {
				const float sgn = (out.yawVelRadS >= 0.0f) ? 1.0f : -1.0f;
				if (_circlingSign == sgn) {
					_circlingTimeSec = std::min(2.0f, _circlingTimeSec + dt);
				} else {
					_circlingSign = sgn;
					_circlingTimeSec = dt;
				}
			} else {
				_circlingTimeSec = std::max(0.0f, _circlingTimeSec - dt * 3.5f);
				if (_circlingTimeSec <= 0.0f) {
					_circlingSign = 0.0f;
				}
			}
			if (_inReversalPivot) {
				_activeTurnSign = _turnSign;
			} else if (std::abs(out.yawVelRadS) > 0.65f || absAimErr > 0.45f) {
				_activeTurnSign = (aimErr >= 0.0f) ? 1.0f : -1.0f;
			} else {
				_activeTurnSign = 0.0f;
			}
			out.inReversalBrake = inRevBrake;
			out.inReversalPivot = _inReversalPivot;
			out.committedTurnSign = _inReversalPivot ? _turnSign : 0.0f;
			out.activeTurnSign = _activeTurnSign;
			return out;
		}

		// In strafe mode, integrate velocity while Starfield controls facing.
		// Use the game's speed target, including stance, aim and encumbrance.
		[[nodiscard]] StepOutput StepStrafe(
			float                  a_moveX,
			float                  a_moveY,
			float                  a_nativeTargetSpeedMps,
			float                  a_camWorldYawRad,
			float                  a_dt,
			const Config&          a_cfg = {},
			bool                   a_crouchMode = false,
			const RootMotionDrive& a_rm = {}) noexcept
		{
			StepOutput out{};
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float inputMag = std::min(1.0f, FastHypot2D(a_moveX, a_moveY));
			_brake = {};
			// Strafe uses native speed directly. Zero without input is an ordinary stop.
			if (HasActiveMoveInput(inputMag) && NativeSpeedBlocksMovement(a_nativeTargetSpeedMps)) {
				Reset();
				return out;
			}
			const float speedBefore = FastHypot2D(_vx, _vy);

			_inReversalPivot = false;
			_jogCurveActive = false;
			_launching = false;
			_reversalPivotElapsed = 0.0f;
			_prevYawVel = 0.0f;
			_smoothedYawVel = 0.0f;
			_activeTurnSign = 0.0f;
			_circlingTimeSec = 0.0f;
			_circlingSign = 0.0f;

			if (dt <= 1e-5f) {
				out.velX = _vx;
				out.velY = _vy;
				out.speed = speedBefore;
				return out;
			}

			const float clampedTarget = std::isfinite(a_nativeTargetSpeedMps)
				? std::clamp(a_nativeTargetSpeedMps, 0.0f, 9.0f)
				: 0.0f;
			const bool landHoldActive = (a_rm.mode == RootMotionMode::kLandHold);

			if (!HasActiveMoveInput(inputMag) || clampedTarget <= 0.05f || landHoldActive) {
				if (speedBefore > a_cfg.stopSnapSpeedMps) {
					float newSpeed = 0.0f;
					if (landHoldActive) {
						const float decel = speedBefore * 8.0f + 16.0f;
						newSpeed = std::max(0.0f, speedBefore - decel * dt);
						if (newSpeed <= 0.10f) newSpeed = 0.0f;
					} else if (a_rm.mode == RootMotionMode::kStop && std::isfinite(a_rm.speedMps)) {
						const float rmSpd = std::clamp(a_rm.speedMps, 0.0f, 10.0f);
						const float targetSpd = std::min(speedBefore, rmSpd);
						const float trackAlpha = Math::ExpAlpha(dt, 0.015f);
						const float rawDrop = (speedBefore - targetSpd) * trackAlpha;
						const float minDrop = (speedBefore > 0.15f) ? (2.2f * dt) : (3.4f * dt);
						const float drop = std::clamp(std::max(rawDrop, minDrop), 0.0f, 28.0f * dt);
						newSpeed = std::max(0.0f, speedBefore - drop);
						if (rmSpd <= a_cfg.stopSnapSpeedMps && newSpeed <= 0.14f) {
							newSpeed = 0.0f;
						}
					} else {
						const bool crispStop = a_crouchMode || (speedBefore <= 2.35f);
						const float linDecel = crispStop
							? std::max(6.8f * a_cfg.surface.brake, a_cfg.stopLinearDecelMps2)
							: (a_cfg.stopLinearDecelMps2 + 0.8f);
						const float drag = crispStop
							? std::max(2.6f * a_cfg.surface.brake, a_cfg.stopDragRate)
							: (a_cfg.stopDragRate + 0.3f);
						newSpeed = std::max(0.0f, speedBefore - (speedBefore * drag + linDecel) * dt);
					}
					const float scale = newSpeed / speedBefore;
					_vx *= scale;
					_vy *= scale;
				} else {
					_vx = 0.0f;
					_vy = 0.0f;
				}
				out.velX = _vx;
				out.velY = _vy;
				out.speed = FastHypot2D(_vx, _vy);
				out.targetSpeed = 0.0f;
				return out;
			}

			const float desiredWorldYaw = Wrap2Pi(a_camWorldYawRad + std::atan2(a_moveX, a_moveY));
			const float desX = std::sin(desiredWorldYaw);
			const float desY = std::cos(desiredWorldYaw);
			const float targetSpeed = clampedTarget;
			const bool isSlowOrAds = a_crouchMode || (targetSpeed <= 2.45f);

			float vFwd = _vx * desX + _vy * desY;
			float vLatX = _vx - desX * vFwd;
			float vLatY = _vy - desY * vFwd;
			const float vLatMag = FastHypot2D(vLatX, vLatY);

			const bool inRevBrake = (vFwd < -0.10f) && (speedBefore >= (isSlowOrAds ? 0.90f : 1.30f));

			// 1. Crisp athletic ground-traction decay on perpendicular strafe velocity (90-deg Box Cuts).
			if (vLatMag > 1e-4f) {
				const float latRate = std::max((isSlowOrAds ? 12.5f : 10.0f) * a_cfg.surface.turn, a_cfg.lateralFrictionRate);
				const float latMaxDecel = std::max(isSlowOrAds ? 20.0f : 18.0f, a_cfg.maxLateralDecelMps2);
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
				const float brakeDecel = std::max(isSlowOrAds ? 18.0f : 17.5f, a_cfg.reversalBrakeDecelMps2) +
				                         std::max(0.0f, -vFwd - 3.6f) * 1.4f;
				vFwd = std::min(0.0f, vFwd + brakeDecel * dt);
			} else if (vFwd < targetSpeed) {
				const float expRate = std::max(isSlowOrAds ? 7.2f : 6.0f, a_cfg.accelRate);
				const float rawDv = (targetSpeed - vFwd) * (1.0f - std::exp(-expRate * dt));
				float maxA = isSlowOrAds
					? std::max(7.8f * a_cfg.surface.accel, a_cfg.walkAccelMps2)
					: std::max(10.0f * a_cfg.surface.accel, a_cfg.maxStartAccelMps2);
				if (vLatMag > 0.45f) {
					maxA = std::max({ maxA, 12.0f * a_cfg.surface.accel, a_cfg.maxExitAccelMps2 });
				} else if (targetSpeed > 5.2f && vFwd >= 4.2f) {
					maxA = std::max(5.5f * a_cfg.surface.accel, a_cfg.sprintAccelMps2);
				}
				const float dv = std::min(rawDv, maxA * dt);
				vFwd = std::min(targetSpeed, vFwd + dv);
			} else if (vFwd > targetSpeed) {
				// Entering ADS mid-run or dropping out of Sprint -> smooth gait coast-down.
				const float coastDecel = (vFwd - targetSpeed) * 2.5f +
				                         std::max(isSlowOrAds ? 7.5f : 4.8f, a_cfg.gaitChangeDecelMps2);
				vFwd = std::max(targetSpeed, vFwd - coastDecel * dt);
			}

			_vx = desX * vFwd + vLatX;
			_vy = desY * vFwd + vLatY;

			out.speed = LimitTurnSpeed(_vx, _vy, speedBefore, targetSpeed);
			out.velX = _vx;
			out.velY = _vy;
			out.targetSpeed = targetSpeed;
			out.inReversalBrake = inRevBrake;
			out.inReversalPivot = inRevBrake;
			return out;
		}

		// Converts world displacement (vx * dt, vy * dt) into Starfield actor-local a_dPos (+X right, +Y forward).
		static void WorldDeltaToActorLocal(
			float  a_worldDx,
			float  a_worldDy,
			float  a_actorHeadingRad,
			float& a_outLocalX,
			float& a_outLocalY) noexcept
		{
			Math::WorldDeltaToActorLocal(a_worldDx, a_worldDy, a_actorHeadingRad, a_outLocalX, a_outLocalY);
		}

		[[nodiscard]] float VelX() const noexcept { return _vx; }
		[[nodiscard]] float VelY() const noexcept { return _vy; }
		[[nodiscard]] float Speed() const noexcept { return FastHypot2D(_vx, _vy); }
		[[nodiscard]] bool  InReversalPivot() const noexcept { return _inReversalPivot; }
		[[nodiscard]] float CommittedTurnSign() const noexcept { return _inReversalPivot ? _turnSign : 0.0f; }
		[[nodiscard]] float ActiveTurnSign() const noexcept { return _activeTurnSign; }

	private:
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

		float _vx = 0.0f;
		float _vy = 0.0f;
		BrakeSpring _brake{};
		float _smoothedAccelX = 0.0f;
		float _smoothedAccelY = 0.0f;
		bool  _hasSmoothedDir = false;
		CameraSteering _camera{};
		bool  _jogCurveActive = false;
		bool  _launching = false;
		float _previousDesiredYaw = 0.0f;
		float _smoothedDirYaw = 0.0f;
		float _turnSign = -1.0f;
		float _activeTurnSign = 0.0f;
		float _prevYawVel = 0.0f;
		float _smoothedYawVel = 0.0f;
		float _circlingTimeSec = 0.0f;
		float _circlingSign = 0.0f;
		bool  _inReversalPivot = false;
		float _reversalTargetYaw = 0.0f;
		float _reversalPivotElapsed = 0.0f;
		bool  _hasPrevCap = false;
		float _prevCapX = 0.0f;
		float _prevCapY = 0.0f;
		float _emaProjRatio = 1.0f;
	};
}
