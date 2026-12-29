#include "Config/LocomotionConfig.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Config
{
	float FeelProfile::CurveLag(bool moving, float speed) const noexcept
	{
		if (!moving) return 0.0f;
		if (mover.smoothCamera) return curveLag.baseLag * Math::Smoothstep(0.50f, 0.90f, speed);
		if (speed < 1.10f) return 0.0f;
		return curveLag.baseLag;
	}

	Matching::TurnPhaseMatcher::Config FeelProfile::TurnTiming(
		const Matching::ClipEntry& clip, bool sprintPlant) const noexcept
	{
		Matching::TurnPhaseMatcher::Config cfg{};
		const float scale = std::clamp(turn180SpeedScale, 0.85f, 1.50f);
		const bool jog = turnTiming.matchJogPushOff && clip.isTurn180 &&
			clip.gait == Matching::ClipGait::kRunTurn;
		// Mover plays through the jogging plant at the authored cadence.
		// Keep a little speed correction for differences in approach speed.
		cfg.baseRate = scale;
		cfg.minRate = (jog ? 0.98f : 0.90f) * scale;
		cfg.maxRate = (jog ? 1.05f : 1.30f) * scale;
		cfg.matchPushOffYaw = jog;
		cfg.restorePushOffCadence = turnTiming.restoreSprintPushOffCadence && sprintPlant;
		if (turnTiming.holdCrouchTurnMinRate && clip.IsTurn180() && clip.gait == Matching::ClipGait::kCrouch)
			cfg.minRate = scale;
		// Walking reversals steer the capsule without locking yaw to the clip.
		// If the foot plants after a large authored turn, share that rotation
		// with the capsule to avoid turning twice.
		if (turnTiming.capLateWalkReversalYaw &&
		    clip.IsTurn180() && clip.gait == Matching::ClipGait::kWalk && !clip.turnsAfterPlant)
			cfg.maxYawScale = turnTiming.lateWalkReversalMaxYawScale;
		return cfg;
	}

	Animation::OffsetRootBoneController::Config FeelProfile::RootRotation(
		const Matching::ClipEntry& clip, const Matching::StopFacing& brake, bool sprintPlant, float elapsed) const noexcept
	{
		auto cfg = offsetRoot;
		if (!rootRotation.useClipHalfLifeOverrides) {
			return cfg;
		}
		if (sprintPlant && clip.turnsAfterPlant) {
			cfg.accumulateHalfLifeSec = rootRotation.sprintPlantHalfLifeSec;
			cfg.maxOffsetTurnRad = rootRotation.sprintPlantMaxOffsetRad;
		}
		if (clip.IsTurn180() && clip.gait == Matching::ClipGait::kCrouch)
			cfg.accumulateHalfLifeSec = rootRotation.crouchTurn180HalfLifeSec;
		// A key gap can bring movement to rest before the opposite
		// input. Keep the turning start over its support foot.
		if (clip.isStart && clip.isTurn180 &&
		    (clip.gait == Matching::ClipGait::kCrouch || clip.gait == Matching::ClipGait::kSprint))
			cfg.accumulateHalfLifeSec = rootRotation.startTurn180HalfLifeSec;
		// Follow a walk reversal through the plant, then ease any
		// residual mesh rotation out during the standing step.
		if (clip.IsTurn180() && clip.gait == Matching::ClipGait::kWalk) {
			cfg.accumulateHalfLifeSec = rootRotation.walkTurn180HalfLifeSec;
			// One clip strides out while its root still faces the approach.
			// Hurrying the body to the capsule swings that step sideways.
			if (clip.turnsAfterPlant) {
				cfg.accumulateHalfLifeSec = rootRotation.walkPlantHalfLifeSec;
				cfg.maxOffsetTurnRad = rootRotation.walkPlantMaxOffsetRad;
			}
		}
		if (clip.IsTurn90() && clip.gait == Matching::ClipGait::kRunTurn)
			cfg.accumulateHalfLifeSec = rootRotation.runTurn90HalfLifeSec;
		// On a walking cut the capsule can turn well ahead of the
		// stance foot. Keep the offset through the braking crossfade.
		if (clip.IsTurn90() && clip.gait == Matching::ClipGait::kWalk) {
			cfg.maxOffsetTurnRad = rootRotation.walkTurn90MaxOffsetRad;
			cfg.accumulateHalfLifeSec = rootRotation.walkTurn90HalfLifeSec;
		}
		if (clip.isStop && brake.fromWalkCut && brake.style == Matching::StopStyle::kForward) {
			cfg.idleHalfLifeSec = rootRotation.walkCutStopIdleHalfLifeSec;
			cfg.maxOffsetNormalRad = rootRotation.walkStopMaxOffsetRad;
		}
		if (clip.gait == Matching::ClipGait::kWalk && (clip.stopStyle == Matching::StopStyle::kLeft90 ||
		    clip.stopStyle == Matching::StopStyle::kRight90)) {
			cfg.idleHalfLifeSec = rootRotation.walkReface90IdleHalfLifeSec;
			cfg.maxOffsetNormalRad = rootRotation.walkStopMaxOffsetRad;
		}
		if (clip.RefacingStop() && brake.SprintPivot()) {
			cfg.maxOffsetNormalRad = rootRotation.sprintPivotRefaceMaxOffsetRad;
			// Keep the outgoing pose through weight transfer, then
			// close the remaining gap to the capsule during recovery.
			const bool walk = clip.gait == Matching::ClipGait::kWalk;
			const float hold = walk ? 0.70f - 0.14f * Math::Smoothstep(0.4f, 1.1f, -brake.approachSpeed) :
				brake.approachSpeed > 0.f ? 0.56f : 0.31f;
			cfg.idleHalfLifeSec = std::lerp(hold, 0.12f, Math::Smoothstep(0.32f, 0.94f, elapsed));
		}
		return cfg;
	}

	void FeelProfile::ApplySpeedProfile() noexcept
	{
		const bool custom = speedProfile == SpeedProfile::kCustom;
		walkSpeedMps = custom ? customSpeeds.walk : SpeedProfileWalkMps(speedProfile);
		mover.walkSpeedMps = walkSpeedMps;
		mover.jogSpeedMps = custom ? customSpeeds.jog : SpeedProfileJogMps(speedProfile);
		mover.sprintSpeedMps = custom ? customSpeeds.sprint : SpeedProfileSprintMps(speedProfile);
		const float jog = Movement::JogSpeedFraction(mover.jogSpeedMps);
		if (speedScaling.scaleShortStopDecel) {
			// Keep the short planting step at the same duration on slower jogs.
			const float scale = std::min(1.0f, mover.jogSpeedMps / Movement::kJogSpeedMps);
			mover.stopLinearDecelMps2 = mover.stopMinDecelMps2 = std::lerp(10.4f, 14.5f, jog) * scale;
		} else if (speedScaling.scaleStraightLaunchAccel && mover.straightLaunch) {
			// Outside the measured range use the nearest launch tuning.
			const float walk = custom ? std::clamp((Movement::kWalkSpeedMps - customSpeeds.walk) /
				(Movement::kWalkSpeedMps - Movement::kVanillaWalkSpeedMps), 0.0f, 1.0f) : jog;
			mover.straightLaunch->walkAccel = std::lerp(5.6f, 4.5f, walk);
			mover.straightLaunch->jogAccel = std::lerp(8.6f, 11.6f, jog);
		}
	}

	FeelProfile FeelProfile::BasePreset(const UserOptions& options) noexcept
	{
		FeelProfile p{ options };
		const auto preset = options.preset;
		constexpr Movement::SmoothMover::Steering weightedSteering{
			.lateralFrictionRate = 5.8f,
			.maxLateralDecelMps2 = 12.0f,
			.yawGain = 6.0f,
			.yawSmoothHalfLifeSec = 0.048f,
		};
		if (preset == FeelPreset::kSnappy) {
			// Snappy removes the tap delay and speeds up reversals.
			p.mover = {};
			p.mover.accelRate = 9.5f;
			p.mover.walkAccelMps2 = 11.0f;
			p.mover.maxStartAccelMps2 = 16.5f;
			p.mover.sprintAccelMps2 = 7.5f;
			p.mover.maxExitAccelMps2 = 16.5f;
			p.mover.gaitChangeDecelMps2 = 8.0f;
			p.mover.lateralFrictionRate = 11.9f;
			p.mover.maxLateralDecelMps2 = 23.1f;
			p.mover.sprintLateralFrictionRate = 7.83f;
			p.mover.sprintMaxLateralDecelMps2 = 17.55f;
			p.mover.reversalBrakeDecelMps2 = 26.0f;
			p.mover.stopDragRate = 4.6f;
			p.mover.stopLinearDecelMps2 = 10.4f;
			p.mover.stopMinDecelMps2 = 10.4f;
			p.mover.brakeTurnRateRadS = 5.0f;
			p.mover.exitTurnRateRadS = 10.5f;
			p.mover.startTurnRateRadS = 10.5f;
			p.mover.jogTurnRateRadS = 8.68f;
			p.mover.sprintTurnRateRadS = 7.29f;
			p.mover.yawGain = 12.5f;
			p.mover.aimDesiredBias = 0.60f;
			p.stopDebounceSec = 0.035f;

			p.offsetRoot = {};
			p.offsetRoot.maxOffsetTurnRad = 1.05f;
			p.offsetRoot.maxOffsetNormalRad = 0.45f;
			p.offsetRoot.accumulateHalfLifeSec = 0.15f;
			p.offsetRoot.interpolateHalfLifeSec = 0.065f;
			p.offsetRoot.idleHalfLifeSec = 0.055f;
			p.offsetRoot.maxPosOffsetTurnM = 0.13f;
			p.offsetRoot.maxPosOffsetNormalM = 0.08f;
			p.offsetRoot.maxPosOffsetIdleM = 0.05f;
			p.offsetRoot.posAccumulateHalfLifeSec = 0.085f;
			p.offsetRoot.posInterpolateHalfLifeSec = 0.055f;
			p.offsetRoot.posIdleStopHalfLifeSec = 0.048f;

			p.leanAndLook = {};
			p.leanAndLook.leanHalfLifeSec = 0.068f;
			p.leanAndLook.lookHalfLifeSec = 0.065f;

			p.leanAndLook.turnLeanScale = 0.85f;
			p.leanAndLook.accelLeanScale = 0.85f;
			p.blendScale = 0.72f;
			p.turn180SpeedScale = 1.20f;
			p.trajectory.startTapDebounceSec = 0.0f;
			p.curveLag = { .baseLag = 0.10f };
			p.turnTiming = {};
			p.rootRotation = {};
			p.speedScaling = { .scaleShortStopDecel = true, .scaleStraightLaunchAccel = false };
			return p;
		}
		if (preset == FeelPreset::kNatural) {
			// Keep deliberate cuts and reversals responsive and smooth ordinary releases.
			p.mover = {};
			p.mover.jogCurve = weightedSteering;
			p.mover.smoothCamera = true;
			p.mover.resolveReversalSide = true;
			p.mover.matchPivotTiming = true;
			p.mover.momentum.pivotTime = 1.0f;
			p.mover.crouchSpeedMps = 1.69f;
			p.mover.straightLaunch = Movement::SmoothMover::Launch{ 0.095f, 4.5f, 11.6f };
			p.mover.brakeSmoothingSec = 0.096f;
			p.mover.stopDragRate = 2.65f;
			p.mover.stopLinearDecelMps2 = 7.1f;
			p.mover.stopMinDecelMps2 = 7.1f;
			p.mover.yawSmoothHalfLifeSec = 0.024f;    // smooth changes in turn rate
			p.mover.accelSmoothHalfLifeSec = 0.023f;  // ease into acceleration
			p.mover.inputDirHalfLifeSec = 0.016f;     // subtle ~16 ms WASD diagonal turn slew (0 ms on starts & 180s)
			p.stopDebounceSec = 0.045f;
			p.offsetRoot = {};
			p.offsetRoot.followTurnTravel = true;
			p.leanAndLook = {};
			p.blendScale = 1.00f;
			p.turn180SpeedScale = 1.00f;
			p.trajectory.startTapDebounceSec = 0.010f;
			p.curveLag = { .baseLag = 0.28f };
			p.turnTiming = {
				.matchJogPushOff = true,
				.restoreSprintPushOffCadence = true,
				.holdCrouchTurnMinRate = true,
				.capLateWalkReversalYaw = true,
			};
			p.rootRotation = { .useClipHalfLifeOverrides = true };
			p.speedScaling = { .scaleShortStopDecel = false, .scaleStraightLaunchAccel = true };
			return p;
		}

		// Weighted keeps the source braking curve and carries more speed
		// through the first step. Leave room for precise walking stops.
		p.mover = {};
		p.mover.momentum = { .walkStop = 1.12f, .jogStop = 1.25f, .sprintStop = 1.18f, .pivotTime = 1.15f };
		p.mover.brakeSmoothingSec = 0.096f;
		p.mover.accelRate = 4.3f;
		p.mover.walkAccelMps2 = 5.0f;
		p.mover.maxStartAccelMps2 = 6.6f;
		p.mover.sprintAccelMps2 = 3.6f;            // UE 5.8 SprintAcceleration top-end ramp (Run -> Sprint)
		p.mover.maxExitAccelMps2 = 9.0f;
		p.mover.gaitChangeDecelMps2 = 3.2f;        // UE 5.8 GaitChangeDeceleration = 300 cm/s^2
		p.mover.lateralFrictionRate = weightedSteering.lateralFrictionRate;
		p.mover.maxLateralDecelMps2 = weightedSteering.maxLateralDecelMps2;
		p.mover.sprintLateralFrictionRate = 4.0f;  // UE 5.8 SprintTurnStrength = 4.0 (wider athletic sprint arcs)
		p.mover.sprintMaxLateralDecelMps2 = 9.5f;
		p.mover.stopDragRate = 1.9f;
		p.mover.stopLinearDecelMps2 = 5.0f;
		p.mover.stopMinDecelMps2 = 1.8f;
		p.stopDebounceSec = 0.045f;
		p.mover.jogTurnRateRadS = 4.5f;            // ~258 deg/s UE5 curve rate
		p.mover.sprintTurnRateRadS = 3.9f;         // ~223 deg/s athletic sweeping sprint arcs
		p.mover.startTurnRateRadS = 5.6f;          // ~320 deg/s fluid launch turn
		p.mover.yawGain = weightedSteering.yawGain;
		p.mover.yawSmoothHalfLifeSec = weightedSteering.yawSmoothHalfLifeSec;
		p.mover.accelSmoothHalfLifeSec = 0.032f;   // longer acceleration ramp
		p.mover.inputDirHalfLifeSec = 0.022f;      // ~22 ms analog-like keyboard turn slew (0ms on starts/180s)

		p.offsetRoot = {};
		p.offsetRoot.accumulateHalfLifeSec = 0.30f;
		p.offsetRoot.interpolateHalfLifeSec = 0.15f;
		p.offsetRoot.idleHalfLifeSec = 0.11f;
		p.offsetRoot.posAccumulateHalfLifeSec = 0.16f;
		p.offsetRoot.posInterpolateHalfLifeSec = 0.11f;
		p.offsetRoot.posIdleStopHalfLifeSec = 0.10f;  // UE 5.8 Get_OffsetRootTranslationHalfLife Idle/Stop

		p.leanAndLook = {};
		p.leanAndLook.leanHalfLifeSec = 0.135f;
		p.leanAndLook.lookHalfLifeSec = 0.120f;

		p.leanAndLook.turnLeanScale = 1.10f;
		p.leanAndLook.accelLeanScale = 1.10f;
		p.blendScale = 1.15f;
		p.turn180SpeedScale = 1.00f;
		p.trajectory.startTapDebounceSec = 0.040f;    // 40 ms accidental micro-tap filter from standstill Idle
		p.curveLag = { .baseLag = 0.28f };
		p.turnTiming = {};
		p.rootRotation = {};
		p.speedScaling = {};
		return p;
	}

	FeelProfile FeelProfile::MakePreset(FeelPreset preset, SpeedProfile speed) noexcept
	{
		Preferences prefs{};
		prefs.options.preset = preset;
		prefs.options.speedProfile = speed;
		return prefs.Resolve();
	}

	void TuningOverrides::ApplyTo(FeelProfile& prof) const noexcept
	{
		if (yawSmoothHalfLifeSec) prof.mover.yawSmoothHalfLifeSec = *yawSmoothHalfLifeSec;
		if (jogTurnRateRadS)      prof.mover.jogTurnRateRadS = *jogTurnRateRadS;
		if (sprintTurnRateRadS)   prof.mover.sprintTurnRateRadS = *sprintTurnRateRadS;
		if (lateralFrictionRate)  prof.mover.lateralFrictionRate = *lateralFrictionRate;
		if (auto& curve = prof.mover.jogCurve) {
			if (yawSmoothHalfLifeSec) curve->yawSmoothHalfLifeSec = *yawSmoothHalfLifeSec;
			if (lateralFrictionRate) curve->lateralFrictionRate = *lateralFrictionRate;
		}
		if (accelRate)            prof.mover.accelRate = *accelRate;
		if (blendScale)           prof.blendScale = *blendScale;
		if (armCarriageDeg)       prof.armCarriageDeg = *armCarriageDeg;
		if (leanHalfLifeSec)      prof.leanAndLook.leanHalfLifeSec = *leanHalfLifeSec;
		if (slopePostureScale)    prof.bodyDynamics.slopePostureScale = *slopePostureScale;
		if (pelvisDynamicsScale)  prof.pelvisDynamicsScale = *pelvisDynamicsScale;
	}

	FeelProfile Preferences::Resolve() const noexcept
	{
		auto profile = FeelProfile::BasePreset(options);
		profile.enabled = profile.enabled && !vanilla;
		tuning.ApplyTo(profile);
		if (liveArm) profile.armCarriageDeg = *liveArm;
		profile.ApplySpeedProfile();
		profile.mover.response = {
			movement.acceleration / 100, movement.stopDistance / 100,
			movement.turnResponse / 100, movement.sprintTurn / 100
		};

		profile.suitClearanceScale = body.suitClearance / 100.0f;
		profile.leanAndLook.turnLeanScale *= body.turnLean / 100.0f;
		profile.leanAndLook.accelLeanScale *= body.accelLean / 100.0f;
		profile.leanAndLook.cameraLookScale = body.cameraLook / 100.0f;
		profile.trajectory.walkStrideScale = body.walkStride / 100.0f;
		const auto scale = [](float base, float percent) {
			return std::clamp(base * (percent / 100.0f), 0.0f, 2.0f);
		};
		profile.pelvisDynamicsScale = scale(profile.pelvisDynamicsScale, body.weightTransfer);
		auto& slope = profile.bodyDynamics.slopePostureScale;
		slope = scale(slope, body.slopePosture);
		profile.SyncTrajectoryFromMover();
		return profile;
	}

	FeelProfile Preferences::ResolveForSaber() const noexcept
	{
		// Star Wars Genesis lets a drawn saber run this fast, and it starts and turns at once.
		constexpr float kGenesisRunMps = 4.31f;
		const auto own = Resolve().mover;
		auto saber = *this;
		saber.options.preset = FeelPreset::kSnappy;
		saber.options.speedProfile = SpeedProfile::kCustom;
		saber.options.customSpeeds = { own.walkSpeedMps, std::max(own.jogSpeedMps, kGenesisRunMps), own.sprintSpeedMps };
		return saber.Resolve();
	}
}
