#pragma once

// The INI supplies a preset and optional [Tuning] overrides.
// Keep kSmooth as the stored name for the Weighted preset.

#include "BuildConfig.h"
#include "Animation/BodyDynamics.h"
#include "Animation/PoseWarping.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/SmoothMover.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Config
{
	enum class FeelPreset : std::uint8_t
	{
		kSmooth = 0,     // Weighted
		kResponsive = 1, // Responsive (default)
		kSnappy = 2,     // Snappy
	};

	enum class SpeedProfile : std::uint8_t
	{
		kMatched = 0,    // 1.69 / 3.83 / 5.98 m/s (UE 5.8 GASP mocap authored, default)
		kFastSprint = 1, // 1.69 / 3.83 / 7.75 m/s (matched walk & jog, vanilla sprint)
		kVanilla = 2,    // 1.09 / 5.00 / 7.75 m/s (vanilla Starfield travel speeds)
		kCustom = 3,
	};

	struct CustomSpeeds
	{
		float walk = Movement::kWalkSpeedMps;
		float jog = Movement::kJogSpeedMps;
		float sprint = Movement::kSprintSpeedMps;
		bool operator==(const CustomSpeeds&) const = default;
	};

	struct MovementPercentages
	{
		float acceleration = 100;
		float stopDistance = 100;
		float turnResponse = 100;
		float sprintTurn = 100;
		bool operator==(const MovementPercentages&) const = default;
	};

	// Fields shared by the saved inputs and each resolved snapshot.
	struct UserOptions
	{
		FeelPreset              preset = FeelPreset::kResponsive;
		SpeedProfile            speedProfile = SpeedProfile::kMatched;
		bool                    enabled = true;
		bool                    enableDirectional = true; // OSF 360° directional + SmoothMover (pose remains independent)
		bool                    enableLoweredWeapon360 = true; // Free 360° exploration while carrying a relaxed/lowered weapon
		bool                    enableMotionMatching = true;
		bool                    enableCombatLocomotion = true;
		bool                    slideAnimations = true;
		bool                    jumpAnimations = true;
		bool                    wallBracing = true;
		CustomSpeeds            customSpeeds{};
		std::optional<float>    walkSpeedOverrideMps{};  // unset = auto-driven by speedProfile
		float                   armCarriageDeg = 0.0f;    // signed user arm spread (-6..+6 deg)
		static constexpr std::int32_t kDefaultLocomotionToggleVk = Build::kDevTelemetry ? 0x75 : 0; // F6 in dev, unbound in release
		static constexpr std::int32_t kDefaultRecordToggleVk     = Build::kDevTelemetry ? 0x76 : 0; // F7 in dev, disabled in release
		static constexpr std::int32_t kDefaultMarkerVk           = Build::kDevTelemetry ? 0x77 : 0; // F8 in dev, disabled in release
		static constexpr std::int32_t kDefaultPresetToggleVk     = Build::kDevTelemetry ? 0x77 : 0; // F8 in dev, unbound in release
		std::int32_t            locomotionToggleVk = kDefaultLocomotionToggleVk;
		std::int32_t            recordToggleVk = kDefaultRecordToggleVk;
		std::int32_t            markerVk = kDefaultMarkerVk;
		std::int32_t            recentVk = 0; // Only buffer when enabled by the development INI.
		std::int32_t            presetToggleVk = kDefaultPresetToggleVk;

		bool operator==(const UserOptions&) const = default;
	};

	struct FeelProfile : UserOptions
	{
		float                                           walkSpeedMps = Movement::kWalkSpeedMps;
		float                                           stopDebounceSec = 0.045f;
		Movement::SmoothMover::Config                   mover{};
		Matching::TrajectoryPredictor::Config           trajectory{};
		Animation::OffsetRootBoneController::Config     offsetRoot{};

		Animation::AdditiveLeanAndLookController::Config leanAndLook{};
		Animation::GroundedBodyDynamicsController::Config bodyDynamics{};
		float                                           pelvisDynamicsScale = 1.0f;
		float                                           suitClearanceScale = 1.0f;

		float                                           blendScale = 1.00f;
		float                                           turn180SpeedScale = 1.00f;

		[[nodiscard]] float CurveLag(bool moving, float speed) const noexcept
		{
			if (!moving) return 0.0f;
			if (mover.smoothCamera) return 0.28f * Math::Smoothstep(0.50f, 0.90f, speed);
			if (speed < 1.10f) return 0.0f;
			return preset == FeelPreset::kSnappy ? 0.10f : 0.28f;
		}

		[[nodiscard]] Matching::TurnPhaseMatcher::Config TurnTiming(
			const Matching::MotionDatabase& db, const Matching::ClipEntry& clip, bool sprintPlant = false) const noexcept
		{
			Matching::TurnPhaseMatcher::Config cfg{};
			const float scale = std::clamp(turn180SpeedScale, 0.85f, 1.50f);
			const bool jog = preset == FeelPreset::kResponsive && clip.isTurn180 &&
				clip.gait == Matching::ClipGait::kRunTurn;
			// Mover plays through the jogging plant at the authored cadence.
			// Keep a little speed correction for differences in approach speed.
			cfg.baseRate = scale;
			cfg.minRate = (jog ? 0.98f : 0.90f) * scale;
			cfg.maxRate = (jog ? 1.05f : 1.30f) * scale;
			cfg.matchPushOffYaw = jog;
			cfg.restorePushOffCadence = preset == FeelPreset::kResponsive && sprintPlant;
			if (sprintPlant && clip.turnsAfterPlant) {
				cfg.maxYawScale = 0.92f;
				cfg.minRemainingClipYawRad = 0.04f;
			}
			if (preset == FeelPreset::kResponsive && clip.isTurn && clip.isTurn180 && clip.gait == Matching::ClipGait::kCrouch)
				cfg.minRate = scale;
			// Walking reversals steer the capsule without locking yaw to the clip.
			// If the foot plants after a large authored turn, share that rotation
			// with the capsule to avoid turning twice.
			if (preset == FeelPreset::kResponsive &&
			    clip.isTurn && clip.isTurn180 && clip.gait == Matching::ClipGait::kWalk && clip.fps > 0.0f) {
				const float plant = Matching::TurnPhaseMatcher::ApexFrame(db, clip) / clip.fps;
				if (std::abs(Matching::TurnPhaseMatcher::RemainingYawCcw(db, clip, plant)) < 135.0f * Math::kDegToRad)
					cfg.maxYawScale = 0.36f;
			}
			return cfg;
		}

		[[nodiscard]] Animation::OffsetRootBoneController::Config RootRotation(
			const Matching::ClipEntry& clip, const Matching::StopFacing& brake, bool sprintPlant = false, float elapsed = 0.f) const noexcept
		{
			auto cfg = offsetRoot;
			if (preset == FeelPreset::kResponsive) {
				if (sprintPlant && clip.turnsAfterPlant) {
					cfg.accumulateHalfLifeSec = 0.85f;
					cfg.maxOffsetTurnRad = 3.0f;
				}
				if (clip.isTurn && clip.isTurn180 && clip.gait == Matching::ClipGait::kCrouch)
					cfg.accumulateHalfLifeSec = 0.20f;
				// A key gap can bring movement to rest before the opposite
				// input. Keep the turning start over its support foot.
				if (clip.isStart && clip.isTurn180 &&
				    (clip.gait == Matching::ClipGait::kCrouch || clip.gait == Matching::ClipGait::kSprint))
					cfg.accumulateHalfLifeSec = 0.55f;
				// Follow a walk reversal through the plant, then ease any
				// residual mesh rotation out during the standing step.
				if (clip.isTurn && clip.isTurn180 && clip.gait == Matching::ClipGait::kWalk)
					cfg.accumulateHalfLifeSec = 0.095f;
				if (clip.isTurn && !clip.isTurn180 && clip.gait == Matching::ClipGait::kRunTurn)
					cfg.accumulateHalfLifeSec = 0.13f;
				// On a walking cut the capsule can turn well ahead of the
				// stance foot. Keep the offset through the braking crossfade.
				if (clip.isTurn && !clip.isTurn180 && clip.gait == Matching::ClipGait::kWalk) {
					cfg.maxOffsetTurnRad = 1.75f;
					cfg.accumulateHalfLifeSec = 0.31f;
				}
				if (clip.isStop && brake.fromWalkCut && brake.style == Matching::StopStyle::kForward) {
					cfg.idleHalfLifeSec = 0.17f;
					cfg.maxOffsetNormalRad = 1.45f;
				}
				if (clip.gait == Matching::ClipGait::kWalk && (clip.stopStyle == Matching::StopStyle::kLeft90 ||
				    clip.stopStyle == Matching::StopStyle::kRight90)) {
					cfg.idleHalfLifeSec = 0.255f;
					cfg.maxOffsetNormalRad = 1.45f;
				}
				if (clip.RefacingStop() && brake.SprintPivot()) {
					cfg.maxOffsetNormalRad = 2.8f;
					// Keep the outgoing pose through weight transfer, then
					// close the remaining gap to the capsule during recovery.
					const bool walk = clip.gait == Matching::ClipGait::kWalk;
					const float hold = walk ? 0.70f - 0.14f * Math::Smoothstep(0.4f, 1.1f, -brake.approachSpeed) :
						brake.approachSpeed > 0.f ? 0.56f : 0.31f;
					cfg.idleHalfLifeSec = std::lerp(hold, 0.12f, Math::Smoothstep(0.32f, 0.94f, elapsed));
				}
				if (clip.isStandTurn) cfg.idleHalfLifeSec = brake.turnsAfterPlant ? 0.155f : 0.14f;
			}
			return cfg;
		}

		void SyncTrajectoryFromMover() noexcept
		{
			const float savedTapDebounce = trajectory.startTapDebounceSec;
			trajectory = {};
			trajectory.startTapDebounceSec = savedTapDebounce;
			trajectory.response = mover.response;
			trajectory.momentum = mover.momentum;
			trajectory.stopMinDecelMps2 = mover.stopMinDecelMps2;
			trajectory.walkSpeedMps = mover.walkSpeedMps;
			trajectory.crouchSpeedMps = mover.crouchSpeedMps;
			trajectory.crouchWalkSpeedMps = mover.crouchWalkSpeedMps;
			trajectory.jogSpeedMps = mover.jogSpeedMps;
			trajectory.sprintSpeedMps = mover.sprintSpeedMps;
			trajectory.accelRate = mover.accelRate;
			trajectory.walkAccelMps2 = mover.walkAccelMps2;
			trajectory.maxStartAccelMps2 = mover.maxStartAccelMps2;
			trajectory.sprintAccelMps2 = mover.sprintAccelMps2;
			trajectory.maxExitAccelMps2 = mover.maxExitAccelMps2;
			trajectory.gaitChangeDecelMps2 = mover.gaitChangeDecelMps2;
			trajectory.lateralFrictionRate = mover.lateralFrictionRate;
			trajectory.maxLateralDecelMps2 = mover.maxLateralDecelMps2;
			trajectory.sprintLateralFrictionRate = mover.sprintLateralFrictionRate;
			trajectory.sprintMaxLateralDecelMps2 = mover.sprintMaxLateralDecelMps2;
			trajectory.reversalBrakeDecelMps2 = mover.reversalBrakeDecelMps2;
			trajectory.stopDragRate = mover.stopDragRate;
			trajectory.brakeSmoothingSec = mover.brakeSmoothingSec;
			trajectory.stopLinearDecelMps2 = mover.stopLinearDecelMps2;
			trajectory.stopSnapSpeedMps = mover.stopSnapSpeedMps;
			trajectory.crispStops = (mover.stopMinDecelMps2 > 2.5f);
			trajectory.brakeTurnRateRadS = mover.brakeTurnRateRadS;
			trajectory.exitTurnRateRadS = mover.exitTurnRateRadS;
			trajectory.startTurnRateRadS = mover.startTurnRateRadS;
			trajectory.jogTurnRateRadS = mover.jogTurnRateRadS;
			trajectory.sprintTurnRateRadS = mover.sprintTurnRateRadS;
			trajectory.yawGain = mover.yawGain;
			trajectory.aimDesiredBias = mover.aimDesiredBias;
			trajectory.yawSmoothHalfLifeSec = mover.yawSmoothHalfLifeSec;
			trajectory.jogCurve = mover.jogCurve;
			trajectory.straightLaunch = mover.straightLaunch;
			trajectory.accelSmoothHalfLifeSec = mover.accelSmoothHalfLifeSec;
			trajectory.inputDirHalfLifeSec = mover.inputDirHalfLifeSec;
			trajectory.smoothCamera = mover.smoothCamera;
			trajectory.resolveReversalSide = mover.resolveReversalSide;
			trajectory.matchPivotTiming = mover.matchPivotTiming;
		}

		[[nodiscard]] static const char* SpeedProfileName(SpeedProfile speed) noexcept
		{
			switch (speed) {
			case SpeedProfile::kCustom:
				return "Custom";
			case SpeedProfile::kFastSprint:
				return "Fast Sprint";
			case SpeedProfile::kVanilla:
				return "Vanilla";
			case SpeedProfile::kMatched:
			default:
				return "Matched";
			}
		}

		[[nodiscard]] static constexpr float SpeedProfileWalkMps(SpeedProfile speed) noexcept
		{
			return (speed == SpeedProfile::kVanilla) ? Movement::kVanillaWalkSpeedMps : Movement::kWalkSpeedMps;
		}

		[[nodiscard]] static constexpr float SpeedProfileJogMps(SpeedProfile speed) noexcept
		{
			return (speed == SpeedProfile::kVanilla) ? Movement::kVanillaJogSpeedMps : Movement::kJogSpeedMps;
		}

		[[nodiscard]] static constexpr float SpeedProfileSprintMps(SpeedProfile speed) noexcept
		{
			return (speed == SpeedProfile::kVanilla || speed == SpeedProfile::kFastSprint) ? Movement::kVanillaSprintSpeedMps : Movement::kSprintSpeedMps;
		}

		[[nodiscard]] static const char* PresetName(FeelPreset preset) noexcept
		{
			switch (preset) {
			case FeelPreset::kSmooth:
				return "Weighted";
			case FeelPreset::kSnappy:
				return "Snappy";
			case FeelPreset::kResponsive:
			default:
				return "Responsive";
			}
		}

		[[nodiscard]] static FeelProfile MakePreset(
			FeelPreset preset,
			SpeedProfile speed = SpeedProfile::kMatched) noexcept;

	private:
		friend struct Preferences;

		void ApplySpeedProfile() noexcept
		{
			const bool custom = speedProfile == SpeedProfile::kCustom;
			walkSpeedMps = custom ? customSpeeds.walk : walkSpeedOverrideMps.value_or(SpeedProfileWalkMps(speedProfile));
			mover.walkSpeedMps = walkSpeedMps;
			mover.jogSpeedMps = custom ? customSpeeds.jog : SpeedProfileJogMps(speedProfile);
			mover.sprintSpeedMps = custom ? customSpeeds.sprint : SpeedProfileSprintMps(speedProfile);
			const float jog = Movement::JogSpeedFraction(mover.jogSpeedMps);
			if (preset == FeelPreset::kSnappy) {
				// Keep the short planting step at the same duration on slower jogs.
				const float scale = std::min(1.0f, mover.jogSpeedMps / Movement::kJogSpeedMps);
				mover.stopLinearDecelMps2 = mover.stopMinDecelMps2 = std::lerp(10.4f, 14.5f, jog) * scale;
			} else if (preset == FeelPreset::kResponsive && mover.straightLaunch) {
				// An INI walk override retains the named profile's original launch.
				// Outside the measured range use the nearest launch tuning.
				const float walk = custom ? std::clamp((Movement::kWalkSpeedMps - customSpeeds.walk) /
					(Movement::kWalkSpeedMps - Movement::kVanillaWalkSpeedMps), 0.0f, 1.0f) : jog;
				mover.straightLaunch->walkAccel = std::lerp(5.6f, 4.5f, walk);
				mover.straightLaunch->jogAccel = std::lerp(8.6f, 11.6f, jog);
			}
		}

		[[nodiscard]] static FeelProfile BasePreset(const UserOptions& options) noexcept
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
				return p;
			}
			if (preset == FeelPreset::kResponsive) {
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
				p.leanAndLook = {};
				p.blendScale = 1.00f;
				p.turn180SpeedScale = 1.00f;
				p.trajectory.startTapDebounceSec = 0.010f;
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
			return p;
		}
	};

	// Only explicitly supplied INI values override a fresh preset.
	struct TuningOverrides
	{
		std::optional<float> yawSmoothHalfLifeSec;
		std::optional<float> jogTurnRateRadS;
		std::optional<float> sprintTurnRateRadS;
		std::optional<float> lateralFrictionRate;
		std::optional<float> accelRate;
		std::optional<float> blendScale;
		std::optional<float> armCarriageDeg;
		std::optional<float> leanHalfLifeSec;
		std::optional<float> slopePostureScale;
		std::optional<float> pelvisDynamicsScale;

		bool operator==(const TuningOverrides&) const = default;

		void ApplyTo(FeelProfile& prof) const noexcept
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
	};

	struct BodyPercentages
	{
		static constexpr int kMaxWeightTransfer = 105;

		float weightTransfer = 100.0f;
		float slopePosture = 100.0f;
		float suitClearance = 100.0f;
		float turnLean = 100.0f;
		float accelLean = 100.0f;
		float cameraLook = 100.0f;

		bool operator==(const BodyPercentages&) const = default;
	};

	template <class Group>
	struct NumericSetting
	{
		const char* key;
		std::string_view ini;
		float Group::* field;
		double min;
		double max;

		[[nodiscard]] bool Accepts(double value) const noexcept { return value >= min && value <= max; }
	};

	inline constexpr NumericSetting<CustomSpeeds> kSpeedSettings[]{
		{ "locomotion.customWalkMps", "customwalkmps", &CustomSpeeds::walk, 0.70, 1.90 },
		{ "locomotion.customJogMps", "customjogmps", &CustomSpeeds::jog, 3.50, 5.40 },
		{ "locomotion.customSprintMps", "customsprintmps", &CustomSpeeds::sprint, 5.75, 10.00 },
	};
	static_assert(kSpeedSettings[0].max < kSpeedSettings[1].min && kSpeedSettings[1].max < kSpeedSettings[2].min);

	inline constexpr NumericSetting<MovementPercentages> kMovementSettings[]{
		{ "locomotion.accelerationPct", "accelerationpct", &MovementPercentages::acceleration, 85, 115 },
		{ "locomotion.stopDistancePct", "stopdistancepct", &MovementPercentages::stopDistance, 95, 120 },
		{ "locomotion.turnResponsePct", "turnresponsepct", &MovementPercentages::turnResponse, 85, 115 },
		{ "locomotion.sprintTurnPct", "sprintturnpct", &MovementPercentages::sprintTurn, 90, 110 },
	};

	inline constexpr NumericSetting<BodyPercentages> kBodySettings[]{
		{ "locomotion.suitClearancePct", "suitclearancepct", &BodyPercentages::suitClearance, 75, 125 },
		{ "locomotion.turnLeanPct", "turnleanpct", &BodyPercentages::turnLean, 0, 125 },
		{ "locomotion.accelLeanPct", "accelleanpct", &BodyPercentages::accelLean, 0, 125 },
		{ "locomotion.weightTransferPct", "weighttransferpct", &BodyPercentages::weightTransfer, 0, BodyPercentages::kMaxWeightTransfer },
		{ "locomotion.slopePosturePct", "slopeposturepct", &BodyPercentages::slopePosture, 0, 125 },
		{ "locomotion.cameraLookPct", "cameralookpct", &BodyPercentages::cameraLook, 0, 100 },
	};

	struct Preferences
	{
		UserOptions          options;
		TuningOverrides      tuning;
		std::optional<float> liveArm;
		BodyPercentages      body;
		MovementPercentages  movement;

		bool operator==(const Preferences&) const = default;

		[[nodiscard]] FeelProfile Resolve() const noexcept
		{
			auto profile = FeelProfile::BasePreset(options);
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
			const auto scale = [](float base, float percent) {
				return std::clamp(base * (percent / 100.0f), 0.0f, 2.0f);
			};
			profile.pelvisDynamicsScale = scale(profile.pelvisDynamicsScale, body.weightTransfer);
			auto& slope = profile.bodyDynamics.slopePostureScale;
			slope = scale(slope, body.slopePosture);
			profile.SyncTrajectoryFromMover();
			return profile;
		}
	};

	inline FeelProfile FeelProfile::MakePreset(FeelPreset preset, SpeedProfile speed) noexcept
	{
		Preferences prefs{};
		prefs.options.preset = preset;
		prefs.options.speedProfile = speed;
		return prefs.Resolve();
	}

	namespace detail
	{
		inline std::string_view Trim(std::string_view text) noexcept
		{
			while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front()))) text.remove_prefix(1);
			while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.remove_suffix(1);
			return text;
		}

		// Keep the INI's numeric prefix and auto-base key syntax. Invalid entries
		// leave an earlier value in effect, including duplicate keys.
		inline bool ParseFloat(const std::string& text, float& out) noexcept
		{
			char* end = nullptr;
			errno = 0;
			const float value = std::strtof(text.c_str(), &end);
			if (end == text.c_str() || errno == ERANGE || !std::isfinite(value)) return false;
			out = value;
			return true;
		}

		inline bool ReadKey(const std::string& text, std::int32_t& out) noexcept
		{
			char* end = nullptr;
			const long value = std::strtol(text.c_str(), &end, 0);
			if (end == text.c_str() || value < 0 || value > 0xFF) return false;
			out = static_cast<std::int32_t>(value);
			return true;
		}

		inline bool ReadBool(std::string_view value, bool& out) noexcept
		{
			if (value == "true" || value == "1" || value == "on" || value == "yes") out = true;
			else if (value == "false" || value == "0" || value == "off" || value == "no") out = false;
			else return false;
			return true;
		}

		inline bool ReadWalkSpeed(const std::string& value, std::optional<float>& out) noexcept
		{
			// An explicit zero selects automatic speed even if [General] sets a speed.
			float speed{};
			if (value == "auto" || value == "default") out = 0.0f;
			else if (ParseFloat(value, speed)) out = speed <= 0.0f ? 0.0f : std::clamp(speed, 1.00f, 2.60f);
			else return false;
			return true;
		}
	}

	struct IniIssues
	{
		bool general = false;
		bool tuning = false;
	};

	inline Preferences ParsePreferences(const std::string& text, IniIssues& issues)
	{
		Preferences prefs{};
		auto& options = prefs.options;
		auto& tuning = prefs.tuning;
		std::optional<float> tuningWalkSpeed;
		std::istringstream input(text);
		std::string section;
		std::string line;
		while (std::getline(input, line)) {
			const auto row = detail::Trim(std::string_view{ line }.substr(0, line.find_first_of(";#")));
			if (row.empty()) continue;
			if (row.front() == '[' && row.back() == ']') {
				section = Math::ToLower(detail::Trim(row.substr(1, row.size() - 2)));
				continue;
			}
			const auto eq = row.find('=');
			if (eq == std::string_view::npos) continue;
			const auto key = Math::ToLower(detail::Trim(row.substr(0, eq)));
			const auto value = Math::ToLower(detail::Trim(row.substr(eq + 1)));
			if (key.empty() || value.empty()) continue;

			if (section.empty() || section == "general") {
				if (key == "enabled") {
					if (!detail::ReadBool(value, options.enabled)) issues.general = true;
				} else if (key == "preset") {
					if (value == "snappy" || value == "crisp" || value == "arcade" || value == "2") {
						options.preset = FeelPreset::kSnappy;
					} else if (value == "responsive" || value == "balanced" || value == "1") {
						options.preset = FeelPreset::kResponsive;
					} else if (value == "weighted" || value == "smooth" || value == "ue5" || value == "0") {
						options.preset = FeelPreset::kSmooth;
					} else {
						issues.general = true;
					}
				} else if (key == "speedprofile" || key == "movementspeed") {
					if (value == "custom") {
						options.speedProfile = SpeedProfile::kCustom;
					} else if (value == "vanilla" || value == "2") {
						options.speedProfile = SpeedProfile::kVanilla;
					} else if (value == "fastsprint" || value == "fast sprint" || value == "fast_sprint" || value == "1") {
						options.speedProfile = SpeedProfile::kFastSprint;
					} else if (value == "matched" || value == "mocap" || value == "gasp" || value == "0") {
						options.speedProfile = SpeedProfile::kMatched;
					} else {
						issues.general = true;
					}
				} else if (key == "motionmatching") {
					if (!detail::ReadBool(value, options.enableMotionMatching)) issues.general = true;
				} else if (key == "directionalmovement") {
					if (!detail::ReadBool(value, options.enableDirectional)) issues.general = true;
				} else if (key == "loweredweapon360") {
					if (!detail::ReadBool(value, options.enableLoweredWeapon360)) issues.general = true;
				} else if (key == "combatlocomotion") {
					if (!detail::ReadBool(value, options.enableCombatLocomotion)) issues.general = true;
				} else if (key == "walkspeedmps") {
					if (!detail::ReadWalkSpeed(value, options.walkSpeedOverrideMps)) issues.general = true;
				} else if (key == "armcarriagedeg") {
					float degrees{};
					if (detail::ParseFloat(value, degrees)) options.armCarriageDeg = std::clamp(degrees, -6.0f, 6.0f);
					else issues.general = true;
				} else if (key == "locomotiontogglekey") {
					if (!detail::ReadKey(value, options.locomotionToggleVk)) issues.general = true;
				} else if (key == "telemetryrecordkey") {
					if (!detail::ReadKey(value, options.recordToggleVk)) issues.general = true;
				} else if (key == "telemetrymarkerkey") {
					if (!detail::ReadKey(value, options.markerVk)) issues.general = true;
				} else if (key == "telemetryrecentkey") {
					if (!detail::ReadKey(value, options.recentVk)) issues.general = true;
				} else if (key == "presettogglekey") {
					if (!detail::ReadKey(value, options.presetToggleVk)) issues.general = true;
				} else if (key == "slideanimations") {
					if (!detail::ReadBool(value, options.slideAnimations)) issues.general = true;
				} else if (key == "jumpanimations") {
					if (!detail::ReadBool(value, options.jumpAnimations)) issues.general = true;
				} else if (key == "wallbracing") {
					if (!detail::ReadBool(value, options.wallBracing)) issues.general = true;
				} else {
					const auto readGroup = [&](const auto& settings, auto& group) {
						for (const auto& setting : settings) {
							if (setting.ini != key) continue;
							char* end = nullptr;
							errno = 0;
							const double number = std::strtod(value.c_str(), &end);
							if (end == value.c_str() + value.size() && errno != ERANGE && setting.Accepts(number))
								group.*setting.field = static_cast<float>(number);
							else issues.general = true;
							return true;
						}
						return false;
					};
					if (!readGroup(kBodySettings, prefs.body) && !readGroup(kMovementSettings, prefs.movement))
						readGroup(kSpeedSettings, options.customSpeeds);
				}
				continue;
			}

			if (section != "tuning") continue;
			if (key == "walkspeedmps") {
				if (!detail::ReadWalkSpeed(value, tuningWalkSpeed)) issues.tuning = true;
				continue;
			}
			auto read = [&](std::optional<float>& target, float low, float high, float factor = 1.0f) {
				float f{};
				if (detail::ParseFloat(value, f)) target = std::clamp(f * factor, low, high);
				else issues.tuning = true;
			};
			if (key == "turnsmoothhalflifesec") {
				read(tuning.yawSmoothHalfLifeSec, 0.0f, 0.15f);
			} else if (key == "jogturnratedegs") {
				read(tuning.jogTurnRateRadS, 2.0f, 12.0f, Math::kDegToRad);
			} else if (key == "sprintturnratedegs") {
				read(tuning.sprintTurnRateRadS, 2.0f, 12.0f, Math::kDegToRad);
			} else if (key == "lateralfriction") {
				read(tuning.lateralFrictionRate, 3.0f, 18.0f);
			} else if (key == "accelrate") {
				read(tuning.accelRate, 2.0f, 14.0f);
			} else if (key == "blenddurationscale") {
				read(tuning.blendScale, 0.60f, 1.80f);
			} else if (key == "armcarriagedeg") {
				read(tuning.armCarriageDeg, -6.0f, 6.0f);
			} else if (key == "leanhalflifesec") {
				read(tuning.leanHalfLifeSec, 0.03f, 0.25f);
			} else if (key == "slopeposturescale") {
				read(tuning.slopePostureScale, 0.0f, 2.0f);
			} else if (key == "pelvisdynamicsscale") {
				read(tuning.pelvisDynamicsScale, 0.0f, 2.0f);
			}
		}

		// [Tuning] wins in either section order. Zero selects the named profile.
		if (tuningWalkSpeed) options.walkSpeedOverrideMps = tuningWalkSpeed;
		if (options.walkSpeedOverrideMps == 0.0f) options.walkSpeedOverrideMps.reset();
		return prefs;
	}

	inline bool ParseIniText(const std::string& text, FeelProfile& outProfile)
	{
		IniIssues issues{};
		outProfile = ParsePreferences(text, issues).Resolve();
		return true;
	}

	inline bool ReadIni(const std::filesystem::path& path, Preferences& prefs, IniIssues& issues)
	{
		std::ifstream in(path);
		if (!in) return false;
		std::ostringstream contents;
		contents << in.rdbuf();
		prefs = ParsePreferences(contents.str(), issues);
		return true;
	}

	inline bool LoadFromFile(const std::filesystem::path& path, FeelProfile& outProfile)
	{
		Preferences prefs{};
		IniIssues issues{};
		const bool found = ReadIni(path, prefs, issues);
		outProfile = prefs.Resolve();
		return found;
	}

	// A callback supplies only the fields read successfully. Missing keys keep
	// their previous values, including a session-only shortcut selection.
	struct SettingsUpdate
	{
		std::optional<FeelPreset>      preset;
		std::optional<SpeedProfile>    speedProfile;
		std::optional<bool>            enabled;
		std::optional<bool>            directional;
		std::optional<bool>            loweredWeapon360;
		std::optional<bool>            motionMatching;
		std::optional<bool>            combatLocomotion;
		std::optional<double>          armCarriageDeg;
		std::optional<BodyPercentages> body;
		std::optional<bool> slideAnimations;
		std::optional<bool> jumpAnimations;
		std::optional<bool> wallBracing;
		std::optional<CustomSpeeds> customSpeeds;
		std::optional<MovementPercentages> movement;

		[[nodiscard]] static bool ValidArm(double degrees) noexcept
		{
			return degrees >= -6.0 && degrees <= 6.0;
		}

		[[nodiscard]] bool Valid() const noexcept
		{
			const auto valid = [](const auto& settings, const auto& group) {
				return !group || std::ranges::all_of(settings, [&](const auto& setting) {
					const float v = (*group).*setting.field;
					return v >= static_cast<float>(setting.min) && v <= static_cast<float>(setting.max);
				});
			};
			return (!preset || *preset <= FeelPreset::kSnappy) &&
				(!speedProfile || *speedProfile <= SpeedProfile::kCustom) &&
				(!armCarriageDeg || ValidArm(*armCarriageDeg)) &&
				valid(kBodySettings, body) && valid(kMovementSettings, movement) && valid(kSpeedSettings, customSpeeds);
		}
	};

	[[nodiscard]] constexpr FeelPreset NextPreset(FeelPreset preset) noexcept
	{
		switch (preset) {
		case FeelPreset::kSmooth: return FeelPreset::kResponsive;
		case FeelPreset::kResponsive: return FeelPreset::kSnappy;
		default: return FeelPreset::kSmooth;
		}
	}

	struct SettingsRevision
	{
		std::uint32_t version;
		FeelProfile profile;
	};
	using SettingsSnapshot = std::shared_ptr<const SettingsRevision>;

	// The camera selects a revision before movement. A sample retains that
	// immutable revision even when another edit arrives before compose.
	class MovementSettings
	{
	public:
		[[nodiscard]] const SettingsSnapshot& Active() const noexcept { return m_active; }

		[[nodiscard]] bool CanDrive(bool gameplayReady, bool rigCompatible) const noexcept
		{
			return gameplayReady && rigCompatible && m_active && m_active->profile.enabled;
		}

		bool Select(SettingsSnapshot latest, bool paused, bool brakingOrPivoting) noexcept
		{
			if (m_active == latest || paused) return false;
			// A master handoff must also work if a clip can no longer advance.
			if (m_active && latest->profile.enabled == m_active->profile.enabled &&
				(m_poseBusy || brakingOrPivoting)) return false;
			m_poseBusy = false;
			m_active = std::move(latest);
			return true;
		}

		void EndCompose(const SettingsSnapshot& sample, bool busy) noexcept
		{
			if (sample == m_active) m_poseBusy = busy;
		}

		void Reset() noexcept { m_poseBusy = false; }

	private:
		SettingsSnapshot m_active;
		bool m_poseBusy = false;
	};

	class RuntimeConfig
	{
	public:
		static RuntimeConfig& GetSingleton()
		{
			static RuntimeConfig instance;
			return instance;
		}

		bool LoadIni(const std::filesystem::path& path, IniIssues& issues)
		{
			Preferences prefs{};
			const bool found = ReadIni(path, prefs, issues);
			std::scoped_lock lock{ m_lock };
			PublishLocked(prefs);
			return found;
		}

		bool LoadIniText(const std::string& text)
		{
			IniIssues issues{};
			const auto prefs = ParsePreferences(text, issues);
			std::scoped_lock lock{ m_lock };
			return PublishLocked(prefs);
		}

		void ClearIniTuningOverrides()
		{
			std::scoped_lock lock{ m_lock };
			auto prefs = m_preferences;
			prefs.tuning = {};
			PublishLocked(prefs);
		}

		[[nodiscard]] FeelProfile Snapshot() const
		{
			std::scoped_lock l{ m_lock };
			return m_snapshot->profile;
		}

		[[nodiscard]] SettingsSnapshot Latest() const
		{
			std::scoped_lock lock{ m_lock };
			return m_snapshot;
		}

		[[nodiscard]] bool Current(const SettingsSnapshot& snapshot) const noexcept
		{
			return snapshot && snapshot->version == m_version.load(std::memory_order_acquire);
		}

		// Steady frames need only the atomic version check.
		bool SnapshotIfChanged(std::uint32_t& ioCachedVersion, FeelProfile& ioProfile) const
		{
			const std::uint32_t v = m_version.load(std::memory_order_acquire);
			if (v == ioCachedVersion) {
				return false;
			}
			std::scoped_lock l{ m_lock };
			ioProfile = m_snapshot->profile;
			ioCachedVersion = m_version.load(std::memory_order_relaxed);
			return true;
		}

		[[nodiscard]] FeelPreset TogglePreset()
		{
			std::scoped_lock l{ m_lock };
			const auto next = NextPreset(m_preferences.options.preset);
			auto prefs = m_preferences;
			prefs.options.preset = next;
			PublishLocked(prefs);
			return next;
		}

		bool Apply(const SettingsUpdate& update)
		{
			if (!update.Valid()) return false;
			std::scoped_lock lock{ m_lock };
			auto prefs = m_preferences;
			auto& options = prefs.options;
			if (update.preset) options.preset = *update.preset;
			if (update.speedProfile) options.speedProfile = *update.speedProfile;
			if (update.enabled) options.enabled = *update.enabled;
			if (update.directional) options.enableDirectional = *update.directional;
			if (update.loweredWeapon360) options.enableLoweredWeapon360 = *update.loweredWeapon360;
			if (update.motionMatching) options.enableMotionMatching = *update.motionMatching;
			if (update.combatLocomotion) options.enableCombatLocomotion = *update.combatLocomotion;
			if (update.armCarriageDeg) prefs.liveArm = static_cast<float>(*update.armCarriageDeg);
			if (update.body) prefs.body = *update.body;
			if (update.slideAnimations) options.slideAnimations = *update.slideAnimations;
			if (update.jumpAnimations) options.jumpAnimations = *update.jumpAnimations;
			if (update.wallBracing) options.wallBracing = *update.wallBracing;
			if (update.customSpeeds) options.customSpeeds = *update.customSpeeds;
			if (update.movement) prefs.movement = *update.movement;
			return PublishLocked(prefs);
		}

	private:
		bool PublishLocked(const Preferences& prefs)
		{
			if (prefs == m_preferences) return true;
			const auto profile = prefs.Resolve();
			const auto& m = profile.mover;
			// Custom and the legacy walk override have separate bounds at input.
			if (!(m.walkSpeedMps > 0.0f &&
				m.walkSpeedMps < m.jogSpeedMps && m.jogSpeedMps < m.sprintSpeedMps &&
				std::isfinite(m.sprintSpeedMps))) return false;
			const auto next = m_version.load(std::memory_order_relaxed) + 1u;
			m_snapshot = std::make_shared<const SettingsRevision>(next, profile);
			m_preferences = prefs;
			m_version.store(next, std::memory_order_release);
			return true;
		}

		RuntimeConfig() = default;
		mutable std::mutex         m_lock;
		std::atomic<std::uint32_t> m_version{ 1u };
		Preferences                m_preferences{};
		SettingsSnapshot           m_snapshot = std::make_shared<const SettingsRevision>(1u, m_preferences.Resolve());
	};
}
