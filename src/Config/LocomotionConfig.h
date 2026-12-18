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
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>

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
	};

	struct FeelProfile
	{
		FeelPreset                                      preset = FeelPreset::kResponsive;
		SpeedProfile                                    speedProfile = SpeedProfile::kMatched;
		bool                                            enableDirectional = true; // OSF 360° directional + SmoothMover (pose remains independent)
		bool                                            enableLoweredWeapon360 = true; // Free 360° exploration while carrying a relaxed/lowered weapon
		bool                                            enableMotionMatching = true;
		bool                                            enableCombatLocomotion = true;
		float                                           walkSpeedMps = Movement::kWalkSpeedMps;
		std::optional<float>                            walkSpeedOverrideMps{};  // unset = auto-driven by speedProfile
		float                                           armCarriageDeg = 0.0f;    // signed user arm spread (-6..+6 deg)
		float                                           stopDebounceSec = 0.045f;
		Movement::SmoothMover::Config                   mover{};
		Matching::TrajectoryPredictor::Config           trajectory{};
		Animation::OffsetRootBoneController::Config     offsetRoot{};

		Animation::AdditiveLeanAndLookController::Config leanAndLook{};
		Animation::GroundedBodyDynamicsController::Config bodyDynamics{};
		float                                           pelvisDynamicsScale = 1.0f;
		static constexpr std::int32_t kDefaultLocomotionToggleVk = Build::kDevTelemetry ? 0x75 : 0; // F6 in dev, unbound in release
		static constexpr std::int32_t kDefaultRecordToggleVk     = Build::kDevTelemetry ? 0x76 : 0; // F7 in dev, disabled in release
		static constexpr std::int32_t kDefaultMarkerVk           = Build::kDevTelemetry ? 0x77 : 0; // F8 in dev, disabled in release
		static constexpr std::int32_t kDefaultPresetToggleVk     = Build::kDevTelemetry ? 0x77 : 0; // F8 in dev, unbound in release

		float                                           blendScale = 1.00f;
		float                                           turn180SpeedScale = 1.00f;
		std::int32_t                                    locomotionToggleVk = kDefaultLocomotionToggleVk;
		std::int32_t                                    recordToggleVk = kDefaultRecordToggleVk;
		std::int32_t                                    markerVk = kDefaultMarkerVk;
		std::int32_t                                    presetToggleVk = kDefaultPresetToggleVk;

		[[nodiscard]] float CurveLag(bool moving, float speed) const noexcept
		{
			if (!moving) return 0.0f;
			if (mover.smoothCamera) return 0.28f * Math::Smoothstep(0.50f, 0.90f, speed);
			if (speed < 1.10f) return 0.0f;
			return preset == FeelPreset::kSnappy ? 0.10f : 0.28f;
		}

		[[nodiscard]] Matching::TurnPhaseMatcher::Config TurnTiming(
			const Matching::MotionDatabase& db, const Matching::ClipEntry& clip) const noexcept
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
			const Matching::ClipEntry& clip, const Matching::StopFacing& brake) const noexcept
		{
			auto cfg = offsetRoot;
			if (preset == FeelPreset::kResponsive) {
				// Follow a walk reversal through the plant, then ease any
				// residual mesh rotation out during the standing step.
				if (clip.isTurn && clip.isTurn180 && clip.gait == Matching::ClipGait::kWalk)
					cfg.accumulateHalfLifeSec = 0.14f;
				// On a walking cut the capsule can turn well ahead of the
				// stance foot. Keep the offset through the braking crossfade.
				if (clip.isTurn && !clip.isTurn180 && clip.gait == Matching::ClipGait::kWalk) {
					cfg.maxOffsetTurnRad = 1.75f;
					cfg.accumulateHalfLifeSec = 0.42f;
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
				if (clip.isStandTurn) cfg.idleHalfLifeSec = 0.14f;
			}
			return cfg;
		}

		void SyncTrajectoryFromMover() noexcept
		{
			const float savedTapDebounce = trajectory.startTapDebounceSec;
			trajectory = {};
			trajectory.startTapDebounceSec = savedTapDebounce;
			mover.walkSpeedMps = std::clamp(walkSpeedMps, 1.00f, 2.60f);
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
		}

		[[nodiscard]] static const char* SpeedProfileName(SpeedProfile speed) noexcept
		{
			switch (speed) {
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
			return (speed == SpeedProfile::kMatched) ? Movement::kSprintSpeedMps : Movement::kVanillaSprintSpeedMps;
		}

		void ApplySpeedProfile() noexcept
		{
			walkSpeedMps = walkSpeedOverrideMps
				? std::clamp(*walkSpeedOverrideMps, 1.00f, 2.60f)
				: SpeedProfileWalkMps(speedProfile);
			mover.walkSpeedMps = walkSpeedMps;
			mover.jogSpeedMps = SpeedProfileJogMps(speedProfile);
			mover.sprintSpeedMps = SpeedProfileSprintMps(speedProfile);
			if (preset == FeelPreset::kSnappy) {
				// Scale Snappy's linear stop decel with the active jog endpoint so both
				// Matched (3.83 m/s) and Vanilla (5.00 m/s) finish their ~0.21 s blend cleanly.
				const float decel = (speedProfile == SpeedProfile::kVanilla) ? 14.5f : 10.4f;
				mover.stopLinearDecelMps2 = decel;
				mover.stopMinDecelMps2 = decel;
			} else if (preset == FeelPreset::kResponsive && mover.straightLaunch) {
				// Match UE 5.8.4 GASP start-from-rest acceleration curves (walk t50/t90 ~267/408 ms,
				// jog t50/t90 ~336/523 ms) at Matched/FastSprint speeds while preserving Vanilla timing.
				if (speedProfile == SpeedProfile::kVanilla) {
					mover.straightLaunch->walkAccel = 4.5f;
					mover.straightLaunch->jogAccel = 11.6f;
				} else {
					mover.straightLaunch->walkAccel = 5.6f;
					mover.straightLaunch->jogAccel = 8.6f;
				}
			}
			SyncTrajectoryFromMover();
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
			FeelPreset   preset,
			SpeedProfile speed = SpeedProfile::kMatched) noexcept
		{
			FeelProfile p{};
			p.preset = preset;
			p.speedProfile = speed;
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
				p.mover.sprintAccelMps2 = 9.0f;
				p.mover.maxExitAccelMps2 = 18.5f;
				p.mover.gaitChangeDecelMps2 = 8.0f;
				p.mover.lateralFrictionRate = 14.5f;
				p.mover.maxLateralDecelMps2 = 26.0f;
				p.mover.sprintLateralFrictionRate = 10.5f;
				p.mover.sprintMaxLateralDecelMps2 = 21.0f;
				p.mover.reversalBrakeDecelMps2 = 26.0f;
				p.mover.stopDragRate = 4.6f;
				p.mover.stopLinearDecelMps2 = 10.4f;
				p.mover.stopMinDecelMps2 = 10.4f;
				p.mover.brakeTurnRateRadS = 5.0f;
				p.mover.exitTurnRateRadS = 10.5f;
				p.mover.startTurnRateRadS = 10.5f;
				p.mover.jogTurnRateRadS = 9.5f;
				p.mover.sprintTurnRateRadS = 8.0f;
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

				p.blendScale = 0.72f;
				p.turn180SpeedScale = 1.25f;
				p.trajectory.startTapDebounceSec = 0.0f;
				p.ApplySpeedProfile();
				return p;
			}
			if (preset == FeelPreset::kResponsive) {
				// Keep deliberate cuts and reversals responsive and smooth ordinary releases.
				p.mover = {};
				p.mover.jogCurve = weightedSteering;
				p.mover.smoothCamera = true;
				p.mover.resolveReversalSide = true;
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
				p.ApplySpeedProfile();
				return p;
			}

			// Weighted follows BP_MovementMode_Walking.
			p.mover = {};
			p.mover.accelRate = 4.3f;
			p.mover.walkAccelMps2 = 5.0f;              // UE 5.8 WalkAcceleration = 500 cm/s^2
			p.mover.maxStartAccelMps2 = 7.8f;          // UE 5.8 RunAcceleration = 800 cm/s^2
			p.mover.sprintAccelMps2 = 3.6f;            // UE 5.8 SprintAcceleration top-end ramp (Run -> Sprint)
			p.mover.maxExitAccelMps2 = 9.0f;
			p.mover.gaitChangeDecelMps2 = 3.2f;        // UE 5.8 GaitChangeDeceleration = 300 cm/s^2
			p.mover.lateralFrictionRate = weightedSteering.lateralFrictionRate;
			p.mover.maxLateralDecelMps2 = weightedSteering.maxLateralDecelMps2;
			p.mover.sprintLateralFrictionRate = 4.0f;  // UE 5.8 SprintTurnStrength = 4.0 (wider athletic sprint arcs)
			p.mover.sprintMaxLateralDecelMps2 = 9.5f;
			p.mover.stopDragRate = 1.9f;               // Full UE 5.8 M_Relaxed_Run_Stop_F (~0.49 s / ~0.92 m)
			p.mover.stopLinearDecelMps2 = 5.0f;
			p.mover.stopMinDecelMps2 = 1.8f;
			p.stopDebounceSec = 0.055f;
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

			p.blendScale = 1.30f;
			p.turn180SpeedScale = 1.00f;
			p.trajectory.startTapDebounceSec = 0.040f;    // 40 ms accidental micro-tap filter from standstill Idle
			p.ApplySpeedProfile();
			return p;
		}
	};

	namespace detail
	{
		inline std::string Trim(std::string s)
		{
			auto isSpace = [](unsigned char c) { return std::isspace(c) != 0; };
			while (!s.empty() && isSpace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
			while (!s.empty() && isSpace(static_cast<unsigned char>(s.back()))) s.pop_back();
			return s;
		}

		inline std::string ToLower(std::string_view s)
		{
			return Math::ToLower(s);
		}

		inline bool ParseFloat(const std::string& val, float& out) noexcept
		{
			try {
				std::size_t idx = 0;
				const float v = std::stof(val, &idx);
				if (idx == 0 || !std::isfinite(v)) return false;
				out = v;
				return true;
			} catch (...) {
				return false;
			}
		}

		inline bool ParseIntAutoBase(const std::string& val, std::int32_t& out) noexcept
		{
			try {
				std::size_t idx = 0;
				const long v = std::stol(val, &idx, 0);
				if (idx == 0) return false;
				out = static_cast<std::int32_t>(v);
				return true;
			} catch (...) {
				return false;
			}
		}

		inline bool ParseBool(const std::string& val, bool& out) noexcept
		{
			const std::string lv = ToLower(val);
			if (lv == "true" || lv == "1" || lv == "on" || lv == "yes") {
				out = true;
				return true;
			}
			if (lv == "false" || lv == "0" || lv == "off" || lv == "no") {
				out = false;
				return true;
			}
			return false;
		}
	}

	// Sparse set of explicit `[Tuning]` overrides parsed from `OSF Locomotion.ini`.
	// Stored separately in RuntimeConfig so preset switches (OSF Settings boot sync or live F8/UI
	// preset changes) compose cleanly (`Preset -> INI [Tuning] overrides -> live OSF Settings`)
	// instead of silently discarding user INI tuning.
	struct TuningOverrides
	{
		std::optional<float> yawSmoothHalfLifeSec;
		std::optional<float> jogTurnRateRadS;
		std::optional<float> sprintTurnRateRadS;
		std::optional<float> lateralFrictionRate;
		std::optional<float> accelRate;
		std::optional<float> blendScale;
		float                generalArmCarriageDeg = 0.0f;
		std::optional<float> armCarriageDeg;
		std::optional<float> leanHalfLifeSec;
		std::optional<float> slopePostureScale;
		std::optional<float> pelvisDynamicsScale;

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

	// Parses an INI string or file into a FeelProfile. Starts from `Responsive` (or `Preset = ...`)
	// and applies any explicit `[Tuning]` overrides on top (optionally outputting the parsed overrides).
	inline bool ParseIniText(
		const std::string& text,
		FeelProfile&       outProfile,
		TuningOverrides*   outTuningOverrides = nullptr)
	{
		// Two-pass parse so `Preset = ...` always applies before `[Tuning]` overrides regardless of line order.
		FeelPreset preset = FeelPreset::kResponsive;
		SpeedProfile speedProfile = SpeedProfile::kMatched;
		bool enableDirectional = true;
		bool enableLoweredWeapon360 = true;
		bool enableMotionMatching = true;
		bool enableCombatLocomotion = true;
		std::optional<float> walkSpeedOverrideMps{};
		float armCarriageDeg = 0.0f;
		std::int32_t locoToggleVk = FeelProfile::kDefaultLocomotionToggleVk;
		std::int32_t recordVk = FeelProfile::kDefaultRecordToggleVk;
		std::int32_t markerVk = FeelProfile::kDefaultMarkerVk;
		std::int32_t toggleVk = FeelProfile::kDefaultPresetToggleVk;

		auto forEachKV = [&](auto&& fn) {
			std::istringstream iss(text);
			std::string line;
			std::string section;
			while (std::getline(iss, line)) {
				const auto semi = line.find(';');
				if (semi != std::string::npos) line.erase(semi);
				const auto hash = line.find('#');
				if (hash != std::string::npos) line.erase(hash);
				line = detail::Trim(line);
				if (line.empty()) continue;
				if (line.front() == '[' && line.back() == ']') {
					section = detail::ToLower(detail::Trim(line.substr(1, line.size() - 2)));
					continue;
				}
				const auto eq = line.find('=');
				if (eq == std::string::npos) continue;
				const std::string key = detail::ToLower(detail::Trim(line.substr(0, eq)));
				const std::string val = detail::Trim(line.substr(eq + 1));
				if (!key.empty() && !val.empty()) {
					fn(section, key, val);
				}
			}
		};

		forEachKV([&](const std::string& sec, const std::string& k, const std::string& v) {
			if (sec.empty() || sec == "general") {
				if (k == "preset") {
					const std::string lv = detail::ToLower(v);
					if (lv == "snappy" || lv == "crisp" || lv == "arcade" || lv == "2") {
						preset = FeelPreset::kSnappy;
					} else if (lv == "responsive" || lv == "balanced" || lv == "1") {
						preset = FeelPreset::kResponsive;
					} else if (lv == "weighted" || lv == "smooth" || lv == "ue5" || lv == "0") {
						preset = FeelPreset::kSmooth;
					}
				} else if (k == "speedprofile" || k == "movementspeed") {
					const std::string lv = detail::ToLower(v);
					if (lv == "vanilla" || lv == "2") {
						speedProfile = SpeedProfile::kVanilla;
					} else if (lv == "fastsprint" || lv == "fast sprint" || lv == "fast_sprint" || lv == "1") {
						speedProfile = SpeedProfile::kFastSprint;
					} else if (lv == "matched" || lv == "mocap" || lv == "gasp" || lv == "0") {
						speedProfile = SpeedProfile::kMatched;
					}
				} else if (k == "motionmatching") {
					bool b = true;
					if (detail::ParseBool(v, b)) {
						enableMotionMatching = b;
					}
				} else if (k == "directionalmovement") {
					bool b = true;
					if (detail::ParseBool(v, b)) {
						enableDirectional = b;
					}
				} else if (k == "loweredweapon360") {
					bool b = true;
					if (detail::ParseBool(v, b)) {
						enableLoweredWeapon360 = b;
					}
				} else if (k == "combatlocomotion") {
					bool b = true;
					if (detail::ParseBool(v, b)) {
						enableCombatLocomotion = b;
					}
				} else if (k == "walkspeedmps") {
					const std::string lv = detail::ToLower(v);
					float f = 0.0f;
					if (lv == "auto" || lv == "default") {
						walkSpeedOverrideMps.reset();
					} else if (detail::ParseFloat(v, f)) {
						if (f <= 0.0f) {
							walkSpeedOverrideMps.reset();
						} else {
							walkSpeedOverrideMps = std::clamp(f, 1.00f, 2.60f);
						}
					}
				} else if (k == "armcarriagedeg") {
					float f = 0.0f;
					if (detail::ParseFloat(v, f)) {
						armCarriageDeg = std::clamp(f, -6.0f, 6.0f);
					}
				} else if (k == "locomotiontogglekey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(v, vk) && vk >= 0 && vk <= 0xFF) {
						locoToggleVk = vk;
					}
				} else if (k == "telemetryrecordkey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(v, vk) && vk >= 0 && vk <= 0xFF) {
						recordVk = vk;
					}
				} else if (k == "telemetrymarkerkey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(v, vk) && vk >= 0 && vk <= 0xFF) {
						markerVk = vk;
					}
				} else if (k == "presettogglekey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(v, vk) && vk >= 0 && vk <= 0xFF) {
						toggleVk = vk;
					}
				}
			}
		});

		FeelProfile prof = FeelProfile::MakePreset(preset, speedProfile);
		prof.enableDirectional = enableDirectional;
		prof.enableLoweredWeapon360 = enableLoweredWeapon360;
		prof.enableMotionMatching = enableMotionMatching;
		prof.enableCombatLocomotion = enableCombatLocomotion;
		prof.walkSpeedOverrideMps = walkSpeedOverrideMps;
		prof.armCarriageDeg = armCarriageDeg;
		prof.locomotionToggleVk = locoToggleVk;
		prof.recordToggleVk = recordVk;
		prof.markerVk = markerVk;
		prof.presetToggleVk = toggleVk;

		TuningOverrides tuningOverrides{};
		forEachKV([&](const std::string& sec, const std::string& k, const std::string& v) {
			if (sec != "tuning") return;
			if (k == "walkspeedmps") {
				const std::string lv = detail::ToLower(v);
				float wf = 0.0f;
				if (lv == "auto" || lv == "default") {
					prof.walkSpeedOverrideMps.reset();
				} else if (detail::ParseFloat(v, wf)) {
					if (wf <= 0.0f) prof.walkSpeedOverrideMps.reset();
					else prof.walkSpeedOverrideMps = std::clamp(wf, 1.00f, 2.60f);
				}
				return;
			}
			float f = 0.0f;
			if (!detail::ParseFloat(v, f)) return;

			if (k == "turnsmoothhalflifesec") {
				tuningOverrides.yawSmoothHalfLifeSec = std::clamp(f, 0.0f, 0.15f);
			} else if (k == "jogturnratedegs") {
				tuningOverrides.jogTurnRateRadS = std::clamp(f * Math::kDegToRad, 2.0f, 12.0f);
			} else if (k == "sprintturnratedegs") {
				tuningOverrides.sprintTurnRateRadS = std::clamp(f * Math::kDegToRad, 2.0f, 12.0f);
			} else if (k == "lateralfriction") {
				tuningOverrides.lateralFrictionRate = std::clamp(f, 3.0f, 18.0f);
			} else if (k == "accelrate") {
				tuningOverrides.accelRate = std::clamp(f, 2.0f, 14.0f);
			} else if (k == "blenddurationscale") {
				tuningOverrides.blendScale = std::clamp(f, 0.60f, 1.80f);
			} else if (k == "armcarriagedeg") {
				tuningOverrides.armCarriageDeg = std::clamp(f, -6.0f, 6.0f);
			} else if (k == "leanhalflifesec") {
				tuningOverrides.leanHalfLifeSec = std::clamp(f, 0.03f, 0.25f);
			} else if (k == "slopeposturescale") {
				tuningOverrides.slopePostureScale = std::clamp(f, 0.0f, 2.0f);
			} else if (k == "pelvisdynamicsscale") {
				tuningOverrides.pelvisDynamicsScale = std::clamp(f, 0.0f, 2.0f);
			}
		});
		tuningOverrides.generalArmCarriageDeg = prof.armCarriageDeg;
		tuningOverrides.ApplyTo(prof);
		if (outTuningOverrides) {
			*outTuningOverrides = tuningOverrides;
		}

		prof.ApplySpeedProfile();
		outProfile = prof;
		return true;
	}

	inline bool LoadFromFile(
		const std::filesystem::path& path,
		FeelProfile&                 outProfile,
		TuningOverrides*             outTuningOverrides = nullptr)
	{
		if (outTuningOverrides) {
			*outTuningOverrides = {};
		}
		std::ifstream in(path);
		if (!in) {
			outProfile = FeelProfile::MakePreset(FeelPreset::kResponsive);
			return false;
		}
		std::ostringstream oss;
		oss << in.rdbuf();
		return ParseIniText(oss.str(), outProfile, outTuningOverrides);
	}

	// Thread-safe runtime holder shared by DirectionalController, LocomotionDriver, and InputObserver.
	class RuntimeConfig
	{
	public:
		static RuntimeConfig& GetSingleton()
		{
			static RuntimeConfig instance;
			return instance;
		}

		bool LoadIni(const std::filesystem::path& path)
		{
			FeelProfile loaded{};
			TuningOverrides overrides{};
			const bool found = LoadFromFile(path, loaded, &overrides);
			std::scoped_lock l{ m_lock };
			m_profile = loaded;
			m_iniTuningOverrides = overrides;
			m_baseLocomotionToggleVk = loaded.locomotionToggleVk;
			m_baseRecordToggleVk = loaded.recordToggleVk;
			m_baseMarkerVk = loaded.markerVk;
			m_baseToggleVk = loaded.presetToggleVk;
			m_version.fetch_add(1u, std::memory_order_release);
			return found;
		}

		bool LoadIniText(const std::string& text)
		{
			FeelProfile loaded{};
			TuningOverrides overrides{};
			const bool parsed = ParseIniText(text, loaded, &overrides);
			std::scoped_lock l{ m_lock };
			m_profile = loaded;
			m_iniTuningOverrides = overrides;
			m_baseLocomotionToggleVk = loaded.locomotionToggleVk;
			m_baseRecordToggleVk = loaded.recordToggleVk;
			m_baseMarkerVk = loaded.markerVk;
			m_baseToggleVk = loaded.presetToggleVk;
			m_version.fetch_add(1u, std::memory_order_release);
			return parsed;
		}

		void ClearIniTuningOverrides()
		{
			std::scoped_lock l{ m_lock };
			if (m_iniTuningOverrides.armCarriageDeg) {
				m_profile.armCarriageDeg = m_iniTuningOverrides.generalArmCarriageDeg;
			}
			m_iniTuningOverrides = {};
			ApplyPresetPreservingUserSettingsLocked(m_profile.preset);
		}

		[[nodiscard]] FeelProfile Snapshot() const
		{
			std::scoped_lock l{ m_lock };
			return m_profile;
		}

		// Lock-free hot-path reader: executes a single atomic load on steady frames (zero mutex, zero copy),
		// and refreshes ioProfile only when LoadIni / TogglePreset / SetPreset bumps m_version.
		bool SnapshotIfChanged(std::uint32_t& ioCachedVersion, FeelProfile& ioProfile) const
		{
			const std::uint32_t v = m_version.load(std::memory_order_acquire);
			if (v == ioCachedVersion) {
				return false;
			}
			std::scoped_lock l{ m_lock };
			ioProfile = m_profile;
			ioCachedVersion = m_version.load(std::memory_order_relaxed);
			return true;
		}

		[[nodiscard]] FeelPreset TogglePreset()
		{
			std::scoped_lock l{ m_lock };
			FeelPreset next = FeelPreset::kResponsive;
			switch (m_profile.preset) {
			case FeelPreset::kSmooth:
				next = FeelPreset::kResponsive;
				break;
			case FeelPreset::kResponsive:
				next = FeelPreset::kSnappy;
				break;
			case FeelPreset::kSnappy:
			default:
				next = FeelPreset::kSmooth;
				break;
			}
			ApplyPresetPreservingUserSettingsLocked(next);
			return next;
		}

		void SetPreset(FeelPreset preset)
		{
			std::scoped_lock l{ m_lock };
			ApplyPresetPreservingUserSettingsLocked(preset);
		}

		void SetSpeedProfile(SpeedProfile speed)
		{
			std::scoped_lock l{ m_lock };
			m_profile.speedProfile = speed;
			ApplyPresetPreservingUserSettingsLocked(m_profile.preset);
		}

		void SetMotionMatchingEnabled(bool enabled)
		{
			std::scoped_lock l{ m_lock };
			m_profile.enableMotionMatching = enabled;
			m_version.fetch_add(1u, std::memory_order_release);
		}

		void SetDirectionalEnabled(bool enabled)
		{
			std::scoped_lock l{ m_lock };
			m_profile.enableDirectional = enabled;
			m_version.fetch_add(1u, std::memory_order_release);
		}

		void SetLoweredWeapon360Enabled(bool enabled)
		{
			std::scoped_lock l{ m_lock };
			m_profile.enableLoweredWeapon360 = enabled;
			m_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCombatLocomotionEnabled(bool enabled)
		{
			std::scoped_lock l{ m_lock };
			m_profile.enableCombatLocomotion = enabled;
			m_version.fetch_add(1u, std::memory_order_release);
		}

		void SetArmCarriageDeg(float deg)
		{
			std::scoped_lock l{ m_lock };
			if (!std::isfinite(deg)) return;
			m_iniTuningOverrides.armCarriageDeg.reset();  // The live slider now owns this setting.
			m_profile.armCarriageDeg = std::clamp(deg, -6.0f, 6.0f);
			m_version.fetch_add(1u, std::memory_order_release);
		}

	private:
		void ApplyPresetPreservingUserSettingsLocked(FeelPreset preset) noexcept
		{
			const SpeedProfile keepSpeedProfile = m_profile.speedProfile;
			const bool keepDirectional = m_profile.enableDirectional;
			const bool keepLoweredWeapon360 = m_profile.enableLoweredWeapon360;
			const bool keepMM = m_profile.enableMotionMatching;
			const bool keepCombat = m_profile.enableCombatLocomotion;
			const auto keepWalkOverride = m_profile.walkSpeedOverrideMps;
			const float keepArmCarriage = m_profile.armCarriageDeg;

			m_profile = FeelProfile::MakePreset(preset, keepSpeedProfile);
			// Layer explicit INI [Tuning] overrides on top of the selected preset before restoring
			// live OSF Settings toggles/sliders, so OSF Settings never silently discards INI tuning.
			m_iniTuningOverrides.ApplyTo(m_profile);
			m_profile.enableDirectional = keepDirectional;
			m_profile.enableLoweredWeapon360 = keepLoweredWeapon360;
			m_profile.enableMotionMatching = keepMM;
			m_profile.enableCombatLocomotion = keepCombat;
			m_profile.walkSpeedOverrideMps = keepWalkOverride;
			m_profile.armCarriageDeg = keepArmCarriage;
			m_profile.ApplySpeedProfile();
			m_profile.locomotionToggleVk = m_baseLocomotionToggleVk;
			m_profile.recordToggleVk = m_baseRecordToggleVk;
			m_profile.markerVk = m_baseMarkerVk;
			m_profile.presetToggleVk = m_baseToggleVk;
			m_version.fetch_add(1u, std::memory_order_release);
		}

		RuntimeConfig() : m_profile(FeelProfile::MakePreset(FeelPreset::kResponsive)) {}
		mutable std::mutex         m_lock;
		std::atomic<std::uint32_t> m_version{ 1u };
		FeelProfile                m_profile;
		TuningOverrides            m_iniTuningOverrides{};
		std::int32_t               m_baseLocomotionToggleVk = FeelProfile::kDefaultLocomotionToggleVk;
		std::int32_t               m_baseRecordToggleVk = FeelProfile::kDefaultRecordToggleVk;
		std::int32_t               m_baseMarkerVk = FeelProfile::kDefaultMarkerVk;
		std::int32_t               m_baseToggleVk = FeelProfile::kDefaultPresetToggleVk;
	};
}
