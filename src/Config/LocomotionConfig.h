#pragma once

// Engine-free locomotion feel configuration & INI parser for OSF Locomotion.
// Ships two curated presets:
//   - Responsive (default: crisp Starfield responsiveness, instant yaw response, tight 1.7G lateral grip,
//     brisk ~0.56 m jog stops that won't overshoot terminals/doorways, brisk blends)
//   - Smooth (UE 5.8 GASP weighty/cinematic flow: C1 angular inertia, gentler carving arcs, full ~0.92 m
//     GASP stop settle, silky 0.21-0.34s BlendStack crossfades, creamier camera spring & banking inertia)
// Supports optional [Tuning] overrides in `SFSE/Plugins/OSF Locomotion.ini`, OSF Settings, and live F8 A/B toggling.

#include "Animation/PoseWarping.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/CameraFraming.h"
#include "Movement/CameraSpring.h"
#include "Movement/SmoothMover.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>

namespace OSF::Locomotion::Config
{
	enum class FeelPreset : std::uint8_t
	{
		kSmooth = 0,     // UE 5.8 GASP weighty / cinematic flow
		kResponsive = 1, // Crisp Starfield responsiveness (default)
	};

	enum class DirectionalMode : std::uint8_t
	{
		kAuto = 0,     // Active unless Stride (DyMC.dll) is detected
		kEnabled = 1,  // Always enable OSF 360° directional + SmoothMover
		kDisabled = 2, // Disable OSF 360° directional + SmoothMover (pose/camera remain independent)
	};

	[[nodiscard]] inline bool ResolveDirectionalEnabled(DirectionalMode a_mode, bool a_stridePresent) noexcept
	{
		switch (a_mode) {
		case DirectionalMode::kEnabled:  return true;
		case DirectionalMode::kDisabled: return false;
		case DirectionalMode::kAuto:
		default:                         return !a_stridePresent;
		}
	}

	struct FeelProfile
	{
		FeelPreset                                      preset = FeelPreset::kResponsive;
		DirectionalMode                                 directionalMode = DirectionalMode::kAuto;
		bool                                            enableMotionMatching = true;
		bool                                            enableCombatLocomotion = true;
		bool                                            scaleWithNativeSpeed = true;
		bool                                            scannerCameraFacing = false;
		float                                           walkSpeedMps = 1.70f;
		float                                           armCarriageDeg = 0.0f;    // signed user arm spread (-6..+6 deg)
		float                                           stopDebounceSec = 0.072f;
		Movement::SmoothMover::Config                   mover{};
		Matching::TrajectoryPredictor::Config           trajectory{};
		Movement::CameraSpringController::Config        camera{};
		Movement::CameraFramingConfig                   cameraFraming{};
		Animation::OffsetRootBoneController::Config     offsetRoot{};
		Animation::AdditiveLeanAndLookController::Config leanAndLook{};
		float                                           blendScale = 1.00f;
		std::int32_t                                    locomotionToggleVk = 0x75; // F6 (0 = disabled)
		std::int32_t                                    recordToggleVk = 0x76;     // F7 (0 = disabled)
		std::int32_t                                    markerVk = 0x77;           // F8 while recording (0 = disabled)
		std::int32_t                                    presetToggleVk = 0x77;     // F8 (0 = disabled)
		bool                                            footstepAudioBridge = true;
		std::int32_t                                    footstepToggleVk = 0x79;  // F10 (0 = disabled)
		std::int32_t                                    framingToggleVk = 0;      // 0 = disabled by default
		std::int32_t                                    shoulderSwapVk = 0;       // 0 = disabled by default
		bool                                            cameraFollow = false;
		bool                                            cameraCrouchOffset = false;
		bool                                            cameraWallEaseOut = false;
		bool                                            cameraDynamicFraming = false;

		void SyncTrajectoryFromMover() noexcept
		{
			const float savedTapDebounce = trajectory.startTapDebounceSec;
			trajectory = {};
			trajectory.startTapDebounceSec = savedTapDebounce;
			mover.walkSpeedMps = std::clamp(walkSpeedMps, 1.10f, 2.60f);
			trajectory.walkSpeedMps = mover.walkSpeedMps;
			trajectory.crouchSpeedMps = mover.crouchSpeedMps;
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
			trajectory.stopLinearDecelMps2 = mover.stopLinearDecelMps2;
			trajectory.crispStops = (mover.stopMinDecelMps2 > 2.5f);
			trajectory.brakeTurnRateRadS = mover.brakeTurnRateRadS;
			trajectory.exitTurnRateRadS = mover.exitTurnRateRadS;
			trajectory.jogTurnRateRadS = mover.jogTurnRateRadS;
			trajectory.sprintTurnRateRadS = mover.sprintTurnRateRadS;
			trajectory.yawGain = mover.yawGain;
		}

		[[nodiscard]] static const char* PresetName(FeelPreset a_preset) noexcept
		{
			return (a_preset == FeelPreset::kSmooth) ? "Smooth" : "Responsive";
		}

		[[nodiscard]] static const char* DirectionalModeName(DirectionalMode a_mode) noexcept
		{
			switch (a_mode) {
			case DirectionalMode::kEnabled:  return "On";
			case DirectionalMode::kDisabled: return "Off";
			case DirectionalMode::kAuto:
			default:                         return "Auto";
			}
		}

		[[nodiscard]] static FeelProfile MakePreset(FeelPreset a_preset) noexcept
		{
			FeelProfile p{};
			p.preset = a_preset;
			// Camera options always default OFF in C++ fallback to match shipped INI and avoid
			// fighting external camera mods when the INI is absent or trimmed.
			p.camera.enableCrouchOffset = false;
			p.camera.enableWallEaseOut = false;
			p.cameraFraming.preset = Movement::CameraFramingPreset::kOff;
			p.cameraFraming.overrideFov = false;
			p.cameraFraming.enableCrouchOffset = false;
			p.cameraFraming.enableDynamicFraming = false;
			if (a_preset == FeelPreset::kResponsive) {
				// Crisp, snappy Starfield responsiveness with restrained ~0.56 m jog stops
				// (prevents overshooting terminals/doorways while keeping grounded foot plants).
				p.mover = {};
				p.mover.stopDragRate = 3.0f;
				p.mover.stopLinearDecelMps2 = 8.2f;
				p.mover.stopMinDecelMps2 = 8.2f;
				p.stopDebounceSec = 0.072f;
				p.cameraFraming.crouchBlendSec = 0.22f;
				p.cameraFraming.enableBlendSec = 0.26f;
				p.cameraFraming.styleDamperW0 = 13.5f;
				p.cameraFraming.aimDamperW0 = 20.0f;
				p.offsetRoot = {};
				p.leanAndLook = {};
				p.blendScale = 1.00f;
				p.trajectory.startTapDebounceSec = 0.015f;
				p.SyncTrajectoryFromMover();
				return p;
			}

			// Smooth (UE 5.8 GASP weighty/cinematic flow — BP_MovementMode_Walking aligned):
			p.mover = {};
			p.mover.accelRate = 4.3f;
			p.mover.walkAccelMps2 = 5.0f;              // UE 5.8 WalkAcceleration = 500 cm/s^2
			p.mover.maxStartAccelMps2 = 7.8f;          // UE 5.8 RunAcceleration = 800 cm/s^2
			p.mover.sprintAccelMps2 = 3.6f;            // UE 5.8 SprintAcceleration top-end ramp (Run -> Sprint)
			p.mover.maxExitAccelMps2 = 9.0f;
			p.mover.gaitChangeDecelMps2 = 3.2f;        // UE 5.8 GaitChangeDeceleration = 300 cm/s^2
			p.mover.lateralFrictionRate = 5.8f;        // Walk/Run carving
			p.mover.maxLateralDecelMps2 = 12.0f;
			p.mover.sprintLateralFrictionRate = 4.0f;  // UE 5.8 SprintTurnStrength = 4.0 (wider athletic sprint arcs)
			p.mover.sprintMaxLateralDecelMps2 = 9.5f;
			p.mover.stopDragRate = 1.9f;               // Full UE 5.8 M_Relaxed_Run_Stop_F (~0.49 s / ~0.92 m)
			p.mover.stopLinearDecelMps2 = 5.0f;
			p.mover.stopMinDecelMps2 = 1.8f;
			p.stopDebounceSec = 0.085f;
			p.mover.jogTurnRateRadS = 4.5f;            // ~258 deg/s UE5 curve rate
			p.mover.sprintTurnRateRadS = 3.9f;         // ~223 deg/s athletic sweeping sprint arcs
			p.mover.startTurnRateRadS = 5.6f;          // ~320 deg/s fluid launch turn
			p.mover.yawGain = 6.0f;
			p.mover.yawSmoothHalfLifeSec = 0.048f;     // ~50 ms C1 angular inertia (eliminates WASD step jerk!)
			p.mover.accelSmoothHalfLifeSec = 0.032f;   // ~32 ms C2 S-curve linear accel ramp (weighted Mover 2.0 feel!)
			p.mover.inputDirHalfLifeSec = 0.022f;      // ~22 ms analog-like keyboard turn slew (0ms on starts/180s)

			p.camera.forwardDampingFactor = 16.0f;  // UE 5.8 FCriticalDamper W0 (53 cm jog / ~76 cm sprint pull-away!)
			p.camera.lateralDampingFactor = 15.0f;  // UE 5.8 FCriticalDamper W0 (57 cm jog lateral sweep!)
			p.camera.verticalDampingFactor = 16.0f; // UE 5.8 FCriticalDamper W0 (plush jump/land absorption)
			p.camera.forwardHalfLifeSec = Movement::CameraSpringController::DampingFactorToHalfLife(16.0f);
			p.camera.lateralHalfLifeSec = Movement::CameraSpringController::DampingFactorToHalfLife(15.0f);
			p.camera.verticalHalfLifeSec = Movement::CameraSpringController::DampingFactorToHalfLife(16.0f);
			p.camera.maxForwardLagM = 0.78f;        // elastic sprint/run pull-away ceiling
			p.camera.maxApproachLagM = 0.42f;       // toward-camera ceiling (stays clear of Starfield actor fade)
			p.camera.maxLateralLagM = 0.62f;        // dramatic lateral sweep on curves & 180-deg pivots
			p.camera.maxVerticalLagM = 0.46f;       // plush jump takeoff, landing thud & stair absorption
			p.camera.crouchForwardM = 0.24f;        // UE 5.8 CameraRig_CrouchOffset gentle pull-in
			p.camera.crouchVerticalM = -0.16f;      // UE 5.8 CameraRig_CrouchOffset smooth drop
			p.camera.crouchBlendSec = 0.26f;        // SmootherStep crouch blend duration
			p.camera.wallPullDampingFactor = 10.0f; // UE 5.8 CameraRig_CollisionOffset PullInterpolator exact DampingFactor=10

			p.cameraFraming.crouchBlendSec = 0.36f;
			p.cameraFraming.enableBlendSec = 0.42f;
			p.cameraFraming.styleDamperW0 = 9.0f;
			p.cameraFraming.aimDamperW0 = 18.5f;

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
			p.trajectory.startTapDebounceSec = 0.040f;    // 40 ms accidental micro-tap filter from standstill Idle
			p.SyncTrajectoryFromMover();
			return p;
		}
	};

	namespace detail
	{
		inline std::string Trim(std::string a_s)
		{
			auto isSpace = [](unsigned char c) { return std::isspace(c) != 0; };
			while (!a_s.empty() && isSpace(static_cast<unsigned char>(a_s.front()))) a_s.erase(a_s.begin());
			while (!a_s.empty() && isSpace(static_cast<unsigned char>(a_s.back()))) a_s.pop_back();
			return a_s;
		}

		inline std::string ToLower(std::string_view a_s)
		{
			return Math::ToLower(a_s);
		}

		inline bool ParseFloat(const std::string& a_val, float& a_out) noexcept
		{
			try {
				std::size_t idx = 0;
				const float v = std::stof(a_val, &idx);
				if (idx == 0 || !std::isfinite(v)) return false;
				a_out = v;
				return true;
			} catch (...) {
				return false;
			}
		}

		inline bool ParseIntAutoBase(const std::string& a_val, std::int32_t& a_out) noexcept
		{
			try {
				std::size_t idx = 0;
				const long v = std::stol(a_val, &idx, 0);
				if (idx == 0) return false;
				a_out = static_cast<std::int32_t>(v);
				return true;
			} catch (...) {
				return false;
			}
		}

		inline bool ParseBool(const std::string& a_val, bool& a_out) noexcept
		{
			const std::string lv = ToLower(a_val);
			if (lv == "true" || lv == "1" || lv == "on" || lv == "yes") {
				a_out = true;
				return true;
			}
			if (lv == "false" || lv == "0" || lv == "off" || lv == "no") {
				a_out = false;
				return true;
			}
			return false;
		}
	}

	// Parses an INI string or file into a FeelProfile. Starts from `Responsive` (or `Preset = ...`)
	// and applies any explicit `[Tuning]` overrides on top.
	inline bool ParseIniText(const std::string& a_text, FeelProfile& a_outProfile)
	{
		// Two-pass parse so `Preset = ...` always applies before `[Tuning]` overrides regardless of line order.
		FeelPreset preset = FeelPreset::kResponsive;
		DirectionalMode directionalMode = DirectionalMode::kAuto;
		bool enableMotionMatching = true;
		bool enableCombatLocomotion = true;
		bool scaleWithNativeSpeed = true;
		bool scannerCameraFacing = false;
		float walkSpeedMps = 1.70f;
		float armCarriageDeg = 0.0f;
		std::int32_t locoToggleVk = 0x75;
		std::int32_t recordVk = 0x76;
		std::int32_t markerVk = 0x77;
		std::int32_t toggleVk = 0x77;
		bool footstepBridge = true;
		std::int32_t footstepVk = 0x79;
		std::int32_t framingVk = 0;
		std::int32_t shoulderVk = 0;
		bool cameraFollow = false;
		bool cameraCrouchOffset = false;
		bool cameraWallEaseOut = false;
		bool cameraDynamicFraming = false;
		Movement::CameraFramingPreset cameraFramingPreset = Movement::CameraFramingPreset::kOff;
		bool cameraFramingFov = false;

		auto forEachKV = [&](auto&& a_fn) {
			std::istringstream iss(a_text);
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
					a_fn(section, key, val);
				}
			}
		};

		forEachKV([&](const std::string& a_sec, const std::string& a_k, const std::string& a_v) {
			if (a_sec.empty() || a_sec == "general") {
				if (a_k == "preset") {
					const std::string lv = detail::ToLower(a_v);
					if (lv == "responsive" || lv == "snappy" || lv == "1") {
						preset = FeelPreset::kResponsive;
					} else if (lv == "smooth" || lv == "weighted" || lv == "ue5" || lv == "0") {
						preset = FeelPreset::kSmooth;
					}
				} else if (a_k == "motionmatching") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						enableMotionMatching = b;
					}
				} else if (a_k == "directionalmode") {
					const std::string lv = detail::ToLower(a_v);
					if (lv == "auto" || lv == "0") {
						directionalMode = DirectionalMode::kAuto;
					} else if (lv == "on" || lv == "enabled" || lv == "true" || lv == "1") {
						directionalMode = DirectionalMode::kEnabled;
					} else if (lv == "off" || lv == "disabled" || lv == "false" || lv == "2") {
						directionalMode = DirectionalMode::kDisabled;
					}
				} else if (a_k == "combatlocomotion") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						enableCombatLocomotion = b;
					}
				} else if (a_k == "scalewithnativespeed") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						scaleWithNativeSpeed = b;
					}
				} else if (a_k == "scannercamerafacing") {
					bool b = false;
					if (detail::ParseBool(a_v, b)) {
						scannerCameraFacing = b;
					}
				} else if (a_k == "walkspeedmps") {
					float f = 1.70f;
					if (detail::ParseFloat(a_v, f)) {
						walkSpeedMps = std::clamp(f, 1.10f, 2.60f);
					}
				} else if (a_k == "armcarriagedeg") {
					float f = 0.0f;
					if (detail::ParseFloat(a_v, f)) {
						armCarriageDeg = std::clamp(f, -6.0f, 6.0f);
					}
				} else if (a_k == "locomotiontogglekey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						locoToggleVk = vk;
					}
				} else if (a_k == "telemetryrecordkey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						recordVk = vk;
					}
				} else if (a_k == "telemetrymarkerkey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						markerVk = vk;
					}
				} else if (a_k == "presettogglekey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						toggleVk = vk;
					}
				} else if (a_k == "footstepaudiobridge") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						footstepBridge = b;
					}
				} else if (a_k == "footsteptogglekey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						footstepVk = vk;
					}
				} else if (a_k == "camerafollow") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						cameraFollow = b;
					}
				} else if (a_k == "cameracrouchoffset") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						cameraCrouchOffset = b;
					}
				} else if (a_k == "camerawalleaseout") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						cameraWallEaseOut = b;
					}
				} else if (a_k == "cameraframing") {
					const std::string lv = detail::ToLower(a_v);
					if (lv == "off" || lv == "vanilla" || lv == "false" || lv == "0") {
						cameraFramingPreset = Movement::CameraFramingPreset::kOff;
					} else if (lv == "medium" || lv == "med" || lv == "gasp" || lv == "on" || lv == "true" || lv == "1") {
						cameraFramingPreset = Movement::CameraFramingPreset::kMedium;
					} else if (lv == "far" || lv == "wide" || lv == "2") {
						cameraFramingPreset = Movement::CameraFramingPreset::kFar;
					} else if (lv == "close" || lv == "near" || lv == "3") {
						cameraFramingPreset = Movement::CameraFramingPreset::kClose;
					}
				} else if (a_k == "cameraframingfov") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						cameraFramingFov = b;
					}
				} else if (a_k == "cameradynamicframing") {
					bool b = true;
					if (detail::ParseBool(a_v, b)) {
						cameraDynamicFraming = b;
					}
				} else if (a_k == "cameraframingtogglekey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						framingVk = vk;
					}
				} else if (a_k == "camerashoulderswapkey") {
					std::int32_t vk = 0;
					if (detail::ParseIntAutoBase(a_v, vk) && vk >= 0 && vk <= 0xFF) {
						shoulderVk = vk;
					}
				}
			}
		});

		FeelProfile prof = FeelProfile::MakePreset(preset);
		prof.directionalMode = directionalMode;
		prof.enableMotionMatching = enableMotionMatching;
		prof.enableCombatLocomotion = enableCombatLocomotion;
		prof.scaleWithNativeSpeed = scaleWithNativeSpeed;
		prof.scannerCameraFacing = scannerCameraFacing;
		prof.walkSpeedMps = walkSpeedMps;
		prof.armCarriageDeg = armCarriageDeg;
		prof.locomotionToggleVk = locoToggleVk;
		prof.recordToggleVk = recordVk;
		prof.markerVk = markerVk;
		prof.presetToggleVk = toggleVk;
		prof.footstepAudioBridge = footstepBridge;
		prof.footstepToggleVk = footstepVk;
		prof.framingToggleVk = framingVk;
		prof.shoulderSwapVk = shoulderVk;
		prof.cameraFollow = cameraFollow;
		prof.cameraCrouchOffset = cameraCrouchOffset;
		prof.cameraWallEaseOut = cameraWallEaseOut;
		prof.cameraDynamicFraming = cameraDynamicFraming;
		prof.camera.enableCrouchOffset = cameraCrouchOffset;
		prof.camera.enableWallEaseOut = cameraWallEaseOut;
		prof.cameraFraming.preset = cameraFramingPreset;
		prof.cameraFraming.overrideFov = cameraFramingFov;
		prof.cameraFraming.enableCrouchOffset = cameraCrouchOffset;
		prof.cameraFraming.enableDynamicFraming = cameraDynamicFraming;

		forEachKV([&](const std::string& a_sec, const std::string& a_k, const std::string& a_v) {
			if (a_sec != "tuning") return;
			float f = 0.0f;
			if (!detail::ParseFloat(a_v, f)) return;

			if (a_k == "turnsmoothhalflifesec") {
				prof.mover.yawSmoothHalfLifeSec = std::clamp(f, 0.0f, 0.15f);
			} else if (a_k == "jogturnratedegs") {
				prof.mover.jogTurnRateRadS = std::clamp(f * Math::kDegToRad, 2.0f, 10.0f);
			} else if (a_k == "sprintturnratedegs") {
				prof.mover.sprintTurnRateRadS = std::clamp(f * Math::kDegToRad, 2.0f, 10.0f);
			} else if (a_k == "lateralfriction") {
				prof.mover.lateralFrictionRate = std::clamp(f, 3.0f, 14.0f);
			} else if (a_k == "accelrate") {
				prof.mover.accelRate = std::clamp(f, 2.0f, 10.0f);
			} else if (a_k == "blenddurationscale") {
				prof.blendScale = std::clamp(f, 0.65f, 1.80f);
			} else if (a_k == "armcarriagedeg") {
				prof.armCarriageDeg = std::clamp(f, -6.0f, 6.0f);
			} else if (a_k == "cameradampingfactor") {
				const float w0 = std::clamp(f, 6.0f, 45.0f);
				prof.camera.forwardDampingFactor = w0;
				prof.camera.lateralDampingFactor = std::max(6.0f, w0 * 0.94f);
				prof.camera.verticalDampingFactor = w0;
				prof.camera.forwardHalfLifeSec = Movement::CameraSpringController::DampingFactorToHalfLife(prof.camera.forwardDampingFactor);
				prof.camera.lateralHalfLifeSec = Movement::CameraSpringController::DampingFactorToHalfLife(prof.camera.lateralDampingFactor);
				prof.camera.verticalHalfLifeSec = Movement::CameraSpringController::DampingFactorToHalfLife(prof.camera.verticalDampingFactor);
			} else if (a_k == "cameralaghalflifesec") {
				const float c = std::clamp(f, 0.015f, 0.220f);
				prof.camera.forwardHalfLifeSec = c;
				prof.camera.lateralHalfLifeSec = c * 1.06f;
				prof.camera.verticalHalfLifeSec = c;
				prof.camera.forwardDampingFactor = Movement::CameraSpringController::HalfLifeToDampingFactor(prof.camera.forwardHalfLifeSec);
				prof.camera.lateralDampingFactor = Movement::CameraSpringController::HalfLifeToDampingFactor(prof.camera.lateralHalfLifeSec);
				prof.camera.verticalDampingFactor = Movement::CameraSpringController::HalfLifeToDampingFactor(prof.camera.verticalHalfLifeSec);
			} else if (a_k == "cameraverticalhalflifesec") {
				const float v = std::clamp(f, 0.015f, 0.240f);
				prof.camera.verticalHalfLifeSec = v;
				prof.camera.verticalDampingFactor = Movement::CameraSpringController::HalfLifeToDampingFactor(v);
			} else if (a_k == "cameramaxforwardlagm") {
				prof.camera.maxForwardLagM = std::clamp(f, 0.05f, 1.20f);
			} else if (a_k == "cameramaxlaterallagm") {
				prof.camera.maxLateralLagM = std::clamp(f, 0.05f, 1.00f);
			} else if (a_k == "cameramaxverticallagm") {
				prof.camera.maxVerticalLagM = std::clamp(f, 0.02f, 0.80f);
			} else if (a_k == "cameracrouchforwardm") {
				prof.camera.crouchForwardM = std::clamp(f, 0.0f, 0.50f);
			} else if (a_k == "cameracrouchverticalm") {
				prof.camera.crouchVerticalM = std::clamp(f, -0.40f, 0.0f);
			} else if (a_k == "camerawallpulldamping") {
				prof.camera.wallPullDampingFactor = std::clamp(f, 3.0f, 30.0f);
			} else if (a_k == "cameraframingfovdeg") {
				prof.cameraFraming.worldFovDeg = std::clamp(f, 55.0f, 115.0f);
			} else if (a_k == "cameraframingaimfovdeg") {
				prof.cameraFraming.aimFovDeg = std::clamp(f, 35.0f, 110.0f);
			} else if (a_k == "cameraframingdistancescale") {
				prof.cameraFraming.armDistanceScale = std::clamp(f, 0.70f, 1.40f);
			} else if (a_k == "cameraframingshoulderscale") {
				prof.cameraFraming.shoulderOffsetScale = std::clamp(f, 0.0f, 1.60f);
			} else if (a_k == "cameraframingheightbiasm") {
				prof.cameraFraming.heightBiasM = std::clamp(f, -0.30f, 0.30f);
			} else if (a_k == "camerasprintfovkickdeg") {
				prof.cameraFraming.sprintFovKickDeg = std::clamp(f, 0.0f, 15.0f);
			} else if (a_k == "camerasprintarmpullm") {
				prof.cameraFraming.sprintArmPullBackM = std::clamp(f, 0.0f, 0.80f);
			} else if (a_k == "camerapitchframingscale") {
				prof.cameraFraming.pitchFramingScale = std::clamp(f, 0.0f, 1.5f);
			} else if (a_k == "cameracorridortuckscale") {
				prof.cameraFraming.corridorTuckScale = std::clamp(f, 0.0f, 1.5f);
			} else if (a_k == "cameralandingpitchnodscale") {
				prof.camera.landingPitchNodScale = std::clamp(f, 0.0f, 1.5f);
			} else if (a_k == "cameraimpactshakescale") {
				prof.camera.impactShakeScale = std::clamp(f, 0.0f, 1.5f);
			} else if (a_k == "cameralateralleadscale") {
				prof.cameraFraming.lateralLeadScale = std::clamp(f, 0.0f, 1.5f);
			} else if (a_k == "cameracurverollscale") {
				prof.camera.curveRollScale = std::clamp(f, 0.0f, 1.5f);
			} else if (a_k == "leanhalflifesec") {
				prof.leanAndLook.leanHalfLifeSec = std::clamp(f, 0.03f, 0.25f);
			}
		});

		prof.SyncTrajectoryFromMover();
		a_outProfile = prof;
		return true;
	}

	inline bool LoadFromFile(const std::filesystem::path& a_path, FeelProfile& a_outProfile)
	{
		std::ifstream in(a_path);
		if (!in) {
			a_outProfile = FeelProfile::MakePreset(FeelPreset::kResponsive);
			return false;
		}
		std::ostringstream oss;
		oss << in.rdbuf();
		return ParseIniText(oss.str(), a_outProfile);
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

		bool LoadIni(const std::filesystem::path& a_path)
		{
			FeelProfile loaded{};
			const bool found = LoadFromFile(a_path, loaded);
			std::scoped_lock l{ _lock };
			_profile = loaded;
			_baseLocomotionToggleVk = loaded.locomotionToggleVk;
			_baseRecordToggleVk = loaded.recordToggleVk;
			_baseMarkerVk = loaded.markerVk;
			_baseToggleVk = loaded.presetToggleVk;
			_baseFootstepToggleVk = loaded.footstepToggleVk;
			_baseFramingToggleVk = loaded.framingToggleVk;
			_baseShoulderSwapVk = loaded.shoulderSwapVk;
			_version.fetch_add(1u, std::memory_order_release);
			return found;
		}

		[[nodiscard]] FeelProfile Snapshot() const
		{
			std::scoped_lock l{ _lock };
			return _profile;
		}

		// Lock-free hot-path reader: executes a single atomic load on steady frames (zero mutex, zero copy),
		// and refreshes a_ioProfile only when LoadIni / TogglePreset / SetPreset bumps _version.
		bool SnapshotIfChanged(std::uint32_t& a_ioCachedVersion, FeelProfile& a_ioProfile) const
		{
			const std::uint32_t v = _version.load(std::memory_order_acquire);
			if (v == a_ioCachedVersion) {
				return false;
			}
			std::scoped_lock l{ _lock };
			a_ioProfile = _profile;
			a_ioCachedVersion = _version.load(std::memory_order_relaxed);
			return true;
		}

		[[nodiscard]] FeelPreset TogglePreset()
		{
			std::scoped_lock l{ _lock };
			const FeelPreset next = (_profile.preset == FeelPreset::kSmooth)
				? FeelPreset::kResponsive
				: FeelPreset::kSmooth;
			ApplyPresetPreservingUserCameraLocked(next);
			return next;
		}

		void SetPreset(FeelPreset a_preset)
		{
			std::scoped_lock l{ _lock };
			ApplyPresetPreservingUserCameraLocked(a_preset);
		}

		[[nodiscard]] bool ToggleCameraShoulder()
		{
			std::scoped_lock l{ _lock };
			_profile.cameraFraming.leftShoulder = !_profile.cameraFraming.leftShoulder;
			_version.fetch_add(1u, std::memory_order_release);
			return _profile.cameraFraming.leftShoulder;
		}

		[[nodiscard]] Movement::CameraFramingPreset CycleCameraFraming()
		{
			std::scoped_lock l{ _lock };
			const auto next = Movement::CameraFramingController::NextPreset(_profile.cameraFraming.preset);
			_profile.cameraFraming.preset = next;
			_version.fetch_add(1u, std::memory_order_release);
			return next;
		}

		void SetCameraFraming(Movement::CameraFramingPreset a_preset)
		{
			std::scoped_lock l{ _lock };
			_profile.cameraFraming.preset = a_preset;
			_version.fetch_add(1u, std::memory_order_release);
		}

		[[nodiscard]] bool ToggleFootstepAudioBridge()
		{
			std::scoped_lock l{ _lock };
			_profile.footstepAudioBridge = !_profile.footstepAudioBridge;
			_version.fetch_add(1u, std::memory_order_release);
			return _profile.footstepAudioBridge;
		}

		void SetFootstepAudioBridge(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.footstepAudioBridge = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetMotionMatchingEnabled(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.enableMotionMatching = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetDirectionalMode(DirectionalMode a_mode)
		{
			std::scoped_lock l{ _lock };
			_profile.directionalMode = a_mode;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCombatLocomotionEnabled(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.enableCombatLocomotion = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetScaleWithNativeSpeed(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.scaleWithNativeSpeed = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetScannerCameraFacing(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.scannerCameraFacing = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetWalkSpeedMps(float a_walkSpeedMps)
		{
			std::scoped_lock l{ _lock };
			_profile.walkSpeedMps = std::clamp(a_walkSpeedMps, 1.10f, 2.60f);
			_profile.SyncTrajectoryFromMover();
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetArmCarriageDeg(float a_deg)
		{
			std::scoped_lock l{ _lock };
			_profile.armCarriageDeg = std::clamp(a_deg, -6.0f, 6.0f);
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCameraFollow(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.cameraFollow = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCameraCrouchOffset(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.cameraCrouchOffset = a_enabled;
			_profile.camera.enableCrouchOffset = a_enabled;
			_profile.cameraFraming.enableCrouchOffset = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCameraWallEaseOut(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.cameraWallEaseOut = a_enabled;
			_profile.camera.enableWallEaseOut = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCameraDynamicFraming(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.cameraDynamicFraming = a_enabled;
			_profile.cameraFraming.enableDynamicFraming = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

		void SetCameraFramingFov(bool a_enabled)
		{
			std::scoped_lock l{ _lock };
			_profile.cameraFraming.overrideFov = a_enabled;
			_version.fetch_add(1u, std::memory_order_release);
		}

	private:
		void ApplyPresetPreservingUserCameraLocked(FeelPreset a_preset) noexcept
		{
			const auto keepDirMode = _profile.directionalMode;
			const bool keepMM = _profile.enableMotionMatching;
			const bool keepCombat = _profile.enableCombatLocomotion;
			const bool keepScaleSpeed = _profile.scaleWithNativeSpeed;
			const bool keepScannerCam = _profile.scannerCameraFacing;
			const float keepWalkSpeed = _profile.walkSpeedMps;
			const float keepArmCarriage = _profile.armCarriageDeg;
			const bool keepFootstep = _profile.footstepAudioBridge;
			const bool keepCamFollow = _profile.cameraFollow;
			const bool keepCamCrouch = _profile.cameraCrouchOffset;
			const bool keepCamWallEase = _profile.cameraWallEaseOut;
			const bool keepCamDyn = _profile.cameraDynamicFraming;
			const float keepNodScale = _profile.camera.landingPitchNodScale;
			const float keepShakeScale = _profile.camera.impactShakeScale;
			const float keepRollScale = _profile.camera.curveRollScale;
			const auto keepFraming = _profile.cameraFraming;

			_profile = FeelProfile::MakePreset(a_preset);
			_profile.directionalMode = keepDirMode;
			_profile.enableMotionMatching = keepMM;
			_profile.enableCombatLocomotion = keepCombat;
			_profile.scaleWithNativeSpeed = keepScaleSpeed;
			_profile.scannerCameraFacing = keepScannerCam;
			_profile.walkSpeedMps = keepWalkSpeed;
			_profile.armCarriageDeg = keepArmCarriage;
			_profile.SyncTrajectoryFromMover();
			_profile.locomotionToggleVk = _baseLocomotionToggleVk;
			_profile.recordToggleVk = _baseRecordToggleVk;
			_profile.markerVk = _baseMarkerVk;
			_profile.presetToggleVk = _baseToggleVk;
			_profile.footstepAudioBridge = keepFootstep;
			_profile.footstepToggleVk = _baseFootstepToggleVk;
			_profile.framingToggleVk = _baseFramingToggleVk;
			_profile.shoulderSwapVk = _baseShoulderSwapVk;
			_profile.cameraFollow = keepCamFollow;
			_profile.cameraCrouchOffset = keepCamCrouch;
			_profile.cameraWallEaseOut = keepCamWallEase;
			_profile.cameraDynamicFraming = keepCamDyn;
			_profile.camera.enableCrouchOffset = keepCamCrouch;
			_profile.camera.enableWallEaseOut = keepCamWallEase;
			_profile.camera.landingPitchNodScale = keepNodScale;
			_profile.camera.impactShakeScale = keepShakeScale;
			_profile.camera.curveRollScale = keepRollScale;
			_profile.cameraFraming.preset = keepFraming.preset;
			_profile.cameraFraming.overrideFov = keepFraming.overrideFov;
			_profile.cameraFraming.enableDynamicFraming = keepCamDyn;
			_profile.cameraFraming.leftShoulder = keepFraming.leftShoulder;
			_profile.cameraFraming.worldFovDeg = keepFraming.worldFovDeg;
			_profile.cameraFraming.aimFovDeg = keepFraming.aimFovDeg;
			_profile.cameraFraming.armDistanceScale = keepFraming.armDistanceScale;
			_profile.cameraFraming.shoulderOffsetScale = keepFraming.shoulderOffsetScale;
			_profile.cameraFraming.heightBiasM = keepFraming.heightBiasM;
			_profile.cameraFraming.sprintFovKickDeg = keepFraming.sprintFovKickDeg;
			_profile.cameraFraming.sprintArmPullBackM = keepFraming.sprintArmPullBackM;
			_profile.cameraFraming.pitchFramingScale = keepFraming.pitchFramingScale;
			_profile.cameraFraming.corridorTuckScale = keepFraming.corridorTuckScale;
			_profile.cameraFraming.lateralLeadScale = keepFraming.lateralLeadScale;
			_profile.cameraFraming.enableCrouchOffset = keepCamCrouch;
			_version.fetch_add(1u, std::memory_order_release);
		}

		RuntimeConfig() : _profile(FeelProfile::MakePreset(FeelPreset::kResponsive)) {}
		mutable std::mutex         _lock;
		std::atomic<std::uint32_t> _version{ 1u };
		FeelProfile                _profile;
		std::int32_t               _baseLocomotionToggleVk = 0x75;
		std::int32_t               _baseRecordToggleVk = 0x76;
		std::int32_t               _baseMarkerVk = 0x77;
		std::int32_t               _baseToggleVk = 0x77;
		std::int32_t               _baseFootstepToggleVk = 0x79;
		std::int32_t               _baseFramingToggleVk = 0;
		std::int32_t               _baseShoulderSwapVk = 0;
	};
}
