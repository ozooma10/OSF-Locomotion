#include "API/CharacterBus.h"
#include "Animation/LocomotionDriver.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Config/SettingsBridge.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/TelemetryObserver.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif
#include <filesystem>

namespace
{
	constexpr REL::Version kVerifiedGameVersion{ 1, 16, 244, 0 };
	bool g_exactGameVersion = false;

	std::string FormatVkName(std::int32_t a_vk)
	{
		if (a_vk >= 0x70 && a_vk <= 0x87) {
			return "F" + std::to_string(a_vk - 0x6F);
		}
		if ((a_vk >= 'A' && a_vk <= 'Z') || (a_vk >= '0' && a_vk <= '9')) {
			return std::string(1, static_cast<char>(a_vk));
		}
		char buf[16]{};
		std::snprintf(buf, sizeof(buf), "0x%02X", static_cast<unsigned>(a_vk & 0xFF));
		return std::string(buf);
	}

	std::filesystem::path ResolvePluginIniPath()
	{
		HMODULE selfMod = nullptr;
		if (GetModuleHandleExW(
				GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
				reinterpret_cast<LPCWSTR>(&ResolvePluginIniPath),
				&selfMod) &&
		    selfMod) {
			wchar_t buf[MAX_PATH]{};
			const DWORD len = GetModuleFileNameW(selfMod, buf, MAX_PATH);
			if (len > 0 && len < MAX_PATH) {
				auto p = std::filesystem::path(buf);
				p.replace_extension(L".ini");
				return p;
			}
		}
		return std::filesystem::path("Data/SFSE/Plugins/OSF Locomotion.ini");
	}

	void MessageCallback(SFSE::MessagingInterface::Message* a_msg)
	{
		switch (a_msg->type) {
		case SFSE::MessagingInterface::kPostDataLoad: {
			const auto iniPath = ResolvePluginIniPath();
			const bool iniLoaded = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().LoadIni(iniPath);
			(void)OSF::Locomotion::Config::SettingsBridge::Install();
			const auto feel = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().Snapshot();
			REX::INFO("[Config] {} '{}' -> Preset={} (stopDebounce={:.0f}ms, yawSmooth={:.0f}ms, jogTurn={:.0f}d/s, latFric={:.1f}, blendScale={:.2f}x, presetVK={:#x}) | MM={} DirMode={} Combat={} SpeedScale={} Walk={:.2f}m/s ScannerCam={} | CameraFollow={} (crouch={}, wallEase={}) | CameraFraming={} (dyn={}, fov={}) | FootstepBridge={}",
				iniLoaded ? "Loaded" : "Defaulted (file not found)",
				iniPath.filename().string(),
				OSF::Locomotion::Config::FeelProfile::PresetName(feel.preset),
				feel.stopDebounceSec * 1000.0f,
				feel.mover.yawSmoothHalfLifeSec * 1000.0f,
				feel.mover.jogTurnRateRadS * 57.29578f,
				feel.mover.lateralFrictionRate,
				feel.blendScale,
				feel.presetToggleVk,
				feel.enableMotionMatching ? "ON" : "OFF",
				OSF::Locomotion::Config::FeelProfile::DirectionalModeName(feel.directionalMode),
				feel.enableCombatLocomotion ? "ON" : "OFF",
				feel.scaleWithNativeSpeed ? "ON" : "OFF",
				feel.walkSpeedMps,
				feel.scannerCameraFacing ? "ON" : "OFF",
				feel.cameraFollow ? "ON" : "OFF",
				feel.cameraCrouchOffset ? "ON" : "OFF",
				feel.cameraWallEaseOut ? "ON" : "OFF",
				OSF::Locomotion::Movement::CameraFramingController::PresetName(feel.cameraFraming.preset),
				feel.cameraFraming.enableDynamicFraming ? "ON" : "OFF",
				feel.cameraFraming.overrideFov ? "ON" : "OFF",
				feel.footstepAudioBridge ? "ON" : "OFF");

			OSF::Locomotion::State::InterOp::Initialize();
			OSF::Locomotion::State::InterOp::RegisterWorldResetSinks([](const char* a_reason) {
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().InvalidatePlayerModelCache();
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().StopAndFlush(a_reason);
				OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().OnWorldReset();
				OSF::Locomotion::Audio::FootstepAudioBridge::GetSingleton().OnWorldReset();
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().OnWorldReset();
				OSF::Locomotion::Input::InputObserver::GetSingleton().ResetState();
				OSF::Locomotion::API::CharacterBus::GetSingleton().OnWorldReset();
			});
			REX::INFO("[Feature] Character Bus C-ABI v{}.{} EXPORTED (OSF_RequestLocomotionAPI)",
				OSF_LOCOMOTION_API_MAJOR, OSF_LOCOMOTION_API_MINOR);
			bool dbLoaded = false;
			if (!g_exactGameVersion) {
				OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().SetEnabled(false);
				REX::WARN("[Boot] Starfield version mismatch — disabling locomotion hooks and reverting cleanly to vanilla");
				OSF::Locomotion::State::InterOp::QueueHudNotice(
					"OSF Locomotion: Unsupported Starfield version (requires 1.16.244.0) — reverted to vanilla");
			} else {
				dbLoaded = OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().LoadDefaultDatabase();
				REX::INFO("[Feature] Motion Database {}", dbLoaded ? "LOADED" : "UNAVAILABLE");
				if (!dbLoaded) {
					OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().SetEnabled(false);
					REX::ERROR("[Boot] Motion database missing (SFSE/Plugins/OSF/Locomotion/gasp_holstered/holstered.mmdb) — reverting cleanly to vanilla");
					OSF::Locomotion::State::InterOp::QueueHudNotice(
						"OSF Locomotion: Missing motion database (holstered.mmdb) — reverted to vanilla");
				}
			}
			auto& footAudio = OSF::Locomotion::Audio::FootstepAudioBridge::GetSingleton();
			footAudio.SetEnabled(dbLoaded && feel.footstepAudioBridge);
			REX::INFO("[Feature] Footstep Audio Bridge {}",
				(dbLoaded && footAudio.InstallHook()) ? "INSTALLED" : "UNAVAILABLE");
			REX::INFO("[Feature] Directional 360 Controller {}",
				(dbLoaded && OSF::Locomotion::Movement::DirectionalController::GetSingleton().InstallHooks()) ? "INSTALLED" : "UNAVAILABLE");
			REX::INFO("[Feature] Compose/Telemetry Hook {}",
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().InstallHook() ? "INSTALLED" : "UNAVAILABLE");
			break;
		}

		case SFSE::MessagingInterface::kPostPostDataLoad: {
			auto& input = OSF::Locomotion::Input::InputObserver::GetSingleton();
			const auto feelInit = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().Snapshot();
			const std::string locoKeyName = FormatVkName(feelInit.locomotionToggleVk);
			input.SetToggleLocomotionCallback(feelInit.locomotionToggleVk, [locoKeyName]() {
				auto& driver = OSF::Locomotion::Animation::LocomotionDriver::GetSingleton();
				const bool enable = !driver.IsEnabled();
				driver.SetEnabled(enable);
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().SetMasterToggle(enable);

				REX::INFO("[Locomotion] Master toggle {}", enable ? "ENABLED" : "DISABLED");
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					std::string("OSF Locomotion: ") + (enable ? "ON (" : "OFF (") + locoKeyName + ")");
			});
			input.SetToggleRecordCallback(feelInit.recordToggleVk, []() {
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().ToggleRecording();
			});
			input.SetMarkerCallback(feelInit.markerVk, [](std::uint32_t a_marker) {
				if (OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().IsRecording()) {
					REX::INFO("[Telemetry] Marker #{}", a_marker);
					OSF::Locomotion::State::InterOp::ShowHudNotice("OSF Locomotion: Marker #" + std::to_string(a_marker));
				}
			});
			const std::string presetKeyName = FormatVkName(feelInit.presetToggleVk);
			input.SetPresetToggleCallback(feelInit.presetToggleVk, [presetKeyName]() {
				const auto next = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().TogglePreset();
				const char* name = OSF::Locomotion::Config::FeelProfile::PresetName(next);
				REX::INFO("[Config] Feel preset toggled -> {}", name);
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					std::string("OSF Locomotion: Feel -> ") + name + " (" + presetKeyName + ")");
			});
			const std::string footKeyName = FormatVkName(feelInit.footstepToggleVk);
			input.SetFootstepToggleCallback(feelInit.footstepToggleVk, [footKeyName]() {
				const bool next = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().ToggleFootstepAudioBridge();
				OSF::Locomotion::Audio::FootstepAudioBridge::GetSingleton().SetEnabled(next);
				REX::INFO("[Audio] Footstep Audio Bridge toggled -> {}", next ? "ON (GASP Synced)" : "OFF (Vanilla)");
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					std::string("OSF Locomotion: Footstep Audio -> ") +
					(next ? "GASP Synced (" : "Vanilla (") + footKeyName + ")");
			});
			const std::string framingKeyName = FormatVkName(feelInit.framingToggleVk);
			input.SetFramingToggleCallback(feelInit.framingToggleVk, [framingKeyName]() {
				const auto next = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().CycleCameraFraming();
				const char* name = OSF::Locomotion::Movement::CameraFramingController::PresetName(next);
				REX::INFO("[Camera] Camera Framing cycled -> {}", name);
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					std::string("OSF Locomotion: Camera Framing -> ") + name + " (" + framingKeyName + ")");
			});
			const std::string shoulderKeyName = FormatVkName(feelInit.shoulderSwapVk);
			input.SetShoulderSwapCallback(feelInit.shoulderSwapVk, [shoulderKeyName, framingKeyName]() {
				const bool left = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().ToggleCameraShoulder();
				const auto snap = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().Snapshot();
				const char* side = left ? "Left" : "Right";
				REX::INFO("[Camera] Camera Shoulder swapped -> {}", side);
				std::string msg = std::string("OSF Locomotion: Shoulder -> ") + side + " (" + shoulderKeyName + ")";
				if (snap.cameraFraming.preset == OSF::Locomotion::Movement::CameraFramingPreset::kOff) {
					msg += " [Press " + framingKeyName + " for GASP Framing]";
				}
				OSF::Locomotion::State::InterOp::ShowHudNotice(msg);
			});
			REX::INFO("[Feature] Input Observer {}", input.Install() ? "INSTALLED" : "UNAVAILABLE");
			break;
		}

		default:
			break;
		}
	}
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* a_sfse)
{
	SFSE::Init(a_sfse, { .trampoline = true, .trampolineSize = 512 });

	const auto runtime = a_sfse->RuntimeVersion();
	const bool exactVersion = (runtime == kVerifiedGameVersion);
	g_exactGameVersion = exactVersion;
	OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().SetRawLayoutSupport(exactVersion);
	OSF::Locomotion::Movement::DirectionalController::GetSingleton().SetRawLayoutSupport(exactVersion);
	OSF::Locomotion::Audio::FootstepAudioBridge::GetSingleton().SetRawLayoutSupport(exactVersion);
	OSF::Locomotion::Input::InputObserver::GetSingleton().SetRawLayoutSupport(exactVersion);

	REX::INFO("[Boot] {} v{} loading — verified for Starfield {}, running on {}",
		SFSE::GetPluginName(), SFSE::GetPluginVersion().string(),
		kVerifiedGameVersion.string(), runtime.string());
	if (!exactVersion) {
		REX::WARN("[Boot] Game version mismatch: raw-offset camera yaw & weapon-state reads disabled");
	}

	SFSE::GetMessagingInterface()->RegisterListener(MessageCallback);
	return true;
}
