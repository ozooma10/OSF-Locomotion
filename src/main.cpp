#include "API/CharacterBus.h"
#include "Animation/LocomotionDriver.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Config/SettingsBridge.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"

#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif
#include <filesystem>

namespace
{
	std::string g_runtimeVersionStr;
	bool g_databaseReady = false;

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
			REX::INFO("[Config] {} '{}' -> Preset={} Speed={} ({:.2f}/{:.2f}/{:.2f}m/s) (stopDebounce={:.0f}ms, yawSmooth={:.0f}ms, jogTurn={:.0f}d/s, latFric={:.1f}, blendScale={:.2f}x, presetVK={:#x}) | MM={} Directional360={} Lowered360={} Combat={} Gaze={}",
				iniLoaded ? "Loaded" : "Defaulted (file not found)",
				iniPath.filename().string(),
				OSF::Locomotion::Config::FeelProfile::PresetName(feel.preset),
				OSF::Locomotion::Config::FeelProfile::SpeedProfileName(feel.speedProfile),
				feel.mover.walkSpeedMps,
				feel.mover.jogSpeedMps,
				feel.mover.sprintSpeedMps,
				feel.stopDebounceSec * 1000.0f,
				feel.mover.yawSmoothHalfLifeSec * 1000.0f,
				feel.mover.jogTurnRateRadS * 57.29578f,
				feel.mover.lateralFrictionRate,
				feel.blendScale,
				feel.presetToggleVk,
				feel.enableMotionMatching ? "ON" : "OFF",
				feel.enableDirectional ? "ON" : "OFF",
				feel.enableLoweredWeapon360 ? "ON" : "OFF",
				feel.enableCombatLocomotion ? "ON" : "OFF",
				feel.enableContextualGaze ? "ON" : "OFF");

			OSF::Locomotion::State::InterOp::Initialize();
			OSF::Locomotion::Telemetry::ProfilerHost::GetSingleton().Initialize(
				SFSE::GetPluginVersion().string(), g_runtimeVersionStr);
			OSF::Locomotion::State::InterOp::RegisterWorldResetSinks([](const char* a_reason) {
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().InvalidatePlayerModelCache();
				OSF::Locomotion::Telemetry::ProfilerHost::GetSingleton().OnWorldReset(a_reason);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().StopAndFlush(a_reason);
#else
				(void)a_reason;
#endif
				OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().OnWorldReset();
				OSF::Locomotion::Audio::FootstepAudioBridge::GetSingleton().OnWorldReset();
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().OnWorldReset();
				OSF::Locomotion::Input::InputObserver::GetSingleton().ResetState();
				OSF::Locomotion::API::CharacterBus::GetSingleton().OnWorldReset();
			});
			REX::INFO("[Feature] Character Bus C-ABI v{}.{} EXPORTED (OSF_RequestLocomotionAPI)",
				OSF_LOCOMOTION_API_MAJOR, OSF_LOCOMOTION_API_MINOR);
			auto& driver = OSF::Locomotion::Animation::LocomotionDriver::GetSingleton();
			driver.SetEnabled(false);
			g_databaseReady = driver.LoadDefaultDatabase();
			if (!g_databaseReady) {
				REX::ERROR("[Boot] Required motion database unavailable. Gameplay hooks skipped.");
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					"OSF Locomotion: Could not load movement assets. Using vanilla movement.");
			}
			break;
		}

		case SFSE::MessagingInterface::kPostPostDataLoad: {
			using namespace OSF::Locomotion;
			if (!g_databaseReady || State::InterOp::GameplayReady()) {
				break;
			}
			auto& input = Input::InputObserver::GetSingleton();
			auto& compose = Telemetry::TelemetryObserver::GetSingleton();
			auto& movement = Movement::DirectionalController::GetSingleton();
			// Address Library IDs locate the code. RTTI subobject offsets and the named
			// movement setting give independent layout evidence before any hook is enabled.
			const bool layout = movement.CheckRuntimeLayout();
			movement.SetRawLayoutSupport(layout);
			compose.SetRawLayoutSupport(layout);
			input.SetRawLayoutSupport(layout);
			const bool installed = State::InstallGameplayHooks(layout, g_databaseReady,
				[&] { return compose.InstallHook(); },
				[&] { return input.Install(); },
				[&] { return movement.InstallHooks(); });
			if (!installed) {
				movement.SetEnabled(false);
				REX::ERROR("[Boot] Required layout, compose, input or movement checks failed. Using vanilla movement.");
				State::InterOp::ShowHudNotice("OSF Locomotion: Startup checks failed. Using vanilla movement.");
				break;
			}

			auto& audio = Audio::FootstepAudioBridge::GetSingleton();
			audio.SetRawLayoutSupport(layout);
			const bool audioInstalled = audio.InstallHook();
			audio.SetEnabled(audioInstalled);
			API::CharacterBus::GetSingleton().SetRawLayoutSupport(layout);
			const auto feelInit = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().Snapshot();
			const std::string locoKeyName = FormatVkName(feelInit.locomotionToggleVk);
			input.SetToggleLocomotionCallback(feelInit.locomotionToggleVk, [locoKeyName]() {
				auto& driver = OSF::Locomotion::Animation::LocomotionDriver::GetSingleton();
				const bool enable = !driver.IsEnabled();
				driver.SetEnabled(enable);
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().SetEnabled(enable);

				REX::INFO("[Locomotion] Master toggle {}", enable ? "ENABLED" : "DISABLED");
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					std::string("OSF Locomotion: ") + (enable ? "ON (" : "OFF (") + locoKeyName + ")");
			});
#if OSF_LOCOMOTION_DEV_TELEMETRY
			input.SetToggleRecordCallback(feelInit.recordToggleVk, []() {
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().ToggleRecording();
			});
			input.SetMarkerCallback(feelInit.markerVk, [](std::uint32_t a_marker) {
				if (OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().IsRecording() ||
				    OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().IsActive()) {
					OSF_PERF_MARK("F8-marker-#" + std::to_string(a_marker));
					REX::INFO("[Telemetry] Marker #{}", a_marker);
					OSF::Locomotion::State::InterOp::ShowHudNotice("OSF Locomotion: Marker #" + std::to_string(a_marker));
				}
			});
#endif
			const std::string presetKeyName = FormatVkName(feelInit.presetToggleVk);
			input.SetPresetToggleCallback(feelInit.presetToggleVk, [presetKeyName]() {
				const auto next = OSF::Locomotion::Config::RuntimeConfig::GetSingleton().TogglePreset();
				const char* name = OSF::Locomotion::Config::FeelProfile::PresetName(next);
				REX::INFO("[Config] Feel preset toggled -> {}", name);
				OSF::Locomotion::State::InterOp::ShowHudNotice(
					std::string("OSF Locomotion: Feel -> ") + name + " (" + presetKeyName + ")");
			});
			Animation::LocomotionDriver::GetSingleton().SetEnabled(true);
			State::InterOp::MarkGameplayReady();
			REX::INFO("[Boot] Gameplay ready. Footstep Audio Bridge {}",
				audioInstalled ? "INSTALLED" : "UNAVAILABLE");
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
	g_runtimeVersionStr = runtime.string();
	if (runtime != SFSE::RUNTIME_SF_1_16_244) {
		REX::WARN("[Boot] Runtime {} has not been verified. Layout checks cannot validate every field or call site.",
			g_runtimeVersionStr);
	}

	const char* buildFlavorTag = OSF::Locomotion::Build::kDevTelemetry
		? " [DEV]"
		: (OSF::Locomotion::Build::kProfiling ? " [PROFILING]" : "");
	REX::INFO("[Boot] {} v{}{} loading on Starfield {}",
		SFSE::GetPluginName(), SFSE::GetPluginVersion().string(),
		buildFlavorTag,
		g_runtimeVersionStr);

	SFSE::GetMessagingInterface()->RegisterListener(MessageCallback);
	return true;
}
