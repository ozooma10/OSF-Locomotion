#include "API/CharacterBus.h"
#include "Animation/LocomotionDriver.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Config/SettingsBridge.h"
#include "Input/InputObserver.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/TelemetryObserver.h"

#include <array>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <string>

namespace
{
	using namespace OSF::Locomotion;

#if OSF_LOCOMOTION_PROFILING
	std::string g_runtimeVersion;
#endif

	std::filesystem::path PluginPath()
	{
		std::array<wchar_t, 1024> path;
		const auto len = REX::W32::GetModuleFileNameW(REX::W32::GetCurrentModule(), path.data(), static_cast<std::uint32_t>(path.size()));
		if (!len || len >= path.size()) {
			return {};
		}
		return std::filesystem::path(path.data(), path.data() + len);
	}

	void LoadConfiguration(const std::filesystem::path& iniPath)
	{
		const bool iniLoaded = Config::RuntimeConfig::GetSingleton().LoadIni(iniPath);
		(void)Config::SettingsBridge::Install();
		const auto feel = Config::RuntimeConfig::GetSingleton().Snapshot();
		REX::INFO("[Config] {} '{}' -> Preset={} Speed={} ({:.2f}/{:.2f}/{:.2f}m/s) (stopDebounce={:.0f}ms, yawSmooth={:.0f}ms, jogTurn={:.0f}d/s, latFric={:.1f}, blendScale={:.2f}x, presetVK={:#x}) | MM={} Directional360={} Lowered360={} Combat={}",
			iniLoaded ? "Loaded" : "Defaulted (file not found)",
			iniPath.filename().string(),
			Config::FeelProfile::PresetName(feel.preset),
			Config::FeelProfile::SpeedProfileName(feel.speedProfile),
			feel.mover.walkSpeedMps,
			feel.mover.jogSpeedMps,
			feel.mover.sprintSpeedMps,
			feel.stopDebounceSec * 1000.0f,
			feel.mover.yawSmoothHalfLifeSec * 1000.0f,
			feel.mover.jogTurnRateRadS * Math::kRadToDeg,
			feel.mover.lateralFrictionRate,
			feel.blendScale,
			feel.presetToggleVk,
			feel.enableMotionMatching ? "ON" : "OFF",
			feel.enableDirectional ? "ON" : "OFF",
			feel.enableLoweredWeapon360 ? "ON" : "OFF",
			feel.enableCombatLocomotion ? "ON" : "OFF");
	}

	void OnWorldReset(const char* reason)
	{
		Telemetry::TelemetryObserver::GetSingleton().InvalidatePlayerModelCache();
		Telemetry::ProfilerHost::GetSingleton().OnWorldReset(reason);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		Telemetry::TelemetryObserver::GetSingleton().StopAndFlush(reason);
#endif
		Animation::LocomotionDriver::GetSingleton().OnWorldReset();
		Audio::FootstepAudioBridge::GetSingleton().OnWorldReset();
		Movement::DirectionalController::GetSingleton().OnWorldReset();
		Input::ResetState();
		API::CharacterBus::GetSingleton().OnWorldReset();
	}

	void OnDataLoaded()
	{
		auto plugin = PluginPath();
		LoadConfiguration(plugin.empty() ? std::filesystem::path("Data/SFSE/Plugins/OSF Locomotion.ini") :
			plugin.replace_extension(".ini"));
		State::InterOp::Initialize();
#if OSF_LOCOMOTION_PROFILING
		Telemetry::ProfilerHost::GetSingleton().Initialize(SFSE::GetPluginVersion().string(), g_runtimeVersion);
#endif
		State::InterOp::RegisterWorldResetSinks(OnWorldReset);
		REX::INFO("[Feature] Character Bus C-ABI v{}.{} EXPORTED (OSF_RequestLocomotionAPI)",
			OSF_LOCOMOTION_API_MAJOR, OSF_LOCOMOTION_API_MINOR);

		auto& driver = Animation::LocomotionDriver::GetSingleton();
		driver.SetEnabled(false);
		if (!driver.LoadDefaultDatabase(plugin.parent_path())) {
			State::InterOp::ShowHudNotice("OSF Locomotion: Could not load movement assets. Using vanilla movement.");
		}
	}

	void OnPostDataLoaded()
	{
		auto& driver = Animation::LocomotionDriver::GetSingleton();
		const bool databaseReady = driver.IsLoaded();
		if (!databaseReady || State::InterOp::GameplayReady()) {
			return;
		}

		auto& compose = Telemetry::TelemetryObserver::GetSingleton();
		auto& movement = Movement::DirectionalController::GetSingleton();
		const bool layout = movement.CheckRuntimeLayout();
		movement.SetRawLayoutSupport(layout);
		compose.SetRawLayoutSupport(layout);
		const bool installed = State::InstallGameplayHooks(layout, databaseReady,
			[&] { return compose.InstallHook(); },
			Input::Install,
			[&] { return movement.InstallHooks(); });
		if (!installed) {
			movement.SetEnabled(false);
			REX::ERROR("[Boot] Required layout, compose, input or movement checks failed. Using vanilla movement.");
			State::InterOp::ShowHudNotice("OSF Locomotion: Startup checks failed. Using vanilla movement.");
			return;
		}

		auto& audio = Audio::FootstepAudioBridge::GetSingleton();
		audio.SetRawLayoutSupport(layout);
		const bool audioInstalled = audio.InstallHook();
		audio.SetEnabled(audioInstalled);
		API::CharacterBus::GetSingleton().SetRawLayoutSupport(layout);
		driver.SetEnabled(true);
		State::InterOp::MarkGameplayReady();
		REX::INFO("[Boot] Gameplay ready. Footstep Audio Bridge {}", audioInstalled ? "INSTALLED" : "UNAVAILABLE");
	}

	void MessageCallback(SFSE::MessagingInterface::Message* msg)
	{
		try {
			switch (msg->type) {
			case SFSE::MessagingInterface::kPostDataLoad:
				OnDataLoaded();
				break;
			case SFSE::MessagingInterface::kPostPostDataLoad:
				OnPostDataLoaded();
				break;
			}
		} catch (const std::exception& error) {
			REX::ERROR("[Boot] Initialization failed at message {}: {}", msg->type, error.what());
		} catch (...) {
			REX::ERROR("[Boot] Initialization failed at message {} with an unknown exception", msg->type);
		}
	}
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* sfse)
{
	SFSE::Init(sfse, { .trampoline = true, .trampolineSize = 512 });

	const auto runtime = sfse->RuntimeVersion();
	const auto version = runtime.string();
#if OSF_LOCOMOTION_PROFILING
	g_runtimeVersion = version;
#endif
	if (runtime != SFSE::RUNTIME_SF_1_16_244) {
		REX::WARN("[Boot] Runtime {} has not been verified. Layout checks cannot validate every field or call site.",
			version);
	}

	const char* buildFlavorTag = OSF::Locomotion::Build::kDevTelemetry
		? " [DEV]"
		: (OSF::Locomotion::Build::kProfiling ? " [PROFILING]" : "");
	REX::INFO("[Boot] {} v{}{} loading on Starfield {}",
		SFSE::GetPluginName(), SFSE::GetPluginVersion().string(),
		buildFlavorTag,
		version);

	// No callbacks or manual hooks have been installed if registration fails.
	const auto* messaging = SFSE::GetMessagingInterface();
	if (!messaging) {
		REX::ERROR("[Boot] SFSE messaging is unavailable");
		return false;
	}
	return messaging->RegisterListener(MessageCallback);
}
