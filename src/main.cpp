#include "API/CharacterBus.h"
#include "Animation/LocomotionDriver.h"
#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Config/SettingsBridge.h"
#include "Input/InputObserver.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalController.h"
#include "Preview/DollPose.h"
#include "Preview/PreviewMenu.h"
#include "State/InterOp.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/TelemetryObserver.h"

#include <array>
#include <cstdint>
#include <exception>
#include <filesystem>

namespace
{
	using namespace OSF::Locomotion;

	// Interior calls and private movement layouts must be verified together.
	bool g_gameplayLayoutSupported = false;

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
		Config::IniIssues issues{};
		const bool iniLoaded = Config::RuntimeConfig::GetSingleton().LoadIni(iniPath, issues);
		if (issues.general) REX::WARN("[Config] Ignored invalid [General] values in OSF Locomotion.ini");
		if (issues.tuning) REX::WARN("[Config] Ignored invalid [Tuning] values in OSF Locomotion.ini");
		(void)Config::SettingsBridge::Install();
		const auto feel = Config::RuntimeConfig::GetSingleton().Snapshot();
		Telemetry::DiagLog::ApplySettings(feel);
		REX::INFO("[Config] {} '{}' -> Preset={} Speed={} ({:.2f}/{:.2f}/{:.2f}m/s) FP={} (stopDebounce={:.0f}ms, yawSmooth={:.0f}ms, jogTurn={:.0f}d/s, latFric={:.1f}, blendScale={:.2f}x, presetVK={:#x}) | MM={} Directional360={} Lowered360={} Combat={} Enabled={} StandingIdle={}",
			iniLoaded ? "Loaded" : "Defaulted (file not found)",
			iniPath.filename().string(),
			Config::FeelProfile::PresetName(feel.preset),
			Config::FeelProfile::SpeedProfileName(feel.speedProfile),
			feel.mover.walkSpeedMps,
			feel.mover.jogSpeedMps,
			feel.mover.sprintSpeedMps,
			Config::FeelProfile::FirstPersonModeName(feel.firstPersonMode),
			feel.stopDebounceSec * 1000.0f,
			feel.mover.yawSmoothHalfLifeSec * 1000.0f,
			feel.mover.jogTurnRateRadS * Math::kRadToDeg,
			feel.mover.lateralFrictionRate,
			feel.blendScale,
			feel.presetToggleVk,
			feel.enableMotionMatching ? "ON" : "OFF",
			feel.enableDirectional ? "ON" : "OFF",
			feel.enableLoweredWeapon360 ? "ON" : "OFF",
			feel.enableCombatLocomotion ? "ON" : "OFF",
			feel.enabled ? "ON" : "OFF",
			feel.standingIdle == Config::StandingIdle::kVanilla ? "Vanilla" : "OSF");
	}

	void OnWorldReset(const char* reason)
	{
		Telemetry::DiagLog::OnWorldReset(reason);
		Telemetry::Observer::InvalidatePlayerModelCache();
		Telemetry::ProfilerHost::OnWorldReset(reason);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		Telemetry::Observer::StopAndFlush(reason);
#endif
		Preview::DollPose::Stop();
		Animation::LocomotionDriver::GetSingleton().OnWorldReset();
		Audio::Footsteps::OnWorldReset();
		Movement::Directional::OnWorldReset();
		Input::ResetState();
		API::CharacterBus::GetSingleton().OnWorldReset();
	}

	void OnDataLoaded()
	{
		const auto plugin = PluginPath();
		State::InterOp::Initialize();
#if OSF_LOCOMOTION_PROFILING
		Telemetry::ProfilerHost::Initialize(SFSE::GetPluginVersion().string(), g_runtimeVersion);
#endif
		State::InterOp::RegisterWorldResetSinks(OnWorldReset);
		REX::INFO("[Feature] OSF Locomotion API v{} exported (OSF_RequestLocomotionAPI)", OSF_LOCOMOTION_API_VERSION_1);

		auto& driver = Animation::LocomotionDriver::GetSingleton();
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

		const bool installed = State::InstallGameplayHooks(g_gameplayLayoutSupported, databaseReady,
			Telemetry::Observer::InstallHook,
			Input::Install,
			Movement::Directional::InstallHooks);
		if (!installed) {
			REX::ERROR("[Boot] Required layout, compose, input or movement checks failed. Using vanilla movement.");
			State::InterOp::ShowHudNotice("OSF Locomotion: Startup checks failed. Using vanilla movement.");
			return;
		}

		bool audioInstalled = false;
		try {
			audioInstalled = Audio::Footsteps::InstallHook();
		} catch (const std::bad_alloc&) {
			REX::WARN("[Audio] Could not allocate the optional footstep bridge");
		}
		Audio::Footsteps::SetEnabled(audioInstalled);
		State::InterOp::MarkGameplayReady();
		Preview::Menu::Register();
		REX::INFO("[Boot] Gameplay ready. Footstep Audio Bridge {}", audioInstalled ? "INSTALLED" : "UNAVAILABLE");
	}

	void MessageCallback(SFSE::MessagingInterface::Message* msg)
	{
		try {
			switch (msg->type) {
			case SFSE::MessagingInterface::kPostLoad: {
				auto path = PluginPath();
				LoadConfiguration(path.empty() ? std::filesystem::path("Data/SFSE/Plugins/OSF Locomotion.ini") :
					path.replace_extension(".ini"));
				break;
			}
			case SFSE::MessagingInterface::kPostDataLoad:
				Config::SettingsBridge::Refresh();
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
	g_gameplayLayoutSupported = runtime == SFSE::RUNTIME_SF_1_16_244;
	if (!g_gameplayLayoutSupported) {
		REX::WARN("[Boot] Gameplay hooks disabled on {}. Private layouts and call sites require Starfield 1.16.244.0.", version);
	}

	const char* buildFlavorTag = OSF::Locomotion::Build::kDevTelemetry
		? " [DEV]"
		: (OSF::Locomotion::Build::kDiagnostic
			? " [DIAG]"
			: (OSF::Locomotion::Build::kProfiling ? " [PROFILING]" : ""));
	REX::INFO("[Boot] {} v{}{} loading on Starfield {}",
		SFSE::GetPluginName(), SFSE::GetPluginVersion().string(),
		buildFlavorTag,
		version);
#if OSF_LOCOMOTION_DIAGNOSTIC
	REX::INFO("[Boot] Diagnostic build active ({})", OSF::Locomotion::Build::kDiagnosticBuildMarker);
#endif

	// No callbacks or manual hooks have been installed if registration fails.
	const auto* messaging = SFSE::GetMessagingInterface();
	if (!messaging) {
		REX::ERROR("[Boot] SFSE messaging is unavailable");
		return false;
	}
	return messaging->RegisterListener(MessageCallback);
}
