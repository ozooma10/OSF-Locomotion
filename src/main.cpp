#include "Animation/LocomotionDriver.h"
#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/TelemetryObserver.h"

namespace
{
	constexpr REL::Version kVerifiedGameVersion{ 1, 16, 244, 0 };

	void MessageCallback(SFSE::MessagingInterface::Message* a_msg)
	{
		switch (a_msg->type) {
		case SFSE::MessagingInterface::kPostDataLoad:
			OSF::Locomotion::State::InterOp::Initialize();
			OSF::Locomotion::State::InterOp::RegisterWorldResetSinks([](const char* a_reason) {
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().InvalidatePlayerModelCache();
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().StopAndFlush(a_reason);
				OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().OnWorldReset();
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().OnWorldReset();
				OSF::Locomotion::Input::InputObserver::GetSingleton().ResetState();
			});
			REX::INFO("[Feature] Motion Database {}",
				OSF::Locomotion::Animation::LocomotionDriver::GetSingleton().LoadDefaultDatabase() ? "LOADED" : "UNAVAILABLE");
			REX::INFO("[Feature] Directional 360 Controller {}",
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().InstallHooks() ? "INSTALLED" : "UNAVAILABLE");
			REX::INFO("[Feature] Compose/Telemetry Hook {}",
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().InstallHook() ? "INSTALLED" : "UNAVAILABLE");
			break;

		case SFSE::MessagingInterface::kPostPostDataLoad: {
			auto& input = OSF::Locomotion::Input::InputObserver::GetSingleton();
			input.SetToggleDirectionalCallback([]() {
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().ToggleEnabled();
			});
			input.SetToggleLocomotionCallback([]() {
				auto& driver = OSF::Locomotion::Animation::LocomotionDriver::GetSingleton();
				const bool enable = !driver.IsEnabled();
				driver.SetEnabled(enable);
				OSF::Locomotion::Movement::DirectionalController::GetSingleton().SetEnabled(enable);

				REX::INFO("[Locomotion] Motion Matching and Built-in 360 {}", enable ? "ENABLED" : "DISABLED");
				OSF::Locomotion::State::InterOp::ShowHudNotice(enable ?
					"OSF Locomotion: Motion Matching + 360 ON (F6)" :
					"OSF Locomotion: Motion Matching + 360 OFF (F6)");
			});
			input.SetToggleRecordCallback([]() {
				OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().ToggleRecording();
			});
			input.SetMarkerCallback([](std::uint32_t a_marker) {
				if (OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().IsRecording()) {
					REX::INFO("[Telemetry] Marker #{}", a_marker);
					OSF::Locomotion::State::InterOp::ShowHudNotice("OSF Locomotion: Marker #" + std::to_string(a_marker));
				}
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
	SFSE::Init(a_sfse, { .trampoline = true, .trampolineSize = 256 });

	const auto runtime = a_sfse->RuntimeVersion();
	const bool exactVersion = (runtime == kVerifiedGameVersion);
	OSF::Locomotion::Telemetry::TelemetryObserver::GetSingleton().SetRawLayoutSupport(exactVersion);
	OSF::Locomotion::Movement::DirectionalController::GetSingleton().SetRawLayoutSupport(exactVersion);

	REX::INFO("[Boot] {} v{} loading — verified for Starfield {}, running on {}",
		SFSE::GetPluginName(), SFSE::GetPluginVersion().string(),
		kVerifiedGameVersion.string(), runtime.string());
	if (!exactVersion) {
		REX::WARN("[Boot] Game version mismatch: raw-offset camera yaw & weapon-state reads disabled");
	}

	SFSE::GetMessagingInterface()->RegisterListener(MessageCallback);
	return true;
}
