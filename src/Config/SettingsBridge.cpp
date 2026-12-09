#include "Config/SettingsBridge.h"

#include "Audio/FootstepAudioBridge.h"
#include "Config/LocomotionConfig.h"
#include "Config/OSFSettings.h"

#include <mutex>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Config::SettingsBridge
{
	namespace
	{
		using OSFSettings::API::Status;

		constexpr const char* kModId = "osf.locomotion";

		OSFSettings::API::Client       g_client;
		OSFSettings::API::Subscription g_subscription{ 0 };
		std::mutex                     g_refreshMutex;

		void RefreshSettings(std::string_view a_key)
		{
			std::scoped_lock lock{ g_refreshMutex };
			if (!g_client.IsReady()) {
				return;
			}

			auto& rt = RuntimeConfig::GetSingleton();
			const bool all = a_key.empty();

			if (all || a_key == "locomotion.feelPreset") {
				std::string opt;
				if (g_client.GetEnum(kModId, "locomotion.feelPreset", opt) == Status::Ok) {
					if (opt == "smooth") {
						rt.SetPreset(FeelPreset::kSmooth);
					} else if (opt == "responsive") {
						rt.SetPreset(FeelPreset::kResponsive);
					}
				}
			}

			if (all || a_key == "locomotion.motionMatching") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.motionMatching", &v) == Status::Ok) {
					rt.SetMotionMatchingEnabled(v);
				}
			}

			if (all || a_key == "locomotion.directionalMode") {
				std::string opt;
				if (g_client.GetEnum(kModId, "locomotion.directionalMode", opt) == Status::Ok) {
					if (opt == "auto") {
						rt.SetDirectionalMode(DirectionalMode::kAuto);
					} else if (opt == "on") {
						rt.SetDirectionalMode(DirectionalMode::kEnabled);
					} else if (opt == "off") {
						rt.SetDirectionalMode(DirectionalMode::kDisabled);
					}
				}
			}

			if (all || a_key == "locomotion.combatLocomotion") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.combatLocomotion", &v) == Status::Ok) {
					rt.SetCombatLocomotionEnabled(v);
				}
			}

			if (all || a_key == "locomotion.scaleWithNativeSpeed") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.scaleWithNativeSpeed", &v) == Status::Ok) {
					rt.SetScaleWithNativeSpeed(v);
				}
			}

			if (all || a_key == "locomotion.walkSpeedMps") {
				double v = 1.70;
				if (g_client.GetFloat(kModId, "locomotion.walkSpeedMps", &v) == Status::Ok) {
					rt.SetWalkSpeedMps(static_cast<float>(v));
				}
			}

			if (all || a_key == "locomotion.armCarriageDeg") {
				double v = 0.0;
				if (g_client.GetFloat(kModId, "locomotion.armCarriageDeg", &v) == Status::Ok) {
					rt.SetArmCarriageDeg(static_cast<float>(v));
				}
			}

			if (all || a_key == "locomotion.scannerCameraFacing") {
				bool v = false;
				if (g_client.GetBool(kModId, "locomotion.scannerCameraFacing", &v) == Status::Ok) {
					rt.SetScannerCameraFacing(v);
				}
			}

			if (all || a_key == "audio.footstepBridge") {
				bool v = true;
				if (g_client.GetBool(kModId, "audio.footstepBridge", &v) == Status::Ok) {
					rt.SetFootstepAudioBridge(v);
					Audio::FootstepAudioBridge::GetSingleton().SetEnabled(v);
				}
			}

			if (all || a_key == "camera.follow") {
				bool v = false;
				if (g_client.GetBool(kModId, "camera.follow", &v) == Status::Ok) {
					rt.SetCameraFollow(v);
				}
			}

			if (all || a_key == "camera.crouchOffset") {
				bool v = false;
				if (g_client.GetBool(kModId, "camera.crouchOffset", &v) == Status::Ok) {
					rt.SetCameraCrouchOffset(v);
				}
			}

			if (all || a_key == "camera.wallEaseOut") {
				bool v = false;
				if (g_client.GetBool(kModId, "camera.wallEaseOut", &v) == Status::Ok) {
					rt.SetCameraWallEaseOut(v);
				}
			}

			if (all || a_key == "camera.framing") {
				std::string opt;
				if (g_client.GetEnum(kModId, "camera.framing", opt) == Status::Ok) {
					if (opt == "off") {
						rt.SetCameraFraming(Movement::CameraFramingPreset::kOff);
					} else if (opt == "close") {
						rt.SetCameraFraming(Movement::CameraFramingPreset::kClose);
					} else if (opt == "medium") {
						rt.SetCameraFraming(Movement::CameraFramingPreset::kMedium);
					} else if (opt == "far") {
						rt.SetCameraFraming(Movement::CameraFramingPreset::kFar);
					}
				}
			}

			if (all || a_key == "camera.framingFov") {
				bool v = false;
				if (g_client.GetBool(kModId, "camera.framingFov", &v) == Status::Ok) {
					rt.SetCameraFramingFov(v);
				}
			}

			if (all || a_key == "camera.dynamicFraming") {
				bool v = false;
				if (g_client.GetBool(kModId, "camera.dynamicFraming", &v) == Status::Ok) {
					rt.SetCameraDynamicFraming(v);
				}
			}
		}

		void OnSettingChanged(const char*, const char* a_key, void*) noexcept
		{
			try {
				RefreshSettings(a_key ? std::string_view{ a_key } : std::string_view{});
			} catch (...) {
				REX::ERROR("[Config] Failed to apply OSF Settings update");
			}
		}
	}

	bool Install()
	{
		if (!g_client.Init()) {
			REX::INFO("[Config] OSF Settings not loaded; using OSF Locomotion.ini and defaults");
			return false;
		}
		const auto status = g_client.Subscribe(kModId, &OnSettingChanged, nullptr, &g_subscription);
		if (status != Status::Ok) {
			REX::WARN("[Config] OSF Settings subscription failed (status {}); check SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json",
				static_cast<unsigned>(status));
			return false;
		}
		RefreshSettings({});
		REX::INFO("[Feature] OSF Settings connected (mod '{}')", kModId);
		return true;
	}
}
