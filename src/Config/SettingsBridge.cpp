#include "Config/SettingsBridge.h"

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

			if (all || a_key == "locomotion.speedProfile") {
				std::string opt;
				if (g_client.GetEnum(kModId, "locomotion.speedProfile", opt) == Status::Ok) {
					if (opt == "vanilla") {
						rt.SetSpeedProfile(SpeedProfile::kVanilla);
					} else if (opt == "fastSprint" || opt == "fastsprint" || opt == "fast_sprint") {
						rt.SetSpeedProfile(SpeedProfile::kFastSprint);
					} else if (opt == "matched" || opt == "mocap") {
						rt.SetSpeedProfile(SpeedProfile::kMatched);
					}
				}
			}

			if (all || a_key == "locomotion.feelPreset") {
				std::string opt;
				if (g_client.GetEnum(kModId, "locomotion.feelPreset", opt) == Status::Ok) {
					if (opt == "snappy") {
						rt.SetPreset(FeelPreset::kSnappy);
					} else if (opt == "responsive") {
						rt.SetPreset(FeelPreset::kResponsive);
					} else if (opt == "smooth" || opt == "weighted") {
						rt.SetPreset(FeelPreset::kSmooth);
					}
				}
			}

			if (all || a_key == "locomotion.motionMatching") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.motionMatching", &v) == Status::Ok) {
					rt.SetMotionMatchingEnabled(v);
				}
			}

			if (all || a_key == "locomotion.directional") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.directional", &v) == Status::Ok) {
					rt.SetDirectionalEnabled(v);
				}
			}

			if (all || a_key == "locomotion.loweredWeapon360") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.loweredWeapon360", &v) == Status::Ok) {
					rt.SetLoweredWeapon360Enabled(v);
				}
			}

			if (all || a_key == "locomotion.combatLocomotion") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.combatLocomotion", &v) == Status::Ok) {
					rt.SetCombatLocomotionEnabled(v);
				}
			}

			if (all || a_key == "locomotion.contextualGaze") {
				bool v = true;
				if (g_client.GetBool(kModId, "locomotion.contextualGaze", &v) == Status::Ok) {
					rt.SetContextualGazeEnabled(v);
				}
			}

			if (all || a_key == "locomotion.armCarriageDeg") {
				double v = 0.0;
				if (g_client.GetFloat(kModId, "locomotion.armCarriageDeg", &v) == Status::Ok) {
					rt.SetArmCarriageDeg(static_cast<float>(v));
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
