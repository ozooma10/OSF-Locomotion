#include "Config/SettingsBridge.h"

#include "Config/SettingsInput.h"
#include "Config/OSFSettings.h"

#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>

namespace OSF::Locomotion::Config::SettingsBridge
{
	namespace
	{
		using OSFSettings::API::Status;

		constexpr const char* kModId = "osf.locomotion";

		OSFSettings::API::Client       g_client;
		OSFSettings::API::Subscription g_subscription{ 0 };
		std::mutex                     g_refreshMutex;

		void RefreshSettings(std::string_view key)
		{
			// The SDK serializes callbacks, but the first one may race Install.
			// Readers of RuntimeConfig never wait on the provider.
			std::scoped_lock lock{ g_refreshMutex };
			if (!g_client.IsReady()) return;
			const auto read = []<class T>(const char* name, T& value) {
				if constexpr (std::is_same_v<T, std::string>) {
					return g_client.GetEnum(kModId, name, value) == Status::Ok;
				} else if constexpr (std::is_same_v<T, bool>) {
					return g_client.GetBool(kModId, name, &value) == Status::Ok;
				} else {
					return g_client.GetFloat(kModId, name, &value) == Status::Ok;
				}
			};
			const auto update = ReadSettings(key, read, [](const char* name) {
				// Install and the SDK's initial callback can both request a full sync.
				static std::set<std::string> reported;
				if (reported.emplace(name).second) {
					REX::WARN("[Config] Keeping previous value for invalid or unavailable setting '{}'", name);
				}
			});
			if (!RuntimeConfig::GetSingleton().Apply(update)) {
				REX::WARN("[Config] Rejected invalid movement settings");
			}
		}

		void OnSettingChanged(const char*, const char* key, void*) noexcept
		{
			try {
				RefreshSettings(key ? std::string_view{ key } : std::string_view{});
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
