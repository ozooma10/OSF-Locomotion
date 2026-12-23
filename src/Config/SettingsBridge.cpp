#include "Config/SettingsBridge.h"
#include "Config/LocomotionConfig.h"
#include "Config/OSFSettings.h"
#include "Config/SettingsInput.h"
#include "Preview/PreviewMenu.h"
#include "State/InterOp.h"
#include "Telemetry/DiagLog.h"

#include <atomic>
#include <map>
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
		constexpr auto kModId = "osf.locomotion";

		OSFSettings::API::Client g_client;
		OSFSettings::API::Subscription g_subscription{};
		std::atomic_bool g_stopped{};
		std::atomic_bool g_connected{};
		std::atomic<unsigned> g_registered{};
		std::atomic<unsigned> g_pressed{};
		std::once_flag g_registration;
		std::mutex g_publication;
		std::uint64_t g_request{};
		std::atomic_flag g_writeWarning{};
		std::atomic_bool g_writing{};
		std::atomic<unsigned> g_pendingToggle{}, g_pendingCycle{};
		std::mutex g_numbersLock;
		std::map<std::string_view, double> g_numbers;  // waiting to be saved
		std::atomic_bool g_numbersFailed{};
		std::atomic<OSFSettings::API::Invocation> g_previewButton{};

		constexpr auto kRead = []<class T>(const char* name, T& value) {
			if constexpr (std::is_same_v<T, std::string>) {
				return g_client.GetEnum(kModId, name, value) == Status::Ok;
			} else if constexpr (std::is_same_v<T, bool>) {
				return g_client.GetBool(kModId, name, &value) == Status::Ok;
			} else {
				return g_client.GetFloat(kModId, name, &value) == Status::Ok;
			}
		};

		void OnHotkey(const char*, const char* id, void*) noexcept
		{
			if (!id || g_stopped || !State::InterOp::GameplayReady()) return;
			const std::string_view action{ id };
			if (action == "toggleLocomotion") g_pressed.fetch_or(kToggle);
			if (action == "cycleStyle") g_pressed.fetch_or(kCycle);
		}

		void OnPreviewButton(OSFSettings::API::Invocation invocation, const char*, const char*, void*) noexcept
		{
			g_previewButton = invocation;
			if (!Preview::Menu::LeaveSettings()) (void)AnswerPreviewButton(false);
		}

		void RegisterActions()
		{
			const auto bind = [](const char* id, Action action) {
				const auto status = g_client.RegisterHotkey(kModId, id, OnHotkey, nullptr);
				if (status == Status::Ok) g_registered.fetch_or(action);
				else REX::WARN("[Config] Cannot register {} ({}), keeping INI key", id, static_cast<unsigned>(status));
			};
			bind("toggleLocomotion", kToggle);
			bind("cycleStyle", kCycle);
			if (const auto status = g_client.RegisterAction(kModId, "openBodyPreview", OnPreviewButton, nullptr); status != Status::Ok) {
				REX::WARN("[Config] Cannot register the body preview button ({})", static_cast<unsigned>(status));
			}
		}

		void OnChanged(const char*, const char*, void*) noexcept
		{
			try {
				// Always copy a complete set, including the initial and reset notifications.
				Refresh();
			} catch (...) {
				REX::ERROR("[Config] Failed to refresh OSF Settings");
			}
		}

		void Save(Action action)
		{
			const auto write = []<class T>(const char* key, T value) {
				if constexpr (std::is_same_v<T, bool>) {
					return g_client.SetBool(kModId, key, value) == Status::Ok;
				} else {
					return g_client.SetEnum(kModId, key, value) == Status::Ok;
				}
			};
			if (!g_client.IsReady() || !SaveShortcut(action, kRead, write)) {
				if (!g_writeWarning.test_and_set()) REX::WARN("[Config] Shortcut could not save OSF Settings, keeping current values");
				return;
			}
			Refresh();
		}

		void SavePending() noexcept
		{
			try {
				const auto drain = [](std::atomic<unsigned>& count, Action action) {
					auto remaining = count.exchange(0);
					while (remaining && !g_stopped) {
						Save(action);
						--remaining;
					}
				};
				drain(g_pendingToggle, kToggle);
				drain(g_pendingCycle, kCycle);
			} catch (...) {
				REX::ERROR("[Config] Could not process shortcut");
			}
			g_writing = false;
		}

		void SavePendingNumbers() noexcept
		{
			try {
				// One writer at a time, so an older value can never land last.
				static std::mutex writer;
				std::scoped_lock turn{ writer };
				std::map<std::string_view, double> values;
				{
					std::scoped_lock lock{ g_numbersLock };
					values.swap(g_numbers);
				}
				if (values.empty() || g_stopped) return;
				bool saved = true;
				for (const auto& [key, value] : values) {
					const auto status = g_client.SetFloat(kModId, key.data(), value);
					if (status == Status::Ok) continue;
					saved = false;
					REX::WARN("[Config] Could not save '{}' ({})", key, static_cast<unsigned>(status));
				}
				g_numbersFailed = !saved;
			} catch (...) {
				g_numbersFailed = true;
				REX::ERROR("[Config] Could not save the body preview sliders");
			}
		}
	}

	void SaveNumbers(const std::vector<std::pair<const char*, double>>& values)
	{
		if (values.empty()) return;
		const auto* tasks = SFSE::GetTaskInterface();
		if (!tasks || !g_connected || g_stopped) {
			g_numbersFailed = true;
			return;
		}
		{
			std::scoped_lock lock{ g_numbersLock };
			for (const auto& [key, value] : values) g_numbers[key] = value;
		}
		tasks->AddTask(SavePendingNumbers);
	}

	bool NumbersUnsaved() noexcept
	{
		return g_numbersFailed;
	}

	bool AnswerPreviewButton(bool canOpen) noexcept
	{
		const auto invocation = g_previewButton.exchange(0);
		return invocation && !g_stopped &&
			g_client.CompleteAction(invocation, canOpen, canOpen ? nullptr : "Load a save to use the preview.") == Status::Ok;
	}

	void Refresh()
	{
		if (g_stopped || !g_connected || !g_client.IsReady()) return;
		std::call_once(g_registration, RegisterActions);

		// Startup, a save and a notification can overlap. Only the most recent
		// full read may publish. No lock is held during SDK reads or writes.
		std::uint64_t request;
		{
			std::scoped_lock lock{ g_publication };
			request = ++g_request;
		}
		const auto update = ReadSettings({}, kRead, [](const char* name) {
			static std::set<std::string_view> reported;
			std::scoped_lock lock{ g_publication };
			if (reported.emplace(name).second) REX::WARN("[Config] Keeping previous value for '{}'", name);
		});
		std::scoped_lock lock{ g_publication };
		if (!g_stopped && request == g_request) {
			const bool applied = RuntimeConfig::GetSingleton().Apply(update);
			if (!applied) {
				REX::WARN("[Config] Rejected invalid movement settings");
			}
#if OSF_LOCOMOTION_DIAGNOSTIC
			Telemetry::DiagLog::OnSettingsApplied(RuntimeConfig::GetSingleton().Snapshot(), applied);
#endif
		}
	}

	bool Install()
	{
		if (!g_client.Init()) {
			REX::INFO("[Config] OSF Settings unavailable, using OSF Locomotion.ini and defaults");
			return false;
		}
		const auto status = g_client.Subscribe(kModId, OnChanged, nullptr, &g_subscription);
		if (status != Status::Ok) {
			REX::WARN("[Config] OSF Settings subscription failed (status {})", static_cast<unsigned>(status));
			return false;
		}
		g_connected = true;
		Refresh();
		REX::INFO("[Feature] OSF Settings connected (mod '{}')", kModId);
		return true;
	}

	void ResetInput() noexcept
	{
		g_pressed = 0;
		g_pendingToggle = 0;
		g_pendingCycle = 0;
	}

	void Shutdown() noexcept
	{
		if (g_stopped.exchange(true)) return;
		ResetInput();
		if (g_connected && g_client.Unsubscribe(g_subscription) != Status::Ok) {
			REX::WARN("[Config] OSF Settings unsubscribe failed");
		}
	}

	bool HasPendingWork() noexcept
	{
		if (g_stopped.load(std::memory_order_relaxed)) {
			return false;
		}
		return g_pressed.load(std::memory_order_relaxed) != 0u ||
		       g_pendingToggle.load(std::memory_order_relaxed) != 0u ||
		       g_pendingCycle.load(std::memory_order_relaxed) != 0u;
	}

	void Dispatch(unsigned fallback, bool blocked, bool marker)
	{
		if (g_stopped) return;
		const auto actions = ResolveActions(g_registered, g_pressed.exchange(0), fallback, blocked, marker);
		if (!g_connected) {
			if (!actions) return;
			auto& config = RuntimeConfig::GetSingleton();
			if (actions & kToggle) {
				const bool enabled = !config.Snapshot().enabled;
				if (config.Apply({ .enabled = enabled })) {
					State::InterOp::ShowHudNotice(enabled ? "OSF Locomotion: ON" : "OSF Locomotion: OFF");
				}
			}
			if (actions & kCycle) {
				const auto next = config.TogglePreset();
				State::InterOp::ShowHudNotice(std::string("OSF Locomotion: ") + FeelProfile::PresetName(next));
			}
			return;
		}

		if (actions & kToggle) ++g_pendingToggle;
		if (actions & kCycle) ++g_pendingCycle;
		if ((!g_pendingToggle && !g_pendingCycle) || g_writing.exchange(true)) return;
		try {
			if (const auto* tasks = SFSE::GetTaskInterface()) {
				tasks->AddTask(SavePending);
				return;
			}
			REX::WARN("[Config] Settings shortcut worker unavailable");
		} catch (...) {
			g_writing = false;
			throw;
		}
		ResetInput();
		g_writing = false;
	}
}
