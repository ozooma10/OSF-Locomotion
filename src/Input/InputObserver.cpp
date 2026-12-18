#include "Input/InputObserver.h"
#include "Animation/LocomotionDriver.h"
#include "Config/LocomotionConfig.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <format>
#include <optional>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Input
{
	namespace
	{
		// Capture the current UI chain only after layout and database checks succeed.
		struct PerformInputProcessing
		{
			static void Modified(RE::BSInputEventReceiver* self, const RE::InputEvent* queueHead);

			static auto& Original()
			{
				(void)REL::FHookStore::GetSingleton();
				static std::optional<REL::THookVFT<decltype(Modified)>> hook;
				return hook;
			}

			// UI's BSInputEventReceiver subobject on Steam 1.16.244.
			static constexpr auto kReceiverVtbl = RE::VTABLE::UI[5];
			static bool Install();
		};

		constexpr std::int32_t   kLeftThumbstickId = 0x0B;

		// Written once before MarkGameplayReady publishes the input hook.
		struct Hotkeys
		{
			std::int32_t locomotion;
			std::int32_t preset;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::int32_t record;
			std::int32_t marker;
#endif
		};
		Hotkeys g_hotkeys{};

		static_assert(std::atomic<HeldActions>::is_always_lock_free);
		std::atomic<HeldActions> g_heldActions{};
		std::atomic_bool g_resetPending{};
		std::atomic<float>        g_stickX{ 0.0f };
		std::atomic<float>        g_stickY{ 0.0f };
		std::atomic<std::uint64_t> g_lastChangeNs{ 0 };
		std::atomic<std::uint64_t> g_lastCombatInputNs{ 0 };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t> g_markerId{ 0 };
#endif

		// Main-thread owned ControlMap binding cache & held-key tracker.
		ActionBindingTable        g_bindings = ActionBindingTable::MakeDefaults();
		HeldActionTracker         g_heldTracker{};
		bool                      g_prevMenuOwned = false;
		bool                      g_loggedBindingsLoaded = false;

		std::string KeyName(std::int32_t vk)
		{
			if (vk >= 0x70 && vk <= 0x87) {
				return std::format("F{}", vk - 0x6F);
			}
			if ((vk >= 'A' && vk <= 'Z') || (vk >= '0' && vk <= '9')) {
				return std::string(1, static_cast<char>(vk));
			}
			return std::format("0x{:02X}", vk & 0xFF);
		}

		struct HotkeyPresses
		{
			bool toggleLoco = false;
			bool togglePreset = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			bool toggleRecord = false;
			std::uint32_t marker = 0;
#endif

			void Press(std::int32_t key)
			{
				if (key <= 0) return;
				if (key == g_hotkeys.locomotion) toggleLoco = true;
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (key == g_hotkeys.record) toggleRecord = true;
				if (key == g_hotkeys.marker && Telemetry::Observer::IsRecording()) {
					marker = ++g_markerId;
				}
				// F8 marks the capture instead of changing presets while recording.
				if (marker) return;
#endif
				if (key == g_hotkeys.preset) togglePreset = true;
			}

			void Dispatch() const
			{
				if (toggleLoco) {
					auto& driver = Animation::LocomotionDriver::GetSingleton();
					const bool enable = !driver.IsEnabled();
					driver.SetEnabled(enable);
					Movement::Directional::SetEnabled(enable);
					REX::INFO("[Locomotion] Master toggle {}", enable ? "ENABLED" : "DISABLED");
					State::InterOp::ShowHudNotice(std::format("OSF Locomotion: {} ({})",
						enable ? "ON" : "OFF", KeyName(g_hotkeys.locomotion)));
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (toggleRecord) {
					Telemetry::Observer::ToggleRecording();
				}
#endif
				if (togglePreset) {
					const auto next = Config::RuntimeConfig::GetSingleton().TogglePreset();
					const auto* name = Config::FeelProfile::PresetName(next);
					REX::INFO("[Config] Feel preset toggled -> {}", name);
					State::InterOp::ShowHudNotice(std::format("OSF Locomotion: Feel -> {} ({})", name, KeyName(g_hotkeys.preset)));
				}
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (marker && (Telemetry::Observer::IsRecording() ||
					Telemetry::RuntimeProfiler::GetSingleton().IsActive())) {
					OSF_PERF_MARK("F8-marker-#" + std::to_string(marker));
					REX::INFO("[Telemetry] Marker #{}", marker);
					State::InterOp::ShowHudNotice(std::format("OSF Locomotion: Marker #{}", marker));
				}
#endif
			}
		};

		std::uint64_t NowNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		void PublishHeldActions() noexcept
		{
			g_heldActions.store(g_heldTracker.ReadHeldActions(g_bindings));
		}

		void SyncBindingsFromControlMap() noexcept
		{
			static const auto defaults = ActionBindingTable::MakeDefaults();
			const auto* cm = RE::ControlMap::GetSingleton();
			if (!cm) {
				g_bindings = defaults;
				return;
			}
			const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(cm);
			const auto expectedVptr = REL::Relocation<std::uintptr_t>{ RE::VTABLE::ControlMap[0] }.address();
			if (liveVptr != expectedVptr) {
				g_bindings = defaults;
				return;
			}

			ActionBindingTable next{};
			auto ingestDevice = [&](RE::InputEvent::DeviceType reDev, BindingDevice bDev) noexcept {
				const auto mappings = cm->GetMappings(RE::UserEvents::INPUT_CONTEXT_ID::kMainGameplay, reDev);
				if (mappings.size() > 2048u) {
					return;
				}
				for (const auto& rec : mappings) {
					const char* rawName = rec.eventID.c_str();
					if (!rawName || rawName[0] == '\0') {
						continue;
					}
					const bool isUnbound = (rec.bindingSlot == RE::ControlMap::BindingSlot::kUnbound);
					next.RegisterControlMapRecord(bDev, rawName, rec.keyCode, isUnbound);
				}
			};
			ingestDevice(RE::InputEvent::DeviceType::kKeyboard, BindingDevice::kKeyboard);
			ingestDevice(RE::InputEvent::DeviceType::kMouse, BindingDevice::kMouse);
			ingestDevice(RE::InputEvent::DeviceType::kGamepad, BindingDevice::kGamepad);
			next.FinalizeWithDefaults(defaults);
			g_bindings = next;

			if (!g_loggedBindingsLoaded) {
				g_loggedBindingsLoaded = true;
				const auto& fwd = g_bindings.Slot(BindingDevice::kKeyboard, Action::kForward);
				const auto& padJmp = g_bindings.Slot(BindingDevice::kGamepad, Action::kJump);
				const auto& padAct = g_bindings.Slot(BindingDevice::kGamepad, Action::kActivate);
				REX::INFO("[Input] Synced live ControlMap MainGameplay bindings (KB Forward={:#x}, Pad Jump={:#x}, Pad Activate={:#x})",
					fwd.count > 0 ? fwd.codes[0] : 0xFFu,
					padJmp.count > 0 ? padJmp.codes[0] : 0xFFu,
					padAct.count > 0 ? padAct.codes[0] : 0xFFu);
			}
		}

		bool MenuOwnsInput() noexcept
		{
			if (auto* main = RE::Main::GetSingleton(); main && main->isGameMenuPaused) {
				return true;
			}
			if (auto* ui = RE::UI::GetSingleton()) {
				static const auto* const consoleMenu = new RE::BSFixedString(RE::Console::MENU_NAME);
				static const auto* const favoritesMenu = new RE::BSFixedString("FavoritesMenu");
				if (ui->IsMenuOpen(*consoleMenu) || ui->IsMenuOpen(*favoritesMenu)) {
					return true;
				}
			}
			return false;
		}

		void ClearHeld() noexcept
		{
			g_heldTracker.Clear();
			PublishHeldActions();
			g_stickX.store(0.0f, std::memory_order_relaxed);
			g_stickY.store(0.0f, std::memory_order_relaxed);
		}

		HotkeyPresses ObserveInput(const RE::InputEvent* queueHead)
		{
			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookInputPerformProcessing);
			HotkeyPresses keys;
			if (g_resetPending.load()) {
				ClearHeld();
				g_lastChangeNs.store(0, std::memory_order_relaxed);
				g_lastCombatInputNs.store(0, std::memory_order_relaxed);
#if OSF_LOCOMOTION_DEV_TELEMETRY
				g_markerId.store(0, std::memory_order_relaxed);
#endif
				g_prevMenuOwned = true;
				g_resetPending.store(false);
			}
			const bool menuOwns = MenuOwnsInput();
			if (menuOwns) {
				ClearHeld();
				g_prevMenuOwned = true;
			} else {
				if (g_prevMenuOwned) {
					// Refresh bindings after a menu may have changed them.
					SyncBindingsFromControlMap();
					g_prevMenuOwned = false;
				}
				bool moveChanged = false;
				bool combatPressed = false;
				bool anyActionUpdated = false;
				constexpr std::uint32_t kCombatActionMask =
					ActionBit(Action::kPrimaryAttack) |
					ActionBit(Action::kSecondaryAttack) |
					ActionBit(Action::kMelee) |
					ActionBit(Action::kAltAttack);
				for (const auto* event = queueHead; event; event = event->next) {
					const auto et = event->eventType;
					if (et == RE::InputEvent::EventType::kDeviceConnect) {
						ClearHeld();
						continue;
					}
					if (et == RE::InputEvent::EventType::kThumbstick &&
						event->deviceType == RE::InputEvent::DeviceType::kGamepad) {
						const auto* stick = static_cast<const RE::ThumbstickEvent*>(event);
						if (stick->idCode == kLeftThumbstickId) {
							const float x = stick->x;
							const float y = stick->y;
							const float oldX = g_stickX.exchange(x, std::memory_order_relaxed);
							const float oldY = g_stickY.exchange(y, std::memory_order_relaxed);
							if (std::abs(x - oldX) > 0.05f || std::abs(y - oldY) > 0.05f) {
								moveChanged = true;
							}
						}
						continue;
					}
					if (et != RE::InputEvent::EventType::kButton) {
						continue;
					}
					const auto* btn = static_cast<const RE::ButtonEvent*>(event);
					const bool  down = btn->value > 0.0f;
					const bool  pressEdge = down && btn->heldDownSecs == 0.0f;

					BindingDevice bDev = BindingDevice::kCount;
					if (btn->deviceType == RE::InputEvent::DeviceType::kKeyboard) {
						bDev = BindingDevice::kKeyboard;
					} else if (btn->deviceType == RE::InputEvent::DeviceType::kMouse) {
						bDev = BindingDevice::kMouse;
					} else if (btn->deviceType == RE::InputEvent::DeviceType::kGamepad) {
						bDev = BindingDevice::kGamepad;
					}

					if (bDev != BindingDevice::kCount && btn->idCode >= 0) {
						const char* rawUserEvt = btn->strUserEvent.c_str();
						const std::string_view userEvt = rawUserEvt ? std::string_view{ rawUserEvt } : std::string_view{};
						const std::uint32_t mask = g_bindings.MatchButton(
							bDev, static_cast<std::uint32_t>(btn->idCode), userEvt);
						if (mask != 0u || !down) {
							if (down && (mask & kCombatActionMask) != 0u) {
								combatPressed = true;
							}
							if (g_heldTracker.Update(bDev, static_cast<std::uint32_t>(btn->idCode), mask, down)) {
								moveChanged = true;
							}
							anyActionUpdated = true;
						}
					}

					if (btn->deviceType == RE::InputEvent::DeviceType::kKeyboard && pressEdge) {
						keys.Press(btn->idCode);
					}
				}
				if (anyActionUpdated) {
					PublishHeldActions();
				}
				if (moveChanged || combatPressed) {
					const auto now = NowNs();
					if (moveChanged) {
						g_lastChangeNs.store(now, std::memory_order_relaxed);
					}
					if (combatPressed) {
						g_lastCombatInputNs.store(now, std::memory_order_relaxed);
					}
				}
			}

			return keys;
		}

		void PerformInputProcessing::Modified(RE::BSInputEventReceiver* self, const RE::InputEvent* queueHead)
		{
			if (!State::InterOp::GameplayReady()) {
				return (*Original())(self, queueHead);
			}

			const auto keys = ObserveInput(queueHead);
			// Always forward the untouched queue before acting on hotkeys.
			(*Original())(self, queueHead);
			Telemetry::ProfilerHost::OnMainThreadFrame();
			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookInputPerformProcessing);
			Telemetry::Observer::RefreshPlayerModelCache();
			Movement::Directional::SyncMenuAndCameraState();

			try {
				keys.Dispatch();
			} catch (const std::exception& error) {
				REX::ERROR("[Input] Hotkey action failed: {}", error.what());
			}
		}

		bool PerformInputProcessing::Install()
		{
			auto& hook = Original();
			if (hook && hook->GetEnabled()) return true;

			auto* ui = RE::UI::GetSingleton();
			if (!ui) {
				REX::ERROR("[Input] RE::UI singleton is null; layout unverifiable");
				return false;
			}
			auto*      receiver = static_cast<RE::BSInputEventReceiver*>(ui);
			const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(receiver);
			const REL::Relocation<std::uintptr_t> vtbl{ kReceiverVtbl };
			if (liveVptr != vtbl.address()) {
				REX::ERROR("[Input] UI BSInputEventReceiver vptr mismatch ({:#x} != ID {} {:#x}); refusing input hook",
					liveVptr, kReceiverVtbl.id(), vtbl.address());
				return false;
			}
			const auto profile = Config::RuntimeConfig::GetSingleton().Snapshot();
			g_hotkeys = {
				.locomotion = profile.locomotionToggleVk,
				.preset = profile.presetToggleVk,
#if OSF_LOCOMOTION_DEV_TELEMETRY
				.record = profile.recordToggleVk,
				.marker = profile.markerVk,
#endif
			};
			SyncBindingsFromControlMap();
			hook.emplace("[Input] UI::PerformInputProcessing", kReceiverVtbl, 1, Modified);
			if (!hook->Init() || !hook->Enable()) {
				hook.reset();
				return false;
			}
			REX::INFO("[Input] installed read-only UI::PerformInputProcessing hook (ControlMap-backed bindings{})",
				Build::kDevTelemetry ? "; dev telemetry enabled" : "");
			return true;
		}
	}

	bool Install()
	{
		return PerformInputProcessing::Install();
	}

	Snapshot ReadSnapshot() noexcept
	{
		if (g_resetPending.load()) return {};
		auto held = g_heldActions.load();
		auto& buttons = held.buttons;
		float sx = g_stickX.load(std::memory_order_relaxed);
		float sy = g_stickY.load(std::memory_order_relaxed);
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		// Only the private workbench DLL translates marker 4's held W into a
		// stick sweep. Starfield still provides its real keyboard speed/locks.
		if (buttons.ReleaseId() == 'W' && buttons.y == 1 && g_markerId.load(std::memory_order_relaxed) == 4 &&
		    Telemetry::Observer::IsRecording()) {
			const auto start = g_lastChangeNs.load(std::memory_order_relaxed);
			const auto now = NowNs();
			const float elapsed = now > start ? static_cast<float>(now - start) * 1e-9f : 0.0f;
			buttons = {};
			sx = 0.0f;
			sy = std::clamp(std::min(elapsed, 2.6f - elapsed), 0.0f, 1.0f);
		}
#endif
		const float kbX = buttons.x;
		const float kbY = buttons.y;
		const bool  useKb = (kbX != 0.0f || kbY != 0.0f);
		const float stickMag = std::hypot(sx, sy);
		const bool  useStick = !useKb && Movement::HasActiveMoveInput(stickMag);
		float       mx = useKb ? kbX : sx;
		float       my = useKb ? kbY : sy;
		const float mag = std::hypot(mx, my);
		if (mag > 1.0f) {
			mx /= mag;
			my /= mag;
		}
		return {
			.moveX = mx,
			.moveY = my,
			.held = held,
			.usingGamepadStick = useStick,
			.lastChangeNs = g_lastChangeNs.load(std::memory_order_relaxed),
			.lastCombatInputNs = g_lastCombatInputNs.load(std::memory_order_relaxed),
#if OSF_LOCOMOTION_DEV_TELEMETRY
			.markerId = g_markerId.load(std::memory_order_relaxed),
#else
			.markerId = 0u,
#endif
		};
	}

	void ResetState() noexcept
	{
		// World events can arrive outside the input callback. Only that callback
		// may mutate the binding table, held-key tracker and menu state.
		g_resetPending.store(true);
	}
}
