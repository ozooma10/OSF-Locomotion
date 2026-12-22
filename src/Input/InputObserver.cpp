#include "Input/InputObserver.h"
#include "Config/SettingsBridge.h"
#include "Animation/LocomotionDriver.h"
#include <Windows.h>
#include "Config/LocomotionConfig.h"
#include "Math/LocomotionMath.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/DiagLog.h"
#include "Telemetry/MovementOverlay.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <format>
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
				static REL::THookVFT hook{ "[Input] UI::PerformInputProcessing", kReceiverVtbl, 1, Modified };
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
#if OSF_LOCOMOTION_VISUALS
			std::int32_t movementView;
			std::int32_t freezeView;
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
			std::int32_t record;
			std::int32_t marker;
			std::int32_t recent;
			std::int32_t comparePacks;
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

		struct HotkeyPresses
		{
			unsigned fallback = 0;
			bool blocked = false;
			std::uint32_t marker = 0;
#if OSF_LOCOMOTION_VISUALS
			bool cycleView = false;
			bool freezeView = false;
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
			bool toggleRecord = false;
			bool saveRecent = false;
			bool comparePacks = false;
#endif

			void Press(std::int32_t key)
			{
				if (key <= 0) return;
				if (key == g_hotkeys.locomotion) fallback |= Config::SettingsBridge::kToggle;
#if OSF_LOCOMOTION_VISUALS
				if (key == g_hotkeys.movementView) cycleView = true;
				if (key == g_hotkeys.freezeView) freezeView = true;
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (key == g_hotkeys.recent) saveRecent = true;
				if (key == g_hotkeys.record) toggleRecord = true;
				if (key == g_hotkeys.comparePacks) comparePacks = true;
				if (key == g_hotkeys.marker && Telemetry::Observer::IsRecording()) {
					marker = ++g_markerId;
				}
				// F8 marks the capture instead of changing presets while recording.
				if (marker) return;
#endif
				if (key == g_hotkeys.preset) fallback |= Config::SettingsBridge::kCycle;
			}

			[[nodiscard]] bool HasAny() const noexcept
			{
				if (fallback != 0u || marker != 0u) return true;
#if OSF_LOCOMOTION_VISUALS
				if (cycleView || freezeView) return true;
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (toggleRecord || saveRecent || comparePacks) return true;
#endif
				return false;
			}

			void Dispatch() const
			{
				Config::SettingsBridge::Dispatch(fallback, blocked, marker != 0);
#if OSF_LOCOMOTION_VISUALS
				if (cycleView && !blocked) Telemetry::MovementView::Cycle();
				if (freezeView && !blocked) Telemetry::MovementView::Freeze();
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
				if (saveRecent && !blocked) Telemetry::Observer::SaveRecent();
				if (comparePacks && !blocked) {
					const auto name = Animation::LocomotionDriver::GetSingleton().SwitchComparePacks();
					REX::INFO("[Input] Animation packs switched to {}", name);
					State::InterOp::ShowHudNotice(std::format("OSF Locomotion: Animations {}", name));
				}
				if (toggleRecord) {
					Telemetry::Observer::ToggleRecording();
				}
				if (marker && (Telemetry::Observer::IsRecording() ||
					Telemetry::RuntimeProfiler::GetSingleton().IsActive())) {
					OSF_PERF_MARK("F8-marker-#" + std::to_string(marker));
					REX::INFO("[Telemetry] Marker #{}", marker);
					State::InterOp::ShowHudNotice(std::format("OSF Locomotion: Marker #{}", marker));
				}
#endif
			}
		};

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
#if OSF_LOCOMOTION_DIAGNOSTIC
				Telemetry::DiagLog::Get().inputMenuPaused.fetch_add(1u, std::memory_order_relaxed);
#endif
				return true;
			}
			if (auto* ui = RE::UI::GetSingleton()) {
				static const auto* const consoleMenu = new RE::BSFixedString(RE::Console::MENU_NAME);
				static const auto* const favoritesMenu = new RE::BSFixedString("FavoritesMenu");
				const bool consoleOpen = ui->IsMenuOpen(*consoleMenu);
				const bool favOpen = ui->IsMenuOpen(*favoritesMenu);
				if (consoleOpen || favOpen) {
#if OSF_LOCOMOTION_DIAGNOSTIC
					if (consoleOpen) Telemetry::DiagLog::Get().inputConsoleOpen.fetch_add(1u, std::memory_order_relaxed);
					if (favOpen) Telemetry::DiagLog::Get().inputFavOpen.fetch_add(1u, std::memory_order_relaxed);
#endif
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
			keys.blocked = menuOwns;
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
					const auto now = Math::NowSteadyNs();
					if (moveChanged) {
						g_lastChangeNs.store(now, std::memory_order_relaxed);
#if OSF_LOCOMOTION_DIAGNOSTIC
						Telemetry::DiagLog::Get().inputMoveEvents.fetch_add(1u, std::memory_order_relaxed);
#endif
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
				return Original()(self, queueHead);
			}

			if (const auto* main = RE::Main::GetSingleton(); main && main->quitGame) {
				Config::SettingsBridge::Shutdown();
				return Original()(self, queueHead);
			}
			auto keys = ObserveInput(queueHead);
			// Always forward the untouched queue before acting on hotkeys.
			Original()(self, queueHead);
			Telemetry::ProfilerHost::OnMainThreadFrame();
			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookInputPerformProcessing);
			Telemetry::Observer::JoinPoseLayers();
			Telemetry::Observer::RefreshPlayerModelCache();
			Movement::Directional::SyncMenuAndCameraState();
#if OSF_LOCOMOTION_DIAGNOSTIC
			{
				auto& diag = Telemetry::DiagLog::Get();
				diag.inputTicks.fetch_add(1u, std::memory_order_relaxed);
				const auto snap = ReadSnapshot();
				diag.lastInputX.store(snap.moveX, std::memory_order_relaxed);
				diag.lastInputY.store(snap.moveY, std::memory_order_relaxed);
				diag.lastUsingPad.store(snap.usingGamepadStick, std::memory_order_relaxed);
				Telemetry::DiagLog::EmitMainThreadHeartbeat(
					Movement::Directional::ReadDiagScreenSpaceSetting(),
					Telemetry::Observer::HasCachedPlayerModel());
			}
#endif

			// Defer the Win32 GetForegroundWindow syscall until a hotkey or Settings shortcut is actually pending.
			if (keys.HasAny() || Config::SettingsBridge::HasPendingWork()) {
				if (!keys.blocked) {
					DWORD foreground{};
					keys.blocked = !::GetWindowThreadProcessId(::GetForegroundWindow(), &foreground) ||
					               foreground != ::GetCurrentProcessId();
				}
				try {
					keys.Dispatch();
				} catch (const std::exception& error) {
					REX::ERROR("[Input] Hotkey action failed: {}", error.what());
				}
			}
#if OSF_LOCOMOTION_VISUALS
			Telemetry::MovementView::Update(keys.blocked);
#endif
		}

		bool PerformInputProcessing::Install()
		{
			auto& hook = Original();
			if (hook.GetEnabled()) return true;

			const auto profile = Config::RuntimeConfig::GetSingleton().Snapshot();
			g_hotkeys = {
				.locomotion = profile.locomotionToggleVk,
				.preset = profile.presetToggleVk,
#if OSF_LOCOMOTION_VISUALS
				.movementView = profile.movementViewVk,
				.freezeView = profile.freezeViewVk,
#endif
#if OSF_LOCOMOTION_DEV_TELEMETRY
				.record = profile.recordToggleVk,
				.marker = profile.markerVk,
				.recent = profile.recentVk,
				.comparePacks = profile.comparePacksVk,
#endif
			};
			SyncBindingsFromControlMap();
			if (!hook.Init() || !hook.Enable()) {
				REX::ERROR("[Input] Could not enable {}", hook.GetName());
				return false;
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (g_hotkeys.recent) Telemetry::Observer::EnableHistory();
#endif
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
			const auto now = Math::NowSteadyNs();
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
		Config::SettingsBridge::ResetInput();
		g_resetPending.store(true);
	}
}
