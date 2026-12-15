#include "Input/InputObserver.h"
#include "Input/InputBindings.h"
#include "Movement/DirectionalController.h"
#include "State/InterOp.h"
#include "Telemetry/ProfilerHost.h"
#include "Telemetry/RuntimeProfiler.h"
#include "Telemetry/TelemetryObserver.h"

#include "RE/B/BSInputEventReceiver.h"
#include "RE/B/BSInputEventUser.h"
#include "RE/C/Console.h"
#include "RE/C/ControlMap.h"
#include "RE/M/Main.h"
#include "RE/U/UI.h"
#include "REL/FHookStore.h"
#include "REL/THook.h"

namespace OSF::Locomotion::Input
{
	namespace
	{
		using PerformInputProcessing_t = void(RE::BSInputEventReceiver*, const RE::InputEvent*);
		using InputHook = REL::THookVFT<PerformInputProcessing_t>;
		std::optional<InputHook>& InputHookSlot()
		{
			(void)REL::FHookStore::GetSingleton();
			static std::optional<InputHook> hook;
			return hook;
		}

		// Verified 1.16.244 UI::BSInputEventReceiver subobject vtable (same as OSF Animation InputService).
		constexpr REL::ID        kReceiverVtbl{ 475439 };
		// Verified 1.16.244 ControlMap vtable (platform.control_map.json).
		constexpr REL::ID        kControlMapVtbl{ 469954 };
		constexpr std::ptrdiff_t kThumbstickIdOffset = 0x30;
		constexpr std::ptrdiff_t kThumbstickXOffset = 0x38;
		constexpr std::ptrdiff_t kThumbstickYOffset = 0x3C;
		constexpr std::int32_t   kLeftThumbstickId = 0x0B;

		// Diagnostic / toggle hotkey defaults (Win32 VK codes).
#if OSF_LOCOMOTION_DEV_TELEMETRY
		constexpr std::int32_t kDefaultLocoToggleVk = 0x75;   // F6
		constexpr std::int32_t kDefaultRecordToggleVk = 0x76; // F7
		constexpr std::int32_t kDefaultMarkerVk = 0x77;       // F8
		constexpr std::int32_t kDefaultPresetToggleVk = 0x77; // F8
#else
		constexpr std::int32_t kDefaultLocoToggleVk = 0;
		constexpr std::int32_t kDefaultPresetToggleVk = 0;
#endif

		std::atomic_bool          g_rawLayoutSupported{ false };
		std::atomic<MovementButtons> g_moveButtons{};
		std::atomic_bool          g_sprint{ false };
		std::atomic_bool          g_jump{ false };
		std::atomic_bool          g_crouch{ false };
		std::atomic_bool          g_activate{ false };
		std::atomic_bool          g_draw{ false };
		std::atomic_bool          g_attack{ false };
		std::atomic_bool          g_aim{ false };
		std::atomic_bool          g_melee{ false };
		std::atomic_bool          g_altAttack{ false };
		std::atomic<float>        g_stickX{ 0.0f };
		std::atomic<float>        g_stickY{ 0.0f };
		std::atomic<std::uint64_t> g_lastChangeNs{ 0 };
		std::atomic<std::uint64_t> g_lastCombatInputNs{ 0 };
		std::atomic<std::int32_t>  g_locoToggleVk{ kDefaultLocoToggleVk };
		std::atomic<std::int32_t>  g_presetToggleVk{ kDefaultPresetToggleVk };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t> g_markerId{ 0 };
		std::atomic<std::int32_t>  g_recordToggleVk{ kDefaultRecordToggleVk };
		std::atomic<std::int32_t>  g_markerVk{ kDefaultMarkerVk };
#endif

		// Main-thread owned ControlMap binding cache & held-key tracker.
		ActionBindingTable        g_bindings = ActionBindingTable::MakeDefaults();
		HeldActionTracker         g_heldTracker{};
		bool                      g_prevMenuOwned = false;
		bool                      g_loggedBindingsLoaded = false;

		std::mutex                           g_cbLock;
		std::function<void()>                g_toggleLocoCb;
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::function<void()>                g_toggleRecordCb;
		std::function<void(std::uint32_t)>   g_markerCb;
#endif
		std::function<void()>                g_togglePresetCb;

		std::uint64_t NowNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		void PublishHeldActions() noexcept
		{
			g_moveButtons.store(g_heldTracker.ReadMovementButtons(g_bindings), std::memory_order_relaxed);
			g_sprint.store(g_heldTracker.IsHeld(Action::kSprint), std::memory_order_relaxed);
			g_jump.store(g_heldTracker.IsHeld(Action::kJump), std::memory_order_relaxed);
			g_crouch.store(g_heldTracker.IsHeld(Action::kSneak), std::memory_order_relaxed);
			g_activate.store(g_heldTracker.IsHeld(Action::kActivate), std::memory_order_relaxed);
			g_draw.store(g_heldTracker.IsHeld(Action::kDraw), std::memory_order_relaxed);
			g_attack.store(g_heldTracker.IsHeld(Action::kPrimaryAttack), std::memory_order_relaxed);
			g_aim.store(g_heldTracker.IsHeld(Action::kSecondaryAttack), std::memory_order_relaxed);
			g_melee.store(g_heldTracker.IsHeld(Action::kMelee), std::memory_order_relaxed);
			g_altAttack.store(g_heldTracker.IsHeld(Action::kAltAttack), std::memory_order_relaxed);
		}

		void SyncBindingsFromControlMap() noexcept
		{
			const auto defaults = ActionBindingTable::MakeDefaults();
			if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
				g_bindings = defaults;
				return;
			}
			const auto* cm = RE::ControlMap::GetSingleton();
			if (!cm) {
				g_bindings = defaults;
				return;
			}
			const auto liveVptr = *reinterpret_cast<const std::uintptr_t*>(cm);
			const auto expectedVptr = REL::Relocation<std::uintptr_t>{ kControlMapVtbl }.address();
			if (liveVptr != expectedVptr) {
				g_bindings = defaults;
				return;
			}

			ActionBindingTable next{};
			auto ingestDevice = [&](RE::InputEvent::DeviceType a_reDev, BindingDevice a_bDev) noexcept {
				const auto mappings = cm->GetMappings(RE::UserEvents::INPUT_CONTEXT_ID::kMainGameplay, a_reDev);
				if (mappings.size() > 2048u) {
					return;
				}
				for (const auto& rec : mappings) {
					const char* rawName = rec.eventID.c_str();
					if (!rawName || rawName[0] == '\0') {
						continue;
					}
					const bool isUnbound = (rec.bindingSlot == RE::ControlMap::BindingSlot::kUnbound);
					next.RegisterControlMapRecord(a_bDev, rawName, rec.keyCode, isUnbound);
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

		void Thunk(RE::BSInputEventReceiver* a_this, const RE::InputEvent* a_queueHead)
		{
			if (!State::InterOp::GameplayReady()) {
				return (*InputHookSlot())(a_this, a_queueHead);
			}
#if OSF_LOCOMOTION_PROFILING
			Telemetry::RuntimeProfiler::ScopedTimer inputPreScope(Telemetry::PerfStage::kHookInputPerformProcessing);
#endif
			bool toggleLoco = false;
			bool togglePreset = false;
#if OSF_LOCOMOTION_DEV_TELEMETRY
			bool toggleRecord = false;
			bool bumpedMarker = false;
			std::uint32_t newMarker = 0;
#endif

			const bool menuOwns = MenuOwnsInput();
			if (menuOwns) {
				ClearHeld();
				g_prevMenuOwned = true;
			} else {
				if (g_prevMenuOwned) {
					// Resuming from Pause/Controls/Favorites: re-read ControlMap so any remaps take effect immediately!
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
				for (const auto* event = a_queueHead; event; event = event->next) {
					const auto et = event->eventType;
					if (et == RE::InputEvent::EventType::kDeviceConnect) {
						ClearHeld();
						continue;
					}
					if (et == RE::InputEvent::EventType::kThumbstick &&
						event->deviceType == RE::InputEvent::DeviceType::kGamepad) {
						if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
							continue;
						}
						const auto* bytes = reinterpret_cast<const std::byte*>(event);
						const auto  id = *reinterpret_cast<const std::int32_t*>(bytes + kThumbstickIdOffset);
						if (id == kLeftThumbstickId) {
							const float x = *reinterpret_cast<const float*>(bytes + kThumbstickXOffset);
							const float y = *reinterpret_cast<const float*>(bytes + kThumbstickYOffset);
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
						const auto locoVk = g_locoToggleVk.load(std::memory_order_relaxed);
						if (locoVk > 0 && btn->idCode == locoVk) {
							toggleLoco = true;
						}
#if OSF_LOCOMOTION_DEV_TELEMETRY
						const auto recordVk = g_recordToggleVk.load(std::memory_order_relaxed);
						if (recordVk > 0 && btn->idCode == recordVk) {
							toggleRecord = true;
						}
						const auto markerVk = g_markerVk.load(std::memory_order_relaxed);
						if (markerVk > 0 && btn->idCode == markerVk &&
						    Telemetry::TelemetryObserver::GetSingleton().IsRecording()) {
							newMarker = g_markerId.fetch_add(1, std::memory_order_relaxed) + 1;
							bumpedMarker = true;
						}
#endif
						const auto presetVk = g_presetToggleVk.load(std::memory_order_relaxed);
						if (presetVk > 0 && btn->idCode == presetVk
#if OSF_LOCOMOTION_DEV_TELEMETRY
						    && !bumpedMarker
#endif
						) {
							togglePreset = true;
						}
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

			// Strictly read-only: always forward the untouched input queue (outside plugin perf timer).
#if OSF_LOCOMOTION_PROFILING
			inputPreScope.FinishNow();
#endif
			(*InputHookSlot())(a_this, a_queueHead);

			// Keep profiler command polling outside both input timing scopes.
			Telemetry::ProfilerHost::GetSingleton().OnMainThreadFrame();

			OSF_PERF_SCOPE(Telemetry::PerfStage::kHookInputPerformProcessing);
			// Refresh the lock-free player BGSModelNode* cache once per frame on the main thread.
			Telemetry::TelemetryObserver::GetSingleton().RefreshPlayerModelCache();
			Movement::DirectionalController::GetSingleton().SyncMenuAndCameraState();

			if (toggleLoco) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_toggleLocoCb;
				}
				if (cb) cb();
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (toggleRecord) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_toggleRecordCb;
				}
				if (cb) cb();
			}
#endif
			if (togglePreset) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_togglePresetCb;
				}
				if (cb) cb();
			}
#if OSF_LOCOMOTION_DEV_TELEMETRY
			if (bumpedMarker) {
				std::function<void(std::uint32_t)> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_markerCb;
				}
				if (cb) cb(newMarker);
			}
#endif
		}

		bool VerifyUiLayout()
		{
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
			return true;
		}
	}

	InputObserver& InputObserver::GetSingleton()
	{
		static InputObserver instance;
		return instance;
	}

	void InputObserver::SetRawLayoutSupport(bool a_supported) noexcept
	{
		g_rawLayoutSupported.store(a_supported, std::memory_order_relaxed);
	}

	void InputObserver::RefreshControlMapBindings() noexcept
	{
		SyncBindingsFromControlMap();
	}

	bool InputObserver::Install()
	{
		if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			REX::WARN("[Input] Raw 1.16.244.0 layout unsupported — refusing UI::PerformInputProcessing hook");
			return false;
		}
		auto& inputHook = InputHookSlot();
		if (inputHook && inputHook->GetEnabled()) {
			return true;
		}
		if (!VerifyUiLayout()) {
			return false;
		}
		SyncBindingsFromControlMap();
		inputHook.emplace("[Input] UI::PerformInputProcessing", kReceiverVtbl, 1, &Thunk);
		if (!inputHook->Enable()) {
			inputHook.reset();
			return false;
		}
		REX::INFO("[Input] installed read-only UI::PerformInputProcessing hook (ControlMap-backed bindings{})",
			Build::kDevTelemetry ? "; dev telemetry enabled" : "");
		return true;
	}

	void InputObserver::SetToggleLocomotionCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
		g_locoToggleVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_toggleLocoCb = std::move(a_cb);
	}

	void InputObserver::SetToggleRecordCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_recordToggleVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_toggleRecordCb = std::move(a_cb);
#else
		(void)a_vkCode;
		(void)a_cb;
#endif
	}

	void InputObserver::SetMarkerCallback(std::int32_t a_vkCode, std::function<void(std::uint32_t)> a_cb)
	{
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_markerVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_markerCb = std::move(a_cb);
#else
		(void)a_vkCode;
		(void)a_cb;
#endif
	}

	void InputObserver::SetPresetToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
		g_presetToggleVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_togglePresetCb = std::move(a_cb);
	}

	Snapshot InputObserver::ReadSnapshot() const noexcept
	{
		auto buttons = g_moveButtons.load(std::memory_order_relaxed);
		float sx = g_stickX.load(std::memory_order_relaxed);
		float sy = g_stickY.load(std::memory_order_relaxed);
#if defined(OSF_LOCOMOTION_WORKBENCH) && OSF_LOCOMOTION_WORKBENCH
		// Only the private workbench DLL translates marker 4's held W into a
		// stick sweep. Starfield still provides its real keyboard speed/locks.
		if (buttons.ReleaseId() == 'W' && buttons.y == 1 && g_markerId.load(std::memory_order_relaxed) == 4 &&
		    Telemetry::TelemetryObserver::GetSingleton().IsRecording()) {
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
			.buttons = buttons,
			.usingGamepadStick = useStick,
			.sprintHeld = g_sprint.load(std::memory_order_relaxed),
			.jumpHeld = g_jump.load(std::memory_order_relaxed),
			.crouchHeld = g_crouch.load(std::memory_order_relaxed),
			.activateHeld = g_activate.load(std::memory_order_relaxed),
			.drawHeld = g_draw.load(std::memory_order_relaxed),
			.attackHeld = g_attack.load(std::memory_order_relaxed),
			.aimHeld = g_aim.load(std::memory_order_relaxed),
			.meleeHeld = g_melee.load(std::memory_order_relaxed),
			.altAttackHeld = g_altAttack.load(std::memory_order_relaxed),
			.lastChangeNs = g_lastChangeNs.load(std::memory_order_relaxed),
			.lastCombatInputNs = g_lastCombatInputNs.load(std::memory_order_relaxed),
#if OSF_LOCOMOTION_DEV_TELEMETRY
			.markerId = g_markerId.load(std::memory_order_relaxed),
#else
			.markerId = 0u,
#endif
		};
	}

	void InputObserver::ResetState() noexcept
	{
		ClearHeld();
		g_lastCombatInputNs.store(0, std::memory_order_relaxed);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_markerId.store(0, std::memory_order_relaxed);
#endif
		g_prevMenuOwned = false;
		SyncBindingsFromControlMap();
	}
}
