#include "Input/InputObserver.h"
#include "Movement/DirectionalController.h"
#include "Telemetry/TelemetryObserver.h"

#include "RE/B/BSInputEventReceiver.h"
#include "RE/B/BSInputEventUser.h"
#include "RE/C/Console.h"
#include "RE/M/Main.h"
#include "RE/U/UI.h"
#include "REL/THook.h"

namespace OSF::Locomotion::Input
{
	namespace
	{
		using PerformInputProcessing_t = void(RE::BSInputEventReceiver*, const RE::InputEvent*);
		std::optional<REL::THookVFT<PerformInputProcessing_t>> g_inputHook;

		// Verified 1.16.244 UI::BSInputEventReceiver subobject vtable (same as OSF Animation InputService).
		constexpr REL::ID        kReceiverVtbl{ 475439 };
		constexpr std::ptrdiff_t kThumbstickIdOffset = 0x30;
		constexpr std::ptrdiff_t kThumbstickXOffset = 0x38;
		constexpr std::ptrdiff_t kThumbstickYOffset = 0x3C;
		constexpr std::int32_t   kLeftThumbstickId = 0x0B;

		// Win32 virtual keys (Starfield keyboard ButtonEvent::idCode uses VK codes).
		constexpr std::int32_t kVkW = 0x57;
		constexpr std::int32_t kVkA = 0x41;
		constexpr std::int32_t kVkS = 0x53;
		constexpr std::int32_t kVkD = 0x44;
		constexpr std::int32_t kVkShift = 0x10;
		constexpr std::int32_t kVkLShift = 0xA0;
		constexpr std::int32_t kVkSpace = 0x20;
		constexpr std::int32_t kVkCtrl = 0x11;
		constexpr std::int32_t kVkLCtrl = 0xA2;
		constexpr std::int32_t kVkC = 0x43;
		constexpr std::int32_t kVkE = 0x45;
		constexpr std::int32_t kVkR = 0x52;
		constexpr std::int32_t kVkF6 = 0x75;
		constexpr std::int32_t kVkF7 = 0x76;
		constexpr std::int32_t kVkF8 = 0x77;
		constexpr std::int32_t kVkF10 = 0x79;
		constexpr std::int32_t kVkF11 = 0x7A;

		// Gamepad button masks (XInput masks reported by Starfield ButtonEvent::idCode).
		constexpr std::int32_t kPadLThumb = 0x0040;   // sprint
		constexpr std::int32_t kPadA = 0x1000;        // jump / activate
		constexpr std::int32_t kPadB = 0x2000;        // crouch
		constexpr std::int32_t kPadX = 0x4000;        // draw / reload

		std::atomic_bool          g_keyW{ false };
		std::atomic_bool          g_keyA{ false };
		std::atomic_bool          g_keyS{ false };
		std::atomic_bool          g_keyD{ false };
		std::atomic_bool          g_sprint{ false };
		std::atomic_bool          g_jump{ false };
		std::atomic_bool          g_crouch{ false };
		std::atomic_bool          g_activate{ false };
		std::atomic_bool          g_draw{ false };
		std::atomic<float>        g_stickX{ 0.0f };
		std::atomic<float>        g_stickY{ 0.0f };
		std::atomic<std::uint64_t> g_lastChangeNs{ 0 };
		std::atomic<std::uint32_t> g_markerId{ 0 };
		std::atomic<std::int32_t>  g_presetToggleVk{ kVkF8 };
		std::atomic<std::int32_t>  g_footstepToggleVk{ kVkF10 };
		std::atomic<std::int32_t>  g_framingToggleVk{ kVkF11 };
		std::atomic<std::int32_t>  g_shoulderSwapVk{ 0x48 };  // H key (unbound on foot in Starfield)

		std::mutex                           g_cbLock;
		std::function<void()>                g_toggleLocoCb;
		std::function<void()>                g_toggleRecordCb;
		std::function<void(std::uint32_t)>   g_markerCb;
		std::function<void()>                g_togglePresetCb;
		std::function<void()>                g_toggleFootstepCb;
		std::function<void()>                g_toggleFramingCb;
		std::function<void()>                g_swapShoulderCb;

		std::uint64_t NowNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		bool MenuOwnsInput() noexcept
		{
			if (auto* main = RE::Main::GetSingleton(); main && main->isGameMenuPaused) {
				return true;
			}
			if (auto* ui = RE::UI::GetSingleton()) {
				static const auto* const consoleMenu = new RE::BSFixedString(RE::Console::MENU_NAME);
				return ui->IsMenuOpen(*consoleMenu);
			}
			return false;
		}

		void ClearHeld() noexcept
		{
			g_keyW.store(false, std::memory_order_relaxed);
			g_keyA.store(false, std::memory_order_relaxed);
			g_keyS.store(false, std::memory_order_relaxed);
			g_keyD.store(false, std::memory_order_relaxed);
			g_sprint.store(false, std::memory_order_relaxed);
			g_jump.store(false, std::memory_order_relaxed);
			g_crouch.store(false, std::memory_order_relaxed);
			g_activate.store(false, std::memory_order_relaxed);
			g_draw.store(false, std::memory_order_relaxed);
			g_stickX.store(0.0f, std::memory_order_relaxed);
			g_stickY.store(0.0f, std::memory_order_relaxed);
		}

		void Thunk(RE::BSInputEventReceiver* a_this, const RE::InputEvent* a_queueHead)
		{
			bool toggleLoco = false;
			bool toggleRecord = false;
			bool bumpedMarker = false;
			bool togglePreset = false;
			bool toggleFootstep = false;
			bool toggleFraming = false;
			bool swapShoulder = false;
			std::uint32_t newMarker = 0;

			const bool menuOwns = MenuOwnsInput();
			if (menuOwns) {
				ClearHeld();
			} else {
				bool moveChanged = false;
				for (const auto* event = a_queueHead; event; event = event->next) {
					const auto et = event->eventType;
					if (et == RE::InputEvent::EventType::kDeviceConnect) {
						ClearHeld();
						continue;
					}
					if (et == RE::InputEvent::EventType::kThumbstick &&
						event->deviceType == RE::InputEvent::DeviceType::kGamepad) {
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

					if (btn->deviceType == RE::InputEvent::DeviceType::kKeyboard) {
						switch (btn->idCode) {
						case kVkW:
							if (g_keyW.exchange(down, std::memory_order_relaxed) != down) moveChanged = true;
							break;
						case kVkA:
							if (g_keyA.exchange(down, std::memory_order_relaxed) != down) moveChanged = true;
							break;
						case kVkS:
							if (g_keyS.exchange(down, std::memory_order_relaxed) != down) moveChanged = true;
							break;
						case kVkD:
							if (g_keyD.exchange(down, std::memory_order_relaxed) != down) moveChanged = true;
							break;
						case kVkShift:
						case kVkLShift:
							g_sprint.store(down, std::memory_order_relaxed);
							break;
						case kVkSpace:
							g_jump.store(down, std::memory_order_relaxed);
							break;
						case kVkCtrl:
						case kVkLCtrl:
						case kVkC:
							g_crouch.store(down, std::memory_order_relaxed);
							break;
						case kVkE:
							g_activate.store(down, std::memory_order_relaxed);
							break;
						case kVkR:
							g_draw.store(down, std::memory_order_relaxed);
							break;
						case kVkF6:
							if (pressEdge) toggleLoco = true;
							break;
						case kVkF7:
							if (pressEdge) toggleRecord = true;
							break;
						case kVkF8:
							if (pressEdge) {
								const auto presetVk = g_presetToggleVk.load(std::memory_order_relaxed);
								const bool recording = Telemetry::TelemetryObserver::GetSingleton().IsRecording();
								if (recording || presetVk != kVkF8) {
									if (recording) {
										newMarker = g_markerId.fetch_add(1, std::memory_order_relaxed) + 1;
										bumpedMarker = true;
									}
								}
							}
							break;
						default:
							break;
						}
						const auto presetVk = g_presetToggleVk.load(std::memory_order_relaxed);
						if (pressEdge && presetVk > 0 && btn->idCode == presetVk && !bumpedMarker) {
							togglePreset = true;
						}
						const auto footstepVk = g_footstepToggleVk.load(std::memory_order_relaxed);
						if (pressEdge && footstepVk > 0 && btn->idCode == footstepVk) {
							toggleFootstep = true;
						}
						const auto framingVk = g_framingToggleVk.load(std::memory_order_relaxed);
						if (pressEdge && framingVk > 0 && btn->idCode == framingVk) {
							toggleFraming = true;
						}
						const auto shoulderVk = g_shoulderSwapVk.load(std::memory_order_relaxed);
						if (pressEdge && shoulderVk > 0 && btn->idCode == shoulderVk) {
							swapShoulder = true;
						}
					} else if (btn->deviceType == RE::InputEvent::DeviceType::kGamepad) {
						switch (btn->idCode) {
						case kPadLThumb:
							g_sprint.store(down, std::memory_order_relaxed);
							break;
						case kPadA:
							g_jump.store(down, std::memory_order_relaxed);
							g_activate.store(down, std::memory_order_relaxed);
							break;
						case kPadB:
							g_crouch.store(down, std::memory_order_relaxed);
							break;
						case kPadX:
							g_draw.store(down, std::memory_order_relaxed);
							break;
						default:
							break;
						}
					}
				}
				if (moveChanged) {
					g_lastChangeNs.store(NowNs(), std::memory_order_relaxed);
				}
			}

			// Strictly read-only: always forward the untouched input queue.
			(*g_inputHook)(a_this, a_queueHead);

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
			if (toggleRecord) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_toggleRecordCb;
				}
				if (cb) cb();
			}
			if (togglePreset) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_togglePresetCb;
				}
				if (cb) cb();
			}
			if (toggleFootstep) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_toggleFootstepCb;
				}
				if (cb) cb();
			}
			if (toggleFraming) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_toggleFramingCb;
				}
				if (cb) cb();
			}
			if (swapShoulder) {
				std::function<void()> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_swapShoulderCb;
				}
				if (cb) cb();
			}
			if (bumpedMarker) {
				std::function<void(std::uint32_t)> cb;
				{
					std::scoped_lock l{ g_cbLock };
					cb = g_markerCb;
				}
				if (cb) cb(newMarker);
			}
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

	bool InputObserver::Install()
	{
		if (g_inputHook && g_inputHook->GetEnabled()) {
			return true;
		}
		if (!VerifyUiLayout()) {
			return false;
		}
		g_inputHook.emplace("[Input] UI::PerformInputProcessing", kReceiverVtbl, 1, &Thunk);
		if (!g_inputHook->Enable()) {
			return false;
		}
		REX::INFO("[Input] installed read-only UI::PerformInputProcessing hook (F6=toggle locomotion, F7=record, F8=feel preset/marker, F10=footstep audio, F11=camera framing, H=shoulder swap)");
		return true;
	}

	void InputObserver::SetToggleLocomotionCallback(std::function<void()> a_cb)
	{
		std::scoped_lock l{ g_cbLock };
		g_toggleLocoCb = std::move(a_cb);
	}

	void InputObserver::SetToggleRecordCallback(std::function<void()> a_cb)
	{
		std::scoped_lock l{ g_cbLock };
		g_toggleRecordCb = std::move(a_cb);
	}

	void InputObserver::SetMarkerCallback(std::function<void(std::uint32_t)> a_cb)
	{
		std::scoped_lock l{ g_cbLock };
		g_markerCb = std::move(a_cb);
	}

	void InputObserver::SetPresetToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
		g_presetToggleVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_togglePresetCb = std::move(a_cb);
	}

	void InputObserver::SetFootstepToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
		g_footstepToggleVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_toggleFootstepCb = std::move(a_cb);
	}

	void InputObserver::SetFramingToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
		g_framingToggleVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_toggleFramingCb = std::move(a_cb);
	}

	void InputObserver::SetShoulderSwapCallback(std::int32_t a_vkCode, std::function<void()> a_cb)
	{
		g_shoulderSwapVk.store(a_vkCode, std::memory_order_relaxed);
		std::scoped_lock l{ g_cbLock };
		g_swapShoulderCb = std::move(a_cb);
	}

	Snapshot InputObserver::ReadSnapshot() const noexcept
	{
		const float kbX = (g_keyD.load(std::memory_order_relaxed) ? 1.0f : 0.0f) -
		                  (g_keyA.load(std::memory_order_relaxed) ? 1.0f : 0.0f);
		const float kbY = (g_keyW.load(std::memory_order_relaxed) ? 1.0f : 0.0f) -
		                  (g_keyS.load(std::memory_order_relaxed) ? 1.0f : 0.0f);
		const float sx = g_stickX.load(std::memory_order_relaxed);
		const float sy = g_stickY.load(std::memory_order_relaxed);
		const bool  useKb = (kbX != 0.0f || kbY != 0.0f);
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
			.sprintHeld = g_sprint.load(std::memory_order_relaxed),
			.jumpHeld = g_jump.load(std::memory_order_relaxed),
			.crouchHeld = g_crouch.load(std::memory_order_relaxed),
			.activateHeld = g_activate.load(std::memory_order_relaxed),
			.drawHeld = g_draw.load(std::memory_order_relaxed),
			.lastChangeNs = g_lastChangeNs.load(std::memory_order_relaxed),
			.markerId = g_markerId.load(std::memory_order_relaxed),
		};
	}

	void InputObserver::ResetState() noexcept
	{
		ClearHeld();
		g_markerId.store(0, std::memory_order_relaxed);
	}
}
