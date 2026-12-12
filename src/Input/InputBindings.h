#pragma once

// Engine-free ControlMap-backed action binding table for OSF Locomotion.
// Resolves MainGameplay movement & action inputs across keyboard, mouse, and gamepad
// (supporting remapped layouts like ESDF/AZERTY, custom mouse binds, and separated
// Starfield gamepad Jump [Y] vs Activate [A]) with safe fallback defaults.

#include "Math/LocomotionMath.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace OSF::Locomotion::Input
{
	enum class Action : std::uint8_t
	{
		kForward = 0,
		kBack,
		kStrafeLeft,
		kStrafeRight,
		kSprint,
		kJump,
		kSneak,
		kActivate,
		kDraw,
		kPrimaryAttack,
		kSecondaryAttack,
		kMelee,
		kAltAttack,
		kCount
	};

	enum class BindingDevice : std::uint8_t
	{
		kKeyboard = 0,
		kMouse = 1,
		kGamepad = 2,
		kCount = 3
	};

	[[nodiscard]] constexpr std::uint32_t ActionBit(Action a_action) noexcept
	{
		return 1u << static_cast<std::uint32_t>(a_action);
	}

	// Maps a Starfield MainGameplay ControlMap/UserEvent name to an OSF Action.
	[[nodiscard]] inline bool ParseMainGameplayAction(std::string_view a_name, Action& a_out) noexcept
	{
		if (a_name.empty()) {
			return false;
		}
		const std::string lower = Math::ToLower(a_name);
		if (lower == "forward") {
			a_out = Action::kForward;
			return true;
		}
		if (lower == "back" || lower == "backward") {
			a_out = Action::kBack;
			return true;
		}
		if (lower == "strafeleft" || lower == "strafe left") {
			a_out = Action::kStrafeLeft;
			return true;
		}
		if (lower == "straferight" || lower == "strafe right") {
			a_out = Action::kStrafeRight;
			return true;
		}
		if (lower == "sprint") {
			a_out = Action::kSprint;
			return true;
		}
		if (lower == "jump") {
			a_out = Action::kJump;
			return true;
		}
		if (lower == "sneak") {
			a_out = Action::kSneak;
			return true;
		}
		if (lower == "activate") {
			a_out = Action::kActivate;
			return true;
		}
		if (lower == "weaponreadyreload" || lower == "readyweapon" || lower == "ready weapon") {
			a_out = Action::kDraw;
			return true;
		}
		if (lower == "primaryattack" || lower == "rightattack" || lower == "fire") {
			a_out = Action::kPrimaryAttack;
			return true;
		}
		if (lower == "secondaryattack" || lower == "leftattack" || lower == "aim" || lower == "ironsights") {
			a_out = Action::kSecondaryAttack;
			return true;
		}
		if (lower == "melee" || lower == "bash" || lower == "powerattack") {
			a_out = Action::kMelee;
			return true;
		}
		if (lower == "altattack" || lower == "throw" || lower == "grenade") {
			a_out = Action::kAltAttack;
			return true;
		}
		return false;
	}

	class ActionBindingTable
	{
	public:
		static constexpr std::size_t   kActionCount = static_cast<std::size_t>(Action::kCount);
		static constexpr std::size_t   kDeviceCount = static_cast<std::size_t>(BindingDevice::kCount);
		static constexpr std::size_t   kMaxCodesPerSlot = 6;
		static constexpr std::uint32_t kUnboundCode = 0xFFu;

		struct CodeSlot
		{
			std::array<std::uint32_t, kMaxCodesPerSlot> codes{};
			std::uint8_t                                count = 0;
			bool                                        seenInControlMap = false;

			void Clear() noexcept
			{
				codes.fill(0u);
				count = 0;
				seenInControlMap = false;
			}

			void AddCode(std::uint32_t a_code) noexcept
			{
				if (a_code == kUnboundCode || a_code == 0xFFFFu || a_code == 0xFFFFFFFFu) {
					return;
				}
				for (std::uint8_t i = 0; i < count; ++i) {
					if (codes[i] == a_code) {
						return;
					}
				}
				if (count < kMaxCodesPerSlot) {
					codes[count++] = a_code;
				}
			}

			[[nodiscard]] bool Contains(std::uint32_t a_code) const noexcept
			{
				for (std::uint8_t i = 0; i < count; ++i) {
					if (codes[i] == a_code) {
						return true;
					}
				}
				return false;
			}
		};

		[[nodiscard]] static ActionBindingTable MakeDefaults() noexcept
		{
			ActionBindingTable t{};
			// Keyboard defaults (Starfield Win32 VK codes)
			t.AddDefault(BindingDevice::kKeyboard, Action::kForward, 0x57u);      // W
			t.AddDefault(BindingDevice::kKeyboard, Action::kStrafeLeft, 0x41u);   // A
			t.AddDefault(BindingDevice::kKeyboard, Action::kBack, 0x53u);         // S
			t.AddDefault(BindingDevice::kKeyboard, Action::kStrafeRight, 0x44u);  // D
			t.AddDefault(BindingDevice::kKeyboard, Action::kSprint, 0x10u);       // Shift
			t.AddDefault(BindingDevice::kKeyboard, Action::kSprint, 0xA0u);       // LShift
			t.AddDefault(BindingDevice::kKeyboard, Action::kJump, 0x20u);         // Space
			t.AddDefault(BindingDevice::kKeyboard, Action::kSneak, 0x11u);        // Ctrl
			t.AddDefault(BindingDevice::kKeyboard, Action::kSneak, 0xA2u);        // LCtrl
			t.AddDefault(BindingDevice::kKeyboard, Action::kSneak, 0x43u);        // C
			t.AddDefault(BindingDevice::kKeyboard, Action::kActivate, 0x45u);     // E
			t.AddDefault(BindingDevice::kKeyboard, Action::kDraw, 0x52u);         // R
			t.AddDefault(BindingDevice::kKeyboard, Action::kMelee, 0x56u);        // V
			t.AddDefault(BindingDevice::kKeyboard, Action::kAltAttack, 0x47u);    // G

			// Mouse defaults (verified Starfield 1.16.244.0 ControlMap MainGameplay defaults)
			t.AddDefault(BindingDevice::kMouse, Action::kPrimaryAttack, 0u);      // LMB
			t.AddDefault(BindingDevice::kMouse, Action::kSecondaryAttack, 1u);    // RMB
			t.AddDefault(BindingDevice::kMouse, Action::kAltAttack, 3u);          // Mouse4

			// Gamepad defaults (Starfield XInput masks: Y=Jump, A=Activate — never conflated!)
			t.AddDefault(BindingDevice::kGamepad, Action::kSprint, 0x0040u);      // LThumb
			t.AddDefault(BindingDevice::kGamepad, Action::kJump, 0x8000u);        // Y
			t.AddDefault(BindingDevice::kGamepad, Action::kActivate, 0x1000u);    // A
			t.AddDefault(BindingDevice::kGamepad, Action::kSneak, 0x2000u);       // B
			t.AddDefault(BindingDevice::kGamepad, Action::kDraw, 0x4000u);        // X
			t.AddDefault(BindingDevice::kGamepad, Action::kPrimaryAttack, 0x000Au);   // RT
			t.AddDefault(BindingDevice::kGamepad, Action::kSecondaryAttack, 0x0009u); // LT
			t.AddDefault(BindingDevice::kGamepad, Action::kMelee, 0x0080u);           // RThumb
			t.AddDefault(BindingDevice::kGamepad, Action::kAltAttack, 0x0200u);       // RB
			return t;
		}

		void Clear() noexcept
		{
			for (auto& dev : _slots) {
				for (auto& slot : dev) {
					slot.Clear();
				}
			}
			_devicePopulated.fill(false);
		}

		// Registers a single ControlMap UserEventMapping record from MainGameplay.
		// Records seenInControlMap even when keyCode == 0xFF so explicitly cleared actions
		// do not fall back to stale default bindings.
		void RegisterControlMapRecord(
			BindingDevice    a_device,
			std::string_view a_eventName,
			std::uint32_t    a_keyCode,
			bool             a_isUnboundSlot = false) noexcept
		{
			const auto dIdx = static_cast<std::size_t>(a_device);
			if (dIdx >= kDeviceCount) {
				return;
			}
			_devicePopulated[dIdx] = true;

			Action act{};
			if (!ParseMainGameplayAction(a_eventName, act)) {
				return;
			}
			auto& slot = _slots[dIdx][static_cast<std::size_t>(act)];
			slot.seenInControlMap = true;
			if (a_isUnboundSlot || a_keyCode == kUnboundCode || a_keyCode == 0xFFFFu || a_keyCode == 0xFFFFFFFFu) {
				return;
			}
			slot.AddCode(a_keyCode);
			if (a_device == BindingDevice::kKeyboard) {
				// Mirror generic <-> left/right Win32 VK modifier codes so either event code matches cleanly.
				if (a_keyCode == 0xA0u || a_keyCode == 0xA1u) slot.AddCode(0x10u);
				else if (a_keyCode == 0x10u) { slot.AddCode(0xA0u); slot.AddCode(0xA1u); }
				else if (a_keyCode == 0xA2u || a_keyCode == 0xA3u) slot.AddCode(0x11u);
				else if (a_keyCode == 0x11u) { slot.AddCode(0xA2u); slot.AddCode(0xA3u); }
				else if (a_keyCode == 0xA4u || a_keyCode == 0xA5u) slot.AddCode(0x12u);
				else if (a_keyCode == 0x12u) { slot.AddCode(0xA4u); slot.AddCode(0xA5u); }
			}
		}

		// Fills any device/action missing from ControlMap with safe defaults, while respecting
		// actions that ControlMap explicitly reported (including user remaps or explicit unbinds)
		// and never letting a fallback default collide with a keyCode ControlMap already assigned
		// to another action on the same device.
		void FinalizeWithDefaults(const ActionBindingTable& a_defaults) noexcept
		{
			for (std::size_t d = 0; d < kDeviceCount; ++d) {
				for (std::size_t a = 0; a < kActionCount; ++a) {
					if (!_devicePopulated[d] || !_slots[d][a].seenInControlMap) {
						CodeSlot filtered{};
						const auto& defSlot = a_defaults._slots[d][a];
						for (std::uint8_t i = 0; i < defSlot.count; ++i) {
							const std::uint32_t code = defSlot.codes[i];
							bool claimedByControlMap = false;
							if (_devicePopulated[d]) {
								for (std::size_t b = 0; b < kActionCount; ++b) {
									if (_slots[d][b].seenInControlMap && _slots[d][b].Contains(code)) {
										claimedByControlMap = true;
										break;
									}
								}
							}
							if (!claimedByControlMap) {
								filtered.AddCode(code);
							}
						}
						_slots[d][a] = filtered;
					}
				}
			}
		}

		// Resolves which OSF Actions match an incoming ButtonEvent.
		// Prefers Starfield's translated strUserEvent when it names a MainGameplay action;
		// otherwise matches against the live ControlMap code table for (device, keyCode).
		[[nodiscard]] std::uint32_t MatchButton(
			BindingDevice    a_device,
			std::uint32_t    a_keyCode,
			std::string_view a_userEvent = {}) const noexcept
		{
			Action named{};
			if (!a_userEvent.empty() && ParseMainGameplayAction(a_userEvent, named)) {
				return ActionBit(named);
			}
			const auto dIdx = static_cast<std::size_t>(a_device);
			if (dIdx >= kDeviceCount) {
				return 0u;
			}
			std::uint32_t mask = 0u;
			for (std::size_t a = 0; a < kActionCount; ++a) {
				if (_slots[dIdx][a].Contains(a_keyCode)) {
					mask |= ActionBit(static_cast<Action>(a));
				}
			}
			return mask;
		}

		[[nodiscard]] const CodeSlot& Slot(BindingDevice a_device, Action a_action) const noexcept
		{
			return _slots[static_cast<std::size_t>(a_device)][static_cast<std::size_t>(a_action)];
		}

	private:
		void AddDefault(BindingDevice a_device, Action a_action, std::uint32_t a_code) noexcept
		{
			auto& slot = _slots[static_cast<std::size_t>(a_device)][static_cast<std::size_t>(a_action)];
			slot.AddCode(a_code);
		}

		std::array<std::array<CodeSlot, kActionCount>, kDeviceCount> _slots{};
		std::array<bool, kDeviceCount>                               _devicePopulated{};
	};

	// Published as one value so a filter tick can't pair a new direction with an old key.
	// For a single direction the other key is its mapped opposite. For a diagonal
	// the pair is the held vertical and horizontal keys, in that order.
	struct MovementButtons
	{
		std::int8_t x = 0;
		std::int8_t y = 0;
		std::uint8_t heldVk = 0;
		std::uint8_t otherVk = 0;

		[[nodiscard]] std::uint16_t ReleaseId() const noexcept
		{
			return x && y ? static_cast<std::uint16_t>(heldVk | (otherVk << 8)) : heldVk;
		}

		template <class IsDown>
		[[nodiscard]] bool ReleasedOrCancelled(IsDown a_isDown) const noexcept
		{
			if (x && y) {
				return heldVk && otherVk && !a_isDown(heldVk) && !a_isDown(otherVk);
			}
			return heldVk && (!a_isDown(heldVk) || (otherVk && a_isDown(otherVk)));
		}
	};

	// Tracks held physical keys per action so holding both Primary and Alternate keys
	// (or releasing an old unbound key) never glitches action held state.
	class HeldActionTracker
	{
	public:
		static constexpr std::size_t kActionCount = static_cast<std::size_t>(Action::kCount);
		static constexpr std::size_t kMaxHeldPerAction = 4;

		void Clear() noexcept
		{
			for (auto& s : _held) {
				s.count = 0;
			}
		}

		// Updates held state for every action bit in a_actionMask for the given (device, keyCode).
		// Returns true if any movement action (Forward/Back/StrafeLeft/StrafeRight) changed state.
		bool Update(BindingDevice a_device, std::uint32_t a_keyCode, std::uint32_t a_actionMask, bool a_down) noexcept
		{
			const std::uint64_t token = (static_cast<std::uint64_t>(a_device) << 32) | static_cast<std::uint64_t>(a_keyCode);
			bool moveChanged = false;
			for (std::size_t a = 0; a < kActionCount; ++a) {
				const bool inMask = (a_actionMask & (1u << a)) != 0u;
				auto& slot = _held[a];
				const bool wasHeld = (slot.count > 0);
				if (a_down) {
					if (inMask) {
						slot.Add(token);
					}
				} else {
					// On key-up, remove token even if bindings changed mid-hold so keys never stick!
					slot.Remove(token);
				}
				const bool isHeld = (slot.count > 0);
				if (wasHeld != isHeld && a <= static_cast<std::size_t>(Action::kStrafeRight)) {
					moveChanged = true;
				}
			}
			return moveChanged;
		}

		[[nodiscard]] bool IsHeld(Action a_action) const noexcept
		{
			return _held[static_cast<std::size_t>(a_action)].count > 0;
		}

		[[nodiscard]] MovementButtons ReadMovementButtons(const ActionBindingTable& a_bindings) const noexcept
		{
			MovementButtons out{};
			out.x = static_cast<std::int8_t>(IsHeld(Action::kStrafeRight) - IsHeld(Action::kStrafeLeft));
			out.y = static_cast<std::int8_t>(IsHeld(Action::kForward) - IsHeld(Action::kBack));
			auto keyFor = [this](Action action) -> std::uint8_t {
				const auto& slot = _held[static_cast<std::size_t>(action)];
				// Tokens carry the device in the high word. Only single keyboard VKs fit here.
				return slot.count == 1 && slot.tokens[0] < 0xFFu ? static_cast<std::uint8_t>(slot.tokens[0]) : 0;
			};
			if (out.x && out.y) {
				const auto vertical = keyFor(out.y > 0 ? Action::kForward : Action::kBack);
				const auto horizontal = keyFor(out.x > 0 ? Action::kStrafeRight : Action::kStrafeLeft);
				if (vertical && horizontal && vertical != horizontal) {
					out.heldVk = vertical;
					out.otherVk = horizontal;
				}
				return out;
			}
			constexpr Action opposite[]{ Action::kBack, Action::kForward, Action::kStrafeRight, Action::kStrafeLeft };
			for (std::size_t i = 0; i < 4; ++i) {
				const auto action = static_cast<Action>(i);
				if (!IsHeld(action)) continue;
				const auto vk = keyFor(action);
				if (out.heldVk || !vk) {
					out.heldVk = out.otherVk = 0;
					break;
				}
				out.heldVk = vk;
				const auto& other = a_bindings.Slot(BindingDevice::kKeyboard, opposite[i]);
				if (other.seenInControlMap && other.count == 1 && other.codes[0] < 0xFFu &&
				    other.codes[0] != out.heldVk) {
					out.otherVk = static_cast<std::uint8_t>(other.codes[0]);
				}
			}
			return out;
		}

	private:
		struct HeldSlot
		{
			std::array<std::uint64_t, kMaxHeldPerAction> tokens{};
			std::uint8_t                                 count = 0;

			void Add(std::uint64_t a_tok) noexcept
			{
				for (std::uint8_t i = 0; i < count; ++i) {
					if (tokens[i] == a_tok) return;
				}
				if (count < kMaxHeldPerAction) {
					tokens[count++] = a_tok;
				}
			}

			void Remove(std::uint64_t a_tok) noexcept
			{
				for (std::uint8_t i = 0; i < count; ++i) {
					if (tokens[i] == a_tok) {
						tokens[i] = tokens[count - 1];
						--count;
						return;
					}
				}
			}
		};

		std::array<HeldSlot, kActionCount> _held{};
	};
}
