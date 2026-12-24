#pragma once

// Engine-free ControlMap-backed action binding table for OSF Locomotion.
// Resolves MainGameplay movement & action inputs across keyboard, mouse, and gamepad
// (supporting remapped layouts like ESDF/AZERTY, custom mouse binds, and separated
// Starfield gamepad Jump [Y] vs Activate [A]) with safe fallback defaults.

#include "Movement/DirectionalMath.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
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

	[[nodiscard]] constexpr std::uint32_t ActionBit(Action action) noexcept
	{
		return 1u << static_cast<std::uint32_t>(action);
	}

	// Input events can name an action independently of its raw binding.
	[[nodiscard]] inline std::optional<Action> ParseMainGameplayAction(std::string_view name) noexcept
	{
		constexpr std::size_t kMaxName = std::string_view{ "weaponreadyreload" }.size();
		if (name.empty() || name.size() > kMaxName) return std::nullopt;
		std::array<char, kMaxName> buffer;
		for (std::size_t i = 0; i < name.size(); ++i) {
			const char c = name[i];
			buffer[i] = c >= 'A' && c <= 'Z' ? static_cast<char>(c + 'a' - 'A') : c;
		}
		const std::string_view lower{ buffer.data(), name.size() };
		if (lower == "forward") return Action::kForward;
		if (lower == "back" || lower == "backward") return Action::kBack;
		if (lower == "strafeleft" || lower == "strafe left") return Action::kStrafeLeft;
		if (lower == "straferight" || lower == "strafe right") return Action::kStrafeRight;
		if (lower == "sprint") return Action::kSprint;
		if (lower == "jump") return Action::kJump;
		if (lower == "sneak") return Action::kSneak;
		if (lower == "activate") return Action::kActivate;
		if (lower == "weaponreadyreload" || lower == "readyweapon" || lower == "ready weapon") return Action::kDraw;
		if (lower == "primaryattack" || lower == "rightattack" || lower == "fire") return Action::kPrimaryAttack;
		if (lower == "secondaryattack" || lower == "leftattack" || lower == "aim" || lower == "ironsights") return Action::kSecondaryAttack;
		if (lower == "melee" || lower == "bash" || lower == "powerattack") return Action::kMelee;
		if (lower == "altattack" || lower == "throw" || lower == "grenade") return Action::kAltAttack;
		return std::nullopt;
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

			void AddCode(std::uint32_t code) noexcept
			{
				if (code == kUnboundCode || code == 0xFFFFu || code == 0xFFFFFFFFu) {
					return;
				}
				for (std::uint8_t i = 0; i < count; ++i) {
					if (codes[i] == code) {
						return;
					}
				}
				if (count < kMaxCodesPerSlot) {
					codes[count++] = code;
				}
			}

			[[nodiscard]] bool Contains(std::uint32_t code) const noexcept
			{
				for (std::uint8_t i = 0; i < count; ++i) {
					if (codes[i] == code) {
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

			// Default XInput bindings are Y for jump and A for activate.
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
			for (auto& dev : m_slots) {
				for (auto& slot : dev) {
					slot.Clear();
				}
			}
			m_devicePopulated.fill(false);
		}

		// Registers a single ControlMap UserEventMapping record from MainGameplay.
		// Records seenInControlMap even when keyCode == 0xFF so explicitly cleared actions
		// do not fall back to stale default bindings.
		void RegisterControlMapRecord(
			BindingDevice    device,
			std::string_view eventName,
			std::uint32_t    keyCode,
			bool             isUnboundSlot = false) noexcept
		{
			const auto dIdx = static_cast<std::size_t>(device);
			if (dIdx >= kDeviceCount) {
				return;
			}
			m_devicePopulated[dIdx] = true;

			const auto act = ParseMainGameplayAction(eventName);
			if (!act) {
				return;
			}
			auto& slot = m_slots[dIdx][static_cast<std::size_t>(*act)];
			slot.seenInControlMap = true;
			if (isUnboundSlot || keyCode == kUnboundCode || keyCode == 0xFFFFu || keyCode == 0xFFFFFFFFu) {
				return;
			}
			slot.AddCode(keyCode);
			if (device == BindingDevice::kKeyboard) {
				// Mirror generic <-> left/right Win32 VK modifier codes so either event code matches cleanly.
				if (keyCode == 0xA0u || keyCode == 0xA1u) slot.AddCode(0x10u);
				else if (keyCode == 0x10u) { slot.AddCode(0xA0u); slot.AddCode(0xA1u); }
				else if (keyCode == 0xA2u || keyCode == 0xA3u) slot.AddCode(0x11u);
				else if (keyCode == 0x11u) { slot.AddCode(0xA2u); slot.AddCode(0xA3u); }
				else if (keyCode == 0xA4u || keyCode == 0xA5u) slot.AddCode(0x12u);
				else if (keyCode == 0x12u) { slot.AddCode(0xA4u); slot.AddCode(0xA5u); }
			}
		}

		// Fills any device/action missing from ControlMap with safe defaults, while respecting
		// actions that ControlMap explicitly reported (including user remaps or explicit unbinds)
		// and never letting a fallback default collide with a keyCode ControlMap already assigned
		// to another action on the same device.
		void FinalizeWithDefaults(const ActionBindingTable& defaults) noexcept
		{
			for (std::size_t d = 0; d < kDeviceCount; ++d) {
				for (std::size_t a = 0; a < kActionCount; ++a) {
					if (!m_devicePopulated[d] || !m_slots[d][a].seenInControlMap) {
						CodeSlot filtered{};
						const auto& defSlot = defaults.m_slots[d][a];
						for (std::uint8_t i = 0; i < defSlot.count; ++i) {
							const std::uint32_t code = defSlot.codes[i];
							bool claimedByControlMap = false;
							if (m_devicePopulated[d]) {
								for (std::size_t b = 0; b < kActionCount; ++b) {
									if (m_slots[d][b].seenInControlMap && m_slots[d][b].Contains(code)) {
										claimedByControlMap = true;
										break;
									}
								}
							}
							if (!claimedByControlMap) {
								filtered.AddCode(code);
							}
						}
						m_slots[d][a] = filtered;
					}
				}
			}
		}

		// Resolves which OSF Actions match an incoming ButtonEvent.
		// Prefers Starfield's translated strUserEvent when it names a MainGameplay action;
		// otherwise matches against the live ControlMap code table for (device, keyCode).
		[[nodiscard]] std::uint32_t MatchButton(
			BindingDevice    device,
			std::uint32_t    keyCode,
			std::string_view userEvent = {}) const noexcept
		{
			if (const auto named = ParseMainGameplayAction(userEvent)) {
				return ActionBit(*named);
			}
			const auto dIdx = static_cast<std::size_t>(device);
			if (dIdx >= kDeviceCount) {
				return 0u;
			}
			std::uint32_t mask = 0u;
			for (std::size_t a = 0; a < kActionCount; ++a) {
				if (m_slots[dIdx][a].Contains(keyCode)) {
					mask |= ActionBit(static_cast<Action>(a));
				}
			}
			return mask;
		}

		[[nodiscard]] const CodeSlot& Slot(BindingDevice device, Action action) const noexcept
		{
			return m_slots[static_cast<std::size_t>(device)][static_cast<std::size_t>(action)];
		}

	private:
		void AddDefault(BindingDevice device, Action action, std::uint32_t code) noexcept
		{
			auto& slot = m_slots[static_cast<std::size_t>(device)][static_cast<std::size_t>(action)];
			slot.AddCode(code);
		}

		std::array<std::array<CodeSlot, kActionCount>, kDeviceCount> m_slots{};
		std::array<bool, kDeviceCount>                               m_devicePopulated{};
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
		[[nodiscard]] bool ReleasedOrCancelled(IsDown isDown) const noexcept
		{
			if (x && y) {
				return heldVk && otherVk && !isDown(heldVk) && !isDown(otherVk);
			}
			return heldVk && (!isDown(heldVk) || (otherVk && isDown(otherVk)));
		}
	};

	struct MoveInput
	{
		float x = 0.0f;
		float y = 0.0f;
		bool  usingStick = false;
	};

	// Auto-move holds forward and leaves sideways steering to the player, as Starfield does.
	[[nodiscard]] inline MoveInput ResolveMoveInput(
		const MovementButtons& buttons, float stickX, float stickY, bool autoMove) noexcept
	{
		const bool useButtons = buttons.x || buttons.y;
		MoveInput  out{
			.x = useButtons ? static_cast<float>(buttons.x) : stickX,
			.y = useButtons ? static_cast<float>(buttons.y) : stickY,
			.usingStick = !useButtons && Movement::HasActiveMoveInput(std::hypot(stickX, stickY)),
		};
		if (autoMove) out.y = 1.0f;
		if (const float mag = std::hypot(out.x, out.y); mag > 1.0f) {
			out.x /= mag;
			out.y /= mag;
		}
		return out;
	}

	// Publish action bits and keyboard release identity from the same event batch.
	struct HeldActions
	{
		MovementButtons buttons{};
		std::uint32_t mask = 0;

		[[nodiscard]] bool IsHeld(Action action) const noexcept
		{
			return (mask & ActionBit(action)) != 0;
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
			for (auto& s : m_held) {
				s.count = 0;
			}
		}

		// Updates held state for every action bit in actionMask for the given (device, keyCode).
		// Returns true if any movement action (Forward/Back/StrafeLeft/StrafeRight) changed state.
		bool Update(BindingDevice device, std::uint32_t keyCode, std::uint32_t actionMask, bool down) noexcept
		{
			const std::uint64_t token = (static_cast<std::uint64_t>(device) << 32) | static_cast<std::uint64_t>(keyCode);
			bool moveChanged = false;
			for (std::size_t a = 0; a < kActionCount; ++a) {
				const bool inMask = (actionMask & (1u << a)) != 0u;
				auto& slot = m_held[a];
				const bool wasHeld = (slot.count > 0);
				if (down) {
					if (inMask) {
						slot.Add(token);
					}
				} else {
					// Clear the original token even if the binding changed while held.
					slot.Remove(token);
				}
				const bool isHeld = (slot.count > 0);
				if (wasHeld != isHeld && a <= static_cast<std::size_t>(Action::kStrafeRight)) {
					moveChanged = true;
				}
			}
			return moveChanged;
		}

		[[nodiscard]] bool IsHeld(Action action) const noexcept
		{
			return m_held[static_cast<std::size_t>(action)].count > 0;
		}

		[[nodiscard]] HeldActions ReadHeldActions(const ActionBindingTable& bindings) const noexcept
		{
			HeldActions result{ .buttons = ReadMovementButtons(bindings) };
			for (std::size_t i = 0; i < kActionCount; ++i) {
				const auto action = static_cast<Action>(i);
				if (IsHeld(action)) result.mask |= ActionBit(action);
			}
			return result;
		}

		[[nodiscard]] MovementButtons ReadMovementButtons(const ActionBindingTable& bindings) const noexcept
		{
			MovementButtons out{};
			out.x = static_cast<std::int8_t>(IsHeld(Action::kStrafeRight) - IsHeld(Action::kStrafeLeft));
			out.y = static_cast<std::int8_t>(IsHeld(Action::kForward) - IsHeld(Action::kBack));
			auto keyFor = [this](Action action) -> std::uint8_t {
				const auto& slot = m_held[static_cast<std::size_t>(action)];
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
				const auto& other = bindings.Slot(BindingDevice::kKeyboard, opposite[i]);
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

			void Add(std::uint64_t tok) noexcept
			{
				for (std::uint8_t i = 0; i < count; ++i) {
					if (tokens[i] == tok) return;
				}
				if (count < kMaxHeldPerAction) {
					tokens[count++] = tok;
				}
			}

			void Remove(std::uint64_t tok) noexcept
			{
				for (std::uint8_t i = 0; i < count; ++i) {
					if (tokens[i] == tok) {
						tokens[i] = tokens[count - 1];
						--count;
						return;
					}
				}
			}
		};

		std::array<HeldSlot, kActionCount> m_held{};
	};
}
