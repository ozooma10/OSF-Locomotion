#pragma once

#include <cstdint>
#include <functional>

namespace OSF::Locomotion::Input
{
	struct Snapshot
	{
		float         moveX = 0.0f;
		float         moveY = 0.0f;
		bool          usingGamepadStick = false;
		bool          sprintHeld = false;
		bool          jumpHeld = false;
		bool          crouchHeld = false;
		bool          activateHeld = false;
		bool          drawHeld = false;
		std::uint64_t lastChangeNs = 0;
		std::uint32_t markerId = 0;
	};

	class InputObserver
	{
	public:
		static InputObserver& GetSingleton();

		bool Install();
		void SetToggleLocomotionCallback(std::int32_t a_vkCode, std::function<void()> a_cb);
		void SetToggleRecordCallback(std::int32_t a_vkCode, std::function<void()> a_cb);
		void SetMarkerCallback(std::int32_t a_vkCode, std::function<void(std::uint32_t)> a_cb);
		void SetPresetToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb);
		void SetFootstepToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb);
		void SetFramingToggleCallback(std::int32_t a_vkCode, std::function<void()> a_cb);
		void SetShoulderSwapCallback(std::int32_t a_vkCode, std::function<void()> a_cb);

		void SetRawLayoutSupport(bool a_supported) noexcept;
		void RefreshControlMapBindings() noexcept;
		[[nodiscard]] Snapshot ReadSnapshot() const noexcept;
		void                   ResetState() noexcept;

	private:
		InputObserver() = default;
	};
}
