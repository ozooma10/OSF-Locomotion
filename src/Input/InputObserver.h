#pragma once

#include <cstdint>
#include <functional>

namespace OSF::Locomotion::Input
{
	struct Snapshot
	{
		float         moveX = 0.0f;
		float         moveY = 0.0f;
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
		void SetToggleDirectionalCallback(std::function<void()> a_cb);
		void SetToggleLocomotionCallback(std::function<void()> a_cb);
		void SetToggleRecordCallback(std::function<void()> a_cb);
		void SetMarkerCallback(std::function<void(std::uint32_t)> a_cb);

		[[nodiscard]] Snapshot ReadSnapshot() const noexcept;
		void                   ResetState() noexcept;

	private:
		InputObserver() = default;
	};
}
