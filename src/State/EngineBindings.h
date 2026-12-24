#pragma once

#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::State
{
	// PlayerCamera stores untyped slots. The partial ThirdPersonState view requires
	// both a matching dynamic type and the third-person state ID.
	[[nodiscard]] inline bool IsThirdPersonState(const void* state) noexcept
	{
		if (!state) return false;
		static const auto table = RE::VTABLE::ThirdPersonState[0].address();
		return *static_cast<const std::uintptr_t*>(state) == table &&
			*reinterpret_cast<const std::uint32_t*>(static_cast<const std::byte*>(state) + 0x50) == RE::CameraState::kThirdPerson;
	}

	// PlayerControls holds forward for the player while auto-move is on. The setting outlasts a scene that takes the
	// controls away, so it only counts as a request to move when the last controls update ran. CommonLibSF has no
	// PlayerControls type. See the OSF RE module engine.player_controls.
	[[nodiscard]] inline bool IsAutoMoving() noexcept
	{
		constexpr REL::ID        kPlayerControlsId{ 938464 };
		constexpr std::ptrdiff_t kAutoMoveOffset = 0xB0;
		constexpr std::ptrdiff_t kControlsLiveOffset = 0x1D4;
		static const REL::Relocation<const std::byte* const*> singleton{ kPlayerControlsId };
		const auto* const controls = *singleton;
		return controls && controls[kAutoMoveOffset] != std::byte{} && controls[kControlsLiveOffset] != std::byte{};
	}

	// IDDB::offset terminates on a missing entry and does not bounds-check v5 IDs
	// in this pin. Use this view only for capabilities with a working fallback.
	struct OptionalBinding : private REL::IDDB
	{
		[[nodiscard]] static std::uint32_t Rva(REL::ID id) noexcept
		{
			const auto view = &OptionalBinding::get_id2offset<std::uint32_t>;
			const auto offsets = (REL::IDDB::GetSingleton()->*view)();
			return id.id() < offsets.size() ? offsets[id.id()] : 0;
		}

		[[nodiscard]] static std::uintptr_t Code(REL::ID id)
		{
			const auto offset = Rva(id);
			if (!offset) return 0;
			const auto image = REX::FModule::GetExecutingModule();
			const auto code = image.GetSection(".text");
			const auto address = image.GetBaseAddress() + offset;
			return address - code.GetAddress() < code.GetSize() ? address : 0;
		}
	};

	[[nodiscard]] inline bool TaskQueueAvailable() noexcept
	{
		namespace ids = RE::ID::BSService::TaskQueue;
		static const bool available = OptionalBinding::Rva(ids::Singleton) &&
			OptionalBinding::Rva(ids::QueueTask) && OptionalBinding::Rva(ids::Enabled) &&
			OptionalBinding::Rva(ids::DrainOwnerThreadID);
		return available;
	}
}
