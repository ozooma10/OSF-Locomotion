#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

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

	// THook handles branch sites, not displaced entry instructions. Both entries
	// below have a verified whole-instruction, position-independent prefix on .244.
	// An existing branch already owns that prefix and must remain in the chain.
	template <std::size_t Prefix, class Function>
	[[nodiscard]] bool InstallEntryHook(REL::ID id, Function modified, std::atomic<Function>& original)
	{
		static_assert(Prefix == 5 || Prefix == 6);
		const auto address = OptionalBinding::Code(id);
		if (!address) return false;

		const auto* bytes = reinterpret_cast<const std::uint8_t*>(address);
		const bool direct = bytes[0] == 0xE9;
		const bool indirect = bytes[0] == 0xFF && bytes[1] == 0x25;
		std::uintptr_t next;
		if (direct) {
			next = REL::ASM::JMP5::TARGET(address);
		} else if (indirect) {
			// JMP6::TARGET returns the address of the pointer, including for JMP14.
			const auto slot = REL::ASM::JMP6::TARGET(address);
			std::memcpy(&next, reinterpret_cast<const void*>(slot), sizeof(next));
		} else {
			auto* gateway = static_cast<std::byte*>(REL::GetTrampoline().allocate(Prefix + sizeof(REL::ASM::JMP14)));
			if (!gateway) return false;
			const REL::ASM::JMP14 resume{ address + Prefix };
			std::memcpy(gateway, bytes, Prefix);
			std::memcpy(gateway + Prefix, &resume, sizeof(resume));
			next = reinterpret_cast<std::uintptr_t>(gateway);
		}
		if (!next) return false;

		// Publish the completed gateway before another thread can enter Modified.
		original.store(reinterpret_cast<Function>(next), std::memory_order_release);
		REL::Relocation<std::uintptr_t> entry{ address };
		entry.write_jmp<5>(modified);
		if constexpr (Prefix > 5) {
			if (!direct && !indirect) entry.write_fill<5>(0x90, Prefix - 5);
		}
		return true;
	}
}
