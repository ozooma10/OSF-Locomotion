#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ranges>
#include <span>

namespace OSF::Locomotion::State
{
	// Movement installs as a unit after data load. Each hook captures the
	// predecessor at its own site, including earlier plugins' direct detours.
	[[nodiscard]] inline bool InstallMovementHooks(std::span<REL::IHook* const> hooks)
	{
		std::size_t required = 0;
		for (const auto* hook : hooks) {
			// The direct sites have five bytes. On this pin THook would invoke
			// the pointer slot itself for a six-byte indirect branch.
			const auto type = hook->GetType();
			if (type == REL::EHookType::CALL6 || type == REL::EHookType::JMP6) {
				REX::ERROR("{} has an unsupported indirect branch at a five-byte call site", hook->GetName());
				return false;
			}
			required += hook->GetSizeTrampoline();
		}
		if (required > REL::GetTrampoline().free_size()) {
			REX::ERROR("[Directional] Insufficient trampoline space for movement hooks ({} bytes required)", required);
			return false;
		}
		for (auto* hook : hooks) {
			if (!hook->Init()) {
				REX::ERROR("{} initialization failed", hook->GetName());
				return false;
			}
		}

		REX::TScopeExit rollback{ [hooks]() noexcept {
			for (auto* hook : std::views::reverse(hooks)) {
				if (!hook->GetEnabled()) continue;
				// This pin's THook::Disable returns false even after restoring the call.
				(void)hook->Disable();
				if (hook->GetEnabled()) {
					REX::ERROR("{} remained enabled after rollback", hook->GetName());
				}
			}
		} };
		for (auto* hook : hooks) {
			if (!hook->Enable()) {
				REX::ERROR("{} could not be enabled, rolling back movement hooks", hook->GetName());
				return false;
			}
		}
		rollback.release();
		return true;
	}

	// THook cannot relocate a function entry. The two verified prefixes consist
	// of whole position-independent instructions on Steam 1.16.244.
	template <std::size_t Prefix, class Function>
	[[nodiscard]] bool InstallEntryHook(std::uintptr_t address, Function modified, std::atomic<Function>& original)
	{
		static_assert(Prefix == 5 || Prefix == 6);
		if (!address || !modified) return false;

		// Recognize existing jumps solely to keep their predecessor in the chain.
		const auto* bytes = reinterpret_cast<const std::uint8_t*>(address);
		const auto process = REX::W32::GetCurrentProcess();
		auto& trampoline = REL::GetTrampoline();
		if (trampoline.free_size() < sizeof(REL::ASM::JMP14)) return false;
		std::uintptr_t next;
		if (bytes[0] == 0xE9) {
			next = REL::ASM::JMP5::TARGET(address);
		} else if (bytes[0] == 0xFF && bytes[1] == 0x25) {
			// JMP6::TARGET returns the address of the pointer, including for JMP14.
			const auto slot = REL::ASM::JMP6::TARGET(address);
			std::memcpy(&next, reinterpret_cast<const void*>(slot), sizeof(next));
		} else {
			constexpr auto size = Prefix + sizeof(REL::ASM::JMP14);
			if (trampoline.free_size() < size + sizeof(REL::ASM::JMP14)) return false;
			auto* gateway = static_cast<std::byte*>(trampoline.allocate(size));
			std::memcpy(gateway, bytes, Prefix);
			REL::WriteData(gateway + Prefix, REL::ASM::JMP14{ address + Prefix });
			if (!REX::W32::FlushInstructionCache(process, gateway, size)) return false;
			next = reinterpret_cast<std::uintptr_t>(gateway);
		}
		if (!next) return false;

		// write_jmp discards the write result on this pin. Use the same REL
		// branch and checked write. The gateway skips the entire displaced prefix.
		const auto* relay = trampoline.allocate<REL::ASM::JMP14>(reinterpret_cast<std::uintptr_t>(modified));
		if (!REX::W32::FlushInstructionCache(process, relay, sizeof(*relay))) return false;
		const REL::ASM::JMP5 jump{ address, reinterpret_cast<std::uintptr_t>(relay) };
		// Publish before writing. WriteSafeData can fail while restoring protection
		// after the jump became visible, so the predecessor must remain callable.
		original.store(reinterpret_cast<Function>(next), std::memory_order_release);
		const bool written = REL::WriteSafeData(address, jump);
		return REX::W32::FlushInstructionCache(process, bytes, sizeof(jump)) && written;
	}
}
