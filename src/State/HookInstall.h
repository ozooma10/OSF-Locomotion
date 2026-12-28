#pragma once

#include <cstddef>
#include <ranges>
#include <span>

namespace OSF::Locomotion::State
{
	// Movement installs as a unit at plugin load. Each hook captures the
	// predecessor at its own site, including earlier plugins' detours.
	[[nodiscard]] inline bool InstallMovementHooks(std::span<REL::IHook* const> hooks, bool (*installEntries)() = nullptr)
	{
		std::size_t required = 0;
		for (const auto* hook : hooks) {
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
		// Entry hooks have no Disable. Commit them last, while the other sites can still roll back.
		if (installEntries && !installEntries()) return false;
		rollback.release();
		return true;
	}
}
