#pragma once

#include <cstdint>

namespace OSF::Locomotion::Config::SettingsBridge
{
	enum Action : std::uint8_t
	{
		kToggle = 1,
		kCycle = 2,
	};

	// Regular Settings hotkeys own their actions even when unbound.
	[[nodiscard]] constexpr unsigned ResolveActions(unsigned registered, unsigned provider,
		unsigned fallback, bool blocked, bool marker) noexcept
	{
		if (blocked) return 0;
		return ((provider & registered) | (fallback & ~registered)) & (marker ? kToggle : kToggle | kCycle);
	}

	bool Install();
	void Refresh();
	void Shutdown() noexcept;
	void ResetInput() noexcept;
	[[nodiscard]] bool HasPendingWork() noexcept;
	void Dispatch(unsigned fallback, bool blocked, bool marker);
}
