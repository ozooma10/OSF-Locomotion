#pragma once

#include <cstdint>
#include <utility>
#include <vector>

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

	// Saves slider values from the body preview page on a worker.
	void SaveNumbers(const std::vector<std::pair<const char*, double>>& values);
	// True while the latest attempt failed.
	[[nodiscard]] bool NumbersUnsaved() noexcept;

	// The body preview opens only after Settings has closed, so one menu owns the cursor at a time.
	// Answers a waiting press of its button. False if there was none or Settings refused the answer.
	[[nodiscard]] bool AnswerPreviewButton(bool canOpen) noexcept;
}
