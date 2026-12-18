#pragma once

#include <atomic>
#include <cstdint>
#include <string_view>

namespace RE { class Actor; }

namespace OSF::Locomotion::State
{
	struct OSFPlaybackQuery
	{
		std::uint32_t flags = 0u;
		bool          hasDetailedFlags = false;
		bool          legacyPlaying = false;
	};

	// Install the movement hooks last. Input and compose remain pass-through until
	// the entire required set succeeds. Optional audio has its own fallback.
	template <class Compose, class Input, class Movement>
	[[nodiscard]] bool InstallGameplayHooks(bool layout, bool database,
		Compose compose, Input input, Movement movement)
	{
		return layout && database && compose() && input() && movement();
	}

	namespace InterOp
	{
		inline std::atomic_bool g_gameplayReady{ false };
		[[nodiscard]] inline bool GameplayReady() noexcept { return g_gameplayReady.load(std::memory_order_acquire); }
		inline void MarkGameplayReady() noexcept { g_gameplayReady.store(true, std::memory_order_release); }

		void Initialize();
		bool IsStridePresent() noexcept;
		bool IsOSFAnimationPresent() noexcept;

		// Zero-link dynamic query to OSF Animation.dll (returns empty if absent or incompatible).
		OSFPlaybackQuery QueryOSFPlaybackOn(RE::Actor* actor) noexcept;

		// Registers SaveLoadEvent + TESLoadGameEvent sinks so active captures flush cleanly.
		using WorldResetCallback = void (*)(const char*);
		void RegisterWorldResetSinks(WorldResetCallback onReset);

		// Brief non-intrusive HUD notification.
		void ShowHudNotice(std::string_view text) noexcept;

		// Queues a notice from compose for delivery by the game thread.
		void QueueHudNotice(std::string_view text) noexcept;
		void FlushQueuedHudNotices() noexcept;
	}
}
