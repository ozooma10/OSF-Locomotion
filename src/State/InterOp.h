#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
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

	class InterOp
	{
		inline static std::atomic_bool m_gameplayReady{ false };

	public:
		static bool GameplayReady() noexcept { return m_gameplayReady.load(std::memory_order_acquire); }
		static void MarkGameplayReady() noexcept { m_gameplayReady.store(true, std::memory_order_release); }

		static void Initialize();
		static bool IsStridePresent() noexcept;
		static bool IsOSFAnimationPresent() noexcept;
		static bool IsAerialMovementPresent() noexcept;

		// Zero-link dynamic query to OSF Animation.dll (returns empty if absent or incompatible).
		static OSFPlaybackQuery QueryOSFPlaybackOn(RE::Actor* actor) noexcept;
		static bool             IsOSFScenePlayingOn(RE::Actor* actor) noexcept;

		// Registers SaveLoadEvent + TESLoadGameEvent sinks so active captures flush cleanly.
		static void RegisterWorldResetSinks(std::function<void(const char*)> onReset);

		// Brief non-intrusive HUD notification.
		static void ShowHudNotice(std::string_view text) noexcept;

		// Queues a one-time HUD notice (e.g. startup version/database/skeleton fallback warning)
		// to be shown once the player enters live gameplay and the HUD event source is ready.
		static void QueueHudNotice(std::string_view text) noexcept;
		static void FlushQueuedHudNotices() noexcept;
	};
}
