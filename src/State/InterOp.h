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
	[[nodiscard]] bool InstallGameplayHooks(bool a_layout, bool a_database,
		Compose a_compose, Input a_input, Movement a_movement)
	{
		return a_layout && a_database && a_compose() && a_input() && a_movement();
	}

	class InterOp
	{
		inline static std::atomic_bool _gameplayReady{ false };

	public:
		static bool GameplayReady() noexcept { return _gameplayReady.load(std::memory_order_acquire); }
		static void MarkGameplayReady() noexcept { _gameplayReady.store(true, std::memory_order_release); }

		static void Initialize();
		static bool IsStridePresent() noexcept;
		static bool IsOSFAnimationPresent() noexcept;
		static bool IsAerialMovementPresent() noexcept;

		// Zero-link dynamic query to OSF Animation.dll (returns empty if absent or incompatible).
		static OSFPlaybackQuery QueryOSFPlaybackOn(RE::Actor* a_actor) noexcept;
		static bool             IsOSFScenePlayingOn(RE::Actor* a_actor) noexcept;

		// Registers SaveLoadEvent + TESLoadGameEvent sinks so active captures flush cleanly.
		static void RegisterWorldResetSinks(std::function<void(const char*)> a_onReset);

		// Brief non-intrusive HUD notification.
		static void ShowHudNotice(std::string_view a_text) noexcept;

		// Queues a one-time HUD notice (e.g. startup version/database/skeleton fallback warning)
		// to be shown once the player enters live gameplay and the HUD event source is ready.
		static void QueueHudNotice(std::string_view a_text) noexcept;
		static void FlushQueuedHudNotices() noexcept;
	};
}
