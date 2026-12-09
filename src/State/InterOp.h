#pragma once

#include <cstdint>
#include <functional>

namespace OSF::Locomotion::State
{
	struct OSFPlaybackQuery
	{
		std::uint32_t flags = 0u;
		bool          hasDetailedFlags = false;
		bool          legacyPlaying = false;
	};

	class InterOp
	{
	public:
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
