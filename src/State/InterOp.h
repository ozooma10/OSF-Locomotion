#pragma once

#include <functional>

namespace OSF::Locomotion::State
{
	class InterOp
	{
	public:
		static void Initialize();
		static bool IsStridePresent() noexcept;
		static bool IsOSFAnimationPresent() noexcept;

		// Zero-link dynamic query to OSF Animation.dll (returns false if absent or incompatible).
		static bool IsOSFScenePlayingOn(RE::Actor* a_actor) noexcept;

		// Registers SaveLoadEvent + TESLoadGameEvent sinks so active captures flush cleanly.
		static void RegisterWorldResetSinks(std::function<void(const char*)> a_onReset);

		// Brief non-intrusive HUD notification.
		static void ShowHudNotice(std::string_view a_text) noexcept;
	};
}
