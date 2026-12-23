#pragma once

// The sliders on the body preview page. Limits come from the settings they edit, and SettingsTest
// checks the labels, hints, steps and defaults against the settings menu.

#include "Config/LocomotionConfig.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace OSF::Locomotion::Preview
{
	// What the character does on the page. Each slider names the motion that shows its effect.
	enum class Motion : std::uint8_t
	{
		kStand,
		kLookAround,
		kWalk,
		kJog,
		kSprint,
		kTurns,
		kSpeedChanges,
		kSlopes,
		kCount
	};

	struct BodyControl
	{
		const char* key;
		const char* label;
		const char* hint;
		Motion      motion;
		double      min;
		double      max;
		double      step;
		double      initial;

		// Empty for arm spread, which is stored on its own.
		float Config::BodyPercentages::* percentField = nullptr;

		// These correct the posture of our clips, so Starfield's own standing idle ignores them.
		[[nodiscard]] constexpr bool FadesInVanillaIdle() const noexcept
		{
			return !percentField || percentField == &Config::BodyPercentages::suitClearance;
		}

		[[nodiscard]] float Get(const Config::Preferences& prefs) const noexcept
		{
			if (percentField) return prefs.body.*percentField;
			return prefs.liveArm.value_or(prefs.Resolve().armCarriageDeg);
		}

		void Set(Config::Preferences& prefs, float value) const noexcept
		{
			if (percentField) prefs.body.*percentField = value;
			else prefs.liveArm = value;
		}
	};

	namespace Detail
	{
		consteval BodyControl Percent(float Config::BodyPercentages::* field, const char* label, const char* hint, Motion motion)
		{
			for (const auto& setting : Config::kBodySettings) {
				if (setting.field == field) {
					return { setting.key, label, hint, motion, double(setting.min), double(setting.max), 5.0, 100.0, field };
				}
			}
			throw "unknown setting";
		}
	}

	inline constexpr std::array kBodyControls{
		BodyControl{ "locomotion.armCarriageDeg", "Arm spread",
			"Angle arms inward (negative) or outward (positive).", Motion::kWalk, -6.0, 6.0, 0.5, 0.0 },
		Detail::Percent(&Config::BodyPercentages::suitClearance, "Spacesuit arm clearance",
			"Extra arm room when wearing a visible spacesuit.", Motion::kWalk),
		Detail::Percent(&Config::BodyPercentages::turnLean, "Turn lean",
			"Sideways lean into turns.", Motion::kTurns),
		Detail::Percent(&Config::BodyPercentages::accelLean, "Start and stop lean",
			"Forward lean when speeding up and lean back when braking.", Motion::kSpeedChanges),
		Detail::Percent(&Config::BodyPercentages::weightTransfer, "Weight transfer",
			"Hip dip on footsteps, stops, and landings.", Motion::kSprint),
		Detail::Percent(&Config::BodyPercentages::slopePosture, "Slope posture",
			"Upper-body tilt to stay balanced on hills and stairs.", Motion::kSlopes),
		Detail::Percent(&Config::BodyPercentages::cameraLook, "Head tracking",
			"How much your head and chest follow the camera.", Motion::kLookAround),
	};
}
