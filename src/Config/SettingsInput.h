#pragma once

#include "Config/LocomotionOptions.h"
#include "Config/SettingsBridge.h"

#include <string>

namespace OSF::Locomotion::Config
{
	// A null SDK key requests the entire schema, including a reset to defaults.
	// Copy only successful reads. Publish each numeric group as a unit.
	template <class Read, class Reject>
	[[nodiscard]] SettingsUpdate ReadSettings(std::string_view changed, Read read, Reject reject)
	{
		SettingsUpdate update{};
		const auto selected = [changed](std::string_view key) { return changed.empty() || changed == key; };

		constexpr auto kSpeed = "locomotion.speedProfile";
		if (selected(kSpeed)) {
			std::string value;
			if (!read(kSpeed, value)) reject(kSpeed);
			else if (value == "custom") update.speedProfile = SpeedProfile::kCustom;
			else if (value == "vanilla") update.speedProfile = SpeedProfile::kVanilla;
			else if (value == "fastSprint") update.speedProfile = SpeedProfile::kFastSprint;
			else if (value == "matched") update.speedProfile = SpeedProfile::kMatched;
			else reject(kSpeed);
		}

		constexpr auto kFirstPerson = "locomotion.firstPersonMovement";
		if (selected(kFirstPerson)) {
			std::string value;
			if (!read(kFirstPerson, value)) reject(kFirstPerson);
			else if (value == "vanilla") update.firstPersonMode = FirstPersonMode::kVanilla;
			else if (value == "adaptive") update.firstPersonMode = FirstPersonMode::kAdaptive;
			else reject(kFirstPerson);
		}

		constexpr auto kIdle = "locomotion.standingIdle";
		if (selected(kIdle)) {
			std::string value;
			if (!read(kIdle, value)) reject(kIdle);
			else if (value == "vanilla") update.standingIdle = StandingIdle::kVanilla;
			else if (value == "osf") update.standingIdle = StandingIdle::kOsf;
			else reject(kIdle);
		}

		constexpr auto kStyle = "locomotion.feelPreset";
		if (selected(kStyle)) {
			std::string value;
			if (!read(kStyle, value)) reject(kStyle);
			else if (value == "snappy") update.preset = FeelPreset::kSnappy;
			else if (value == "natural") update.preset = FeelPreset::kNatural;
			else if (value == "weighted") update.preset = FeelPreset::kWeighted;
			else reject(kStyle);
		}

		const auto flag = [&](const char* key, std::optional<bool>& option) {
			if (!selected(key)) return;
			bool value{};
			if (read(key, value)) option = value;
			else reject(key);
		};
		flag("locomotion.enabled", update.enabled);
		flag("locomotion.motionMatching", update.motionMatching);
		flag("locomotion.directional", update.directional);
		flag("locomotion.loweredWeapon360", update.loweredWeapon360);
		flag("locomotion.combatLocomotion", update.combatLocomotion);

		constexpr auto kArm = "locomotion.armCarriageDeg";
		if (selected(kArm)) {
			double value{};
			if (read(kArm, value) && SettingsUpdate::ValidArm(value)) update.armCarriageDeg = value;
			else reject(kArm);
		}
		flag("locomotion.jumpAnimations", update.jumpAnimations);
		flag("locomotion.wallBracing", update.wallBracing);
		flag("locomotion.detailedLogging", update.detailedLogging);
		const auto group = [&]<class T>(const auto& settings, std::optional<T>& result, bool force = false) {
			if (!force && !std::ranges::any_of(settings, [&](const auto& setting) { return selected(setting.key); })) return;
			T values{};
			for (const auto& setting : settings) {
				double value{};
				if (!read(setting.key, value) || !setting.Accepts(value)) {
					reject(setting.key);
					return;
				}
				values.*setting.field = static_cast<float>(value);
			}
			result = values;
		};
		group(kBodySettings, update.body);
		group(kMovementSettings, update.movement);
		group(kSpeedSettings, update.customSpeeds, update.speedProfile == SpeedProfile::kCustom);
		if (update.speedProfile == SpeedProfile::kCustom && !update.customSpeeds) update.speedProfile.reset();
		return update;
	}

	// Read from the provider before computing the next value. The prior write
	// may already be saved while its notification is still queued.
	template <class Read, class Write>
	[[nodiscard]] bool SaveShortcut(SettingsBridge::Action action, Read read, Write write)
	{
		if (action == SettingsBridge::kToggle) {
			constexpr auto kEnabled = "locomotion.enabled";
			bool enabled{};
			return read(kEnabled, enabled) && write(kEnabled, !enabled);
		}
		constexpr auto kStyle = "locomotion.feelPreset";
		const auto current = ReadSettings(kStyle, read, [](const char*) {});
		if (!current.preset) return false;
		switch (NextPreset(*current.preset)) {
		case FeelPreset::kNatural: return write(kStyle, "natural");
		case FeelPreset::kSnappy: return write(kStyle, "snappy");
		default: return write(kStyle, "weighted");
		}
	}
}
