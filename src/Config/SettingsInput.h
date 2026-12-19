#pragma once

#include "Config/LocomotionConfig.h"
#include "Config/SettingsBridge.h"

namespace OSF::Locomotion::Config
{
	// A null SDK key requests the entire schema, including a reset to defaults.
	// Copy only successful reads. Publish the six percentages together.
	template <class Read, class Reject>
	[[nodiscard]] SettingsUpdate ReadSettings(std::string_view changed, Read read, Reject reject)
	{
		SettingsUpdate update{};
		const auto selected = [changed](std::string_view key) { return changed.empty() || changed == key; };

		constexpr auto kSpeed = "locomotion.speedProfile";
		if (selected(kSpeed)) {
			std::string value;
			if (!read(kSpeed, value)) reject(kSpeed);
			else if (value == "vanilla") update.speedProfile = SpeedProfile::kVanilla;
			else if (value == "fastSprint" || value == "fastsprint" || value == "fast_sprint")
				update.speedProfile = SpeedProfile::kFastSprint;
			else if (value == "matched" || value == "mocap") update.speedProfile = SpeedProfile::kMatched;
			else reject(kSpeed);
		}

		constexpr auto kStyle = "locomotion.feelPreset";
		if (selected(kStyle)) {
			std::string value;
			if (!read(kStyle, value)) reject(kStyle);
			else if (value == "snappy") update.preset = FeelPreset::kSnappy;
			else if (value == "responsive") update.preset = FeelPreset::kResponsive;
			else if (value == "smooth" || value == "weighted") update.preset = FeelPreset::kSmooth;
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
		if (std::ranges::any_of(kBodySettings, [&](const BodySetting& setting) { return selected(setting.key); })) {
			BodyPercentages body;
			for (const auto& setting : kBodySettings) {
				double value{};
				if (!read(setting.key, value) || !setting.Accepts(value)) {
					reject(setting.key);
					return update;
				}
				body.*setting.field = static_cast<float>(value);
			}
			update.body = body;
		}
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
		case FeelPreset::kResponsive: return write(kStyle, "responsive");
		case FeelPreset::kSnappy: return write(kStyle, "snappy");
		default: return write(kStyle, "smooth");
		}
	}
}
