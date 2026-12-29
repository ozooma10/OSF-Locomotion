#include "Config/LocomotionConfig.h"
#include "Config/SettingsInput.h"

#include <nlohmann/json.hpp>

#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>

namespace
{
	using namespace OSF::Locomotion::Config;
	using Json = nlohmann::json;

	int g_failures = 0;

	void Check(bool ok, const char* message)
	{
		if (!ok) {
			std::cerr << "FAIL: " << message << '\n';
			++g_failures;
		}
	}

	constexpr auto kTuned =
		"[Tuning]\nArmCarriageDeg=1.5\nSlopePostureScale=0\nPelvisDynamicsScale=1.4\n"
		"TurnSmoothHalfLifeSec=.03\nJogTurnRateDegS=423\nSprintTurnRateDegS=309\n"
		"LateralFriction=8.8\nAccelRate=6.4\nBlendDurationScale=.95\nLeanHalfLifeSec=.110\n"
		"[General]\nArmCarriageDeg=-2\nPresetToggleKey=0x79\n"
		"LocomotionToggleKey=0x76\nTelemetryRecordKey=121\nTelemetryMarkerKey=0x77\n"
		"DirectionalMovement=off\nCombatLocomotion=off\nLoweredWeapon360=off\nSaberAssist=on\nMotionMatching=off\n";

	// Compare effective values, never object bytes or padding. Keep the projection
	// usable with the pre-resolver header for a direct before/after comparison.
	Json Fields(const FeelProfile& p)
	{
		const auto motion = [](const auto& m) {
			return Json::array({ m.walkSpeedMps, m.jogSpeedMps, m.sprintSpeedMps,
				m.accelRate, m.walkAccelMps2, m.maxStartAccelMps2, m.sprintAccelMps2,
				m.stopLinearDecelMps2, m.stopDragRate, m.brakeSmoothingSec,
				m.momentum.walkStop, m.momentum.jogStop, m.momentum.sprintStop, m.momentum.pivotTime,
				m.jogTurnRateRadS, m.sprintTurnRateRadS, m.yawSmoothHalfLifeSec, m.lateralFrictionRate,
				m.jogCurve ? m.jogCurve->yawSmoothHalfLifeSec : -1.f,
				m.jogCurve ? m.jogCurve->lateralFrictionRate : -1.f,
				m.straightLaunch ? m.straightLaunch->walkAccel : -1.f,
				m.straightLaunch ? m.straightLaunch->jogAccel : -1.f });
		};
		Check(motion(p.mover) == motion(p.trajectory.mover), "Predictor tracks the resolved mover");
		return Json::array({ p.preset, p.speedProfile, p.firstPersonMode, p.walkSpeedMps,
			p.enableDirectional, p.enableCombatLocomotion, p.enableLoweredWeapon360, p.enableSaberAssist, p.enableMotionMatching,
			p.locomotionToggleVk, p.presetToggleVk, p.recordToggleVk, p.markerVk, p.armCarriageDeg,
			p.stopDebounceSec, p.trajectory.startTapDebounceSec, p.mover.stopMinDecelMps2,
			p.blendScale, p.turn180SpeedScale, p.leanAndLook.leanHalfLifeSec, p.leanAndLook.lookHalfLifeSec,
			p.bodyDynamics.slopePostureScale, p.pelvisDynamicsScale, motion(p.mover) });
	}

	void Profiles(bool print)
	{
		auto& rt = RuntimeConfig::GetSingleton();
		for (const auto* ini : { "", kTuned }) {
			rt.LoadIniText(ini);
			for (const auto speed : { "Matched", "Fast Sprint", "Vanilla" }) {
				for (const auto style : { "Natural", "Weighted", "Snappy" }) {
					FeelProfile p{};
					const auto text = std::string(ini) + "[General]\nPreset=" + style + "\nSpeedProfile=" + speed;
					Check(ParseIniText(text, p), "Profile INI parses");
					const auto fields = Fields(p);
					Check(rt.Apply({ .preset = p.preset, .speedProfile = p.speedProfile }) &&
						Fields(rt.Snapshot()) == fields, "Live style and speed match fresh INI resolution");
					if (print) std::cout << fields << '\n';
				}
			}
		}
	}

	void CheckMenuConditions(const Json& schema, const Json& entries, const Json& groupFor)
	{
		const Json enabled{ { "locomotion.enabled", true } };
		const Json matching{ { "locomotion.motionMatching", true } };
		const Json directional{ { "locomotion.directional", true } };
		// A disabled Movement speed row can still hold Custom.
		auto customSpeeds = directional;
		customSpeeds["locomotion.speedProfile"] = "custom";
		auto advancedMovement = directional;
		advancedMovement["locomotion.showAdvanced"] = true;
		auto advancedBody = matching;
		advancedBody["locomotion.showAdvanced"] = true;
		Check(schema.at("groupVisibleWhen") == Json{
			{ "Animations", matching },
			{ "Advanced - Movement", advancedMovement },
			{ "Advanced - Body", advancedBody } },
			"Conditional groups require their movement modes and Show advanced tuning");
		Check(entries.at("locomotion.speedProfile").at("options").contains("custom"),
			"Custom speed condition references a published profile");
		Check(entries.at("locomotion.showAdvanced").at("default") == false,
			"Advanced tuning starts hidden");
		Check(schema.at("groups").at("Shortcuts").is_array() && schema.at("groups").at("Shortcuts").empty(),
			"Shortcuts group hosts the hotkey rows");

		const auto checkRow = [&](std::string_view key, std::string_view group,
			const Json& visibility = {}, const Json& prerequisite = {}) {
			const auto& row = entries.at(key);
			Check(groupFor.at(key).get_ref<const std::string&>() == group, "Setting belongs to the expected group");
			if (visibility.is_null()) {
				Check(!row.contains("visibleWhen"), "Master and grouped controls need no row visibility rule");
			} else {
				Check(row.at("visibleWhen") == visibility, "Row visibility matches its prerequisites");
			}
			if (prerequisite.is_null()) {
				Check(!row.contains("enabledWhen") && !row.contains("disabledHint"), "Other visible rows remain editable");
			} else {
				Check(row.at("enabledWhen") == prerequisite && !row.value("disabledHint", std::string{}).empty(),
					"Unavailable controls explain their prerequisites");
			}
		};
		checkRow("locomotion.enabled", "General");
		checkRow("locomotion.feelPreset", "General", enabled);
		checkRow("locomotion.speedProfile", "General", enabled, directional);
		for (const auto& setting : kSpeedSettings) checkRow(setting.key, "General", customSpeeds);
		checkRow("locomotion.firstPersonMovement", "General", enabled, directional);
		checkRow("locomotion.directional", "General", enabled);
		checkRow("locomotion.loweredWeapon360", "General", enabled, directional);
		checkRow("locomotion.saberAssist", "General", enabled, Json{
			{ "locomotion.directional", true }, { "locomotion.loweredWeapon360", true },
			{ "locomotion.motionMatching", true }, { "locomotion.combatLocomotion", true } });
		checkRow("locomotion.motionMatching", "General", enabled);
		checkRow("locomotion.combatLocomotion", "Animations");
		checkRow("locomotion.jumpAnimations", "Animations");
		checkRow("locomotion.wallBracing", "Animations", {}, directional);
		checkRow("locomotion.showAdvanced", "Advanced");
		checkRow("locomotion.detailedLogging", "Troubleshooting");
		for (const auto& setting : kMovementSettings) checkRow(setting.key, "Advanced - Movement");
		checkRow("locomotion.armCarriageDeg", "Advanced - Body");
		for (const auto& setting : kBodySettings) checkRow(setting.key, "Advanced - Body");
	}

	void Menu()
	{
		std::ifstream file("assets/settings/osf.locomotion.json");
		const auto schema = Json::parse(file);
		Json values, entries, groupFor;
		for (const auto& [name, group] : schema.at("groups").items()) {
			for (const auto& entry : group) {
				const auto key = entry.at("key").get<std::string>();
				Check(!entries.contains(key) && !entry.at("label").empty(), "Unique labeled setting");
				groupFor[key] = name;
				entries[key] = entry;
				values[key] = entry.at("default");
			}
		}
		CheckMenuConditions(schema, entries, groupFor);
		const auto& actions = schema.at("hotkeys");
		Check(actions.size() == 2 && actions.at("toggleLocomotion").at("label") == "Toggle locomotion" &&
			actions.at("cycleStyle").at("label") == "Cycle movement style" &&
			actions.at("toggleLocomotion").at("group") == "Shortcuts" &&
			actions.at("cycleStyle").at("group") == "Shortcuts" &&
			!actions.at("toggleLocomotion").contains("default") && !actions.at("cycleStyle").contains("default"),
			"Two regular Controls actions start unbound in Shortcuts");
		Check(values.at("locomotion.enabled") == true, "Master defaults on");
		const auto defaults = values;
		const auto& arm = entries.at("locomotion.armCarriageDeg");
		Check(entries.size() == 28 && arm.at("min") == -6 && arm.at("max") == 6 && arm.at("step") == .5,
			"Only the qualified controls, menu toggle and arm range are published");

		auto& rt = RuntimeConfig::GetSingleton();
		unsigned reads = 0, rejected = 0;
		auto refresh = [&](std::string_view key = {}) {
			reads = rejected = 0;
			auto update = ReadSettings(key, [&]<class T>(const char* name, T& output) {
				++reads;
				if (!values.contains(name)) return false;
				constexpr auto type = std::is_same_v<T, bool> ? "bool" : std::is_same_v<T, double> ? "float" : "enum";
				Check(entries.at(name).at("type") == type, "Getter matches schema type");
				output = values.at(name).get<T>();
				return true;
			}, [&](const char*) { ++rejected; });
			Check(rt.Apply(update), "Publish validated settings");
		};
		FeelProfile shipped{}, cached{};
		Check(LoadFromFile("assets/OSF Locomotion.ini", shipped), "Read release INI");
		rt.LoadIniText(kTuned);
		std::uint32_t version = 0;
		rt.SnapshotIfChanged(version, cached);
		const auto before = version;
		refresh();
		Check(reads == entries.size() - 1 && rejected == 0 && rt.SnapshotIfChanged(version, cached) && version == before + 1,
			"All gameplay defaults publish together");
		FeelProfile expected{};
		ParseIniText(kTuned, expected);
		expected.enableDirectional = shipped.enableDirectional;
		expected.enableLoweredWeapon360 = shipped.enableLoweredWeapon360;
		expected.enableSaberAssist = shipped.enableSaberAssist;
		expected.enableMotionMatching = shipped.enableMotionMatching;
		expected.enableCombatLocomotion = shipped.enableCombatLocomotion;
		expected.armCarriageDeg = shipped.armCarriageDeg;
		Check(Fields(cached) == Fields(expected), "Schema reset preserves unshared tuning and keys");
		refresh();
		Check(!rt.SnapshotIfChanged(version, cached), "Identical refresh is a no-op");
		refresh("locomotion.showAdvanced");
		Check(!reads && !rejected && !rt.SnapshotIfChanged(version, cached), "Menu-only advanced toggle is a no-op");
		refresh("other.setting");
		Check(!reads && !rejected && !rt.SnapshotIfChanged(version, cached), "Unknown notification is a no-op");

		Check(!shipped.detailedLogging && values.at("locomotion.detailedLogging") == false && !rt.Snapshot().detailedLogging,
			"Detailed logging ships off in the menu and the INI");
		Check(!shipped.enableSaberAssist && !rt.Snapshot().enableSaberAssist, "Lightsaber assist ships off");
		values["locomotion.saberAssist"] = true;
		refresh("locomotion.saberAssist");
		Check(reads == 1 && !rejected && rt.Snapshot().enableSaberAssist, "The menu turns on lightsaber assist");
		values["locomotion.saberAssist"] = false;
		refresh("locomotion.saberAssist");
		values["locomotion.detailedLogging"] = true;
		refresh("locomotion.detailedLogging");
		FeelProfile logging{};
		ParseIniText("[General]\nDetailedLogging = on\n", logging);
		Check(reads == 1 && !rejected && rt.Snapshot().detailedLogging && logging.detailedLogging,
			"The menu and the INI both turn on detailed logging");
		values["locomotion.detailedLogging"] = false;
		refresh("locomotion.detailedLogging");
		Check(!rt.Snapshot().detailedLogging, "Detailed logging turns off during play");

		for (const auto& setting : kMovementSettings) {
			const auto& row = entries.at(setting.key);
			Check(row.at("min") == setting.min && row.at("max") == setting.max &&
				row.at("step") == 5 && row.at("default") == 100, "Movement slider agrees with the resolver");
		}
		values["locomotion.speedProfile"] = "custom";
		refresh("locomotion.speedProfile");
		for (const auto& setting : kSpeedSettings) {
			const auto& row = entries.at(setting.key);
			Check(row.at("min") == setting.min && row.at("max") == setting.max && row.at("step") == .01 &&
				row.at("default").get<float>() == CustomSpeeds{}.*setting.field, "Custom speed limits match the menu");
			for (double value : { setting.min, setting.max }) {
				values[setting.key] = value;
				refresh(setting.key);
				const auto actual = rt.Snapshot();
				IniIssues issues{};
				const auto ini = ParsePreferences(std::string("SpeedProfile=Custom\n") + std::string(setting.ini) +
					"=" + std::to_string(value), issues).Resolve();
				const auto speeds = [](const auto& m) { return CustomSpeeds{ m.walkSpeedMps, m.jogSpeedMps, m.sprintSpeedMps }; };
				CustomSpeeds target{};
				target.*setting.field = static_cast<float>(value);
				Check(!rejected && !issues.general && actual.customSpeeds == target &&
					speeds(actual.mover) == target && speeds(actual.trajectory.mover) == target && speeds(ini.mover) == target,
					"Menu and INI endpoints reach movement and prediction without clipping");
				Check(actual.mover.straightLaunch && actual.mover.straightLaunch->walkAccel >= 4.5f &&
					actual.mover.straightLaunch->walkAccel <= 5.6f,
					"Custom walks keep launch acceleration within the calibrated range");
			}
			const auto previous = rt.Latest();
			for (double bad : { setting.min - 0.00000001, setting.max + 0.00000001,
				std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() }) {
				values[setting.key] = bad;
				refresh(setting.key);
				Check(rejected == 1 && rt.Current(previous), "Invalid edits preserve the previous Custom speeds");
			}
			values[setting.key] = row.at("default");
			refresh(setting.key);
		}
		values["locomotion.customWalkMps"] = 1.385;
		values["locomotion.customJogMps"] = 4.5;
		values["locomotion.customSprintMps"] = 7.25;
		values["locomotion.stopDistancePct"] = 97.5;
		values["locomotion.jumpAnimations"] = false;
		values["locomotion.wallBracing"] = false;
		refresh();
		const auto custom = rt.Snapshot();
		Check(!rejected && !custom.jumpAnimations && !custom.wallBracing && custom.walkSpeedMps == 1.385f &&
			custom.mover.jogSpeedMps == 4.5f && custom.trajectory.mover.sprintSpeedMps == 7.25f &&
			custom.mover.response.stopDistance == .975f, "Custom speeds apply walk, jog, sprint and stop scale");
		values["locomotion.speedProfile"] = "matched";
		refresh();
		Check(rt.Snapshot().walkSpeedMps == expected.walkSpeedMps, "Named speed restores Matched walk speed");
		values["locomotion.speedProfile"] = "custom";
		values["locomotion.customJogMps"] = kSpeedSettings[1].max + 0.00000001;
		values["locomotion.customWalkMps"] = 1.09;
		values["locomotion.accelerationPct"] = 120;
		values["locomotion.stopDistancePct"] = 100;
		refresh();
		Check(rejected == 2 && rt.Snapshot().speedProfile == SpeedProfile::kMatched &&
			rt.Snapshot().customSpeeds == custom.customSpeeds && rt.Snapshot().mover.response.stopDistance == .975f,
			"Invalid numbers cannot activate a partial gait or movement group");
		values = defaults;
		FeelProfile iniProfile{};
		ParseIniText("SpeedProfile=Custom\nCustomWalkMps=1.385\nCustomJogMps=4.5\n"
			"CustomSprintMps=7.25\nJumpAnimations=off\nWallBracing=off\nStopDistancePct=97.5\n", iniProfile);
		Check(iniProfile.customSpeeds == custom.customSpeeds && iniProfile.walkSpeedMps == 1.385f &&
			!iniProfile.jumpAnimations && !iniProfile.wallBracing && iniProfile.trajectory.mover.response.stopDistance == .975f,
			"Standalone INI resolves the same speeds, stop scale and animation choices");

		const auto body = [](const FeelProfile& p) {
			return Json::array({ p.suitClearanceScale, p.leanAndLook.turnLeanScale, p.leanAndLook.accelLeanScale,
				p.pelvisDynamicsScale, p.bodyDynamics.slopePostureScale, p.leanAndLook.cameraLookScale,
				p.trajectory.walkStrideScale });
		};
		rt.LoadIniText("");
		refresh();
		const auto neutral = rt.Snapshot();
		for (const auto& setting : kBodySettings) {
			const auto& row = entries.at(setting.key);
			Check(row.at("min") == setting.min && row.at("max") == setting.max &&
				row.at("step") == 5 && row.at("default") == 100, "Percentage limits match the schema");
			for (double pct = setting.min; pct <= setting.max; pct += 2.5) {
				values[setting.key] = pct;
				refresh(setting.key);
				const auto actual = rt.Snapshot();
				FeelProfile ini{};
				ParseIniText(std::string(setting.ini) + "=" + std::to_string(pct), ini);
				Preferences prefs{};
				prefs.body.*setting.field = static_cast<float>(pct);
				Check(!rejected && body(actual) == body(ini) && body(actual) == body(prefs.Resolve()) &&
					(actual.preset == neutral.preset && actual.speedProfile == neutral.speedProfile),
					"Editor steps and intermediate values agree with the INI and preserve the preset");
			}
			const auto previous = rt.Latest();
			for (double invalid : { setting.min - 0.0000001, setting.max + 0.0000001,
				std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() }) {
				values[setting.key] = invalid;
				refresh();
				Check(rejected == 1 && rt.Current(previous), "Reject invalid percentages before narrowing");
			}
			values.erase(setting.key);
			refresh();
			Check(rejected == 1 && rt.Current(previous), "Missing body key keeps the last complete group");
			values = defaults;
			refresh();
			Check(body(rt.Snapshot()) == body(neutral), "Menu reset restores every percentage");
		}
		IniIssues issues{};
		const auto malformed = ParsePreferences("SuitClearancePct=76.5\nSuitClearancePct=74.99\n"
			"TurnLeanPct=nan\nCameraLookPct=100.0000001\nAccelLeanPct=12oops\n", issues).Resolve();
		Check(issues.general && malformed.suitClearanceScale == .765f &&
			malformed.leanAndLook.turnLeanScale == 1 && malformed.leanAndLook.cameraLookScale == 1 &&
			malformed.leanAndLook.accelLeanScale == 1, "Bad INI entries preserve earlier valid values");
		rt.LoadIniText(kTuned);
		refresh();
		const auto& styles = entries.at("locomotion.feelPreset");
		Check(styles.at("default") == "natural" && styles.at("options").size() == 3 &&
			styles.at("options").at("natural") == "Natural" &&
			styles.at("options").at("weighted") == "Weighted",
			"Movement style uses canonical IDs and defaults to Natural");
		const auto& speeds = entries.at("locomotion.speedProfile");
		Check(speeds.at("default") == "fastSprint" && speeds.at("options").size() == 4 &&
			speeds.at("options").at("fastSprint") == "Fast Sprint", "Movement speed defaults to Fast Sprint with four menu choices");
		const auto& firstPerson = entries.at("locomotion.firstPersonMovement");
		Check(firstPerson.at("default") == "adaptive" && firstPerson.at("options").size() == 2 &&
			firstPerson.at("options").at("adaptive") == "Adaptive" &&
			firstPerson.at("options").at("vanilla") == "Vanilla",
			"First-person movement defaults to Adaptive with Vanilla and Adaptive choices");
		for (const auto key : { "locomotion.feelPreset", "locomotion.speedProfile", "locomotion.firstPersonMovement" }) {
			for (const auto& [id, label] : entries.at(key).at("options").items()) {
				values[key] = id;
				refresh(key);
				const auto profile = rt.Snapshot();
				const auto name = std::string_view(key) == "locomotion.feelPreset"
					? FeelProfile::PresetName(profile.preset)
					: (std::string_view(key) == "locomotion.speedProfile"
						? FeelProfile::SpeedProfileName(profile.speedProfile)
						: FeelProfile::FirstPersonModeName(profile.firstPersonMode));
				Check(reads == (id == "custom" ? 4u : 1u) && !rejected && label == name, "Stored enum ID selects its displayed label");
			}
		}
		values["locomotion.armCarriageDeg"] = 2.125;
		refresh("locomotion.armCarriageDeg");
		(void)rt.TogglePreset();
		rt.SnapshotIfChanged(version, cached);
		Check(cached.armCarriageDeg == 2.125f, "Between-step arm edit survives shortcut");
		for (const double value : { 6.00000001, -6.1, std::numeric_limits<double>::infinity(),
			std::numeric_limits<double>::quiet_NaN() }) {
			values["locomotion.armCarriageDeg"] = value;
			refresh("locomotion.armCarriageDeg");
			Check(rejected == 1 && !rt.SnapshotIfChanged(version, cached), "Reject invalid arm before narrowing");
		}
		values.erase("locomotion.feelPreset");
		values["locomotion.speedProfile"] = "invalid";
		values["locomotion.motionMatching"] = false;
		refresh();
		const auto partial = rt.Snapshot();
		Check(rejected == 3 && partial.preset == cached.preset && partial.speedProfile == cached.speedProfile &&
			partial.armCarriageDeg == cached.armCarriageDeg && !partial.enableMotionMatching,
			"Failed and invalid reads retain prior selections while independent valid edits apply");
		rt.LoadIniText(kTuned);
		refresh();
		Check(rejected == 3 && rt.Snapshot().armCarriageDeg == 1.5f, "Failed startup read keeps INI tuning");
		values = defaults;
		refresh();
		Check(Fields(rt.Snapshot()) == Fields(expected), "Full reset restores defaults with INI tuning");
		rt.LoadIniText("");
		Check(Fields(rt.Snapshot()) == Fields(shipped), "Missing INI uses release defaults");
		refresh();
		Check(Fields(rt.Snapshot()) == Fields(shipped), "Schema, missing INI and release defaults agree");
	}

	void Shortcuts()
	{
		using namespace SettingsBridge;
		constexpr unsigned both = kToggle | kCycle;
		Check(ResolveActions(both, 0, both, false, false) == 0, "Unbound actions cannot leak through the INI");
		Check(ResolveActions(kToggle, kToggle, both, false, false) == both, "Partial registration keeps only the failed action local");
		Check(ResolveActions(both, kCycle, kToggle, false, false) == kCycle, "Rebinding changes dispatch without reinstalling");
		Check(!ResolveActions(both, kCycle, both, false, true), "Capture marker wins over a registered cycle");
		Check(!ResolveActions(kToggle, kToggle, kCycle, true, false), "Menu or focus loss discards both routes");
		Check(!ResolveActions(0, 0, 0, false, false), "No shortcut repeats without another edge");

		auto& rt = RuntimeConfig::GetSingleton();
		rt.LoadIniText("[General]\nEnabled=false\nPreset=Weighted\n[Tuning]\nAccelRate=6.4\n");
		auto saved = Json{ { "locomotion.enabled", false }, { "locomotion.feelPreset", "weighted" } };
		bool fail = false;
		const auto read = [&]<class T>(const char* key, T& value) {
			if (!saved.contains(key)) return false;
			value = saved.at(key).get<T>();
			return true;
		};
		const auto write = [&](const char* key, auto value) {
			if (fail) return false;
			saved[key] = value;
			return true;
		};
		const auto reload = [&] { return rt.Apply(ReadSettings({}, read, [](const char*) {})); };
		const auto off = rt.Latest();
		Check(!off->profile.enabled && reload() && rt.Current(off), "Saved Off survives startup");
		fail = true;
		Check(!SaveShortcut(kToggle, read, write) && !SaveShortcut(kCycle, read, write) &&
			reload() && rt.Current(off), "A failed save never publishes optimistic preferences");
		fail = false;
		for (const auto* expected : { "natural", "snappy", "weighted" }) {
			Check(SaveShortcut(kCycle, read, write) && saved["locomotion.feelPreset"] == expected,
				"Rapid cycles use the persisted ID before notification");
		}
		Check(SaveShortcut(kToggle, read, write) && reload() && rt.Snapshot().enabled &&
			rt.Snapshot().mover.accelRate == 6.4f, "Readback enables without discarding tuning");
		rt.LoadIniText("Enabled=false\nPreset=Snappy");
		Check(reload() && rt.Snapshot().enabled && rt.Snapshot().preset == FeelPreset::kWeighted, "Restart reads saved state");
		saved.erase("locomotion.enabled");
		Check(!SaveShortcut(kToggle, read, write) && !saved.contains("locomotion.enabled"), "Missing key prevents writes");
	}

	void Revisions()
	{
		auto& rt = RuntimeConfig::GetSingleton();
		rt.LoadIniText("");
		MovementSettings movement;
		Check(movement.Select(rt.Latest(), false, false), "First sample selects startup settings");
		Check(!movement.CanDrive(false, true) && !movement.CanDrive(true, false) && movement.CanDrive(true, true),
			"Enabling cannot bypass a failed pack, hook or missing rig");
		Check(!movement.CanDriveFirstPerson(false) && movement.CanDriveFirstPerson(true),
			"Direct first-person startup requires gameplay readiness without waiting for third-person rig binding");
		rt.Apply({ .firstPersonMode = FirstPersonMode::kVanilla });
		Check(movement.Select(rt.Latest(), false, false) && !movement.CanDriveFirstPerson(true),
			"Vanilla first-person mode disables Adaptive first-person movement");
		rt.Apply({ .firstPersonMode = FirstPersonMode::kAdaptive });
		Check(movement.Select(rt.Latest(), false, false) && movement.CanDriveFirstPerson(true),
			"Adaptive first-person mode re-enables immediately");
		rt.Apply({ .motionMatching = false });
		Check(movement.Select(rt.Latest(), false, false) && movement.CanDriveFirstPerson(true),
			"Adaptive first-person keeps working with vanilla animations");
		rt.Apply({ .directional = false, .motionMatching = true });
		Check(movement.Select(rt.Latest(), false, false) && !movement.CanDriveFirstPerson(true),
			"Adaptive first-person requires 360 movement");
		rt.Apply({ .directional = true });
		Check(movement.Select(rt.Latest(), false, false) && movement.CanDriveFirstPerson(true),
			"Restoring 360 movement restores Adaptive first-person");
		const auto sample = movement.Active();
		rt.Apply({ .preset = FeelPreset::kSnappy, .body = BodyPercentages{ .turnLean = 0 } });
		Check(sample->profile.preset == FeelPreset::kNatural && movement.Active() == sample,
			"Edit between movement and compose leaves the complete sample unchanged");
		movement.EndCompose(sample, true);
		rt.Apply({ .preset = FeelPreset::kWeighted, .speedProfile = SpeedProfile::kVanilla,
			.body = BodyPercentages{ .turnLean = 125, .cameraLook = 0 } });
		Check(!movement.Select(rt.Latest(), false, false), "Active stop, pivot or landing keeps its profile");
		movement.EndCompose(sample, false);
		Check(!movement.Select(rt.Latest(), true, false) && !movement.Select(rt.Latest(), false, true),
			"Paused frames and reversal braking cannot consume the pending edit");
		Check(movement.Select(rt.Latest(), false, false) && !movement.Select(rt.Latest(), false, false),
			"Coalesced edit applies once after release");
		const auto next = movement.Active();
		Check(sample->profile.leanAndLook.turnLeanScale == 1 && next->profile.leanAndLook.turnLeanScale == 1.10f * 1.25f &&
			next->profile.leanAndLook.cameraLookScale == 0, "Only the final body edit reaches the resumed pose");
		Check(next->profile.preset == FeelPreset::kWeighted && next->profile.mover.jogSpeedMps == 5 &&
			next->profile.trajectory.mover.jogSpeedMps == 5 && sample->profile.trajectory.mover.jogSpeedMps == 3.83f,
			"Pose-first and filter-first reads keep the corresponding prediction");
		movement.EndCompose(sample, true);
		rt.Apply({ .preset = FeelPreset::kNatural });
		Check(movement.Select(rt.Latest(), false, false), "Late feedback from an older revision is ignored");
		movement.EndCompose(movement.Active(), true);
		rt.Apply({ .enabled = false });
		Check(movement.Select(rt.Latest(), false, true) && !movement.CanDrive(true, true),
			"Master Off interrupts an active action");
		rt.Apply({ .enabled = true });
		Check(movement.Select(rt.Latest(), false, false), "Re-enable keeps the requested profile");
		rt.Apply({ .vanilla = true });
		rt.Apply({ .enabled = true });
		Check(!rt.Snapshot().enabled && movement.Select(rt.Latest(), false, true) && !movement.CanDrive(true, true),
			"Vanilla outlasts a settings refresh");
		rt.Apply({ .vanilla = false });
		Check(rt.Snapshot().enabled && movement.Select(rt.Latest(), false, false), "Leaving vanilla restores the saved setting");
		movement.EndCompose(movement.Active(), true);
		rt.Apply({ .speedProfile = SpeedProfile::kMatched });
		movement.Reset();
		Check(movement.Select(rt.Latest(), false, false), "World or model change drops action holds without losing preferences");
	}

	void SaberFeel()
	{
		auto& rt = RuntimeConfig::GetSingleton();
		rt.LoadIniText("");
		Check(rt.Latest(true) == rt.Latest(), "Without SaberAssist a lightsaber changes nothing");
		rt.Apply({ .saberAssist = true });
		const auto own = rt.Latest(), saber = rt.Latest(true);
		Check(own->profile.preset == FeelPreset::kNatural && own->profile.mover.jogSpeedMps == 3.83f, "The chosen style stays for everything else");
		Check(saber->profile.preset == FeelPreset::kSnappy && saber->profile.mover.jogSpeedMps == 4.31f &&
			saber->profile.trajectory.mover.jogSpeedMps == 4.31f && saber->profile.enableSaberAssist, "A lightsaber runs and starts as fast as in Genesis");
		Check(saber->profile.mover.walkSpeedMps == own->profile.mover.walkSpeedMps &&
			saber->profile.mover.sprintSpeedMps == own->profile.mover.sprintSpeedMps, "Walking and sprinting keep the chosen speeds");
		Check(rt.Current(saber, true) && !rt.Current(saber, false) && rt.Current(own, false) && !rt.Current(own, true),
			"Drawing the saber and putting it away both change the settings");
		// In a recorded fight Genesis took 0.3 to 0.5 s from rest to 3.6 m/s.
		const auto secondsTo = [](const FeelProfile& feel, float fromMps) {
			OSF::Locomotion::Movement::SmoothMover mover;
			mover.SyncFromActual(0.0f, 0.0f, 0.0f, fromMps);
			float sec = 0.0f, mps = fromMps;
			for (; mps < 3.6f && sec < 3.0f; sec += 0.01f) {
				mps = mover.StepStrafe(0.0f, 1.0f, feel.mover.jogSpeedMps, 0.0f, 0.01f, feel.mover).velY;
			}
			return sec;
		};
		Check(secondsTo(saber->profile, 0.0f) < 0.30f, "A lightsaber fight starts to run as fast as in Genesis");
		Check(secondsTo(saber->profile, -4.0f) < 0.45f, "It turns around without a long brake");
		rt.Apply({ .speedProfile = SpeedProfile::kVanilla });
		Check(rt.Latest(true)->profile.mover.jogSpeedMps == 5.0f, "A faster run stays");
		Check(!rt.Current(saber, true), "An edit reaches the lightsaber as well");
		rt.LoadIniText("");
		Check(rt.Latest(true) == rt.Latest(), "Turning it off leaves one style");
	}

	void MovementRanges()
	{
		using OSF::Locomotion::Movement::SmoothMover;
		Preferences prefs{};
		for (auto style : { FeelPreset::kNatural, FeelPreset::kWeighted, FeelPreset::kSnappy }) {
			prefs.options.preset = style;
			prefs.options.speedProfile = SpeedProfile::kCustom;
			const float lean = style == FeelPreset::kWeighted ? 1.10f : style == FeelPreset::kSnappy ? 0.85f : 1.0f;
			prefs.body = { .turnLean = 125, .accelLean = 75 };
			const auto pose = prefs.Resolve().leanAndLook;
			Check(pose.turnLeanScale == lean * 1.25f && pose.accelLeanScale == lean * .75f,
				"Body percentages scale each style's own turn and acceleration lean");
			prefs.body = {};
			prefs.movement = {};
			for (const auto& setting : kSpeedSettings) {
				const bool walk = setting.field == &CustomSpeeds::walk;
				const bool sprint = setting.field == &CustomSpeeds::sprint;
				for (double target : { setting.min, setting.max }) {
					prefs.options.customSpeeds = {};
					prefs.options.customSpeeds.*setting.field = static_cast<float>(target);
					const auto profile = prefs.Resolve();
					SmoothMover mover;
					for (int frame = 0; frame < 300; ++frame)
						(void)mover.Step(0, 1, sprint, walk, 0, 0, 1.0f / 60, profile.mover);
					Check(std::abs(mover.Speed() - target) < .01, "Each style reaches both Custom speed limits from rest");
				}
			}
			for (auto speed : { SpeedProfile::kMatched, SpeedProfile::kFastSprint, SpeedProfile::kVanilla }) {
				prefs.options.speedProfile = speed;
				prefs.movement = {};
				const auto named = prefs.Resolve();
				prefs.options.customSpeeds = { named.walkSpeedMps, named.mover.jogSpeedMps, named.mover.sprintSpeedMps };
				prefs.options.speedProfile = SpeedProfile::kCustom;
				auto exact = prefs.Resolve();
				exact.speedProfile = speed;
				Check(Fields(named) == Fields(exact), "Custom endpoints reproduce every named gait and tuning field");
				prefs.options.speedProfile = speed;
				for (const auto& setting : kMovementSettings) {
					float prior = -1;
					for (float pct = static_cast<float>(setting.min); pct <= setting.max; pct += 5) {
						prefs.movement = {};
						prefs.movement.*setting.field = pct;
						const auto profile = prefs.Resolve();
						const auto& m = profile.mover;
						const auto& predicted = profile.trajectory.mover;
						const bool sprint = setting.field == &MovementPercentages::sprintTurn;
						const bool release = setting.field == &MovementPercentages::stopDistance;
						SmoothMover mover;
						SmoothMover prediction;
						float heading = 0, launch = 0, turn = 0, distance = 0, lastAngle = 0;
						constexpr float dt = 1.0f / 240;
						const float target = sprint ? m.sprintSpeedMps : m.jogSpeedMps;
						for (int i = 0; i < 960; ++i) {
							const bool cut = i >= 600;
							const float x = cut && !release ? 1.0f : 0.0f;
							const float y = cut ? 0.0f : 1.0f;
							const auto out = mover.Step(x, y, sprint, false, 0, heading, dt, m);
							const auto next = prediction.Step(x, y, sprint, false, 0, heading, dt, predicted);
							Check(out.velX == next.velX && out.velY == next.velY && out.yawVelRadS == next.yawVelRadS,
								"Resolved movement and predictor remain synchronized");
							heading += out.yawVelRadS * dt;
							if (!launch && out.speed >= .9f * target) launch = (i + 1) * dt;
							if (i == 599) Check(std::abs(out.speed - target) < .01f, "Approach speed unchanged");
							if (cut && release) distance += out.speed * dt;
							if (cut && !release && !turn) {
								const float angle = std::atan2(out.velX, out.velY);
								constexpr float targetAngle = 1.3962634f;
								if (angle >= targetAngle)
									turn = (i - 600 + (targetAngle - lastAngle) / (angle - lastAngle)) * dt;
								lastAngle = angle;
							}
						}
						const float metric = release ? distance : setting.field == &MovementPercentages::acceleration ? launch : turn;
						if (!(metric > 0 && (prior < 0 || (release ? metric > prior : metric < prior)))) {
							std::cerr << setting.key << " " << FeelProfile::PresetName(style) << " " <<
								FeelProfile::SpeedProfileName(speed) << " " << pct << " " << prior << " -> " << metric << "\n";
							Check(false, "Each movement step changes the requested outcome in order");
						}
						prior = metric;
					}
				}
			}
		}
	}

	void Edits()
	{
		auto& rt = RuntimeConfig::GetSingleton();
		const auto ini = std::string(kTuned) + "[General]\nPreset=Snappy\nSpeedProfile=FastSprint\n";
		rt.LoadIniText(ini);
		const auto start = Fields(rt.Snapshot());
		Check(rt.Snapshot().preset == FeelPreset::kSnappy && rt.Snapshot().speedProfile == SpeedProfile::kFastSprint,
			"Canonical INI style and speed profile parse");
		for (int i = 0; i < 32; ++i) {
			rt.Apply({ .speedProfile = SpeedProfile::kVanilla });
			rt.Apply({ .preset = FeelPreset::kNatural });
			const auto one = Fields(rt.Snapshot());
			rt.Apply({ .preset = FeelPreset::kWeighted, .speedProfile = SpeedProfile::kMatched });
			rt.Apply({ .preset = FeelPreset::kNatural });
			rt.Apply({ .speedProfile = SpeedProfile::kVanilla });
			Check(Fields(rt.Snapshot()) == one, "Speed and style edits commute");
			rt.Apply({ .speedProfile = SpeedProfile::kFastSprint });
			(void)rt.TogglePreset();
			Check(Fields(rt.Snapshot()) == start, "Returning by shortcut restores every projected field");
		}
		const auto invalid = std::numeric_limits<float>::quiet_NaN();
		Check(!rt.Apply({ .preset = static_cast<FeelPreset>(99) }) &&
			!rt.Apply({ .speedProfile = static_cast<SpeedProfile>(99) }) &&
			!rt.Apply({ .firstPersonMode = static_cast<FirstPersonMode>(99) }) &&
			!rt.Apply({ .armCarriageDeg = invalid }) && Fields(rt.Snapshot()) == start, "Reject invalid typed edits");
		rt.LoadIniText("[Tuning]\nSlopePostureScale=0\nPelvisDynamicsScale=2.0\n");
		rt.Apply({ .body = BodyPercentages{ 105, 125 } });
		Check(rt.Snapshot().pelvisDynamicsScale == 2 && rt.Snapshot().bodyDynamics.slopePostureScale == 0,
			"Relative body scales respect upper bound and disabled INI contributions");
		rt.Apply({ .body = BodyPercentages{ 50, 50 } });
		const auto half = Fields(rt.Snapshot());
		(void)rt.TogglePreset();
		(void)rt.TogglePreset();
		(void)rt.TogglePreset();
		Check(!rt.Apply({ .body = BodyPercentages{ 0, invalid } }) &&
			!rt.Apply({ .body = BodyPercentages{ 105.1f, 100 } }) && !rt.Apply({ .body = BodyPercentages{ 0, -1 } }) &&
			Fields(rt.Snapshot()) == half && rt.Snapshot().pelvisDynamicsScale == 1, "Invalid group keeps the last complete set");
		IniIssues issues{};
		const auto parsed = ParsePreferences("Preset=Responsive\nSpeedProfile=Mocap\nFirstPersonMovement=1\nPresetToggleKey=999\n"
			"[Tuning]\nAccelRate=8\nAccelRate=inf\nUnsupported=invalid\n", issues).Resolve();
		Check(issues.general && issues.tuning && parsed.preset == FeelPreset::kNatural &&
			parsed.speedProfile == SpeedProfile::kFastSprint &&
			parsed.firstPersonMode == FirstPersonMode::kAdaptive &&
			parsed.mover.accelRate == 8, "Invalid and removed INI values fall back once to valid inputs");
		IniIssues fpIssues{};
		const auto fpVanilla = ParsePreferences("FirstPersonMovement=Vanilla\n", fpIssues).Resolve();
		Check(!fpIssues.general && fpVanilla.firstPersonMode == FirstPersonMode::kVanilla,
			"INI parses FirstPersonMovement=Vanilla");
		const auto fpAdaptive = ParsePreferences("FirstPersonMovement=Adaptive\n", fpIssues).Resolve();
		Check(!fpIssues.general && fpAdaptive.firstPersonMode == FirstPersonMode::kAdaptive,
			"INI parses FirstPersonMovement=Adaptive");
	}

	void PresetPolicies()
	{
		const auto snappy = FeelProfile::MakePreset(FeelPreset::kSnappy);
		const auto natural = FeelProfile::MakePreset(FeelPreset::kNatural);
		const auto weighted = FeelProfile::MakePreset(FeelPreset::kWeighted);

		// 1. CurveLag policy values and ramp behavior across presets.
		Check(snappy.curveLag.baseLag == 0.10f && natural.curveLag.baseLag == 0.28f && weighted.curveLag.baseLag == 0.28f,
			"BasePreset initializes CurveLagPolicy explicitly for all three presets");
		Check(std::abs(snappy.CurveLag(true, 1.5f) - 0.10f) < 1e-5f &&
		      std::abs(natural.CurveLag(true, 1.5f) - 0.28f) < 1e-5f &&
		      std::abs(weighted.CurveLag(true, 1.5f) - 0.28f) < 1e-5f,
			"CurveLag high-speed values match policy across Snappy/Natural/Weighted");
		Check(snappy.CurveLag(true, 0.70f) == 0.0f && weighted.CurveLag(true, 0.70f) == 0.0f &&
		      std::abs(natural.CurveLag(true, 0.70f) - 0.14f) < 1e-4f,
			"CurveLag smooth-camera ramp applies on Natural while Snappy/Weighted stay 0 below 1.1 m/s");

		// 2. TurnTiming policy drives jog push-off matching, sprint push-off cadence, and crouch min rate.
		OSF::Locomotion::Matching::ClipEntry runTurn180{};
		runTurn180.isTurn = true;
		runTurn180.isTurn180 = true;
		runTurn180.gait = OSF::Locomotion::Matching::ClipGait::kRunTurn;

		const auto natRun = natural.TurnTiming(runTurn180, /*sprintPlant=*/true);
		const auto snapRun = snappy.TurnTiming(runTurn180, /*sprintPlant=*/true);
		const auto wgtRun = weighted.TurnTiming(runTurn180, /*sprintPlant=*/true);
		Check(natRun.matchPushOffYaw && natRun.restorePushOffCadence &&
		      std::abs(natRun.minRate - 0.98f) < 1e-5f && std::abs(natRun.maxRate - 1.05f) < 1e-5f,
			"Natural TurnTiming policy matches jog push-off yaw and restores sprint cadence");
		Check(!snapRun.matchPushOffYaw && !snapRun.restorePushOffCadence &&
		      !wgtRun.matchPushOffYaw && !wgtRun.restorePushOffCadence,
			"Snappy and Weighted TurnTiming policies leave push-off overrides disabled");

		OSF::Locomotion::Matching::ClipEntry crouchTurn180{};
		crouchTurn180.isTurn = true;
		crouchTurn180.isTurn180 = true;
		crouchTurn180.gait = OSF::Locomotion::Matching::ClipGait::kCrouch;
		Check(std::abs(natural.TurnTiming(crouchTurn180).minRate - 1.00f) < 1e-5f &&
		      std::abs(weighted.TurnTiming(crouchTurn180).minRate - 0.90f) < 1e-5f,
			"Natural TurnTiming policy holds crouch 180 minRate at base scale");

		// 3. RootRotation policy enables clip-specific overrides only where configured.
		OSF::Locomotion::Matching::ClipEntry walkTurn90{};
		walkTurn90.isTurn = true;
		walkTurn90.isTurn180 = false;
		walkTurn90.gait = OSF::Locomotion::Matching::ClipGait::kWalk;
		OSF::Locomotion::Matching::StopFacing noBrake{};
		const auto natRoot = natural.RootRotation(walkTurn90, noBrake);
		const auto snapRoot = snappy.RootRotation(walkTurn90, noBrake);
		const auto wgtRoot = weighted.RootRotation(walkTurn90, noBrake);
		Check(std::abs(natRoot.accumulateHalfLifeSec - 0.31f) < 1e-5f &&
		      std::abs(natRoot.maxOffsetTurnRad - 1.75f) < 1e-5f,
			"Natural RootRotation policy applies walk 90-deg cut half-life and max offset");
		Check(snapRoot.accumulateHalfLifeSec == snappy.offsetRoot.accumulateHalfLifeSec &&
		      wgtRoot.accumulateHalfLifeSec == weighted.offsetRoot.accumulateHalfLifeSec,
			"Snappy and Weighted RootRotation policies leave base offsetRoot unchanged");

		// 4. SpeedScaling policy drives Snappy stop decel and Natural straight-launch scaling.
		Check(snappy.speedScaling.scaleShortStopDecel && !snappy.speedScaling.scaleStraightLaunchAccel &&
		      !natural.speedScaling.scaleShortStopDecel && natural.speedScaling.scaleStraightLaunchAccel &&
		      !weighted.speedScaling.scaleShortStopDecel && !weighted.speedScaling.scaleStraightLaunchAccel,
			"BasePreset initializes SpeedScalingPolicy cleanly across presets");
		const auto snapVan = FeelProfile::MakePreset(FeelPreset::kSnappy, SpeedProfile::kVanilla);
		const auto natVan = FeelProfile::MakePreset(FeelPreset::kNatural, SpeedProfile::kVanilla);
		const auto wgtVan = FeelProfile::MakePreset(FeelPreset::kWeighted, SpeedProfile::kVanilla);
		Check(snapVan.mover.stopLinearDecelMps2 > snappy.mover.stopLinearDecelMps2 &&
		      natVan.mover.straightLaunch->jogAccel > natural.mover.straightLaunch->jogAccel &&
		      wgtVan.mover.stopLinearDecelMps2 == weighted.mover.stopLinearDecelMps2,
			"SpeedScalingPolicy scales Snappy stop decel and Natural launch accel while keeping Weighted fixed");
	}
}

int main(int argc, char** argv)
{
	Profiles(argc == 2 && std::string_view(argv[1]) == "--profiles");
	Menu();
	MovementRanges();
	Shortcuts();
	Revisions();
	SaberFeel();
	Edits();
	PresetPolicies();
	return g_failures ? 1 : 0;
}
