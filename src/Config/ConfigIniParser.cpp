#include "Config/LocomotionConfig.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string_view>

namespace OSF::Locomotion::Config
{
	namespace
	{
		std::string_view Trim(std::string_view text) noexcept
		{
			while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front()))) text.remove_prefix(1);
			while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.remove_suffix(1);
			return text;
		}

		// Keep the INI's numeric prefix and auto-base key syntax. Invalid entries
		// leave an earlier value in effect, including duplicate keys.
		bool ParseFloat(const std::string& text, float& out) noexcept
		{
			char* end = nullptr;
			errno = 0;
			const float value = std::strtof(text.c_str(), &end);
			if (end == text.c_str() || errno == ERANGE || !std::isfinite(value)) return false;
			out = value;
			return true;
		}

		bool ReadKey(const std::string& text, std::int32_t& out) noexcept
		{
			char* end = nullptr;
			const long value = std::strtol(text.c_str(), &end, 0);
			if (end == text.c_str() || value < 0 || value > 0xFF) return false;
			out = static_cast<std::int32_t>(value);
			return true;
		}

		bool ReadBool(std::string_view value, bool& out) noexcept
		{
			if (value == "true" || value == "1" || value == "on" || value == "yes") out = true;
			else if (value == "false" || value == "0" || value == "off" || value == "no") out = false;
			else return false;
			return true;
		}

		bool ReadWalkSpeed(const std::string& value, std::optional<float>& out) noexcept
		{
			// An explicit zero selects automatic speed even if [General] sets a speed.
			float speed{};
			if (value == "auto" || value == "default") out = 0.0f;
			else if (ParseFloat(value, speed)) out = speed <= 0.0f ? 0.0f : std::clamp(speed, 1.00f, 2.60f);
			else return false;
			return true;
		}
	}

	Preferences ParsePreferences(const std::string& text, IniIssues& issues)
	{
		Preferences prefs{};
		auto& options = prefs.options;
		auto& tuning = prefs.tuning;
		std::optional<float> tuningWalkSpeed;
		std::istringstream input(text);
		std::string section;
		std::string line;
		while (std::getline(input, line)) {
			const auto row = Trim(std::string_view{ line }.substr(0, line.find_first_of(";#")));
			if (row.empty()) continue;
			if (row.front() == '[' && row.back() == ']') {
				section = Math::ToLower(Trim(row.substr(1, row.size() - 2)));
				continue;
			}
			const auto eq = row.find('=');
			if (eq == std::string_view::npos) continue;
			const auto key = Math::ToLower(Trim(row.substr(0, eq)));
			const auto value = Math::ToLower(Trim(row.substr(eq + 1)));
			if (key.empty() || value.empty()) continue;

			if (section.empty() || section == "general") {
				if (key == "enabled") {
					if (!ReadBool(value, options.enabled)) issues.general = true;
				} else if (key == "preset") {
					if (value == "snappy" || value == "crisp" || value == "arcade" || value == "2") {
						options.preset = FeelPreset::kSnappy;
					} else if (value == "natural" || value == "responsive" || value == "balanced" || value == "1") {
						options.preset = FeelPreset::kNatural;
					} else if (value == "weighted" || value == "smooth" || value == "ue5" || value == "0") {
						options.preset = FeelPreset::kSmooth;
					} else {
						issues.general = true;
					}
				} else if (key == "speedprofile" || key == "movementspeed") {
					if (value == "custom") {
						options.speedProfile = SpeedProfile::kCustom;
					} else if (value == "vanilla" || value == "2") {
						options.speedProfile = SpeedProfile::kVanilla;
					} else if (value == "fastsprint" || value == "fast sprint" || value == "fast_sprint" || value == "1") {
						options.speedProfile = SpeedProfile::kFastSprint;
					} else if (value == "matched" || value == "mocap" || value == "gasp" || value == "0") {
						options.speedProfile = SpeedProfile::kMatched;
					} else {
						issues.general = true;
					}
				} else if (key == "firstpersonmovement") {
					if (value == "adaptive" || value == "1") {
						options.firstPersonMode = FirstPersonMode::kAdaptive;
					} else if (value == "vanilla" || value == "0") {
						options.firstPersonMode = FirstPersonMode::kVanilla;
					} else {
						issues.general = true;
					}
				} else if (key == "motionmatching") {
					if (!ReadBool(value, options.enableMotionMatching)) issues.general = true;
				} else if (key == "directionalmovement") {
					if (!ReadBool(value, options.enableDirectional)) issues.general = true;
				} else if (key == "loweredweapon360") {
					if (!ReadBool(value, options.enableLoweredWeapon360)) issues.general = true;
				} else if (key == "combatlocomotion") {
					if (!ReadBool(value, options.enableCombatLocomotion)) issues.general = true;
				} else if (key == "walkspeedmps") {
					if (!ReadWalkSpeed(value, options.walkSpeedOverrideMps)) issues.general = true;
				} else if (key == "armcarriagedeg") {
					float degrees{};
					if (ParseFloat(value, degrees)) options.armCarriageDeg = std::clamp(degrees, -6.0f, 6.0f);
					else issues.general = true;
				} else if (key == "locomotiontogglekey") {
					if (!ReadKey(value, options.locomotionToggleVk)) issues.general = true;
				} else if (key == "telemetryrecordkey") {
					if (!ReadKey(value, options.recordToggleVk)) issues.general = true;
				} else if (key == "telemetrymarkerkey") {
					if (!ReadKey(value, options.markerVk)) issues.general = true;
				} else if (key == "telemetryrecentkey") {
					if (!ReadKey(value, options.recentVk)) issues.general = true;
				} else if (key == "presettogglekey") {
					if (!ReadKey(value, options.presetToggleVk)) issues.general = true;
				} else if (key == "jumpanimations") {
					if (!ReadBool(value, options.jumpAnimations)) issues.general = true;
				} else if (key == "wallbracing") {
					if (!ReadBool(value, options.wallBracing)) issues.general = true;
				} else {
					const auto readGroup = [&](const auto& settings, auto& group) {
						for (const auto& setting : settings) {
							if (setting.ini != key) continue;
							char* end = nullptr;
							errno = 0;
							const double number = std::strtod(value.c_str(), &end);
							if (end == value.c_str() + value.size() && errno != ERANGE && setting.Accepts(number))
								group.*setting.field = static_cast<float>(number);
							else issues.general = true;
							return true;
						}
						return false;
					};
					if (!readGroup(kBodySettings, prefs.body) && !readGroup(kMovementSettings, prefs.movement))
						readGroup(kSpeedSettings, options.customSpeeds);
				}
				continue;
			}

			if (section != "tuning") continue;
			if (key == "walkspeedmps") {
				if (!ReadWalkSpeed(value, tuningWalkSpeed)) issues.tuning = true;
				continue;
			}
			auto read = [&](std::optional<float>& target, float low, float high, float factor = 1.0f) {
				float f{};
				if (ParseFloat(value, f)) target = std::clamp(f * factor, low, high);
				else issues.tuning = true;
			};
			if (key == "turnsmoothhalflifesec") {
				read(tuning.yawSmoothHalfLifeSec, 0.0f, 0.15f);
			} else if (key == "jogturnratedegs") {
				read(tuning.jogTurnRateRadS, 2.0f, 12.0f, Math::kDegToRad);
			} else if (key == "sprintturnratedegs") {
				read(tuning.sprintTurnRateRadS, 2.0f, 12.0f, Math::kDegToRad);
			} else if (key == "lateralfriction") {
				read(tuning.lateralFrictionRate, 3.0f, 18.0f);
			} else if (key == "accelrate") {
				read(tuning.accelRate, 2.0f, 14.0f);
			} else if (key == "blenddurationscale") {
				read(tuning.blendScale, 0.60f, 1.80f);
			} else if (key == "armcarriagedeg") {
				read(tuning.armCarriageDeg, -6.0f, 6.0f);
			} else if (key == "leanhalflifesec") {
				read(tuning.leanHalfLifeSec, 0.03f, 0.25f);
			} else if (key == "slopeposturescale") {
				read(tuning.slopePostureScale, 0.0f, 2.0f);
			} else if (key == "pelvisdynamicsscale") {
				read(tuning.pelvisDynamicsScale, 0.0f, 2.0f);
			}
		}

		// [Tuning] wins in either section order. Zero selects the named profile.
		if (tuningWalkSpeed) options.walkSpeedOverrideMps = tuningWalkSpeed;
		if (options.walkSpeedOverrideMps == 0.0f) options.walkSpeedOverrideMps.reset();
		return prefs;
	}

	bool ParseIniText(const std::string& text, FeelProfile& outProfile)
	{
		IniIssues issues{};
		outProfile = ParsePreferences(text, issues).Resolve();
		return true;
	}

	bool ReadIni(const std::filesystem::path& path, Preferences& prefs, IniIssues& issues)
	{
		std::ifstream in(path);
		if (!in) return false;
		std::ostringstream contents;
		contents << in.rdbuf();
		prefs = ParsePreferences(contents.str(), issues);
		return true;
	}

	bool LoadFromFile(const std::filesystem::path& path, FeelProfile& outProfile)
	{
		Preferences prefs{};
		IniIssues issues{};
		const bool found = ReadIni(path, prefs, issues);
		outProfile = prefs.Resolve();
		return found;
	}
}
