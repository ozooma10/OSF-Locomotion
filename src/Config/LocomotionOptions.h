#pragma once

// Lightweight user-facing configuration types, numeric bounds tables, and
// OSF Settings update payloads shared between INI parsing, SettingsBridge,
// and FeelProfile resolution.

#include "BuildConfig.h"
#include "Movement/DirectionalMath.h"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <ranges>
#include <string_view>

namespace OSF::Locomotion::Config
{
	enum class FeelPreset : std::uint8_t
	{
		kWeighted = 0, // Weighted
		kNatural = 1,  // Natural (default)
		kSnappy = 2,   // Snappy
	};

	enum class SpeedProfile : std::uint8_t
	{
		kMatched = 0,    // 1.69 / 3.83 / 5.98 m/s (UE 5.8 GASP mocap authored)
		kFastSprint = 1, // 1.69 / 3.83 / 7.75 m/s (matched walk & jog, vanilla sprint, default)
		kVanilla = 2,    // 1.09 / 5.00 / 7.75 m/s (vanilla Starfield travel speeds)
		kCustom = 3,
	};

	enum class FirstPersonMode : std::uint8_t
	{
		kVanilla = 0,  // Leave ordinary first-person movement to Starfield
		kAdaptive = 1, // Share travel speeds with crisp first-person steering and braking
	};

	enum class StandingIdle : std::uint8_t
	{
		kVanilla = 0, // Starfield's own upper body over our legs
		kOsf = 1,     // Our idle clip with its gestures
	};

	struct CustomSpeeds
	{
		float walk = Movement::kWalkSpeedMps;
		float jog = Movement::kJogSpeedMps;
		float sprint = Movement::kSprintSpeedMps;
		bool operator==(const CustomSpeeds&) const = default;
	};

	struct MovementPercentages
	{
		float acceleration = 100;
		float stopDistance = 100;
		float turnResponse = 100;
		float sprintTurn = 100;
		bool operator==(const MovementPercentages&) const = default;
	};

	// Fields shared by the saved inputs and each resolved snapshot.
	struct UserOptions
	{
		FeelPreset              preset = FeelPreset::kNatural;
		SpeedProfile            speedProfile = SpeedProfile::kFastSprint;
		FirstPersonMode         firstPersonMode = FirstPersonMode::kAdaptive;
		bool                    enabled = true;
		bool                    enableDirectional = true; // OSF 360° directional + SmoothMover (pose remains independent)
		bool                    enableLoweredWeapon360 = true; // Free 360° exploration while carrying a relaxed/lowered weapon
		bool                    enableMotionMatching = true;
		bool                    enableCombatLocomotion = true;
		bool                    jumpAnimations = true;
		bool                    wallBracing = true;
		StandingIdle            standingIdle = StandingIdle::kVanilla;
		CustomSpeeds            customSpeeds{};
		float                   armCarriageDeg = 0.0f;    // signed user arm spread (-6..+6 deg)
		static constexpr std::int32_t kDefaultLocomotionToggleVk = Build::kDevTelemetry ? 0x75 : 0; // F6 in dev, unbound in release
		static constexpr std::int32_t kDefaultRecordToggleVk     = Build::kDevTelemetry ? 0x73 : 0; // F4 in dev, disabled in release
		static constexpr std::int32_t kDefaultMarkerVk           = Build::kDevTelemetry ? 0x77 : 0; // F8 in dev, disabled in release
		static constexpr std::int32_t kDefaultPresetToggleVk     = Build::kDevTelemetry ? 0x77 : 0; // F8 in dev, unbound in release
		std::int32_t            locomotionToggleVk = kDefaultLocomotionToggleVk;
		std::int32_t            recordToggleVk = kDefaultRecordToggleVk;
		std::int32_t            markerVk = kDefaultMarkerVk;
		std::int32_t            recentVk = 0; // Only buffer when enabled by the development INI.
		std::int32_t            comparePacksVk = 0; // Swaps Packs and ComparePacks when bound by the development INI.
#if OSF_LOCOMOTION_VISUALS
		std::int32_t            movementViewVk = 0x72;
		std::int32_t            freezeViewVk = 0x71;
#endif
		std::int32_t            presetToggleVk = kDefaultPresetToggleVk;

		bool operator==(const UserOptions&) const = default;
	};

	struct BodyPercentages
	{
		static constexpr int kMaxWeightTransfer = 105;

		float weightTransfer = 100.0f;
		float slopePosture = 100.0f;
		float suitClearance = 100.0f;
		float turnLean = 100.0f;
		float accelLean = 100.0f;
		float cameraLook = 100.0f;

		bool operator==(const BodyPercentages&) const = default;
	};

	// Degrees added to the pose of every clip.
	struct BodyPosition
	{
		float shoulderHeight = 0.0f;
		float shoulderForward = 0.0f;
		float chestTilt = 0.0f;  // forward
		float headTilt = 0.0f;   // down

		bool operator==(const BodyPosition&) const = default;
	};

	template <class Group>
	struct NumericSetting
	{
		const char* key;
		std::string_view ini;
		float Group::* field;
		double min;
		double max;

		[[nodiscard]] bool Accepts(double value) const noexcept { return value >= min && value <= max; }
	};

	inline constexpr NumericSetting<CustomSpeeds> kSpeedSettings[]{
		{ "locomotion.customWalkMps", "customwalkmps", &CustomSpeeds::walk, 0.70, 1.90 },
		{ "locomotion.customJogMps", "customjogmps", &CustomSpeeds::jog, 3.50, 5.40 },
		{ "locomotion.customSprintMps", "customsprintmps", &CustomSpeeds::sprint, 5.75, 10.00 },
	};
	static_assert(kSpeedSettings[0].max < kSpeedSettings[1].min && kSpeedSettings[1].max < kSpeedSettings[2].min);

	inline constexpr NumericSetting<MovementPercentages> kMovementSettings[]{
		{ "locomotion.accelerationPct", "accelerationpct", &MovementPercentages::acceleration, 85, 115 },
		{ "locomotion.stopDistancePct", "stopdistancepct", &MovementPercentages::stopDistance, 95, 120 },
		{ "locomotion.turnResponsePct", "turnresponsepct", &MovementPercentages::turnResponse, 85, 115 },
		{ "locomotion.sprintTurnPct", "sprintturnpct", &MovementPercentages::sprintTurn, 90, 110 },
	};

	inline constexpr NumericSetting<BodyPercentages> kBodySettings[]{
		{ "locomotion.suitClearancePct", "suitclearancepct", &BodyPercentages::suitClearance, 75, 125 },
		{ "locomotion.turnLeanPct", "turnleanpct", &BodyPercentages::turnLean, 0, 125 },
		{ "locomotion.accelLeanPct", "accelleanpct", &BodyPercentages::accelLean, 0, 125 },
		{ "locomotion.weightTransferPct", "weighttransferpct", &BodyPercentages::weightTransfer, 0, BodyPercentages::kMaxWeightTransfer },
		{ "locomotion.slopePosturePct", "slopeposturepct", &BodyPercentages::slopePosture, 0, 125 },
		{ "locomotion.cameraLookPct", "cameralookpct", &BodyPercentages::cameraLook, 0, 100 },
	};

	// The clips carry the shoulders about 10 degrees lower than Starfield's idle, so there is more room upward.
	inline constexpr NumericSetting<BodyPosition> kPositionSettings[]{
		{ "locomotion.shoulderHeightDeg", "shoulderheightdeg", &BodyPosition::shoulderHeight, -8, 12 },
		{ "locomotion.shoulderForwardDeg", "shoulderforwarddeg", &BodyPosition::shoulderForward, -10, 10 },
		{ "locomotion.chestTiltDeg", "chesttiltdeg", &BodyPosition::chestTilt, -10, 10 },
		{ "locomotion.headTiltDeg", "headtiltdeg", &BodyPosition::headTilt, -10, 10 },
	};

	struct IniIssues
	{
		bool general = false;
		bool tuning = false;
	};

	// A callback supplies only the fields read successfully. Missing keys keep
	// their previous values, including a session-only shortcut selection.
	struct SettingsUpdate
	{
		std::optional<FeelPreset>          preset;
		std::optional<SpeedProfile>        speedProfile;
		std::optional<FirstPersonMode>     firstPersonMode;
		std::optional<bool>                enabled;
		std::optional<bool>                directional;
		std::optional<bool>                loweredWeapon360;
		std::optional<bool>                motionMatching;
		std::optional<bool>                combatLocomotion;
		std::optional<double>              armCarriageDeg;
		std::optional<BodyPercentages>     body;
		std::optional<BodyPosition>        position;
		std::optional<bool>                jumpAnimations;
		std::optional<bool>                wallBracing;
		std::optional<StandingIdle>        standingIdle;
		std::optional<CustomSpeeds>        customSpeeds;
		std::optional<MovementPercentages> movement;

		[[nodiscard]] static bool ValidArm(double degrees) noexcept
		{
			return degrees >= -6.0 && degrees <= 6.0;
		}

		[[nodiscard]] bool Valid() const noexcept
		{
			const auto valid = [](const auto& settings, const auto& group) {
				return !group || std::ranges::all_of(settings, [&](const auto& setting) {
					const float v = (*group).*setting.field;
					return v >= static_cast<float>(setting.min) && v <= static_cast<float>(setting.max);
				});
			};
			return (!preset || *preset <= FeelPreset::kSnappy) &&
				(!speedProfile || *speedProfile <= SpeedProfile::kCustom) &&
				(!firstPersonMode || *firstPersonMode <= FirstPersonMode::kAdaptive) &&
				(!standingIdle || *standingIdle <= StandingIdle::kOsf) &&
				(!armCarriageDeg || ValidArm(*armCarriageDeg)) &&
				valid(kBodySettings, body) && valid(kPositionSettings, position) &&
				valid(kMovementSettings, movement) && valid(kSpeedSettings, customSpeeds);
		}
	};

	[[nodiscard]] constexpr FeelPreset NextPreset(FeelPreset preset) noexcept
	{
		switch (preset) {
		case FeelPreset::kWeighted: return FeelPreset::kNatural;
		case FeelPreset::kNatural: return FeelPreset::kSnappy;
		default: return FeelPreset::kWeighted;
		}
	}
}
