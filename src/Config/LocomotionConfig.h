#pragma once

// The INI supplies a preset and optional [Tuning] overrides.

#include "Animation/BodyDynamics.h"
#include "Animation/LeanAndLook.h"
#include "Animation/OffsetRootBone.h"
#include "Config/LocomotionOptions.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/SmoothMover.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace OSF::Locomotion::Config
{
	struct FeelProfile : UserOptions
	{
		struct CurveLagPolicy
		{
			float baseLag = 0.28f;
		};

		struct TurnTimingPolicy
		{
			bool  matchJogPushOff = false;
			bool  restoreSprintPushOffCadence = false;
			bool  holdCrouchTurnMinRate = false;
			bool  capLateWalkReversalYaw = false;
			float lateWalkReversalMaxYawScale = 0.36f;
		};

		struct RootRotationPolicy
		{
			bool  useClipHalfLifeOverrides = false;
			float sprintPlantHalfLifeSec = 0.85f;
			float sprintPlantMaxOffsetRad = 3.0f;
			float crouchTurn180HalfLifeSec = 0.20f;
			float startTurn180HalfLifeSec = 0.55f;
			float walkTurn180HalfLifeSec = 0.095f;
			float walkPlantHalfLifeSec = 0.65f;
			float walkPlantMaxOffsetRad = 2.2f;
			float runTurn90HalfLifeSec = 0.13f;
			float walkTurn90HalfLifeSec = 0.31f;
			float walkTurn90MaxOffsetRad = 1.75f;
			float walkCutStopIdleHalfLifeSec = 0.17f;
			float walkReface90IdleHalfLifeSec = 0.255f;
			float walkStopMaxOffsetRad = 1.45f;
			float sprintPivotRefaceMaxOffsetRad = 2.8f;
		};

		struct SpeedScalingPolicy
		{
			bool scaleShortStopDecel = false;
			bool scaleStraightLaunchAccel = false;
		};

		float                                            walkSpeedMps = Movement::kWalkSpeedMps;
		float                                            stopDebounceSec = 0.045f;
		Movement::SmoothMover::Config                    mover{};
		Matching::TrajectoryPredictor::Config            trajectory{};
		Animation::OffsetRootBoneController::Config      offsetRoot{};

		Animation::AdditiveLeanAndLookController::Config leanAndLook{};
		Animation::GroundedBodyDynamicsController::Config bodyDynamics{};
		float                                            pelvisDynamicsScale = 1.0f;
		float                                            suitClearanceScale = 1.0f;

		float                                            blendScale = 1.00f;
		float                                            turn180SpeedScale = 1.00f;

		CurveLagPolicy                                   curveLag{};
		TurnTimingPolicy                                 turnTiming{};
		RootRotationPolicy                               rootRotation{};
		SpeedScalingPolicy                               speedScaling{};

		[[nodiscard]] float CurveLag(bool moving, float speed) const noexcept;

		[[nodiscard]] Matching::TurnPhaseMatcher::Config TurnTiming(
			const Matching::ClipEntry& clip, bool sprintPlant = false) const noexcept;

		[[nodiscard]] Animation::OffsetRootBoneController::Config RootRotation(
			const Matching::ClipEntry& clip, const Matching::StopFacing& brake,
			bool sprintPlant = false, float elapsed = 0.f) const noexcept;

		void SyncTrajectoryFromMover() noexcept
		{
			trajectory.mover = mover;
			trajectory.crispStops = (mover.stopMinDecelMps2 > 2.5f);
		}

		[[nodiscard]] static const char* SpeedProfileName(SpeedProfile speed) noexcept
		{
			switch (speed) {
			case SpeedProfile::kCustom:
				return "Custom";
			case SpeedProfile::kFastSprint:
				return "Fast Sprint";
			case SpeedProfile::kVanilla:
				return "Vanilla";
			case SpeedProfile::kMatched:
			default:
				return "Matched";
			}
		}

		[[nodiscard]] static constexpr float SpeedProfileWalkMps(SpeedProfile speed) noexcept
		{
			return (speed == SpeedProfile::kVanilla) ? Movement::kVanillaWalkSpeedMps : Movement::kWalkSpeedMps;
		}

		[[nodiscard]] static constexpr float SpeedProfileJogMps(SpeedProfile speed) noexcept
		{
			return (speed == SpeedProfile::kVanilla) ? Movement::kVanillaJogSpeedMps : Movement::kJogSpeedMps;
		}

		[[nodiscard]] static constexpr float SpeedProfileSprintMps(SpeedProfile speed) noexcept
		{
			return (speed == SpeedProfile::kVanilla || speed == SpeedProfile::kFastSprint)
				? Movement::kVanillaSprintSpeedMps
				: Movement::kSprintSpeedMps;
		}

		[[nodiscard]] static const char* FirstPersonModeName(FirstPersonMode mode) noexcept
		{
			switch (mode) {
			case FirstPersonMode::kAdaptive:
				return "Adaptive";
			case FirstPersonMode::kVanilla:
			default:
				return "Vanilla";
			}
		}

		[[nodiscard]] static const char* PresetName(FeelPreset preset) noexcept
		{
			switch (preset) {
			case FeelPreset::kWeighted:
				return "Weighted";
			case FeelPreset::kSnappy:
				return "Snappy";
			case FeelPreset::kNatural:
			default:
				return "Natural";
			}
		}

		[[nodiscard]] static FeelProfile MakePreset(
			FeelPreset preset,
			SpeedProfile speed = SpeedProfile::kFastSprint) noexcept;

	private:
		friend struct Preferences;

		void ApplySpeedProfile() noexcept;
		[[nodiscard]] static FeelProfile BasePreset(const UserOptions& options) noexcept;
	};

	// Only explicitly supplied INI values override a fresh preset.
	struct TuningOverrides
	{
		std::optional<float> yawSmoothHalfLifeSec;
		std::optional<float> jogTurnRateRadS;
		std::optional<float> sprintTurnRateRadS;
		std::optional<float> lateralFrictionRate;
		std::optional<float> accelRate;
		std::optional<float> blendScale;
		std::optional<float> armCarriageDeg;
		std::optional<float> leanHalfLifeSec;
		std::optional<float> slopePostureScale;
		std::optional<float> pelvisDynamicsScale;

		bool operator==(const TuningOverrides&) const = default;

		void ApplyTo(FeelProfile& prof) const noexcept;
	};

	struct Preferences
	{
		UserOptions          options;
		TuningOverrides      tuning;
		std::optional<float> liveArm;
		BodyPercentages      body;
		MovementPercentages  movement;
		bool                 vanilla = false;  // Starfield moves and animates the player this session, whatever the options say.

		bool operator==(const Preferences&) const = default;

		[[nodiscard]] FeelProfile Resolve() const noexcept;

		// With a lightsaber in hand, for SaberAssist.
		[[nodiscard]] FeelProfile ResolveForSaber() const noexcept;
	};

	Preferences ParsePreferences(const std::string& text, IniIssues& issues);
	bool        ParseIniText(const std::string& text, FeelProfile& outProfile);
	bool        ReadIni(const std::filesystem::path& path, Preferences& prefs, IniIssues& issues);
	bool        LoadFromFile(const std::filesystem::path& path, FeelProfile& outProfile);

	struct SettingsRevision
	{
		std::uint32_t version;
		FeelProfile   profile;
		bool          forSaber = false;
	};
	using SettingsSnapshot = std::shared_ptr<const SettingsRevision>;

	// The camera selects a revision before movement. A sample retains that
	// immutable revision even when another edit arrives before compose.
	class MovementSettings
	{
	public:
		[[nodiscard]] const SettingsSnapshot& Active() const noexcept { return m_active; }

		[[nodiscard]] bool CanDrive(bool gameplayReady, bool rigCompatible) const noexcept
		{
			return gameplayReady && rigCompatible && m_active && m_active->profile.enabled;
		}

		[[nodiscard]] bool CanDriveFirstPerson(bool gameplayReady) const noexcept
		{
			return gameplayReady && m_active && m_active->profile.enabled &&
				m_active->profile.enableDirectional &&
				m_active->profile.firstPersonMode == FirstPersonMode::kAdaptive;
		}

		bool Select(SettingsSnapshot latest, bool paused, bool brakingOrPivoting) noexcept
		{
			if (m_active == latest || paused) return false;
			// A master handoff must also work if a clip can no longer advance.
			if (m_active && latest->profile.enabled == m_active->profile.enabled &&
				(m_poseBusy || brakingOrPivoting)) return false;
			m_poseBusy = false;
			m_active = std::move(latest);
			return true;
		}

		void EndCompose(const SettingsSnapshot& sample, bool busy) noexcept
		{
			if (sample == m_active) m_poseBusy = busy;
		}

		void Reset() noexcept { m_poseBusy = false; }

	private:
		SettingsSnapshot m_active;
		bool             m_poseBusy = false;
	};

	class RuntimeConfig
	{
	public:
		static RuntimeConfig& GetSingleton()
		{
			static RuntimeConfig instance;
			return instance;
		}

		bool LoadIni(const std::filesystem::path& path, IniIssues& issues)
		{
			Preferences prefs{};
			const bool found = ReadIni(path, prefs, issues);
			std::scoped_lock lock{ m_lock };
			PublishLocked(prefs);
			return found;
		}

		bool LoadIniText(const std::string& text)
		{
			IniIssues issues{};
			const auto prefs = ParsePreferences(text, issues);
			std::scoped_lock lock{ m_lock };
			return PublishLocked(prefs);
		}

		void ClearIniTuningOverrides()
		{
			std::scoped_lock lock{ m_lock };
			auto prefs = m_preferences;
			prefs.tuning = {};
			PublishLocked(prefs);
		}

		[[nodiscard]] FeelProfile Snapshot() const
		{
			std::scoped_lock l{ m_lock };
			return m_snapshot->profile;
		}

		[[nodiscard]] SettingsSnapshot Latest(bool withSaber = false) const
		{
			std::scoped_lock lock{ m_lock };
			return withSaber && m_saberSnapshot ? m_saberSnapshot : m_snapshot;
		}

		[[nodiscard]] bool Current(const SettingsSnapshot& snapshot, bool withSaber = false) const noexcept
		{
			return snapshot && snapshot->version == m_version.load(std::memory_order_acquire) && snapshot->forSaber == withSaber;
		}

		// Steady frames need only the atomic version check.
		bool SnapshotIfChanged(std::uint32_t& ioCachedVersion, FeelProfile& ioProfile) const
		{
			const std::uint32_t v = m_version.load(std::memory_order_acquire);
			if (v == ioCachedVersion) {
				return false;
			}
			std::scoped_lock l{ m_lock };
			ioProfile = m_snapshot->profile;
			ioCachedVersion = m_version.load(std::memory_order_relaxed);
			return true;
		}

		[[nodiscard]] FeelPreset TogglePreset()
		{
			std::scoped_lock l{ m_lock };
			const auto next = NextPreset(m_preferences.options.preset);
			auto prefs = m_preferences;
			prefs.options.preset = next;
			PublishLocked(prefs);
			return next;
		}

		bool Apply(const SettingsUpdate& update)
		{
			if (!update.Valid()) return false;
			std::scoped_lock lock{ m_lock };
			auto prefs = m_preferences;
			auto& options = prefs.options;
			if (update.preset) options.preset = *update.preset;
			if (update.speedProfile) options.speedProfile = *update.speedProfile;
			if (update.firstPersonMode) options.firstPersonMode = *update.firstPersonMode;
			if (update.enabled) options.enabled = *update.enabled;
			if (update.vanilla) prefs.vanilla = *update.vanilla;
			if (update.directional) options.enableDirectional = *update.directional;
			if (update.loweredWeapon360) options.enableLoweredWeapon360 = *update.loweredWeapon360;
			if (update.saberAssist) options.enableSaberAssist = *update.saberAssist;
			if (update.motionMatching) options.enableMotionMatching = *update.motionMatching;
			if (update.combatLocomotion) options.enableCombatLocomotion = *update.combatLocomotion;
			if (update.armCarriageDeg) prefs.liveArm = static_cast<float>(*update.armCarriageDeg);
			if (update.body) prefs.body = *update.body;
			if (update.jumpAnimations) options.jumpAnimations = *update.jumpAnimations;
			if (update.wallBracing) options.wallBracing = *update.wallBracing;
			if (update.detailedLogging) options.detailedLogging = *update.detailedLogging;
			if (update.customSpeeds) options.customSpeeds = *update.customSpeeds;
			if (update.movement) prefs.movement = *update.movement;
			return PublishLocked(prefs);
		}

	private:
		bool PublishLocked(const Preferences& prefs)
		{
			if (prefs == m_preferences) return true;
			const auto profile = prefs.Resolve();
			const auto& m = profile.mover;
			if (!(m.walkSpeedMps > 0.0f &&
				m.walkSpeedMps < m.jogSpeedMps && m.jogSpeedMps < m.sprintSpeedMps &&
				std::isfinite(m.sprintSpeedMps))) return false;
			const auto next = m_version.load(std::memory_order_relaxed) + 1u;
			m_snapshot = std::make_shared<const SettingsRevision>(next, profile);
			m_saberSnapshot = profile.enableSaberAssist
				? std::make_shared<const SettingsRevision>(next, prefs.ResolveForSaber(), true)
				: nullptr;
			m_preferences = prefs;
			m_version.store(next, std::memory_order_release);
			return true;
		}

		RuntimeConfig() = default;
		mutable std::mutex         m_lock;
		std::atomic<std::uint32_t> m_version{ 1u };
		Preferences                m_preferences{};
		SettingsSnapshot           m_snapshot = std::make_shared<const SettingsRevision>(1u, m_preferences.Resolve());
		SettingsSnapshot           m_saberSnapshot;  // None without SaberAssist.
	};
}
