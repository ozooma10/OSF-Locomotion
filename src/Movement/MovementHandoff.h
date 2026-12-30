#pragma once

// What movement tells animation. The filter tick, camera update and pose driver run on
// different threads, so related values are written and read together under one lock.

#include "Config/LocomotionConfig.h"
#include "Movement/SmoothMover.h"
#include "Movement/StepPath.h"
#if OSF_LOCOMOTION_DEV_TELEMETRY
#include "Telemetry/MovementTrace.h"
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <utility>

namespace OSF::Locomotion::Movement
{
	// One filter tick's analytical velocity and simulation step. Expires with the tick.
	struct MotionSample
	{
		bool                         braking = false;
		bool                         hasVelocity = false;
		float                        velX = 0.0f;
		float                        velY = 0.0f;
		float                        strideScale = 1.f;  // Applied to this velocity, independent of the next pose.
		StopHeading                  stopHeading{};
		bool                         hasSimDt = false;
		float                        simDt = 0.0f;
		std::uint16_t                releasedKey = 0;  // Single key or diagonal ahead of the UI queue for this tick.
		bool                         hasMoverState = false;
		SmoothMover::PredictionState moverState{};
		std::optional<float>         cutHeading;          // SaberAssist turns the body to it and moves it. The camera has no say.
		bool                         cutWalks = false;    // The feet follow the velocity then. Else they come to a stand.
		std::optional<CutSteps>      cutSteps;            // For SaberFootwork. Also for a while after a cut.
#if OSF_LOCOMOTION_DEV_TELEMETRY
		Telemetry::MovementTrace     trace{};
#endif
	};

	// Gait and turn state from the last smoothed tick. Holds until movement changes it.
	struct SteeringState
	{
		bool  reversalBrake = false;
		bool  reversalPivot = false;
		bool  walkMode = false;
		bool  sprinting = false;
		float committedTurnSign = 0.0f;
		float activeTurnSign = 0.0f;
		float speedScale = 1.0f;
		float targetSpeedMps = -1.0f;  // Negative when the clip speed decides.

		void EndTurn() noexcept
		{
			reversalBrake = reversalPivot = false;
			committedTurnSign = activeTurnSign = 0.0f;
		}

		bool operator==(const SteeringState&) const = default;
	};

	struct CameraState
	{
		bool                 directionalEnabled = false;
		bool                 loweredWeapon360 = false;
		bool                 meleeOrbit = false;  // Independent facing with the drawn combat bank.
		bool                 saberAssist = false;  // Keeps 360 movement with a raised lightsaber.
		bool                 drawCarry = false;  // A fresh draw keeps the pace the player had.
		bool                 combatSnapAlign = false;
		bool                 freeOrbiting = false;  // Free orbit or vanity camera, detached from actor facing.
		bool                 scannerOpen = false;
		bool                 starfieldShowsBody = false;  // In first person, as in a pilot seat.
		std::optional<float> worldYaw;              // Radians. Already includes any orbit rotation.
		std::optional<float> worldPitch;            // Radians, positive looking up.
	};

	struct MovementFrame
	{
		Config::SettingsSnapshot settings;  // The revision that produced motion while it is fresh.
		MotionSample             motion{};
		SteeringState            steering{};
		CameraState              camera{};
	};

	class MovementHandoff
	{
	public:
		using Clock = std::chrono::steady_clock;

		static constexpr std::chrono::milliseconds kMotionLifetime{ 65 };
		static constexpr std::chrono::milliseconds kClockTolerance{ 5 };

		[[nodiscard]] MovementFrame Read(bool nativeOverride, Clock::time_point now = Clock::now()) const
		{
			std::scoped_lock lock{ m_lock };
			MovementFrame out{ .settings = m_settings.Active(), .steering = m_steering, .camera = m_camera };
			if (!m_tickTime || now - *m_tickTime < -kClockTolerance || now - *m_tickTime > kMotionLifetime) {
				return out;
			}
			out.settings = m_tickSettings;
			out.motion = m_motion;
			if (!m_smoothing || nativeOverride) {
				out.motion.hasVelocity = false;
				out.motion.strideScale = 1.f;
				out.motion.hasMoverState = false;
			}
			return out;
		}

		[[nodiscard]] CameraState Camera() const
		{
			std::scoped_lock lock{ m_lock };
			return m_camera;
		}

		void PublishTick(float deltaTime, const MotionSample& motion, const SteeringState& steering, bool smoothing,
			Clock::time_point now = Clock::now())
		{
			std::scoped_lock lock{ m_lock };
			m_steering = steering;
			m_smoothing = smoothing;
			StoreTickLocked(deltaTime, motion, now);
		}

		// The filter ran without steering the player. Keep the last gait state.
		void PublishYieldedTick(float deltaTime, Clock::time_point now = Clock::now())
		{
			std::scoped_lock lock{ m_lock };
			StoreTickLocked(deltaTime, {}, now);
		}

		void PublishExternalDriveTick(float deltaTime, Clock::time_point now = Clock::now())
		{
			std::scoped_lock lock{ m_lock };
			m_steering.reversalBrake = m_steering.reversalPivot = false;
			m_smoothing = false;
			StoreTickLocked(deltaTime, {}, now);
		}

		// Changes steering and camera state together. Only StopSmoothing may be called from the callback.
		template <class Change>
		void Update(Change&& change)
		{
			std::scoped_lock lock{ m_lock };
			std::forward<Change>(change)(m_steering, m_camera);
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		template <class Change>
		void UpdateTrace(Change&& change)
		{
			std::scoped_lock lock{ m_lock };
			std::forward<Change>(change)(m_motion.trace);
		}
#endif

		// Movement hooks poll these on every call, so they stay readable without the lock.
		[[nodiscard]] bool Smoothing() const noexcept { return m_smoothing; }
		[[nodiscard]] bool HasStopHeading() const noexcept { return m_hasStopHeading; }
		[[nodiscard]] bool HasCutHeading() const noexcept { return m_hasCutHeading; }

		void StopSmoothing() noexcept
		{
			m_smoothing = false;
			m_hasStopHeading = false;
			m_hasCutHeading = false;
		}

		void ClearStopHeading() noexcept { m_hasStopHeading = false; }

		[[nodiscard]] Config::SettingsSnapshot Settings() const
		{
			std::scoped_lock lock{ m_lock };
			return m_settings.Active();
		}

		[[nodiscard]] bool CanDrive(bool gameplayReady, bool rigCompatible) const
		{
			std::scoped_lock lock{ m_lock };
			return m_settings.CanDrive(gameplayReady, rigCompatible);
		}

		[[nodiscard]] bool CanDriveFirstPerson(bool gameplayReady) const
		{
			std::scoped_lock lock{ m_lock };
			return m_settings.CanDriveFirstPerson(gameplayReady);
		}

		void SelectSettings(const Config::SettingsSnapshot& latest)
		{
			std::scoped_lock lock{ m_lock };
			const bool braking = m_steering.reversalBrake || m_steering.reversalPivot || (m_motion.braking && m_smoothing);
			if (!m_settings.Select(latest, /*paused=*/false, braking)) return;
			// Keep the last valid command and its prediction parameters paired until the next filter tick.
			if (!m_motion.hasVelocity || !latest->profile.enabled || !m_smoothing ||
				latest->profile.enableMotionMatching != m_tickSettings->profile.enableMotionMatching ||
				latest->profile.enableDirectional != m_tickSettings->profile.enableDirectional) {
				ClearTickLocked();
			}
		}

		void EndCompose(const Config::SettingsSnapshot& settings, bool busy)
		{
			std::scoped_lock lock{ m_lock };
			m_settings.EndCompose(settings, busy);
		}

		void ResetPose()
		{
			std::scoped_lock lock{ m_lock };
			m_settings.Reset();
		}

		// Active settings and the enabled flag survive a world change.
		void OnWorldReset()
		{
			std::scoped_lock lock{ m_lock };
			m_settings.Reset();
			m_steering = {};
			m_camera = { .directionalEnabled = m_camera.directionalEnabled };
			m_smoothing = false;
			ClearTickLocked();
		}

	private:
		void StoreTickLocked(float deltaTime, const MotionSample& motion, Clock::time_point now)
		{
			m_motion = motion;
			if (std::isfinite(deltaTime) && deltaTime > 0.001f && deltaTime < 0.08f) {
				m_motion.hasSimDt = true;
				m_motion.simDt = deltaTime;
			}
			m_tickSettings = m_settings.Active();
			m_tickTime = now;
			m_hasStopHeading = m_motion.stopHeading.Active();
			m_hasCutHeading = m_motion.cutHeading.has_value();
		}

		void ClearTickLocked()
		{
			m_motion = {};
			m_tickSettings = m_settings.Active();
			m_tickTime.reset();
			m_hasStopHeading = false;
			m_hasCutHeading = false;
		}

		mutable std::mutex               m_lock;
		Config::MovementSettings         m_settings{};
		Config::SettingsSnapshot         m_tickSettings;
		std::optional<Clock::time_point> m_tickTime;
		MotionSample                     m_motion{};
		SteeringState                    m_steering{};
		CameraState                      m_camera{};
		std::atomic_bool                 m_smoothing{ false };
		std::atomic_bool                 m_hasStopHeading{ false };
		std::atomic_bool                 m_hasCutHeading{ false };
	};
}
