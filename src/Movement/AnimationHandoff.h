#pragma once

// What animation tells movement. The pose driver publishes one finished frame, so a filter
// tick never sees this frame's permissions with the previous frame's clip drive.

#include "Movement/SmoothMover.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>

namespace OSF::Locomotion::Movement
{
	struct AnimationFeedback
	{
		bool            rigCompatible = false;
		bool            smoothMoverAllowed = false;
		bool            combatSmoothAllowed = false;
		bool            nativeMovementOverride = false;
		bool            powerTargetAimActive = false;
		bool            loweredWeapon360Blocked = false;
		bool            turnForEvade = false;  // The override is only a roll, which still needs the body to face the camera.
		bool            carriesGun = false;      // Our arms take a lowered pistol or heavy weapon along.
		bool            loweredArmsRun = false;  // We carry a pistol, which Starfield's run holds better than its jog.
		std::uint32_t   facingBlockers = 0;  // FacingBlocker
		float           capsuleVelX = 0.0f;  // Smoothed capsule world velocity (m/s).
		float           capsuleVelY = 0.0f;
		RootMotionDrive rootMotion{};        // Live clip speed, apex and yaw for turns and stops.

		[[nodiscard]] bool AllowsSmoothing() const noexcept
		{
			return !nativeMovementOverride && (smoothMoverAllowed || combatSmoothAllowed);
		}
	};

	class AnimationHandoff
	{
	public:
		using Clock = std::chrono::steady_clock;

		static constexpr std::chrono::milliseconds kRootMotionLifetime{ 120 };
		static constexpr std::chrono::milliseconds kClockTolerance{ 10 };

		// Returns whether the frame carries a usable root-motion drive.
		[[nodiscard]] bool Publish(const AnimationFeedback& feedback, Clock::time_point now = Clock::now())
		{
			std::scoped_lock lock{ m_lock };
			m_feedback = feedback;
			m_feedback.rootMotion = Bounded(feedback.rootMotion);
			m_publishTime = now;
			return m_feedback.rootMotion.mode != RootMotionMode::kNone;
		}

		// Permissions hold until the next frame. Root motion expires if animation stops advancing.
		[[nodiscard]] AnimationFeedback Read(Clock::time_point now = Clock::now()) const
		{
			std::scoped_lock lock{ m_lock };
			auto out = m_feedback;
			if (now - m_publishTime < -kClockTolerance || now - m_publishTime > kRootMotionLifetime) {
				out.rootMotion = {};
			}
			return out;
		}

		void ClearRootMotion()
		{
			std::scoped_lock lock{ m_lock };
			m_feedback.rootMotion = {};
		}

		// Third person ended. Drop everything that turns or drives the player.
		void EndSteering()
		{
			std::scoped_lock lock{ m_lock };
			m_feedback.powerTargetAimActive = false;
			m_feedback.rootMotion = {};
		}

		void Reset()
		{
			std::scoped_lock lock{ m_lock };
			m_feedback = {};
		}

	private:
		[[nodiscard]] static RootMotionDrive Bounded(RootMotionDrive drive) noexcept
		{
			if (drive.mode == RootMotionMode::kNone || !std::isfinite(drive.speedMps) || !std::isfinite(drive.stopHeadingRad)) {
				return {};
			}
			drive.speedMps = std::clamp(drive.speedMps, 0.0f, 10.0f);
			drive.hasYawRate = drive.hasYawRate && std::isfinite(drive.yawRateCw);
			drive.yawRateCw = std::isfinite(drive.yawRateCw) ? std::clamp(drive.yawRateCw, -12.0f, 12.0f) : 0.0f;
			return drive;
		}

		mutable std::mutex m_lock;
		AnimationFeedback  m_feedback{};
		Clock::time_point  m_publishTime{};
	};
}
