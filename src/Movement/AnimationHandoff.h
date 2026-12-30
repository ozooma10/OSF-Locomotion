#pragma once

// What animation tells movement. The pose driver publishes one finished frame, so a filter
// tick never sees this frame's permissions with the previous frame's clip drive.

#include "Math/Vec2.h"
#include "Movement/MeleeFacing.h"
#include "Movement/SmoothMover.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>

namespace OSF::Locomotion::Movement
{
	// Actor-local travel of a full-body attack. Zero velocity plants the feet
	// while an inactive step leaves travel to the game.
	struct MeleeStep
	{
		bool  active = false;
		float rightMps = 0.0f;
		float forwardMps = 0.0f;
		// Armed travel keeps steering alive. Its axes follow the camera,
		// while the attack uses the body's own facing.
		std::optional<float> travelYaw;
		bool carryVelocity = false;

		[[nodiscard]] std::optional<Math::Vec2> ExitVelocity() const noexcept
		{
			if (!active || !carryVelocity || !travelYaw) return {};
			return Math::Turned({ rightMps, forwardMps }, *travelYaw);
		}
	};

	struct AnimationFeedback
	{
		bool            rigCompatible = false;
		bool            smoothMoverAllowed = false;
		bool            combatSmoothAllowed = false;
		bool            nativeMovementOverride = false;
		bool            powerTargetAimActive = false;
		bool            loweredWeapon360Blocked = false;
		bool            loweredArmsRun = false;  // Starfield's run holds a lowered pistol steadier than its jog.
		bool            oneHandedMelee = false;
		std::uint32_t   facingBlockers = 0;  // FacingBlocker
		float           capsuleVelX = 0.0f;  // Smoothed capsule world velocity (m/s).
		float           capsuleVelY = 0.0f;
		RootMotionDrive rootMotion{};        // Live clip speed, apex and yaw for turns and stops.
		MeleeStep       meleeStep{};
		MeleeFacing     meleeFacing{};
		float           combatRunMps = 0.0f;
		float           lightPace = 1.f;

		// The step overrides strafe completely. Scale only the copy used
		// for displacement so its exit can still seed the nominal gait.
		[[nodiscard]] MeleeStep DrivenStep(bool moving, bool cancelled) const noexcept
		{
			auto step = meleeStep;
			if (!step.travelYaw || lightPace == 1.f) return step;
			if (!moving) return {};  // Let the mover brake from the physical speed.
			if (cancelled) return step;
			step.rightMps *= lightPace;
			step.forwardMps *= lightPace;
			return step;
		}

		[[nodiscard]] float CombatPace(float native, bool running) const noexcept
		{
			return running && combatRunMps > 0.0f ? std::min(native, combatRunMps) : native;
		}

		[[nodiscard]] bool BlocksSteering() const noexcept
		{
			return nativeMovementOverride || (meleeStep.active && !meleeStep.travelYaw);
		}

		[[nodiscard]] bool AllowsSmoothing() const noexcept
		{
			return !BlocksSteering() && (smoothMoverAllowed || combatSmoothAllowed);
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
			if (!(feedback.lightPace >= .2f && feedback.lightPace <= 1.3f)) m_feedback.lightPace = 1.f;
			m_feedback.meleeStep = Bounded(feedback.meleeStep, m_feedback.lightPace);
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
				out.meleeStep = {};
				out.meleeFacing = {};
				out.combatRunMps = 0.0f;
				out.lightPace = 1.f;
			}
			return out;
		}

		// Steering stops during a full-body attack. Only clear the turn/stop drive here.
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
			m_feedback.meleeStep = {};
			m_feedback.meleeFacing = {};
			m_feedback.combatRunMps = 0.0f;
			m_feedback.lightPace = 1.f;
		}

		void Reset()
		{
			std::scoped_lock lock{ m_lock };
			m_feedback = {};
		}

	private:
		static constexpr float kMaxSpeedMps = 10.0f;

		[[nodiscard]] static MeleeStep Bounded(MeleeStep step, float& lightPace) noexcept
		{
			if (!step.active || (step.travelYaw && !std::isfinite(*step.travelYaw))) return {};
			const float speed = std::hypot(step.rightMps, step.forwardMps);
			if (!std::isfinite(speed)) return {};
			if (speed > kMaxSpeedMps) {
				const float scale = kMaxSpeedMps / speed;
				step.rightMps *= scale;
				step.forwardMps *= scale;
			}
			if (step.travelYaw && lightPace > 1.f && speed * lightPace > kMaxSpeedMps)
				lightPace = kMaxSpeedMps / std::min(speed, kMaxSpeedMps);
			return step;
		}

		[[nodiscard]] static RootMotionDrive Bounded(RootMotionDrive drive) noexcept
		{
			if (drive.mode == RootMotionMode::kNone || !std::isfinite(drive.speedMps) || !std::isfinite(drive.stopHeadingRad)) {
				return {};
			}
			drive.speedMps = std::clamp(drive.speedMps, 0.0f, kMaxSpeedMps);
			drive.hasYawRate = drive.hasYawRate && std::isfinite(drive.yawRateCw);
			drive.yawRateCw = std::isfinite(drive.yawRateCw) ? std::clamp(drive.yawRateCw, -12.0f, 12.0f) : 0.0f;
			return drive;
		}

		mutable std::mutex m_lock;
		AnimationFeedback  m_feedback{};
		Clock::time_point  m_publishTime{};
	};
}
