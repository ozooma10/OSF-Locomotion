#pragma once

#include "Matching/TurnPhaseMatcher.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Matching
{
	// Freeze intent at release. Orbiting the camera during recovery must not
	// retarget the planted turn. All signed angles here are clockwise radians.
	struct StopFacing
	{
		StopStyle style = StopStyle::kForward;
		float coastCw = 0.0f;
		float turnCw = 0.0f;
		float releaseHeading = 0.0f;

		// A moving reversal is already committed. Waiting out another key
		// gap here advances the old pivot into its push-off before braking.
		[[nodiscard]] bool ContinuesReversal(const ClipEntry* clip) const noexcept
		{
			return clip && clip->isTurn && clip->isTurn180 && clip->turnDir * turnCw > 0.0f;
		}

		[[nodiscard]] static StopFacing Predict(float heading, float desiredHeading, float vx, float vy,
			float headingRate, float cameraRate, float committedTurnSign = 0.0f) noexcept
		{
			if (!std::isfinite(heading) || !std::isfinite(desiredHeading) || !std::isfinite(headingRate) ||
			    !std::isfinite(cameraRate) || !std::isfinite(vx) || !std::isfinite(vy) ||
			    vx * vx + vy * vy < 0.01f) return {};

			StopFacing plan{};
			plan.releaseHeading = heading;
			// Carry a little of the incoming turn, even for a forward brake.
			if (std::abs(headingRate) > 0.20f)
				plan.coastCw = std::clamp(headingRate * 0.11f, -0.32f, 0.32f);

			const float travel = Math::WrapPi(std::atan2(vx, vy) - heading);
			if (std::abs(travel) >= 50.0f * Math::kDegToRad) {
				// Back/side stops absorb momentum across the body. A reface
				// would incorrectly start with a forward step in this case.
				plan.style = std::abs(travel) >= 135.0f * Math::kDegToRad ? StopStyle::kBack :
					(travel < 0 ? StopStyle::kLeft : StopStyle::kRight);
				return plan;
			}

			const float lead = std::clamp(cameraRate * 0.10f, -0.26f, 0.26f);
			float delta = Math::WrapPi(desiredHeading - heading + lead);
			if (std::abs(delta) < 55.0f * Math::kDegToRad) return plan;
			// A reversal can have committed a foot before any measurable yaw.
			// Keep that side across the ±180° seam, then fall back to turn rate.
			const float side = std::abs(committedTurnSign) > 0.5f ? committedTurnSign : headingRate;
			if (std::abs(delta) > 172.0f * Math::kDegToRad && std::abs(side) > 0.35f && side * delta < 0.0f)
				delta += std::copysign(Math::kTwoPi, side);
			const bool halfTurn = std::abs(delta) >= 135.0f * Math::kDegToRad;
			plan.style = halfTurn ? (delta < 0 ? StopStyle::kLeft180 : StopStyle::kRight180) :
				(delta < 0 ? StopStyle::kLeft90 : StopStyle::kRight90);
			plan.turnCw = delta;
			return plan;
		}

		[[nodiscard]] float Coast(float elapsed) const noexcept
		{
			return coastCw * (1.0f - std::exp(-std::max(elapsed, 0.0f) / 0.11f));
		}

		[[nodiscard]] float AngleAt(float elapsed, float turnFraction) const noexcept
		{
			return std::lerp(Coast(elapsed), turnCw, turnFraction);
		}
	};

	// Drive a heading target from the same distance-matched cursor as the pose.
	// Sampling an absolute target makes repeated movement reads idempotent.
	struct StopRotation
	{
		StopFacing plan{};
		float startHeading = 0.0f;
		float startTime = 0.0f;
		float entryYaw = 0.0f;

		[[nodiscard]] bool Active() const noexcept { return plan.coastCw != 0.0f || plan.turnCw != 0.0f; }

		void Begin(const MotionDatabase& db, const ClipEntry& clip, const StopFacing& intent,
			float heading, float time) noexcept
		{
			*this = {};
			if (!clip.isStop || clip.stopStyle != intent.style || clip.isCrouch || clip.gait == ClipGait::kSprint)
				return;
			if (clip.RefacingStop()) {
				entryYaw = -TurnPhaseMatcher::RemainingYawCcw(db, clip, time);
				if (!std::isfinite(entryYaw) || entryYaw * intent.turnCw <= 0.0f || std::abs(entryYaw) < 0.5f)
					return;
			}
			plan = intent;
			if (clip.RefacingStop())
				plan.turnCw += Math::WrapPi(intent.releaseHeading - heading);
			startHeading = heading;
			startTime = time;
		}

		[[nodiscard]] float HeadingAt(const MotionDatabase& db, const ClipEntry& clip, float time) const noexcept
		{
			const float fraction = entryYaw != 0.0f ?
				std::clamp(1.0f + TurnPhaseMatcher::RemainingYawCcw(db, clip, time) / entryYaw, 0.0f, 1.0f) : 0.0f;
			return Math::Wrap2Pi(startHeading + plan.AngleAt(time - startTime, fraction));
		}
	};
}
