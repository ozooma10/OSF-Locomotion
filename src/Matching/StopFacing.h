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
		bool fromTurn = false;
		bool fromWalkCut = false;
		ClipGait pivotGait = ClipGait::kIdle;
		bool cameraBrake = false;

		// A moving reversal is already committed. Waiting out another key
		// gap here advances the old pivot into its push-off before braking.
		[[nodiscard]] bool ContinuesReversal(const ClipEntry* clip) const noexcept
		{
			return clip && clip->isTurn && clip->isTurn180 && clip->turnDir * turnCw > 0.0f;
		}

		[[nodiscard]] static StopFacing Predict(float heading, float desiredHeading, float vx, float vy,
			float headingRate, float cameraRate, float committedTurnSign = 0.0f, const ClipEntry* pivot = nullptr) noexcept
		{
			if (!std::isfinite(heading) || !std::isfinite(desiredHeading) || !std::isfinite(headingRate) ||
			    !std::isfinite(cameraRate) || !std::isfinite(vx) || !std::isfinite(vy)) return {};

			StopFacing plan{};
			plan.releaseHeading = heading;
			// At the plant, velocity passes through zero and can already point
			// behind the body. The outgoing turn still has a foot and a side.
			const float lead = std::clamp(cameraRate * 0.10f, -0.26f, 0.26f);
			float delta = Math::WrapPi(desiredHeading - heading + lead);
			const bool turning = pivot && pivot->isTurn && pivot->turnDir != 0 &&
				(pivot->turnDir * delta > 0.0f || (pivot->isTurn180 && std::abs(delta) > 172.0f * Math::kDegToRad));
			if (!turning && vx * vx + vy * vy < 0.01f) return {};
			plan.fromTurn = turning;
			plan.fromWalkCut = turning && pivot->gait == ClipGait::kWalk && !pivot->isTurn180;
			// Carry a little of the incoming turn, even for a forward brake.
			if (std::abs(headingRate) > 0.20f)
				plan.coastCw = std::clamp(headingRate * 0.11f, -0.32f, 0.32f);

			const float travel = Math::WrapPi(std::atan2(vx, vy) - heading);
			if (!turning && std::abs(travel) >= 50.0f * Math::kDegToRad) {
				// Back/side stops absorb momentum across the body. A reface
				// would incorrectly start with a forward step in this case.
				plan.style = std::abs(travel) >= 135.0f * Math::kDegToRad ? StopStyle::kBack :
					(travel < 0 ? StopStyle::kLeft : StopStyle::kRight);
				return plan;
			}

			// On a quarter turn the planted foot can still trail the capsule
			// by a full step. Finish that step with a forward brake instead of
			// starting another 90-degree turn on the other foot.
			const float forwardLimit = plan.fromWalkCut ? 65.0f : 55.0f;
			if (std::abs(delta) < forwardLimit * Math::kDegToRad) {
				if (turning) {
					plan.coastCw = 0.0f;
					plan.turnCw = delta;
				}
				return plan;
			}
			// A reversal can have committed a foot before any measurable yaw.
			// Keep that side across the ±180° seam, then fall back to turn rate.
			const float side = turning ? pivot->turnDir : (std::abs(committedTurnSign) > 0.5f ? committedTurnSign : headingRate);
			if (std::abs(delta) > 172.0f * Math::kDegToRad && std::abs(side) > 0.35f && side * delta < 0.0f)
				delta += std::copysign(Math::kTwoPi, side);
			const bool jogReversal = turning && pivot->isTurn180 && pivot->gait == ClipGait::kRunTurn;
			// The outgoing jog can still be rotating quickly when the first
			// braking step lands. Carry that speed through the approach, then
			// let the reface clip turn through the remaining angle.
			if (jogReversal)
				plan.coastCw = delta * std::clamp(headingRate * 0.30f / delta, 0.0f, 0.40f);
			const bool halfTurn = std::abs(delta) >= 135.0f * Math::kDegToRad;
			plan.style = halfTurn ? (delta < 0 ? StopStyle::kLeft180 : StopStyle::kRight180) :
				(delta < 0 ? StopStyle::kLeft90 : StopStyle::kRight90);
			plan.turnCw = delta;
			return plan;
		}

		[[nodiscard]] float Coast(float elapsed) const noexcept
		{
			const float tau = cameraBrake ? 0.15f : 0.11f;
			return coastCw * (1.0f - std::exp(-std::max(elapsed, 0.0f) / tau));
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
			const bool standing = clip.isStandTurn && intent.fromTurn;
			if ((!standing && (!clip.isStop || clip.stopStyle != intent.style)) || clip.isCrouch || clip.gait == ClipGait::kSprint)
				return;
			if (clip.RefacingStop() || standing) {
				entryYaw = -TurnPhaseMatcher::RemainingYawCcw(db, clip, time);
				if (!std::isfinite(entryYaw) || entryYaw * intent.turnCw <= 0.0f || std::abs(entryYaw) < 0.5f)
					return;
			}
			plan = intent;
			if (standing) plan.coastCw = 0.0f;
			if (entryYaw != 0.0f) {
				plan.turnCw += Math::WrapPi(intent.releaseHeading - heading);
			} else if (intent.fromTurn || intent.cameraBrake) {
				// A forward brake can finish the last part of a pivot. The
				// capsule may already be several steps ahead of the pose.
				plan.coastCw = Math::WrapPi(intent.releaseHeading + intent.turnCw - heading);
				plan.turnCw = 0.0f;
			}
			startHeading = heading;
			startTime = time;
		}

		[[nodiscard]] float HeadingAt(const MotionDatabase& db, const ClipEntry& clip, float time) const noexcept
		{
			float fraction = entryYaw != 0.0f ?
				std::clamp(1.0f + TurnPhaseMatcher::RemainingYawCcw(db, clip, time) / entryYaw, 0.0f, 1.0f) : 0.0f;
			// A running pivot keeps rotating while the incoming brake is
			// still on its approach. Carry that motion through the crossfade.
			if (plan.fromTurn && entryYaw != 0.0f && clip.gait == ClipGait::kRunStop) {
				if (plan.pivotGait == ClipGait::kSprint) {
					// A sprint can release before either foot has landed. Let
					// the braking step take weight before spending its rotation.
					fraction = std::min(fraction, Math::Smoothstep(0.14f, 0.94f, time - startTime));
				} else if (plan.pivotGait == ClipGait::kRunTurn && std::abs(plan.turnCw) >= 135.f * Math::kDegToRad) {
					// Don't spend the entire turn impulse in the first third of
					// the braking step and then wait for the clip to catch up.
					fraction = std::max(fraction, Math::Smoothstep(0.0f, 0.95f, time - startTime));
				} else {
					const float carry = 0.25f * Math::Smoothstep(0.0f, 0.34f, time - startTime);
					fraction += (1.0f - fraction) * carry;
				}
			}
			if (entryYaw != 0.f && clip.gait == ClipGait::kWalk) {
				// A short release can select a walking brake before the
				// incoming foot begins to rotate. Keep the original turn side.
				if (plan.pivotGait == ClipGait::kRunTurn && std::abs(plan.turnCw) < 135.0f * Math::kDegToRad)
					fraction = std::max(fraction, Math::Smoothstep(0.f, .72f, time - startTime));
				if (plan.pivotGait == ClipGait::kWalk && std::abs(plan.turnCw) >= 135.f * Math::kDegToRad)
					fraction = std::max(fraction, Math::Smoothstep(0.f, 1.2f, time - startTime));
			}
			return Math::Wrap2Pi(startHeading + plan.AngleAt(time - startTime, fraction));
		}
	};
}
