#pragma once

#include "Matching/MotionDatabase.h"
#include "Matching/TrajectoryPredictor.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string_view>

namespace OSF::Locomotion::Matching
{
	struct FootChangeInput
	{
		bool enabled = false;
		float dt = 0.0f;
		float velX = 0.0f, velY = 0.0f;  // m/s in the displayed body's axes
		float moveX = 0.0f, moveY = 0.0f;  // movement intent in the same axes
		std::int32_t currentClip = -1;
		float localTimeSec = 0.0f;
	};

	struct FootChangeSample
	{
		std::int32_t clipIndex = -1;
		float entrySec = 0.0f;
		bool continuing = false;
	};

	// These takes change which foot leads during straight travel. They do
	// not turn the body or decelerate a reversal. Sample just the transfer.
	class FootChange
	{
	public:
		void Configure(const MotionDatabase& db) noexcept
		{
			Reset();
			m_count = 0;
			for (std::size_t i = 0; i < db.clips.size() && m_count < m_takes.size(); ++i) {
				const auto& c = db.clips[i];
				if (!c.requiresGroundSelector) continue;
				const std::string_view name = c.name;
				const bool walk = name.contains("_Walk_");
				if ((!walk && !name.contains("_Run_")) ||
				    (!name.contains("_Shuffle_") && !name.contains("_Switch_")) ||
				    c.isLoop || c.isJump || c.isSlide || c.isCrouch || c.fps != 30.0f || c.frameCount < 12 ||
				    c.startFrameIndex > db.frames.size() || c.frameCount > db.frames.size() - c.startFrameIndex)
					continue;

				const bool forward = name.contains("_Shuffle_F_");
				const auto* f = db.frames.data() + c.startFrameIndex;
				// Side takes change R-leading to L-leading in Y. The forward
				// walk pair instead uncrosses the feet in X. Require a sustained
				// crossing so a brief early toe pass is not mistaken for it.
				auto lead = [forward](const MmdbFrame& pose) {
					return forward ? pose.lFootLocal[0] - pose.rFootLocal[0] :
					                 pose.rFootLocal[1] - pose.lFootLocal[1];
				};
				for (std::uint32_t k = 5; k + 4 < c.frameCount; ++k) {
					if (!(lead(f[k - 1]) > 0.0f && lead(f[k]) <= 0.0f &&
					      lead(f[k - 5]) > 0.03f && lead(f[k + 3]) < -0.035f)) continue;
					const auto& delta = f[k].trajPosXY[1];  // +200 ms
					const auto axis = Travel(delta[0], delta[1]);
					if (axis == Axis::kNone || (axis == Axis::kForward) != forward ||
					    !(std::abs(f[k].rootYawRate) < 0.1f)) continue;
					m_takes[m_count++] = { static_cast<std::int32_t>(i), k, axis, walk };
					break;
				}
			}
		}

		void Reset() noexcept
		{
			m_active = {};
			m_axis = Axis::kNone;
			m_age = 0.0f;
			m_cooldown = 0.0f;
		}

		[[nodiscard]] std::optional<FootChangeSample> Update(
			const MotionDatabase& db, const QueryFeatures& q, const FootChangeInput& in) noexcept
		{
			if (!m_count) return {};
			if (!in.enabled || !(in.dt > 0.0f && in.dt <= 0.1f) ||
			    !q.isMoving || q.isCrouching || q.sprintHeld || q.brakingFromSprint ||
			    q.inReversal || q.strafeReversal || q.strafeCut90 || q.sustainedCut90 ||
			    q.preparingWalkCut || q.steerSprint || !(q.turnAngleRad < 0.70f)) {
				Reset();
				return {};
			}
			m_cooldown = std::max(0.0f, m_cooldown - in.dt);
			const auto axis = Travel(in.moveX, in.moveY);
			const float speed = std::sqrt(in.velX * in.velX + in.velY * in.velY) / std::clamp(q.speedScale, 0.35f, 2.0f);
			// A lowering weapon can leave the new 360 bank facing sideways for
			// a few frames. Do not restart the strafe transfer during that turn.
			const bool aligned = axis != Axis::kNone && (q.strafeMode || axis == Axis::kForward) &&
				axis == Travel(in.velX, in.velY) &&
				(q.walkMode ? (speed >= 1.05f && speed <= 2.5f) : (speed >= 2.2f && speed <= 5.2f));
			if (!aligned || m_axis != axis) {
				m_active = {};
				m_axis = aligned ? axis : Axis::kNone;
				m_age = 0.0f;
				if (!aligned) return {};
			}
			m_age += in.dt;
			if (m_active.clipIndex >= 0) {
				m_active.elapsed += in.dt;
				if (m_active.clipIndex == in.currentClip && static_cast<std::size_t>(in.currentClip) < db.clips.size() &&
				    db.clips[in.currentClip].requiresGroundSelector && q.walkMode == m_active.walk &&
				    m_active.elapsed < 0.30f && in.localTimeSec >= m_active.entrySec - 0.001f &&
				    in.localTimeSec < m_active.endSec) {
					return FootChangeSample{ m_active.clipIndex, m_active.entrySec, true };
				}
				m_active = {};
				return {};
			}

			// One chance on acquisition. Already settled LL/RL loops have
			// the opposite lead, and a normal forward walk never crosses.
			const float lead = axis == Axis::kForward ? q.lFootLocal[0] - q.rFootLocal[0] :
			                                           q.rFootLocal[1] - q.lFootLocal[1];
			if (m_age < 0.033f || m_age > 0.32f || m_cooldown > 0.0f || !(lead > 0.01f)) return {};
			if (in.currentClip >= 0 && static_cast<std::size_t>(in.currentClip) < db.clips.size()) {
				const auto& c = db.clips[in.currentClip];
				if (c.requiresGroundSelector || c.isTurn || c.isPivot || c.isBoxCut || c.isStandTurn || c.isJump || c.isSlide ||
				    c.isTransition || c.isStop || c.isMicroStep || (c.isStart && in.localTimeSec < 0.15f)) return {};
			}

			// The incoming live feet can cross during the entry blend. In that
			// case start at the crossing itself to avoid repeating the lead change.
			const float closing = axis == Axis::kForward ? q.rFootVel[0] - q.lFootVel[0] :
			                                              q.lFootVel[1] - q.rFootVel[1];
			const bool imminent = closing > 0.0f && lead < closing * 0.045f;
			// Combined pose tolerance in squared metres, projecting 40 ms of foot velocity.
			float best = 0.14f;
			for (std::size_t i = 0; i < m_count; ++i) {
				const auto& take = m_takes[i];
				if (take.axis != axis || q.walkMode != take.walk ||
				    static_cast<std::size_t>(take.clipIndex) >= db.clips.size()) continue;
				const auto& c = db.clips[take.clipIndex];
				if (!c.requiresGroundSelector || take.crossing + 3 >= c.frameCount || c.startFrameIndex > db.frames.size() ||
				    c.frameCount > db.frames.size() - c.startFrameIndex) continue;
				for (auto k = imminent ? take.crossing : take.crossing - 5; k <= take.crossing; ++k) {
					const auto& frame = db.frames[c.startFrameIndex + k];
					const float recorded = axis == Axis::kForward ? frame.lFootLocal[0] - frame.rFootLocal[0] :
					                                                 frame.rFootLocal[1] - frame.lFootLocal[1];
					if (recorded > lead + 0.08f) continue;
					const float cost = Cost(frame, q, speed) + (recorded - lead) * (recorded - lead);
					if (cost < best) {
						best = cost;
						m_active = { take.clipIndex, k / c.fps, (take.crossing + 3) / c.fps, 0.0f, take.walk };
					}
				}
			}
			if (m_active.clipIndex < 0) return {};
			m_cooldown = 0.50f;
			return FootChangeSample{ m_active.clipIndex, m_active.entrySec, false };
		}

	private:
		enum class Axis { kNone, kLeft, kRight, kForward };

		static Axis Travel(float x, float y) noexcept
		{
			// Stay within 30 degrees of the recorded root travel.
			if (std::abs(x) > 0.2f && std::abs(y) < 0.577f * std::abs(x))
				return x < 0.0f ? Axis::kLeft : Axis::kRight;
			if (y > 0.2f && std::abs(x) < 0.577f * y) return Axis::kForward;
			return Axis::kNone;
		}

		static float Cost(const MmdbFrame& frame, const QueryFeatures& q, float speed) noexcept
		{
			auto sq = [](float v) { return v * v; };
			float cost = 0.012f * sq(speed - frame.rootSpeedXY);
			for (int j = 0; j < 3; ++j) {
				const float position = sq(q.lFootLocal[j] - frame.lFootLocal[j]) +
				                       sq(q.rFootLocal[j] - frame.rFootLocal[j]);
				const float velocity = sq(q.lFootVel[j] - frame.lFootVel[j]) +
				                       sq(q.rFootVel[j] - frame.rFootVel[j]);
				cost += (j == 2 ? 2.0f : 1.0f) * position + 0.0016f * velocity;
			}
			return cost;
		}

		struct Take
		{
			std::int32_t clipIndex;
			std::uint32_t crossing;
			Axis axis;
			bool walk;
		};
		struct Active
		{
			std::int32_t clipIndex = -1;
			float entrySec = 0.0f;
			float endSec = 0.0f;
			float elapsed = 0.0f;
			bool walk = false;
		};
		std::array<Take, 18> m_takes{};
		std::size_t m_count = 0;
		Active m_active{};
		Axis m_axis = Axis::kNone;
		float m_age = 0.0f;
		float m_cooldown = 0.0f;
	};
}
