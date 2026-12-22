#pragma once

// Engine-free UE 5.8 GASP-style multi-slot BlendStack for live concurrent clip crossfading.
// Unlike pose-frozen inertialization, fading-out clips CONTINUE advancing their animation clock
// while crossfading out over `blendDurationSec` with a C2 quintic curve, so swinging limbs
// follow their natural articulated arcs across every Start/Loop/Turn/Stop transition.

#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class BlendCurve : std::uint8_t
	{
		kQuintic = 0,     // Default C2 quintic smoothstep
		kNatural = 1,  // C1 cubic smoothstep 3u^2 - 2u^3 (crisp zero-whip ballistic takeoff/landing)
		kQuadraticInOut,
	};

	[[nodiscard]] inline float BlendWeight(BlendCurve curve, float u) noexcept
	{
		if (curve == BlendCurve::kQuadraticInOut) {
			const float t = std::min(u, 1.0f - u);
			return u < 0.5f ? 2.0f * t * t : 1.0f - 2.0f * t * t;
		}
		return curve == BlendCurve::kNatural ? Math::Smoothstep(0.0f, 1.0f, u) : Math::QuinticSmoothstep(u);
	}

	struct BlendStackSlot
	{
		bool         active = false;
		std::int32_t clipIndex = -1;
		std::int32_t poseIndex = -1; // paired sprint take, or the movement clip itself

		struct Clips
		{
			const Matching::ClipEntry& movement;
			const Matching::ClipEntry& pose;
		};

		[[nodiscard]] std::optional<Clips> ResolveClips(const Matching::MotionDatabase& db) const noexcept
		{
			const auto* movement = db.FindPlayableClip(clipIndex);
			if (!movement) return {};
			const auto* pose = poseIndex == clipIndex ? movement : db.FindPlayableClip(poseIndex);
			if (!pose) return {};
			return Clips{ *movement, *pose };
		}

		float        localTimeSec = 0.0f;
		float        durationSec = 0.0f;
		float        playRate = 1.0f;
		float        fadeRateScale = 1.0f; // retime the outgoing pose without changing capsule speed
		bool         isLoop = false;

		// Blend envelope state (UE 5.8 hierarchical FAnimNode_BlendStack: each slot advances its own
		// independent blend-in curve `alpha`, with optional Per-Bone Blend Profile upper-body lag).
		bool          isPrimary = false;
		bool          freezeBlendIn = false;
		BlendCurve    curve = BlendCurve::kQuintic;
		float         fadeElapsed = 0.0f;
		float         fadeDuration = 0.20f;
		float         upperFadeDuration = 0.20f;
		float         rootFadeDuration = 0.20f;
		float         rootWeight = 0.0f;
		float         weight = 0.0f;
		float         upperWeight = 0.0f;
		std::uint64_t pushOrder = 0;

		// Per-slot pose warping state (UE 5.8 BlendStack internal OrientationWarping)
		float orientWarpCw = 0.0f;
		std::optional<float> hipWarpCw;
		bool steeredTurn = false;
		bool sprintPlant = false;

		// A sprint cut can fade into a jog. Keep its stride correction
		// on the hips until this slot disappears, even after the new
		// primary has returned to ordinary steering.
		bool UseHipWarp(bool cameraSteering, bool sprintTurn) noexcept
		{
			steeredTurn |= sprintTurn;
			return cameraSteering || steeredTurn;
		}
	};

	struct InterruptionDeadBlendDecision
	{
		bool  useDeadBlend = false;
		float durationSec = 0.09f;
		float extrapHalfLifeSec = 0.040f;
		float canceledWeight = 0.0f;
	};

	class BlendStack
	{
	public:
		// Matches UE 5.8 GASP FAnimNode_BlendStack default MaxActiveBlends = 5.
		static constexpr std::size_t kMaxSlots = 5;

		void Reset() noexcept
		{
			m_slots = {};
			m_lastEvictedWeight = 0.0f;
			m_nextPushOrder = 0;
		}

		[[nodiscard]] bool Empty() const noexcept
		{
			for (const auto& s : m_slots) {
				if (s.active) return false;
			}
			return true;
		}

		// Starts a new primary clip. Existing active slots smoothly fade out over `blendDurationSec`
		// while continuing to advance their own local clock, playRate, and OrientationWarper state.
		// `upperBlendScale` (> 1.0, e.g. 1.38x) gives UE 5.8 Per-Bone Blend Profile upper-body lag
		// so spine/shoulders/arms glide like silk while legs/hips commit crisply.
		BlendStackSlot& PushClip(
			std::int32_t clipIndex,
			float        startTimeSec,
			bool         isLoop,
			float        durationSec,
			float        playRate,
			float        blendDurationSec,
			float        initialOrientWarpCw = 0.0f,
			BlendCurve   curve = BlendCurve::kQuintic,
			float        initialElapsedSec = 0.0f,
			float        upperBlendScale = 1.0f,
			float        rootBlendScale = 1.0f) noexcept
		{
			const float blendDur = std::clamp(blendDurationSec, 0.04f, 0.45f);
			const float upperDur = std::clamp(blendDur * std::clamp(upperBlendScale, 0.5f, 2.0f), 0.04f, 0.65f);
			const float initElapsed = std::clamp(initialElapsedSec, 0.0f, blendDur);
			const std::size_t prevActiveCount = ActiveCount();
			const bool wasEmpty = (prevActiveCount == 0);

			// Demote existing primary without disturbing any active slot's ongoing blend clock:
			// in hierarchical BlendStack evaluation `w_k = alpha_k * prod_{j > k}(1 - alpha_j)`,
			// normal sequential progressions (e.g. Idle -> Start -> Loop) finish fading older clips
			// on schedule with zero quintic plateau stall, while canceled slots marked via
			// FreezeDemotedBlendIn() freeze their blend-in progress and decay strictly monotonically.
			// Drop any non-sole slot that never became visible yet (0% weight on same-frame re-push).
			std::size_t remainingActive = prevActiveCount;
			for (auto& s : m_slots) {
				if (!s.active) continue;
				s.isPrimary = false;
				if (remainingActive > 1u && s.weight < 1e-4f && s.upperWeight < 1e-4f) {
					s = {};
					--remainingActive;
				}
			}

			// Choose a free slot, or evict the lowest-weight slot (recording evicted weight for DeadBlend catch).
			// Slots remain at stable array indices so external ozz SamplingJob::Context cursors never thrash.
			std::size_t dstIdx = 0;
			float minW = 2.0f;
			for (std::size_t i = 0; i < kMaxSlots; ++i) {
				if (!m_slots[i].active) {
					dstIdx = i;
					break;
				}
				const float slotW = std::max(m_slots[i].weight, m_slots[i].upperWeight);
				if (slotW < minW) {
					minW = slotW;
					dstIdx = i;
				}
			}

			auto& dst = m_slots[dstIdx];
			m_lastEvictedWeight = dst.active ? std::max(dst.weight, dst.upperWeight) : 0.0f;
			dst.active = true;
			dst.clipIndex = clipIndex;
			dst.poseIndex = clipIndex;
			dst.localTimeSec = std::clamp(startTimeSec, 0.0f, std::max(0.0f, durationSec));
			dst.durationSec = std::max(0.0f, durationSec);
			dst.playRate = playRate;
			dst.fadeRateScale = 1.f;
			dst.isLoop = isLoop;
			dst.isPrimary = true;
			dst.freezeBlendIn = false;
			dst.curve = curve;
			dst.fadeElapsed = wasEmpty ? std::max(blendDur, upperDur) : initElapsed;
			dst.fadeDuration = blendDur;
			dst.rootFadeDuration = blendDur * std::clamp(rootBlendScale, 0.5f, 1.0f);
			dst.upperFadeDuration = upperDur;
			dst.weight = wasEmpty ? 1.0f : 0.0f;
			dst.upperWeight = wasEmpty ? 1.0f : 0.0f;
			dst.pushOrder = ++m_nextPushOrder;
			dst.orientWarpCw = wasEmpty ? 0.0f : initialOrientWarpCw;
			dst.hipWarpCw.reset();
			dst.steeredTurn = false;
			dst.sprintPlant = false;

			RecomputeWeights();
			return dst;
		}

		// Collapses the active stack immediately to a single primary clip at weight 1.0.
		// Pair with pre-warp Dead-Blending (`stackInertializer`) when an active turn/pivot/reface
		// is interrupted or reversed mid-maneuver so the canceled clip stops evaluating immediately
		// and blended feature curves (contactL/R, rootYawRate, rootSpeed) switch cleanly.
		BlendStackSlot& ReplaceWithSingleClip(
			std::int32_t clipIndex,
			float        startTimeSec,
			bool         isLoop,
			float        durationSec,
			float        playRate,
			float        initialOrientWarpCw = 0.0f) noexcept
		{
			m_slots = {};
			m_lastEvictedWeight = 0.0f;
			auto& dst = m_slots[0];
			dst.active = true;
			dst.clipIndex = clipIndex;
			dst.poseIndex = clipIndex;
			dst.localTimeSec = std::clamp(startTimeSec, 0.0f, std::max(0.0f, durationSec));
			dst.durationSec = std::max(0.0f, durationSec);
			dst.playRate = playRate;
			dst.isLoop = isLoop;
			dst.isPrimary = true;
			dst.freezeBlendIn = false;
			dst.curve = BlendCurve::kQuintic;
			dst.fadeElapsed = 0.20f;
			dst.fadeDuration = 0.20f;
			dst.rootFadeDuration = 0.20f;
			dst.rootWeight = 1.0f;
			dst.upperFadeDuration = 0.20f;
			dst.weight = 1.0f;
			dst.upperWeight = 1.0f;
			dst.pushOrder = ++m_nextPushOrder;
			dst.orientWarpCw = initialOrientWarpCw;
			return dst;
		}

		// Call immediately before the next PushClip/ReplaceWithSingleClip. A banked
		// stride can keep playing through the crossfade, but its influence must stop
		// increasing the moment steering changes. Sharp cuts need pose continuity too.
		[[nodiscard]] InterruptionDeadBlendDecision PrepareInterruption(
			const Matching::MotionDatabase& db,
			std::int32_t                    nextIndex,
			bool                            explicitCancel,
			float                           blendScale) noexcept
		{
			InterruptionDeadBlendDecision out{};
			if (nextIndex < 0 || static_cast<std::size_t>(nextIndex) >= db.clips.size()) {
				return out;
			}
			const auto& next = db.clips[static_cast<std::size_t>(nextIndex)];
			bool trigger = false;
			float canceledW = 0.0f;
			for (auto& slot : m_slots) {
				if (!slot.active || slot.clipIndex < 0 || static_cast<std::size_t>(slot.clipIndex) >= db.clips.size()) {
					continue;
				}
				const auto& cur = db.clips[static_cast<std::size_t>(slot.clipIndex)];
				const float weight = std::max(slot.weight, slot.upperWeight);
				if (explicitCancel && slot.isPrimary) {
					trigger = true;
					canceledW = std::max(canceledW, weight);
					continue;
				}
				if (cur.isArcLoop) {
					const auto nextDir = next.isArcLoop ? next.arcDir : next.turnDir;
					if (nextDir == 0 || nextDir != cur.arcDir) {
						slot.freezeBlendIn = true;
					}
					continue;
				}

				const bool cut = cur.isPivot || cur.isBoxCut;
				const bool action = cut || cur.isTurn || cur.isStandTurn;
				const bool reface = cur.isStart && cur.turnDir != 0;
				if (!action && !reface) continue;

				const bool opposite = (cur.turnDir != 0 && next.turnDir != 0 && cur.turnDir != next.turnDir) ||
					(cut && (next.isPivot || next.isBoxCut) && OpposedStrafeExits(db, cur, next));
				const bool invalidated = opposite || next.isStop ||
					(action && (next.isLoop || (cur.isTurn180 && !next.isTurn180))) ||
					(reface && (next.isTurn || next.isPivot || next.isBoxCut));
				if (!invalidated) continue;

				// Even a barely visible interrupted slot can grow on a later frame.
				// Freeze that envelope without restarting a blend for a tiny residual.
				// Do the same for a start or turn that is already handing over to the next stride.
				// Cancelling a start would also drop its loop, whose weight tells a turn how far to
				// lift the braking boot.
				const bool finishedTurn = cur.isTurn && !opposite && next.isLoop;
				const bool handingOver = (reface && next.isTurn) || finishedTurn;
				if (!slot.isPrimary && (weight < 0.02f || handingOver)) {
					slot.freezeBlendIn = true;
					continue;
				}
				// A turn that fills the pose is leaving, not being cancelled. The short cancel time
				// would squeeze the rest of its body rotation into a few frames.
				if (finishedTurn && TurnWeight(db, cur.turnDir) >= 0.92f) continue;
				if (!slot.isPrimary || weight < 0.92f || ActiveCount() >= 2u || (action && opposite)) {
					trigger = true;
					canceledW = std::max(canceledW, weight);
				}
			}

			if (!trigger) {
				return out;
			}

			const float cw = std::clamp(canceledW, 0.0f, 1.0f);
			const float scale = std::clamp(blendScale, 0.65f, 1.35f);
			out.useDeadBlend = true;
			out.canceledWeight = cw;
			out.durationSec = std::clamp((0.070f + 0.040f * cw) * scale, 0.060f, 0.145f);
			out.extrapHalfLifeSec = 0.028f + 0.014f * cw;
			return out;
		}

		// Marks all currently active slots so their blend-in curve freezes once demoted
		// (fallback guard when an interruption occurs while pre-warp Dead-Blending is unavailable,
		// ensuring canceled slots decay strictly monotonically instead of gaining weight).
		void FreezeDemotedBlendIn() noexcept
		{
			for (auto& s : m_slots) {
				if (s.active) {
					s.freezeBlendIn = true;
				}
			}
		}

		// How much of the displayed pose comes from turns, or only from those in one direction.
		[[nodiscard]] float TurnWeight(const Matching::MotionDatabase& db, int turnDir = 0) const noexcept
		{
			float weight = 0.0f;
			for (const auto& slot : m_slots) {
				const auto* clip = slot.active ? db.FindPlayableClip(slot.clipIndex) : nullptr;
				if (clip && clip->isTurn && (turnDir == 0 || clip->turnDir == turnDir)) {
					weight += std::min(slot.weight, slot.upperWeight);
				}
			}
			return weight;
		}

		[[nodiscard]] float LastEvictedWeight() const noexcept { return m_lastEvictedWeight; }

		[[nodiscard]] bool HasSplitUpperWeights() const noexcept
		{
			for (const auto& s : m_slots) {
				if (s.active && (std::abs(s.weight - s.upperWeight) > 1e-4f || std::abs(s.weight - s.rootWeight) > 1e-4f)) {
					return true;
				}
			}
			return false;
		}

		// Smoothly updates an individual slot's playRate (both primary and fading-out slots track their own clip speed).
		void UpdateSlotPlayRate(
			std::size_t slotIdx,
			float       targetRate,
			float       deltaTime,
			float       halfLifeSec = 0.080f) noexcept
		{
			if (slotIdx >= kMaxSlots || !m_slots[slotIdx].active) return;
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			auto& s = m_slots[slotIdx];
			s.playRate += (targetRate - s.playRate) * Math::ExpAlpha(dt, halfLifeSec);
		}

		// Advances all active slots using each slot's own independent playRate and updates normalized weights.
		void AdvanceSlots(float deltaTime, bool holdBlend = false) noexcept
		{
			const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
			for (auto& s : m_slots) {
				if (!s.active) continue;
				s.localTimeSec += dt * s.playRate * s.fadeRateScale;
				if (s.isLoop) {
					if (s.durationSec > 1e-4f) {
						s.localTimeSec = Math::WrapPeriod(s.localTimeSec, s.durationSec);
					}
				} else if (s.localTimeSec > s.durationSec) {
					s.localTimeSec = s.durationSec;
				}

				// Advance blend-in progress unless this demoted slot was explicitly frozen by an
				// interrupted transition (normal sequential progressions keep fading older clips on schedule).
				// On a reversal release, keep the last displayed mix while the
				// clips advance. The braking plant takes over this same tick.
				if (!holdBlend && (s.isPrimary || !s.freezeBlendIn)) {
					const float maxDur = std::max(s.fadeDuration, s.upperFadeDuration);
					if (s.fadeElapsed < maxDur) {
						s.fadeElapsed = std::min(maxDur, s.fadeElapsed + dt);
					}
				}
			}
			RecomputeWeights();
		}

		[[nodiscard]] const std::array<BlendStackSlot, kMaxSlots>& Slots() const noexcept { return m_slots; }
		[[nodiscard]] std::array<BlendStackSlot, kMaxSlots>& MutableSlots() noexcept { return m_slots; }

		[[nodiscard]] const BlendStackSlot* PrimarySlot() const noexcept
		{
			for (const auto& s : m_slots) {
				if (s.active && s.isPrimary) return &s;
			}
			return nullptr;
		}

		[[nodiscard]] std::size_t ActiveCount() const noexcept
		{
			std::size_t n = 0;
			for (const auto& s : m_slots) {
				if (s.active) ++n;
			}
			return n;
		}

		// Blends `count` sampled AoS joint poses with normalized weights (exact sequential SLERP
		// for rotations + linear interpolation for translations).
		static void BlendPoses(
			const std::vector<Matching::InertialPoseJoint>* const poses[],
			const float                                           weights[],
			std::size_t                                           count,
			std::vector<Matching::InertialPoseJoint>&             out) noexcept
		{
			if (count == 0 || !poses[0]) return;
			const std::size_t nJoints = poses[0]->size();
			if (count == 1) {
				out = *poses[0];
				return;
			}
			out.resize(nJoints);

			// Fast exact accumulation: start from pose 0, sequentially blend pose k with weight w_k / sum_{0..k} w_j.
			for (std::size_t j = 0; j < nJoints; ++j) {
				auto acc = (*poses[0])[j];
				float wSum = weights[0];
				for (std::size_t s = 1; s < count; ++s) {
					const float ws = weights[s];
					if (ws <= 1e-5f || !poses[s] || poses[s]->size() != nJoints) continue;
					const float denom = wSum + ws;
					const float t = (denom > 1e-6f) ? (ws / denom) : 1.0f;
					const auto& src = (*poses[s])[j];
					for (int k = 0; k < 3; ++k) {
						acc.pos[k] += (src.pos[k] - acc.pos[k]) * t;
					}
					float blendedQ[4];
					Math::QuatSlerp(acc.rot, src.rot, t, blendedQ);
					for (int k = 0; k < 4; ++k) acc.rot[k] = blendedQ[k];
					wSum = denom;
				}
				out[j] = acc;
			}
		}

	private:
		// Box cuts and pivots can exit forward, backward, sideways or diagonally.
		// Sample the authored +0.6 to +1.0 s trajectory from mid-clip, past the
		// entry approach. The sign of a turn or the plant foot cannot identify it.
		[[nodiscard]] static bool OpposedStrafeExits(
			const Matching::MotionDatabase& db,
			const Matching::ClipEntry&      from,
			const Matching::ClipEntry&      to) noexcept
		{
			auto exit = [&](const Matching::ClipEntry& clip) -> std::array<float, 2> {
				const auto frame = static_cast<std::size_t>(clip.startFrameIndex) + clip.frameCount / 2u;
				if (clip.frameCount == 0 || frame >= db.frames.size()) return {};
				const auto& p = db.frames[frame].trajPosXY;
				return { p[4][0] - p[3][0], p[4][1] - p[3][1] };
			};
			const auto a = exit(from);
			const auto b = exit(to);
			const float aa = a[0] * a[0] + a[1] * a[1];
			const float bb = b[0] * b[0] + b[1] * b[1];
			// Same directional tolerance as SearchStrafe's activePivotOpposesInput.
			return aa > 0.01f && bb > 0.01f && a[0] * b[0] + a[1] * b[1] < -0.25f * std::sqrt(aa * bb);
		}

		void RecomputeWeights() noexcept
		{
			// Collect active slots sorted newest (highest pushOrder) -> oldest so we evaluate the exact
			// UE 5.8 hierarchical stack: w_r = rem * alpha_r, rem *= (1 - alpha_r), oldest receives rem.
			std::size_t order[kMaxSlots]{};
			std::size_t nActive = 0;
			for (std::size_t i = 0; i < kMaxSlots; ++i) {
				if (m_slots[i].active) {
					order[nActive++] = i;
				}
			}
			if (nActive == 0) {
				return;
			}
			for (std::size_t i = 1; i < nActive; ++i) {
				const std::size_t key = order[i];
				std::size_t j = i;
				while (j > 0 && m_slots[order[j - 1]].pushOrder < m_slots[key].pushOrder) {
					order[j] = order[j - 1];
					--j;
				}
				order[j] = key;
			}

			float remRoot = 1.0f;
			float remLower = 1.0f;
			float remUpper = 1.0f;
			bool prunedAny = false;
			for (std::size_t r = 0; r < nActive; ++r) {
				auto& s = m_slots[order[r]];
				// Prune imperceptible (< 0.5%) residual trailing slots so rapid transitions don't
				// keep sampling 3-5 concurrent ozz clips across the flat quintic tail.
				if (r > 0 && remLower < 0.005f && remUpper < 0.005f) {
					s = {};
					prunedAny = true;
					continue;
				}
				const bool isOldest = (r + 1u == nActive);
				if (isOldest) {
					s.rootWeight = remRoot;
					s.weight = remLower;
					s.upperWeight = remUpper;
					remLower = 0.0f;
					remUpper = 0.0f;
				} else {
					const float uLower = (s.fadeDuration > 1e-5f) ? std::clamp(s.fadeElapsed / s.fadeDuration, 0.0f, 1.0f) : 1.0f;
					const float uUpper = (s.upperFadeDuration > 1e-5f) ? std::clamp(s.fadeElapsed / s.upperFadeDuration, 0.0f, 1.0f) : 1.0f;
					const float kLower = BlendWeight(s.curve, uLower);
					const float kUpper = s.upperFadeDuration == s.fadeDuration ? kLower : BlendWeight(s.curve, uUpper);
					const float kRoot = (s.rootFadeDuration == s.fadeDuration) ? kLower :
						Math::QuinticSmoothstep(std::clamp(s.fadeElapsed / s.rootFadeDuration, 0.0f, 1.0f));
					s.rootWeight = remRoot * kRoot;
					remRoot *= (1.0f - kRoot);
					s.weight = remLower * kLower;
					s.upperWeight = remUpper * kUpper;
					remLower *= (1.0f - kLower);
					remUpper *= (1.0f - kUpper);
				}
			}

			// Re-normalize when occluded trailing slots (< 0.001 residual) were pruned so each region sums to exact 1.0.
			if (prunedAny) {
				float totalRoot = 0.0f;
				float totalLower = 0.0f;
				float totalUpper = 0.0f;
				for (const auto& s : m_slots) {
					if (s.active) {
						totalRoot += s.rootWeight;
						totalLower += s.weight;
						totalUpper += s.upperWeight;
					}
				}
				if (totalRoot > 1e-5f) {
					for (auto& s : m_slots) {
						if (s.active) s.rootWeight /= totalRoot;
					}
				}
				if (totalLower > 1e-5f) {
					const float inv = 1.0f / totalLower;
					for (auto& s : m_slots) {
						if (s.active) s.weight *= inv;
					}
				} else {
					for (auto& s : m_slots) {
						if (s.active && s.isPrimary) s.weight = 1.0f;
					}
				}
				if (totalUpper > 1e-5f) {
					const float inv = 1.0f / totalUpper;
					for (auto& s : m_slots) {
						if (s.active) s.upperWeight *= inv;
					}
				} else {
					for (auto& s : m_slots) {
						if (s.active && s.isPrimary) s.upperWeight = 1.0f;
					}
				}
			}
		}

		std::array<BlendStackSlot, kMaxSlots> m_slots{};
		float                                 m_lastEvictedWeight = 0.0f;
		std::uint64_t                         m_nextPushOrder = 0;
	};
}
