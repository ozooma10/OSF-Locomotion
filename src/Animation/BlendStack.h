#pragma once

// Engine-free UE 5.8 GASP-style multi-slot BlendStack for live concurrent clip crossfading.
// Unlike pose-frozen inertialization, fading-out clips CONTINUE advancing their animation clock
// while crossfading out over `blendDurationSec` with a C2 quintic curve, so swinging limbs
// follow their natural articulated arcs across every Start/Loop/Turn/Stop transition.

#include "Matching/Inertializer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class BlendCurve : std::uint8_t
	{
		kQuintic = 0,     // Default C2 quintic smoothstep (silky grounded locomotion)
		kResponsive = 1,  // C1 cubic smoothstep 3u^2 - 2u^3 (crisp zero-whip ballistic takeoff/landing)
	};

	struct BlendStackSlot
	{
		bool         active = false;
		std::int32_t clipIndex = -1;
		float        localTimeSec = 0.0f;
		float        durationSec = 0.0f;
		float        playRate = 1.0f;
		bool         isLoop = false;

		// Blend envelope state (UE 5.8 hierarchical FAnimNode_BlendStack: each slot advances its own
		// independent blend-in curve `alpha`, with optional Per-Bone Blend Profile upper-body lag).
		bool          isPrimary = false;
		bool          freezeBlendIn = false;
		BlendCurve    curve = BlendCurve::kQuintic;
		float         fadeElapsed = 0.0f;
		float         fadeDuration = 0.20f;
		float         upperFadeDuration = 0.20f;
		float         weight = 0.0f;
		float         upperWeight = 0.0f;
		std::uint64_t pushOrder = 0;

		// Per-slot pose warping state (UE 5.8 BlendStack internal OrientationWarping)
		float orientWarpCw = 0.0f;
	};

	struct ClipInterruptDescriptor
	{
		bool        isTurn = false;
		bool        isTurn180 = false;
		bool        isPivot = false;
		bool        isBoxCut = false;
		bool        isStandTurn = false;
		bool        isStart = false;
		bool        isLoop = false;
		bool        isStop = false;
		std::int8_t turnDir = 0;  // -1 left, +1 right, 0 none

		[[nodiscard]] bool IsDirectionalAction() const noexcept
		{
			return isTurn || isPivot || isBoxCut || isStandTurn || (isStart && turnDir != 0);
		}

		[[nodiscard]] bool IsInvalidatedBy(const ClipInterruptDescriptor& a_next) const noexcept
		{
			if (isTurn || isPivot || isBoxCut || isStandTurn) {
				if (a_next.isLoop || a_next.isStop) {
					return true;
				}
				if (turnDir != 0 && a_next.turnDir != 0 && turnDir != a_next.turnDir) {
					return true;
				}
				if (isTurn180 && !a_next.isTurn180) {
					return true;
				}
				return false;
			}
			if (isStart && turnDir != 0) {
				if (a_next.turnDir != 0 && turnDir != a_next.turnDir) {
					return true;
				}
				if (a_next.isStop || a_next.isTurn || a_next.isPivot || a_next.isBoxCut) {
					return true;
				}
			}
			return false;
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
			_slots = {};
			_lastEvictedWeight = 0.0f;
			_nextPushOrder = 0;
		}

		[[nodiscard]] bool Empty() const noexcept
		{
			for (const auto& s : _slots) {
				if (s.active) return false;
			}
			return true;
		}

		// Starts a new primary clip. Existing active slots smoothly fade out over `a_blendDurationSec`
		// while continuing to advance their own local clock, playRate, and OrientationWarper state.
		// `a_upperBlendScale` (> 1.0, e.g. 1.38x) gives UE 5.8 Per-Bone Blend Profile upper-body lag
		// so spine/shoulders/arms glide like silk while legs/hips commit crisply.
		void PushClip(
			std::int32_t a_clipIndex,
			float        a_startTimeSec,
			bool         a_isLoop,
			float        a_durationSec,
			float        a_playRate,
			float        a_blendDurationSec,
			float        a_initialOrientWarpCw = 0.0f,
			BlendCurve   a_curve = BlendCurve::kQuintic,
			float        a_initialElapsedSec = 0.0f,
			float        a_upperBlendScale = 1.0f) noexcept
		{
			const float blendDur = std::clamp(a_blendDurationSec, 0.04f, 0.45f);
			const float upperDur = std::clamp(blendDur * std::clamp(a_upperBlendScale, 0.5f, 2.0f), 0.04f, 0.65f);
			const float initElapsed = std::clamp(a_initialElapsedSec, 0.0f, blendDur);
			const std::size_t prevActiveCount = ActiveCount();
			const bool wasEmpty = (prevActiveCount == 0);

			// Demote existing primary without disturbing any active slot's ongoing blend clock:
			// in hierarchical BlendStack evaluation `w_k = alpha_k * prod_{j > k}(1 - alpha_j)`,
			// normal sequential progressions (e.g. Idle -> Start -> Loop) finish fading older clips
			// on schedule with zero quintic plateau stall, while canceled slots marked via
			// FreezeDemotedBlendIn() freeze their blend-in progress and decay strictly monotonically.
			// Drop any non-sole slot that never became visible yet (0% weight on same-frame re-push).
			std::size_t remainingActive = prevActiveCount;
			for (auto& s : _slots) {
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
				if (!_slots[i].active) {
					dstIdx = i;
					break;
				}
				const float slotW = std::max(_slots[i].weight, _slots[i].upperWeight);
				if (slotW < minW) {
					minW = slotW;
					dstIdx = i;
				}
			}

			auto& dst = _slots[dstIdx];
			_lastEvictedWeight = dst.active ? std::max(dst.weight, dst.upperWeight) : 0.0f;
			dst.active = true;
			dst.clipIndex = a_clipIndex;
			dst.localTimeSec = std::clamp(a_startTimeSec, 0.0f, std::max(0.0f, a_durationSec));
			dst.durationSec = std::max(0.0f, a_durationSec);
			dst.playRate = a_playRate;
			dst.isLoop = a_isLoop;
			dst.isPrimary = true;
			dst.freezeBlendIn = false;
			dst.curve = a_curve;
			dst.fadeElapsed = wasEmpty ? std::max(blendDur, upperDur) : initElapsed;
			dst.fadeDuration = blendDur;
			dst.upperFadeDuration = upperDur;
			dst.weight = wasEmpty ? 1.0f : 0.0f;
			dst.upperWeight = wasEmpty ? 1.0f : 0.0f;
			dst.pushOrder = ++_nextPushOrder;
			dst.orientWarpCw = wasEmpty ? 0.0f : a_initialOrientWarpCw;

			RecomputeWeights();
		}

		// Collapses the active stack immediately to a single primary clip at weight 1.0.
		// Pair with pre-warp Dead-Blending (`stackInertializer`) when an active turn/pivot/reface
		// is interrupted or reversed mid-maneuver so the canceled clip stops evaluating immediately
		// and blended feature curves (contactL/R, rootYawRate, rootSpeed) switch cleanly.
		void ReplaceWithSingleClip(
			std::int32_t a_clipIndex,
			float        a_startTimeSec,
			bool         a_isLoop,
			float        a_durationSec,
			float        a_playRate,
			float        a_initialOrientWarpCw = 0.0f) noexcept
		{
			_slots = {};
			_lastEvictedWeight = 0.0f;
			auto& dst = _slots[0];
			dst.active = true;
			dst.clipIndex = a_clipIndex;
			dst.localTimeSec = std::clamp(a_startTimeSec, 0.0f, std::max(0.0f, a_durationSec));
			dst.durationSec = std::max(0.0f, a_durationSec);
			dst.playRate = a_playRate;
			dst.isLoop = a_isLoop;
			dst.isPrimary = true;
			dst.freezeBlendIn = false;
			dst.curve = BlendCurve::kQuintic;
			dst.fadeElapsed = 0.20f;
			dst.fadeDuration = 0.20f;
			dst.upperFadeDuration = 0.20f;
			dst.weight = 1.0f;
			dst.upperWeight = 1.0f;
			dst.pushOrder = ++_nextPushOrder;
			dst.orientWarpCw = a_initialOrientWarpCw;
		}

		// Decides whether switching from the current BlendStack state into `a_nextClip` represents
		// an interrupted/canceled directional action that should collapse the stack into selective
		// pre-warp Dead-Blending instead of continuing to evaluate the canceled clip underneath.
		template <typename DescribeFn>
		[[nodiscard]] InterruptionDeadBlendDecision EvaluateInterruptionDeadBlend(
			const ClipInterruptDescriptor& a_curClip,
			const ClipInterruptDescriptor& a_nextClip,
			bool                           a_explicitCancel,
			float                          a_blendScale,
			DescribeFn&&                   a_describeClip) const noexcept
		{
			InterruptionDeadBlendDecision out{};
			const auto* primary = PrimarySlot();
			if (!primary) {
				return out;
			}

			const float primaryW = std::max(primary->weight, primary->upperWeight);
			bool trigger = false;
			float canceledW = 0.0f;

			if (a_explicitCancel) {
				trigger = true;
				canceledW = std::max(canceledW, primaryW);
			}

			// 1. Primary directional action interrupted before finishing its blend-in (e.g. Turn_090
			//    or Reface_Start canceled back to Loop_F / Stop / opposite turn after 17..100 ms).
			if (a_curClip.IsDirectionalAction() && a_curClip.IsInvalidatedBy(a_nextClip)) {
				const bool unfinishedBlendIn = (primaryW < 0.92f) || (ActiveCount() >= 2u);
				const bool oppositeTurnFlip =
					(a_curClip.isTurn || a_curClip.isPivot || a_curClip.isBoxCut || a_curClip.isStandTurn) &&
					(a_curClip.turnDir != 0) && (a_nextClip.turnDir != 0) &&
					(a_curClip.turnDir != a_nextClip.turnDir);
				if (unfinishedBlendIn || oppositeTurnFlip) {
					trigger = true;
					canceledW = std::max(canceledW, primaryW);
				}
			}

			// 2. Any demoted directional slot still active in the stack that is invalidated by the
			//    incoming clip (e.g. rapid 3-clip zigzag Loop -> Turn_R -> Turn_L -> Loop).
			for (const auto& s : _slots) {
				if (!s.active || s.isPrimary) {
					continue;
				}
				const float sw = std::max(s.weight, s.upperWeight);
				if (sw < 0.02f) {
					continue;
				}
				const ClipInterruptDescriptor desc = a_describeClip(s.clipIndex);
				if (desc.IsDirectionalAction() && desc.IsInvalidatedBy(a_nextClip)) {
					trigger = true;
					canceledW = std::max(canceledW, sw);
				}
			}

			if (!trigger) {
				return out;
			}

			const float cw = std::clamp(canceledW, 0.0f, 1.0f);
			const float scale = std::clamp(a_blendScale, 0.65f, 1.35f);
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
			for (auto& s : _slots) {
				if (s.active) {
					s.freezeBlendIn = true;
				}
			}
		}

		[[nodiscard]] float LastEvictedWeight() const noexcept { return _lastEvictedWeight; }

		[[nodiscard]] bool HasSplitUpperWeights() const noexcept
		{
			for (const auto& s : _slots) {
				if (s.active && std::abs(s.weight - s.upperWeight) > 1e-4f) {
					return true;
				}
			}
			return false;
		}

		// Smoothly updates an individual slot's playRate (both primary and fading-out slots track their own clip speed).
		void UpdateSlotPlayRate(
			std::size_t a_slotIdx,
			float       a_targetRate,
			float       a_dt,
			float       a_halfLifeSec = 0.080f) noexcept
		{
			if (a_slotIdx >= kMaxSlots || !_slots[a_slotIdx].active) return;
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			auto& s = _slots[a_slotIdx];
			s.playRate += (a_targetRate - s.playRate) * Math::ExpAlpha(dt, a_halfLifeSec);
		}

		// Advances all active slots using each slot's own independent playRate and updates normalized weights.
		void AdvanceSlots(float a_dt) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			for (auto& s : _slots) {
				if (!s.active) continue;
				s.localTimeSec += dt * s.playRate;
				if (s.isLoop) {
					if (s.durationSec > 1e-4f) {
						s.localTimeSec = std::fmod(s.localTimeSec, s.durationSec);
						if (s.localTimeSec < 0.0f) s.localTimeSec += s.durationSec;
					}
				} else if (s.localTimeSec > s.durationSec) {
					s.localTimeSec = s.durationSec;
				}

				// Advance blend-in progress unless this demoted slot was explicitly frozen by an
				// interrupted transition (normal sequential progressions keep fading older clips on schedule).
				if (s.isPrimary || !s.freezeBlendIn) {
					const float maxDur = std::max(s.fadeDuration, s.upperFadeDuration);
					if (s.fadeElapsed < maxDur) {
						s.fadeElapsed = std::min(maxDur, s.fadeElapsed + dt);
					}
				}
			}
			RecomputeWeights();
		}

		// Legacy single-rate helper: sets primary slot playRate and advances all active slots.
		void Advance(float a_dt, float a_primaryPlayRate) noexcept
		{
			for (auto& s : _slots) {
				if (s.active && s.isPrimary) {
					s.playRate = a_primaryPlayRate;
					break;
				}
			}
			AdvanceSlots(a_dt);
		}

		[[nodiscard]] const std::array<BlendStackSlot, kMaxSlots>& Slots() const noexcept { return _slots; }
		[[nodiscard]] std::array<BlendStackSlot, kMaxSlots>& MutableSlots() noexcept { return _slots; }

		[[nodiscard]] const BlendStackSlot* PrimarySlot() const noexcept
		{
			for (const auto& s : _slots) {
				if (s.active && s.isPrimary) return &s;
			}
			return nullptr;
		}

		[[nodiscard]] std::size_t ActiveCount() const noexcept
		{
			std::size_t n = 0;
			for (const auto& s : _slots) {
				if (s.active) ++n;
			}
			return n;
		}

		// Blends `a_count` sampled AoS joint poses with normalized weights (exact sequential SLERP
		// for rotations + linear interpolation for translations).
		static void BlendPoses(
			const std::vector<Matching::InertialPoseJoint>* const a_poses[],
			const float                                           a_weights[],
			std::size_t                                           a_count,
			std::vector<Matching::InertialPoseJoint>&             a_out) noexcept
		{
			if (a_count == 0 || !a_poses[0]) return;
			const std::size_t nJoints = a_poses[0]->size();
			if (a_count == 1) {
				a_out = *a_poses[0];
				return;
			}
			a_out.resize(nJoints);

			// Fast exact accumulation: start from pose 0, sequentially blend pose k with weight w_k / sum_{0..k} w_j.
			for (std::size_t j = 0; j < nJoints; ++j) {
				auto acc = (*a_poses[0])[j];
				float wSum = a_weights[0];
				for (std::size_t s = 1; s < a_count; ++s) {
					const float ws = a_weights[s];
					if (ws <= 1e-5f || !a_poses[s] || a_poses[s]->size() != nJoints) continue;
					const float denom = wSum + ws;
					const float t = (denom > 1e-6f) ? (ws / denom) : 1.0f;
					const auto& src = (*a_poses[s])[j];
					for (int k = 0; k < 3; ++k) {
						acc.pos[k] += (src.pos[k] - acc.pos[k]) * t;
					}
					float blendedQ[4];
					Matching::detail::QuatSlerp(acc.rot, src.rot, t, blendedQ);
					for (int k = 0; k < 4; ++k) acc.rot[k] = blendedQ[k];
					wSum = denom;
				}
				a_out[j] = acc;
			}
		}

	private:
		void RecomputeWeights() noexcept
		{
			// Collect active slots sorted newest (highest pushOrder) -> oldest so we evaluate the exact
			// UE 5.8 hierarchical stack: w_r = rem * alpha_r, rem *= (1 - alpha_r), oldest receives rem.
			std::size_t order[kMaxSlots]{};
			std::size_t nActive = 0;
			for (std::size_t i = 0; i < kMaxSlots; ++i) {
				if (_slots[i].active) {
					order[nActive++] = i;
				}
			}
			if (nActive == 0) {
				return;
			}
			for (std::size_t i = 1; i < nActive; ++i) {
				const std::size_t key = order[i];
				std::size_t j = i;
				while (j > 0 && _slots[order[j - 1]].pushOrder < _slots[key].pushOrder) {
					order[j] = order[j - 1];
					--j;
				}
				order[j] = key;
			}

			float remLower = 1.0f;
			float remUpper = 1.0f;
			bool prunedAny = false;
			for (std::size_t r = 0; r < nActive; ++r) {
				auto& s = _slots[order[r]];
				// Prune imperceptible (< 0.5%) residual trailing slots so rapid transitions don't
				// keep sampling 3-5 concurrent ozz clips across the flat quintic tail.
				if (r > 0 && remLower < 0.005f && remUpper < 0.005f) {
					s = {};
					prunedAny = true;
					continue;
				}
				const bool isOldest = (r + 1u == nActive);
				if (isOldest) {
					s.weight = remLower;
					s.upperWeight = remUpper;
					remLower = 0.0f;
					remUpper = 0.0f;
				} else {
					const float uLower = (s.fadeDuration > 1e-5f) ? std::clamp(s.fadeElapsed / s.fadeDuration, 0.0f, 1.0f) : 1.0f;
					const float uUpper = (s.upperFadeDuration > 1e-5f) ? std::clamp(s.fadeElapsed / s.upperFadeDuration, 0.0f, 1.0f) : 1.0f;
					const float kLower = (s.curve == BlendCurve::kResponsive)
						? Math::Smoothstep(0.0f, 1.0f, uLower)
						: Math::QuinticSmoothstep(uLower);
					const float kUpper = (s.curve == BlendCurve::kResponsive)
						? Math::Smoothstep(0.0f, 1.0f, uUpper)
						: Math::QuinticSmoothstep(uUpper);
					s.weight = remLower * kLower;
					s.upperWeight = remUpper * kUpper;
					remLower *= (1.0f - kLower);
					remUpper *= (1.0f - kUpper);
				}
			}

			// Re-normalize when occluded trailing slots (< 0.001 residual) were pruned so each region sums to exact 1.0.
			if (prunedAny) {
				float totalLower = 0.0f;
				float totalUpper = 0.0f;
				for (const auto& s : _slots) {
					if (s.active) {
						totalLower += s.weight;
						totalUpper += s.upperWeight;
					}
				}
				if (totalLower > 1e-5f) {
					const float inv = 1.0f / totalLower;
					for (auto& s : _slots) {
						if (s.active) s.weight *= inv;
					}
				} else {
					for (auto& s : _slots) {
						if (s.active && s.isPrimary) s.weight = 1.0f;
					}
				}
				if (totalUpper > 1e-5f) {
					const float inv = 1.0f / totalUpper;
					for (auto& s : _slots) {
						if (s.active) s.upperWeight *= inv;
					}
				} else {
					for (auto& s : _slots) {
						if (s.active && s.isPrimary) s.upperWeight = 1.0f;
					}
				}
			}
		}

		std::array<BlendStackSlot, kMaxSlots> _slots{};
		float                                 _lastEvictedWeight = 0.0f;
		std::uint64_t                         _nextPushOrder = 0;
	};
}
