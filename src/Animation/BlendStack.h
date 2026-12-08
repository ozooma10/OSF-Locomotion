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

		// Blend envelope state
		bool       isPrimary = false;
		BlendCurve curve = BlendCurve::kQuintic;
		float      fadeElapsed = 0.0f;
		float      fadeDuration = 0.20f;
		float      startWeight = 1.0f;
		float      weight = 0.0f;

		// Per-slot pose warping state (UE 5.8 BlendStack internal OrientationWarping)
		float orientWarpCw = 0.0f;
	};

	class BlendStack
	{
	public:
		static constexpr std::size_t kMaxSlots = 3;

		void Reset() noexcept
		{
			_slots = {};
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
		void PushClip(
			std::int32_t a_clipIndex,
			float        a_startTimeSec,
			bool         a_isLoop,
			float        a_durationSec,
			float        a_playRate,
			float        a_blendDurationSec,
			float        a_initialOrientWarpCw = 0.0f,
			BlendCurve   a_curve = BlendCurve::kQuintic,
			float        a_initialElapsedSec = 0.0f) noexcept
		{
			const float blendDur = std::clamp(a_blendDurationSec, 0.04f, 0.45f);
			const float initElapsed = std::clamp(a_initialElapsedSec, 0.0f, blendDur);
			const bool  wasEmpty = Empty();

			// Demote all currently active slots into smooth fade-out.
			for (auto& s : _slots) {
				if (!s.active) continue;
				s.isPrimary = false;
				s.curve = a_curve;
				s.startWeight = std::max(s.weight, 1e-4f);
				s.fadeElapsed = initElapsed;
				s.fadeDuration = blendDur;
			}

			// Choose a free slot, or evict the lowest-weight fading slot.
			std::size_t dstIdx = 0;
			float minW = 2.0f;
			for (std::size_t i = 0; i < kMaxSlots; ++i) {
				if (!_slots[i].active) {
					dstIdx = i;
					break;
				}
				if (_slots[i].weight < minW) {
					minW = _slots[i].weight;
					dstIdx = i;
				}
			}

			auto& dst = _slots[dstIdx];
			dst.active = true;
			dst.clipIndex = a_clipIndex;
			dst.localTimeSec = std::clamp(a_startTimeSec, 0.0f, std::max(0.0f, a_durationSec));
			dst.durationSec = std::max(0.0f, a_durationSec);
			dst.playRate = a_playRate;
			dst.isLoop = a_isLoop;
			dst.isPrimary = true;
			dst.curve = a_curve;
			dst.fadeElapsed = wasEmpty ? blendDur : initElapsed;
			dst.fadeDuration = blendDur;
			dst.startWeight = wasEmpty ? 1.0f : 0.0f;
			dst.weight = wasEmpty ? 1.0f : 0.0f;
			dst.orientWarpCw = wasEmpty ? 0.0f : a_initialOrientWarpCw;

			RecomputeWeights();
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

				if (s.fadeElapsed < s.fadeDuration) {
					s.fadeElapsed = std::min(s.fadeDuration, s.fadeElapsed + dt);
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
			float primaryRaw = 0.0f;
			float fadingRawSum = 0.0f;
			for (auto& s : _slots) {
				if (!s.active) continue;
				const float u = (s.fadeDuration > 1e-5f) ? (s.fadeElapsed / s.fadeDuration) : 1.0f;
				const float k = (s.curve == BlendCurve::kResponsive)
					? Math::Smoothstep(0.0f, 1.0f, u)
					: Math::QuinticSmoothstep(u);
				if (s.isPrimary) {
					s.weight = k;
					primaryRaw = k;
				} else {
					s.weight = s.startWeight * (1.0f - k);
					if (s.weight < 0.001f || u >= 1.0f) {
						s = {};
					} else {
						fadingRawSum += s.weight;
					}
				}
			}

			// Normalize so primary + fading sum to exactly 1.0 (zero brightness/scale drift).
			const float total = primaryRaw + fadingRawSum;
			if (total > 1e-5f) {
				const float inv = 1.0f / total;
				for (auto& s : _slots) {
					if (s.active) s.weight *= inv;
				}
			} else {
				for (auto& s : _slots) {
					if (s.active && s.isPrimary) s.weight = 1.0f;
				}
			}
		}

		std::array<BlendStackSlot, kMaxSlots> _slots{};
	};
}
