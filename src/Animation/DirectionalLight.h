#pragma once

#include "Animation/StepTracks.h"
#include "Telemetry/RigMath.h"

namespace OSF::Locomotion::Animation
{
	inline constexpr float kMeleeLeadFrame = 1.5f;

	// Each light has Ready, eight walks and eight runs in StepTracks slot order.
	// Travel already comes from the camera-relative mover, including direction
	// changes. The timed root paths give the speed at which each pose fits.
	struct DirectionalLight
	{
		static constexpr unsigned kTracks = 17;
		static constexpr unsigned kSpinJoinFrame = 12;
		enum class Entry { kNormal, kTransfer, kChainSpin, kDirectSpin };
		enum class Support { kContact, kNone, kLeft, kRight };
		unsigned end = 0;
		unsigned secondHit = 0;
		unsigned releaseMask = 0;
		float spinSign = 0.f;
		float entryStart = 0.f;
		float entryEnd = 3.f;
		Entry chainEntry = Entry::kNormal;
		Support support = Support::kContact;
		std::vector<StepTracks::Clip> tracks;
		// Cumulative travel in frames at the ordinary gait speed. All
		// directions share one clock, even during a mid-cut reversal.
		std::vector<float> travelFrames;

		[[nodiscard]] Math::Vec2 NominalVelocity(const StepTracks::Clip& track) const noexcept
		{
			const auto& root = track.frames.back().root;
			const float duration = travelFrames.empty() ? static_cast<float>(end) : travelFrames.back();
			return { root[0] * StepTracks::kFps / duration, root[1] * StepTracks::kFps / duration };
		}

		// Integrate over the upcoming movement tick. Any part past the
		// release belongs to ordinary locomotion, with no distance to repay.
		[[nodiscard]] float TravelPace(float frame, float dt) const noexcept
		{
			if (travelFrames.empty() || !(frame >= 0.f && frame < end && dt > .0001f && dt <= .1f)) return 1.f;
			const auto at = [&](float f) {
				if (f >= end) return travelFrames.back() + (f - end);
				const auto i = static_cast<unsigned>(f);
				return std::lerp(travelFrames[i], travelFrames[i + 1], f - i);
			};
			const float span = dt * StepTracks::kFps;
			return std::clamp((at(frame + span) - at(frame)) / span, .2f, 1.3f);
		}

		// The lateral axis of the pelvis is local Z on both rigs. Integrate
		// it once on the ready track, in clockwise actor heading space.
		void MeasureSpin(unsigned hit) noexcept
		{
			const auto& keys = tracks.front().frames;
			float previous = 0.f;
			float sweep = 0.f;
			for (unsigned frame = 0; frame <= hit; ++frame) {
				const auto& q = keys[frame].rotations;
				float hips[4];
				Math::QuatMul(q[0], q[1], hips);
				const auto axis = RigMath::QuatRotate(hips, { 0.f, 0.f, 1.f });
				if (axis.x * axis.x + axis.y * axis.y < .25f) return;
				const float angle = std::atan2(axis.x, axis.y);
				if (frame) sweep += Math::WrapPi(angle - previous);
				previous = angle;
			}
			if (std::abs(sweep) >= 1.5f * Math::kPi) spinSign = std::copysign(1.f, sweep);
		}

		// Without the 360 foot solver, hold the loaded foot through either
		// strike. Older packs prescribed a support side for the return and spin.
		[[nodiscard]] Support StrikeFoot(float frame, unsigned hit, float left, float right) const noexcept
		{
			if (support == Support::kNone ||
				(std::abs(frame - hit) > 3.f && (!secondHit || std::abs(frame - secondHit) > 3.f))) return Support::kNone;
			const bool useRight = support == Support::kRight || (support == Support::kContact && right > left);
			if ((useRight ? right : left) <= .8f) return Support::kNone;
			return useRight ? Support::kRight : Support::kLeft;
		}

		struct Selection
		{
			unsigned low, high;
			float across;
			float gait;
			unsigned landing;
		};

		[[nodiscard]] Selection Select(Math::Vec2 velocity) const noexcept
		{
			const float speed = velocity.Length();
			if (!(speed > .01f) || !std::isfinite(speed)) return {};
			const float sector = velocity.Heading() * (4.f / std::numbers::pi_v<float>);
			const int base = static_cast<int>(std::floor(sector));
			const float across = sector - base;
			const unsigned walk = 1 + (base + 8) % 8;
			const unsigned run = walk + 8;
			const auto pace = [&](unsigned i) { return NominalVelocity(tracks[i]).Length(); };
			const auto nominal = [&](unsigned i) { return std::lerp(pace(i), pace(Next(i)), across); };
			const float walking = nominal(walk);
			const bool slow = speed <= walking;
			const float gait = slow ? speed / walking :
				std::min(1.f, (speed - walking) / (nominal(run) - walking));
			const unsigned low = slow ? 0u : walk;
			const unsigned high = slow ? walk : run;
			const unsigned closest = gait < .5f ? low : high;
			return { low, high, across, gait, across < .5f ? closest : Next(closest) };
		}

		// B12 and C0 share a stance. The graph has already advanced the
		// incoming clip by 1.5 frames when the first pose is requested.
		// Recover that small phase difference before C's hit on frame 11.
		[[nodiscard]] static float SpinPhase(float frame, float outgoing) noexcept
		{
			const float offset = std::clamp(outgoing - kSpinJoinFrame - kMeleeLeadFrame, -kMeleeLeadFrame, kMeleeLeadFrame);
			return std::max(0.f, frame + offset * (1.f - Math::Smoothstep(kMeleeLeadFrame, 10.f, frame)));
		}

		// A direct finisher has no matching B stance. Keep the incoming
		// hips short of the half-turn during the blend. Otherwise shortest-arc
		// interpolation can reverse as C advances past the opposing pose.
		[[nodiscard]] static float DirectSpinPhase(float frame) noexcept
		{
			const float early = .30f * std::max(0.f, frame - kMeleeLeadFrame);
			return std::lerp(early, frame, Math::Smoothstep(kMeleeLeadFrame, 11.f, frame));
		}

		[[nodiscard]] static float PoseFrame(Entry entry, float frame, float previousFrame) noexcept
		{
			if (entry == Entry::kChainSpin) return SpinPhase(frame, previousFrame);
			if (entry == Entry::kDirectSpin) return DirectSpinPhase(frame);
			return frame;
		}

		// Mix whole poses before foot IK, with one weight for the hips, both
		// legs, spine and hands. The strike never contributes a second stride.
		[[nodiscard]] StepSample Sample(Math::Vec2 velocity, float frame, StepFrame& result,
			const DirectionalLight* previous = nullptr, float previousFrame = 0.f,
			Entry entry = Entry::kNormal) const noexcept
		{
			if (tracks.empty() || !(frame >= 0 && frame < end)) return {};
			const auto s = Select(velocity);
			const float phase = PoseFrame(entry, frame, previousFrame);
			const auto i = static_cast<unsigned>(phase);
			const auto at = [&](unsigned index, StepFrame& pose) {
				const auto& f = tracks[index].frames;
				Mix(f[i], f[i+1], phase - i, pose);
			};
			const auto direction = [&](unsigned index, StepFrame& pose) {
				at(index, pose);
				if (index && s.across > .001f) {
					StepFrame neighbour;
					at(Next(index), neighbour);
					Mix(pose, neighbour, s.across, pose);
				}
			};
			if (s.gait >= .999f) {
				direction(s.high, result);
			} else {
				direction(s.low, result);
				if (s.gait > .001f) {
					StepFrame other;
					direction(s.high, other);
					Mix(result, other, s.gait, result);
				}
			}
			// Past B15 the passing leg is already on its way back to gait.
			// Give a late cut its full blend interval after the graph lead.
			const bool direct = entry == Entry::kDirectSpin;
			const float delay = entry == Entry::kChainSpin ? kMeleeLeadFrame * Math::Smoothstep(15.f, 17.f, previousFrame) : 0.f;
			const float start = direct ? kMeleeLeadFrame : entryStart + delay;
			const float finish = direct ? kMeleeLeadFrame + 4.f : entryEnd + delay;
			float weight = Math::Smoothstep(start, finish, frame) *
				(1.f - Math::Smoothstep(end - 4.f, static_cast<float>(end), frame));
			// Stay on the outgoing full body through a buffered combo, even
			// when the next marker falls between two steps of a turn.
			if (previous && frame < finish) {
				StepFrame outgoing;
				if (const auto from = previous->Sample(velocity, previousFrame, outgoing); from.a) {
					// A late input can arrive while the outgoing cut is already
					// fading into gait. Preserve that gait share through the mix.
					const float total = std::lerp(from.weight, 1.f, weight);
					if (total > 0.f) Mix(outgoing, result, weight / total, result);
					// The two cuts can have different footprints for the same
					// foot. Let it pass between them without pinning it midair.
					if (entry == Entry::kTransfer && frame > start) {
						const float planted = 1.f - Math::Smoothstep(.10f, .50f, velocity.Length());
						for (unsigned foot : { 0u, 1u }) {
							if (releaseMask & (1u << foot)) result.contact[foot] = std::min(result.contact[foot], planted);
						}
					}
					weight = total;
				}
			}
			return {
				.a = &result, .b = &result,
				.weight = weight,
				.velocity = velocity,
				.destination = StepTracks::kSlots[s.landing],
				.landingPhase = tracks[s.landing].landingPhase,
				.remainingSec = (end - frame) / StepTracks::kFps,
			};
		}

	private:
		[[nodiscard]] static unsigned Next(unsigned i) noexcept
		{
			return i == 0 ? 0u : (i % 8 ? i + 1 : i - 7);
		}

		static void Mix(const StepFrame& a, const StepFrame& b, float t, StepFrame& out) noexcept
		{
			for (unsigned axis = 0; axis < 3; ++axis) out.com[axis] = std::lerp(a.com[axis], b.com[axis], t);
			for (unsigned foot = 0; foot < 2; ++foot) out.contact[foot] = std::lerp(a.contact[foot], b.contact[foot], t);
			for (std::size_t j = 0; j < kDrivenLocomotionBones.size(); ++j)
				Math::QuatSlerp(a.rotations[j], b.rotations[j], t, out.rotations[j]);
		}
	};
}
