#pragma once

#include "Animation/StepTracks.h"

namespace OSF::Locomotion::Animation
{
	// Each light has Ready, eight walks and eight runs in StepTracks slot order.
	// Travel already comes from the camera-relative mover, including direction
	// changes. The timed root paths give the speed at which each pose fits.
	struct DirectionalLight
	{
		static constexpr unsigned kTracks = 17;
		unsigned end = 0;
		float entryStart = 0.f;
		float entryEnd = 3.f;
		std::vector<StepTracks::Clip> tracks;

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
			const auto pace = [&](unsigned i) {
				const auto& v = tracks[i].frames.back().root;
				return std::hypot(v[0], v[1]) * StepTracks::kFps / end;
			};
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

		// Mix whole poses before foot IK, with one weight for the hips, both
		// legs, spine and hands. The strike never contributes a second stride.
		[[nodiscard]] StepSample Sample(Math::Vec2 velocity, float frame, StepFrame& result, const DirectionalLight* previous = nullptr, float previousFrame = 0.f) const noexcept
		{
			if (tracks.empty() || !(frame >= 0 && frame < end)) return {};
			const auto s = Select(velocity);
			const auto i = static_cast<unsigned>(frame);
			const auto at = [&](unsigned index, StepFrame& pose) {
				const auto& f = tracks[index].frames;
				Mix(f[i], f[i+1], frame - i, pose);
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
			float weight = Math::Smoothstep(entryStart, entryEnd, frame) *
				(1.f - Math::Smoothstep(end - 4.f, static_cast<float>(end), frame));
			// Stay on the outgoing full body through a buffered combo, even
			// when the next marker falls between two steps of a turn.
			if (previous && frame < entryEnd) {
				StepFrame outgoing;
				if (const auto from = previous->Sample(velocity, previousFrame, outgoing); from.a) {
					// A late input can arrive while the outgoing cut is already
					// fading into gait. Preserve that gait share through the mix.
					const float total = std::lerp(from.weight, 1.f, weight);
					if (total > 0.f) Mix(outgoing, result, weight / total, result);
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
