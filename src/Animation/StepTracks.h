#pragma once

#include "Animation/ClipLoader.h"
#include "Math/LocomotionMath.h"
#include "Math/Vec2.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <optional>
#include <string_view>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// OSFT v1 and v2. The track is shared by both rigs. Only COM translates.
	struct StepFrame
	{
		float root[2]{};
		float contact[2]{};
		float com[3]{};
		float rotations[kDrivenLocomotionBones.size()][4]{};

		static void Mix(const StepFrame& a, const StepFrame& b, float t, StepFrame& out) noexcept
		{
			for (unsigned axis = 0; axis < 3; ++axis) out.com[axis] = std::lerp(a.com[axis], b.com[axis], t);
			for (unsigned foot = 0; foot < 2; ++foot) out.contact[foot] = std::lerp(a.contact[foot], b.contact[foot], t);
			for (std::size_t j = 0; j < kDrivenLocomotionBones.size(); ++j)
				Math::QuatSlerp(a.rotations[j], b.rotations[j], t, out.rotations[j]);
		}
	};
	static_assert(sizeof(StepFrame) == 291 * sizeof(float));

	struct StepTracks
	{
		static constexpr unsigned kStates = 20;
		static constexpr unsigned kCount = 2 * kStates * (kStates - 1);
		static constexpr float kFps = 30.0f;
		struct Clip
		{
			std::vector<StepFrame> frames;
			float landingPhase = 0.f;
			float ankleSpan[3]{};
			float midpoint[3]{}; // Ankle midpoint relative to the hips.
			unsigned phaseTag = 0;
		};
		static constexpr std::array<std::string_view, kStates> kSlots{
			"combat.idle.standing",
			"combat.walk.forward", "combat.walk.forward_right", "combat.walk.right", "combat.walk.back_right",
			"combat.walk.back", "combat.walk.back_left", "combat.walk.left", "combat.walk.forward_left",
			"combat.run.forward", "combat.run.forward_right", "combat.run.right", "combat.run.back_right",
			"combat.run.back", "combat.run.back_left", "combat.run.left", "combat.run.forward_left",
			"combat.sprint.forward", "combat.sprint.forward_right", "combat.sprint.forward_left"
		};
		std::vector<Clip> clips;
		// Only braking edges need the denser set, indexed without a side.
		std::vector<std::vector<Clip>> extra;
		unsigned phaseCount = 0;

		[[nodiscard]] bool HasPhases(unsigned from, unsigned to) const noexcept
		{
			const auto key = Index(from, to, false) / 2;
			return key < extra.size() && !extra[key].empty();
		}

		[[nodiscard]] static constexpr unsigned Index(unsigned from, unsigned to, bool right) noexcept
		{
			return ((from * kStates + to) * 2) + right;
		}

		[[nodiscard]] bool Load(const std::filesystem::path& path);
	};

	struct StepSample
	{
		const StepFrame* a = nullptr;
		const StepFrame* b = nullptr;
		float fraction = 0.0f;
		float weight = 0.0f;
		Math::Vec2 velocity{};
		bool entering = false;
		bool movingEntry = false;
		bool matchedBrake = false;
		std::string_view destination;
		float landingPhase = 0.f;
		float remainingSec = 0.f;
		bool settling = false;

		// Seek only the matching incoming loop while the transition fully
		// covers it. The matcher advances the next tick at normal play rate.
		[[nodiscard]] std::optional<float> LoopTime(std::string_view slot, float duration, float rate) const noexcept
		{
			if (settling || weight < .999f || slot != destination || duration <= 0.f) return {};
			return Math::WrapPeriod(landingPhase * duration - remainingSec * rate, duration);
		}

		void Blend(std::vector<Math::PoseJoint>& pose,
			const std::array<int, kDrivenLocomotionBones.size()>& indices, std::size_t com,
			float& leftContact, float& rightContact) const noexcept
		{
			for (std::size_t i = 0; i < indices.size(); ++i) {
				const auto index = static_cast<std::size_t>(indices[i]);
				if (index >= pose.size()) continue;
				auto& joint = pose[index];
				float rotation[4];
				Math::QuatSlerp(a->rotations[i], b->rotations[i], fraction, rotation);
				Math::QuatSlerp(joint.rot, rotation, weight, joint.rot);
				if (index == com) {
					for (unsigned j = 0; j < 3; ++j)
						joint.pos[j] = std::lerp(joint.pos[j], std::lerp(a->com[j], b->com[j], fraction), weight);
				}
			}
			leftContact = std::lerp(leftContact, std::lerp(a->contact[0], b->contact[0], fraction), weight);
			rightContact = std::lerp(rightContact, std::lerp(a->contact[1], b->contact[1], fraction), weight);
		}
	};

	// A second input can replace a step before the legs reach its destination.
	// Blend from the pose we actually showed, never the loop hidden beneath it.
	// Cache before the light layer and IK so neither correction feeds back.
	class StepHandoff
	{
	public:
		void Reset() noexcept
		{
			m_active = false;
			m_elapsed = kDuration;
		}

		void Apply(const StepSample& step, float dt, std::vector<Math::PoseJoint>& pose,
			const std::array<int, kDrivenLocomotionBones.size()>& joints, std::size_t com,
			float& leftContact, float& rightContact) noexcept
		{
			if (!step.a) {
				Reset();
				return;
			}
			if (step.entering && m_active && !step.matchedBrake) {
				m_from = m_last;
				m_elapsed = 0.f;
			}
			if (step.matchedBrake) m_elapsed = kDuration;
			step.Blend(pose, joints, com, leftContact, rightContact);
			if (m_elapsed < kDuration) {
				m_elapsed = std::min(kDuration, m_elapsed + dt);
				const StepSample outgoing{ &m_from, &m_from, 0.f, 1.f - Math::Smoothstep(0.f, kDuration, m_elapsed) };
				outgoing.Blend(pose, joints, com, leftContact, rightContact);
			}
			for (std::size_t i = 0; i < joints.size(); ++i) {
				const auto index = static_cast<std::size_t>(joints[i]);
				if (index >= pose.size()) continue;
				std::copy_n(pose[index].rot, 4, m_last.rotations[i]);
				if (index == com) std::copy_n(pose[index].pos, 3, m_last.com);
			}
			m_last.contact[0] = leftContact;
			m_last.contact[1] = rightContact;
			m_active = true;
		}

	private:
		static constexpr float kDuration = .15f;
		StepFrame m_last{}, m_from{};
		float m_elapsed = kDuration;
		bool m_active = false;
	};

	// Keep the attack's clock and controller travel exact. Only bound a change
	// in the velocity used to choose directional poses. A full reversal crosses
	// Ready instead of swapping straight between two opposed strides.
	class LightTravel
	{
	public:
		void Reset() noexcept { m_active = false; }

		[[nodiscard]] Math::Vec2 Update(Math::Vec2 target, float dt) noexcept
		{
			constexpr float kAcceleration = 38.f;
			m_velocity = m_active ? m_velocity + (target - m_velocity).Limited(kAcceleration * dt) : target;
			m_active = true;
			return m_velocity;
		}

	private:
		Math::Vec2 m_velocity{};
		bool m_active = false;
	};

	// The controller can round off a decelerating step between simulation
	// samples. Track centimetre-scale errors along the previous travel axis.
	// A blocked, deflected or interrupted step must never bank travel.
	class BrakeTravel
	{
	public:
		[[nodiscard]] Math::Vec2 Drive(Math::Vec2 velocity, Math::Vec2 capsule, float yaw, float dt) noexcept
		{
			const float speed = velocity.Length();
			if (!(dt > .0001f && dt <= .05f && speed > .01f)) {
				*this = {};
				return velocity;
			}

			const auto delta = capsule - m_previous;
			const float distance = Math::Dot(delta, m_axis);
			const float error = m_target - distance;
			// Near a stop, a one-centimetre variation can exceed half an
			// interval. Require forward progress even at that scale.
			const float previousError = m_error;
			const bool tracking = m_target > 0.f && std::abs(error) < std::max(.03f, .45f * m_target) &&
			    distance > .94f * delta.Length();
			if (tracking) {
				m_error = std::clamp(m_error + error, -.03f, .03f);
			} else {
				m_error = 0.f;
			}
			m_previous = capsule;
			m_axis = Math::Turned(velocity * (1.f / speed), yaw);
			m_target = speed * dt;
			// Keep the correction within a fifth of this interval's speed.
			// It falls to zero with the curve, including on the final sample.
			const float limit = std::min(.8f, .20f * speed);
			// Alternate short and long capsule intervals should cancel
			// instead of making the requested speed oscillate as well.
			const float filtered = tracking ? (previousError + m_error) * .5f : 0.f;
			const float correction = std::clamp(filtered / std::max(.025f, dt), -limit, limit);
			return velocity * (1.f + correction / speed);
		}

	private:
		Math::Vec2 m_previous{};
		Math::Vec2 m_axis{};
		float m_target = 0.f;
		float m_error = 0.f;
	};

	// Sectors clockwise from camera forward. Ready, eight walks, eight
	// runs and three forward sprints. Changing direction keeps facing.
	class StepPlayer
	{
	public:
		struct Input
		{
			const StepTracks* tracks = nullptr;
			unsigned weapon = 0;
			Math::Vec2 stick{};
			bool moving = false;
			bool walk = false;
			bool sprint = false;
			float dt = 0.f;
			float speed = 0.f;
			float leftZ = 0.f;
			float rightZ = 0.f;
			std::optional<Math::Vec2> ankleSpan;
			std::optional<std::array<float, 3>> midpoint;
			Math::Vec2 capsule{};
			float cameraYaw = 0.f;

			[[nodiscard]] float AnkleError(const StepTracks::Clip& clip, bool useMidpoint) const noexcept
			{
				const auto* span = clip.ankleSpan;
				const float dx = ankleSpan->x - span[0];
				const float dy = ankleSpan->y - span[1];
				const float dz = rightZ - leftZ - span[2];
				float sum = dx * dx + dy * dy + dz * dz;
				// Span alone is ambiguous when a trailing boot is
				// crossing the other on its way to the ground.
				if (useMidpoint && midpoint) {
					for (unsigned axis = 0; axis < 3; ++axis) {
						const float offset = (*midpoint)[axis] - clip.midpoint[axis];
						sum += 4.f * offset * offset;
					}
				}
				return sum;
			}
		};

		[[nodiscard]] static unsigned State(const Input& in) noexcept
		{
			if (!in.moving) return 0;
			const int sector = static_cast<int>(std::lround(in.stick.Heading() * (4.f / std::numbers::pi_v<float>)));
			if (!in.walk && in.sprint && std::abs(sector) <= 1) return sector == -1 ? 19u : 17u + sector;
			return (in.walk ? 1u : 9u) + (sector + 8) % 8;
		}

		// Replace any launch or brief stop with the pivot. Its receiving
		// gait stays forward, so there is no second launch on exit.
		void ResumeStride(const Input& in) noexcept
		{
			m_state = State(in);
			m_clip = nullptr;
			m_launch = false;
		}

		[[nodiscard]] StepSample Update(const Input& in) noexcept
		{
			if (!in.tracks || in.tracks->clips.empty() || !in.weapon || !std::isfinite(in.dt) ||
			    in.dt < 0.f || in.dt > .1f || !std::isfinite(in.stick.x) || !std::isfinite(in.stick.y)) {
				*this = {};
				return {};
			}
			const unsigned next = State(in);
			if (in.tracks != m_tracks || m_weapon != in.weapon) {
				*this = {};
				m_tracks = in.tracks;
				m_weapon = in.weapon;
				// A handback at speed must not launch a second time.
				if (in.speed > .50f) m_state = next;
			}
			const bool entering = m_state != next;
			const bool movingEntry = entering && m_state != 0;
			if (entering) {
				// On level double support push from the trailing foot.
				bool right = std::abs(in.leftZ - in.rightZ) > .025f ?
					in.rightZ < in.leftZ : in.stick.x < in.stick.y;
				// An interrupted launch has not reached the stride assumed by
				// a full stop or running pivot. Use the ready stance as its
				// landing target, or push off anew on an early reversal.
				const bool partial = m_clip && m_launch && m_frame < .16f * StepTracks::kFps;
				m_shortStop = partial && !next;
				m_launch = next && (!m_state || partial);
				const auto first = StepTracks::Index(m_launch ? 0u : m_state, next, false);
				m_clip = nullptr;
				m_matched = false;
				m_brake = {};
				if (first + 1 < m_tracks->clips.size()) {
					const bool phased = !partial && in.midpoint && m_tracks->HasPhases(m_state, next);
					if (m_state && !m_launch && in.ankleSpan) {
						const float diff = in.AnkleError(m_tracks->clips[first], phased) - in.AnkleError(m_tracks->clips[first + 1], phased);
						if (std::abs(diff) > .0025f) right = diff > 0.f;
					}
					m_clip = &m_tracks->clips[first + right];
					if (in.ankleSpan && phased) {
						float best = in.AnkleError(*m_clip, true);
						for (const auto& candidate : m_tracks->extra[first / 2]) {
							const float score = in.AnkleError(candidate, true);
							if (score < best) {
								best = score;
								m_clip = &candidate;
							}
						}
						// Span and twice the midpoint give four times mean
						// squared ankle error. Interruptions can miss the stride.
						constexpr float kMaxAnkleRms = .12f;
						m_matched = best <= 4.f * kMaxAnkleRms * kMaxAnkleRms;
					}
				}
				m_state = next;
				m_frame = 0.f;
				m_scale = 1.f;
				if (!m_clip || m_clip->frames.size() < 2) {
					m_clip = nullptr;
					return {};
				}
				// A tap or wall can leave nearly no momentum to brake.
				if (!next) {
					const auto& f = m_clip->frames[1];
					const float pace = std::hypot(f.root[0], f.root[1]) * StepTracks::kFps;
					m_scale = std::clamp(in.speed / std::max(.01f, pace), 0.f, 1.f);
				}
			}
			if (!m_clip) return {};
			const auto& frames = m_clip->frames;
			const float end = static_cast<float>(frames.size() - 1);
			if (m_frame >= end) {
				// A short stop can land while a launch is still blending out
				// underneath it. Cover that stride until the ready loop settles.
				// A phase-matched brake already lands on the receiving pose.
				const float after = m_frame - end;
				const float hold = m_matched ? 0.f : 4.f;
				const float fade = m_matched ? 2.f : 3.f;
				if (!next && after < hold + fade) {
					m_frame += in.dt * StepTracks::kFps;
					return { .a = &frames.back(), .b = &frames.back(),
						.weight = 1.f - Math::QuinticSmoothstep(std::max(0.f, after - hold) / fade),
						.matchedBrake = m_matched, .destination = StepTracks::kSlots[next], .settling = true };
				}
				m_clip = nullptr;
				return {};
			}
			const float at = m_frame;
			const auto lo = static_cast<unsigned>(at);
			m_frame = std::min(end, at + in.dt * StepTracks::kFps);
			const auto hi = std::min(static_cast<unsigned>(m_frame), static_cast<unsigned>(end) - 1);
			const auto coord = [&](unsigned j, float f, unsigned axis) {
				return std::lerp(frames[j].root[axis], frames[j + 1].root[axis], f - j);
			};
			const auto speed = [&](unsigned axis) {
				return in.dt > .0001f ? (coord(hi, m_frame, axis) - coord(lo, at, axis)) * m_scale / in.dt : 0.f;
			};
			// A matched brake already starts on the outgoing stride and
			// ends on the receiving loop. Another pin or blended stride
			// would pull its ankles off the baked ground path.
			const float ramp = next ? std::min(at * .5f, (end - at) / 3.f) : at * .5f;
			const float weight = m_matched ? 1.f : Math::QuinticSmoothstep(std::clamp(ramp, 0.f, 1.f));
			const Math::Vec2 velocity{ speed(0), speed(1) };
			const auto drive = m_matched ? m_brake.Drive(velocity, in.capsule, in.cameraYaw, in.dt) : velocity;
			if (m_shortStop) {
				return { &frames.back(), &frames.back(), 0.f, weight, drive, entering, movingEntry, false,
					StepTracks::kSlots[next], m_clip->landingPhase, (end - at) / StepTracks::kFps };
			}
			return { &frames[lo], &frames[lo + 1], at - lo, weight, drive, entering, movingEntry, m_matched,
				StepTracks::kSlots[next], m_clip->landingPhase, (end - at) / StepTracks::kFps };
		}

	private:
		const StepTracks* m_tracks = nullptr;
		const StepTracks::Clip* m_clip = nullptr;
		unsigned m_weapon = 0;
		unsigned m_state = 0;
		float m_frame = 0.f;
		float m_scale = 1.f;
		bool m_matched = false;
		bool m_launch = false;
		bool m_shortStop = false;
		BrakeTravel m_brake;
	};
}
