#pragma once

#include "Animation/StepTracks.h"

#include <utility>

namespace OSF::Locomotion::Animation
{
	// A free-facing turn has forward locomotion at both ends. Crossfade a
	// planted cut in the old travel frame with its partner in the new one.
	// The two roots are world-space alternatives for the same interval.
	class TravelPivot
	{
	public:
		struct Output
		{
			StepSample step{};
			std::optional<float> heading;
		};

		void Reset() noexcept
		{
			m_tracks = nullptr;
			m_weapon = 0;
			m_active = false;
			m_gait = 0;
			m_fade = m_neutral = 0.f;
			m_brakeYaw.reset();
		}

		// The stop still belongs to StepPlayer. Retain the actual direction
		// of motion if the player lets go before completing the turn.
		[[nodiscard]] Output Update(StepPlayer::Input& in, float heading, Math::Vec2 velocity,
			std::optional<bool> plantedRight) noexcept
		{
			if (!in.tracks || !in.weapon || !(in.dt > .0001f && in.dt <= .1f) ||
			    !std::isfinite(in.cameraYaw) || !std::isfinite(heading)) {
				Reset();
				return {};
			}
			if (m_weapon != in.weapon || m_tracks != in.tracks) {
				Reset();
				m_weapon = in.weapon;
				m_tracks = in.tracks;
			}
			const float priorDt = std::exchange(m_dt, in.dt);
			const auto delta = in.capsule - std::exchange(m_position, in.capsule);
			const auto gait = StepPlayer::State(in);
			if (!gait) {
				// Keys and sticks both cross neutral. Start braking now and
				// briefly remember which stride the new direction came from.
				if (m_active) {
					in.speed = m_velocity.Length();
					m_brakeYaw = in.speed > .1f ? m_velocity.Heading() : heading;
				}
				if (m_brakeYaw) in.cameraYaw = *m_brakeYaw;
				m_active = false;
				m_fade = 0.f;
				m_neutral += in.dt;
				if (m_neutral > kNeutral) m_gait = 0;
				return {};
			}
			// The stick can briefly report a walk on either side of center.
			// Let StepPlayer decelerate, but keep the previous intent until
			// the jog threshold is crossed again or the grace period ends.
			if (gait == kWalk && (m_gait == kRun || m_gait == kSprint) &&
			    in.stick.y < .72f && m_neutral + in.dt <= kNeutral) {
				m_active = false;
				m_fade = 0.f;
				m_neutral += in.dt;
				return {};
			}
			m_neutral = 0.f;
			m_brakeYaw.reset();
			m_request = in.cameraYaw;
			if (m_gait != gait || (gait != kWalk && gait != kRun && gait != kSprint)) {
				m_gait = gait;
				m_intent = m_request;
				m_active = false;
				m_fade = 0.f;
				return {};
			}
			// Compare with a short intent history so an analog sweep through
			// the diagonals can plant as decisively as a keyboard reversal.
			const float change = Math::WrapPi(m_request - m_intent);
			if (m_active || m_fade > 0.f) m_intent = m_request;
			else m_intent = Math::WrapPi(m_intent + change * Math::ExpAlpha(in.dt, .06f));

			if (m_active && std::abs(Math::WrapPi(m_request - m_exit)) > 35.f * Math::kDegToRad) {
				// A second redirect returns control immediately. Only the pose
				// fades, never the old root delta or its facing target.
				m_active = false;
				m_fade = kRelease;
			}
			if (m_fade > 0.f) {
				m_fade = std::max(0.f, m_fade - in.dt);
				return { .step = { .a = &m_pose, .b = &m_pose,
					.weight = m_weight * Math::Smoothstep(0.f, kRelease, m_fade),
					.velocity = velocity, .settling = true } };
			}

			if (!m_active) {
				// Require a sharp input change as well as opposing momentum.
				// Merely crossing octants while circling is continuous travel.
				if (std::abs(change) < 45.f * Math::kDegToRad || !in.ankleSpan) return {};
				// Prefer the previous distance actually covered. The movement
				// filter can already be pointing into the new direction.
				const auto measured = delta * (1.f / priorDt);
				const float speed = measured.Length();
				if (speed > 9.f || !std::isfinite(speed)) return {};
				if (speed > .1f) velocity = measured;
				if (!Begin(in, heading, velocity, plantedRight)) return {};
			}
			return Advance(in);
		}

	private:
		static constexpr unsigned kWalk = 1, kRun = 9, kSprint = 17;
		static constexpr float kNeutral = .08f;
		static constexpr float kRelease = .08f;

		[[nodiscard]] static Math::Vec2 Root(const StepTracks::Clip& clip, float frame) noexcept
		{
			const auto i = std::min(static_cast<unsigned>(frame), static_cast<unsigned>(clip.frames.size()) - 2);
			const auto& a = clip.frames[i].root;
			const auto& b = clip.frames[i + 1].root;
			return { std::lerp(a[0], b[0], frame - i), std::lerp(a[1], b[1], frame - i) };
		}

		[[nodiscard]] bool Begin(const StepPlayer::Input& in, float heading, Math::Vec2 velocity,
			std::optional<bool> plantedRight) noexcept
		{
			const float speed = velocity.Length();
			const float minimum = m_gait == kWalk ? .8f : m_gait == kRun ? 1.6f : 2.5f;
			if (!(speed >= minimum && speed <= 9.f)) return false;
			const float angle = Math::WrapPi(m_request - velocity.Heading());
			if (std::abs(angle) < 67.5f * Math::kDegToRad) return false;
			const int sector = static_cast<int>(std::lround(angle * (4.f / Math::kPi)));
			// Sprint has no lateral/back loops. Use a sprint-to-run plant
			// and run-to-sprint exit, both ending in the requested gait.
			const unsigned base = m_gait == kWalk ? kWalk : kRun;
			const auto first = StepTracks::Index(m_gait, base + (8 + sector) % 8, false);
			const auto last = StepTracks::Index(base + (8 - sector) % 8, m_gait, false);
			const auto& clips = in.tracks->clips;
			if (first + 1 >= clips.size() || last + 1 >= clips.size()) return false;
			bool right = in.rightZ < in.leftZ;
			if (plantedRight) {
				right = *plantedRight;
			} else {
				const float difference = in.AnkleError(clips[first], true) - in.AnkleError(clips[first + 1], true);
				if (std::abs(difference) > .0025f) right = difference > 0.f;
			}
			m_from = first + right;
			m_to = last + right;
			const auto& entry = clips[m_from];
			if (entry.frames.size() < 5 || entry.frames.size() != clips[m_to].frames.size()) return false;
			const float authored = (Root(entry, 1.f) - Root(entry, 0.f)).Length() * StepTracks::kFps;
			if (!(authored > .1f)) return false;
			m_scale = std::clamp(speed / authored, .45f, 1.10f);
			m_intent = m_request;
			m_axis = velocity.Heading();
			m_start = heading;
			m_exit = m_request;
			m_turn = Math::WrapPi(m_exit - heading);
			// At a half turn choose the side of the loaded foot once.
			if (std::abs(m_turn) >= 175.f * Math::kDegToRad && (m_turn > 0.f) == right)
				m_turn += right ? -Math::kTwoPi : Math::kTwoPi;
			m_frame = 0.f;
			m_active = true;
			return true;
		}

		[[nodiscard]] Output Advance(const StepPlayer::Input& in) noexcept
		{
			const auto& a = in.tracks->clips[m_from];
			const auto& b = in.tracks->clips[m_to];
			const float end = static_cast<float>(a.frames.size() - 1);
			const float at = m_frame;
			const float span = in.dt * StepTracks::kFps;
			m_frame = std::min(at + span, end);
			const auto i = static_cast<unsigned>(at);
			const float t = at - i;
			const float w = Math::Smoothstep(0.f, end, at);
			StepFrame other;
			StepFrame::Mix(a.frames[i], a.frames[i + 1], t, m_pose);
			StepFrame::Mix(b.frames[i], b.frames[i + 1], t, other);
			StepFrame::Mix(m_pose, other, w, m_pose);
			m_weight = Math::QuinticSmoothstep(std::min(at, end - at) * .5f);

			const auto oldDelta = Math::Turned(Root(a, m_frame) - Root(a, at), m_axis) * m_scale;
			const auto newDelta = Root(b, m_frame) - Root(b, at);
			const auto next = Math::Turned(newDelta, m_request);
			const float mix = Math::Smoothstep(0.f, end, (at + m_frame) * .5f);
			auto travel = oldDelta + (next - oldDelta) * mix;
			// A partial final interval continues at the receiving velocity.
			if (at + span > end) {
				const auto exit = Root(b, end) - Root(b, end - 1.f);
				travel = travel + Math::Turned(exit, m_request) * (at + span - end);
			}
			m_velocity = travel * (1.f / in.dt);
			m_active = m_frame < end;
			const float turn = m_turn + Math::WrapPi(m_request - m_exit);
			const float yaw = m_start + Math::Smoothstep(0.f, end, m_frame) * turn;
			return { .step = { .a = &m_pose, .b = &m_pose, .weight = m_weight,
				.velocity = m_velocity, .entering = at == 0.f, .movingEntry = true,
				.destination = StepTracks::kSlots[m_gait], .landingPhase = b.landingPhase,
				.remainingSec = (end - at) / StepTracks::kFps }, .heading = yaw };
		}

		const StepTracks* m_tracks = nullptr;
		unsigned m_weapon = 0, m_gait = 0, m_from = 0, m_to = 0;
		Math::Vec2 m_position{}, m_velocity{};
		float m_request = 0.f, m_intent = 0.f, m_dt = 0.f, m_neutral = 0.f;
		float m_axis = 0.f, m_start = 0.f, m_exit = 0.f, m_turn = 0.f;
		float m_scale = 1.f, m_frame = 0.f, m_fade = 0.f, m_weight = 0.f;
		bool m_active = false;
		std::optional<float> m_brakeYaw;
		StepFrame m_pose{};
	};
}
