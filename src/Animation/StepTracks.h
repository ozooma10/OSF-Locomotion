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
	// OSFT v1. The track is shared by both rigs. Only COM translates.
	struct StepFrame
	{
		float root[2]{};
		float contact[2]{};
		float com[3]{};
		float rotations[kDrivenLocomotionBones.size()][4]{};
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
		std::string_view destination;
		float landingPhase = 0.f;
		float remainingSec = 0.f;

		// Seek only the matching incoming loop while the transition fully
		// covers it. The matcher advances the next tick at normal play rate.
		[[nodiscard]] std::optional<float> LoopTime(std::string_view slot, float duration, float rate) const noexcept
		{
			if (weight < .999f || slot != destination || duration <= 0.f) return {};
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
		};

		[[nodiscard]] static unsigned State(const Input& in) noexcept
		{
			if (!in.moving) return 0;
			const int sector = static_cast<int>(std::lround(in.stick.Heading() * (4.f / std::numbers::pi_v<float>)));
			if (!in.walk && in.sprint && std::abs(sector) <= 1) return sector == -1 ? 19u : 17u + sector;
			return (in.walk ? 1u : 9u) + (sector + 8) % 8;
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
				const auto first = StepTracks::Index(m_state, next, false);
				if (m_state && in.ankleSpan && first + 1 < m_tracks->clips.size()) {
					// At a crossing both ankles can be low. Match the stance
					// in all three axes before committing to the new support.
					const auto error = [&](const StepTracks::Clip& clip) {
						const auto* span = clip.ankleSpan;
						const float dx = in.ankleSpan->x - span[0];
						const float dy = in.ankleSpan->y - span[1];
						const float dz = in.rightZ - in.leftZ - span[2];
						return dx * dx + dy * dy + dz * dz;
					};
					const float diff = error(m_tracks->clips[first]) - error(m_tracks->clips[first + 1]);
					if (std::abs(diff) > .0025f) right = diff > 0.f;
				}
				const auto index = first + right;
				m_state = next;
				m_clip = index < m_tracks->clips.size() ? &m_tracks->clips[index] : nullptr;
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
			// The normal motion matcher keeps advancing underneath the step.
			// Overlap the first two and final three frames with that pose.
			const float weight = Math::QuinticSmoothstep(std::clamp(std::min(at * .5f, (end - at) / 3.f), 0.f, 1.f));
			return { &frames[lo], &frames[lo + 1], at - lo, weight, { speed(0), speed(1) }, entering, movingEntry,
				StepTracks::kSlots[next], m_clip->landingPhase, (end - at) / StepTracks::kFps };
		}

	private:
		const StepTracks* m_tracks = nullptr;
		const StepTracks::Clip* m_clip = nullptr;
		unsigned m_weapon = 0;
		unsigned m_state = 0;
		float m_frame = 0.f;
		float m_scale = 1.f;
	};
}
