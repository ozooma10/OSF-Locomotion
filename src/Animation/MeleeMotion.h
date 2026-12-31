#pragma once

#include "Animation/ClipLoader.h"
#include "Animation/DirectionalLight.h"
#include "Animation/TwoBoneLegIK.h"
#include "OSF/MeleePoseAPI.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// OSFM v2 keeps v1's layout. The graph owns selection, buffering, damage
	// and cancellation. Only the light chain in v2 leaves the feet to the mover.
	struct MeleeFrame
	{
		float root[2]{};
		float com[3]{};
		float gripPos[3]{};
		float gripRot[4]{};
		float rotations[kDrivenLocomotionBones.size()][4]{};
	};
	static_assert(sizeof(MeleeFrame) == 296 * sizeof(float));

	struct MeleeClip
	{
		std::uint32_t audience{};
		std::uint32_t lead{};
		std::uint32_t hit{};
		std::uint32_t free{};
		float fps{};
		std::vector<MeleeFrame> frames;

		[[nodiscard]] unsigned Tail() const noexcept { return lead == 22 ? 6 : lead - 10; }

		[[nodiscard]] float Root(float frame, unsigned axis) const noexcept
		{
			const auto f = std::clamp(frame, 0.0f, static_cast<float>(free));
			const auto i = static_cast<unsigned>(f);
			return std::lerp(frames[i].root[axis], frames[std::min(i + 1, free)].root[axis], f - i);
		}
	};

	struct MeleeMotions
	{
		std::string provider;
		std::vector<MeleeClip> clips;
		StepTracks steps;
		std::array<DirectionalLight, 3> lights;
		MeleeClip guard;
		bool freeformLights = false;
		bool faceTravel = false;
		bool timedLights = false;
		bool travelPivots = false;

		[[nodiscard]] const DirectionalLight* Directional(unsigned lead) const noexcept
		{
			if (lead < 11 || lead > 13 || lights[lead - 11].tracks.empty()) return nullptr;
			return &lights[lead - 11];
		}

		[[nodiscard]] bool IsFreeLight(int marker) const noexcept
		{
			return freeformLights && marker >= 11 && marker <= 13;
		}

		[[nodiscard]] DirectionalLight::Entry LightEntry(unsigned lead, const DirectionalLight* previous) const noexcept
		{
			using enum DirectionalLight::Entry;
			const auto* light = Directional(lead);
			if (!light) return kNormal;
			if (previous && previous == Directional(lead - 1)) return light->chainEntry;
			return light->chainEntry == kChainSpin ? kDirectSpin : kNormal;
		}

		[[nodiscard]] bool Load(const std::filesystem::path& path);
		[[nodiscard]] const MeleeClip* Find(unsigned audience, unsigned lead) const noexcept
		{
			for (const auto& clip : clips) {
				if (clip.audience == audience && clip.lead == lead) return &clip;
			}
			return nullptr;
		}
	};

	struct MeleeSample
	{
		const MeleeClip* clip = nullptr;
		float frame = 0.0f;
		float rate = 1.0f;
		float rightMps = 0.0f;
		float forwardMps = 0.0f;
		bool entering = false;
		bool freeLight = false;
		const DirectionalLight* previous = nullptr;
		float previousFrame = 0.f;
		bool groundedSprint = false;

		[[nodiscard]] OSFMeleePoseV1 ContactPose(unsigned weapon) const noexcept
		{
			if (!clip) return {};
			return { weapon, 0, clip->lead, frame, clip->hit, clip->free };
		}

		[[nodiscard]] float NativeBlend() const noexcept
		{
			// The native sprint can still be airborne when the authored
			// landing is planted. Return directly to the matcher at free.
			if (groundedSprint) return 0.f;
			const auto start = clip->free - std::min(clip->free - clip->hit, 4u);
			return Math::Smoothstep(static_cast<float>(start), static_cast<float>(clip->free), frame);
		}

		[[nodiscard]] RigMath::Transform Grip() const noexcept
		{
			const auto i = static_cast<unsigned>(frame);
			const auto& a = clip->frames[i];
			const auto& b = clip->frames[i + 1];
			const float t = frame - i;
			float q[4], rows[12];
			Math::QuatSlerp(a.gripRot, b.gripRot, t, q);
			RigMath::QuatToMatrix3x3(q, rows);
			return {
				.row0 = { rows[0], rows[1], rows[2] },
				.row1 = { rows[4], rows[5], rows[6] },
				.row2 = { rows[8], rows[9], rows[10] },
				.pos = { std::lerp(a.gripPos[0], b.gripPos[0], t), std::lerp(a.gripPos[1], b.gripPos[1], t),
					std::lerp(a.gripPos[2], b.gripPos[2], t) },
			};
		}

		// After locomotion, turns and foot IK. C_Spine and C_Waist both hang
		// directly from COM. Preserve their attack-space orientation without
		// rotating the hips, translating the body or changing the planted leg.
		void LayerLight(std::vector<Math::PoseJoint>& pose,
			const std::array<int, kDrivenLocomotionBones.size()>& joints) const noexcept
		{
			if (!freeLight) return;
			const float weight = Math::QuinticSmoothstep(frame / (clip->fps * 0.07f)) *
				Math::QuinticSmoothstep((clip->free - frame) / 4.0f);
			LayerUpper(pose, joints, weight);
		}

		void LayerUpper(std::vector<Math::PoseJoint>& pose,
			const std::array<int, kDrivenLocomotionBones.size()>& joints, float weight) const noexcept
		{
			if (joints[0] < 0) return;
			const auto i = static_cast<unsigned>(frame);
			const auto& a = clip->frames[i];
			const auto& b = clip->frames[i + 1];
			const float t = frame - i;
			const auto& com = pose[joints[0]].rot;
			const float inverse[4]{ -com[0], -com[1], -com[2], com[3] };
			float attackCom[4], relative[4];
			Math::QuatSlerp(a.rotations[0], b.rotations[0], t, attackCom);
			Math::QuatMul(inverse, attackCom, relative);
			static_assert(kDrivenLocomotionBones[2] == "c_waist" && kDrivenLocomotionBones[3] == "c_spine" &&
				kDrivenLocomotionBones[11] == "l_thigh" && kDrivenLocomotionBones[23] == "l_clavicle");
			for (std::size_t bone = 2; bone < joints.size(); ++bone) {
				if (joints[bone] < 0 || (bone >= 11 && bone < 23)) continue;
				auto& shown = pose[joints[bone]].rot;
				float local[4], compensated[4];
				Math::QuatSlerp(a.rotations[bone], b.rotations[bone], t, local);
				if (bone <= 3) Math::QuatMul(relative, local, compensated);
				Math::QuatSlerp(shown, bone <= 3 ? compensated : local, weight, shown);
			}
		}
	};

	// Consecutive clips have independent origins. If both poses share a
	// single planted foot, align their origins over the same blend as the
	// limbs. Never correct a swing foot or repay travel blocked by collision.
	class MeleePlant
	{
	public:
		[[nodiscard]] static float BlendSec(const MeleeSample& sample) noexcept
		{
			// A long vault has room to finish the outgoing stride. A short
			// lunge must already be on the authored pose by its early hit.
			return sample.groundedSprint && sample.clip->hit - kMeleeLeadFrame >= .2f * sample.clip->fps * sample.rate ?
				.15f : .085f;
		}

		void Begin(const FootPositions& from, const FootPositions& to) noexcept
		{
			*this = {};
			constexpr float kLowAnkleM = 0.15f;
			const bool left = from.left.z < kLowAnkleM && to.left.z < kLowAnkleM;
			const bool right = from.right.z < kLowAnkleM && to.right.z < kLowAnkleM;
			if (left == right) return;
			const auto drift = left ? from.left - to.left : from.right - to.right;
			if (drift.IsFinite() && RigMath::LengthXY(drift) <= 0.24f) m_offset = drift;
		}

		void Apply(MeleeSample& sample, float dt) noexcept
		{
			const float duration = BlendSec(sample);
			if (m_elapsed >= duration || dt <= 0.0001f) return;
			const float start = Math::QuinticSmoothstep(m_elapsed / duration);
			m_elapsed = std::min(m_elapsed + dt, duration);
			const float velocity = (Math::QuinticSmoothstep(m_elapsed / duration) - start) / dt;
			sample.rightMps += m_offset.x * velocity;
			sample.forwardMps += m_offset.y * velocity;
		}

	private:
		RigMath::Vec3 m_offset{};
		float m_elapsed = 0.0f;
	};

	// Do not show the native swing again while the graph is changing to
	// block. Guard gameplay has already begun. Carry the last displayed pose
	// into the authored guard, then yield the arms to the live block.
	class LightGuardBlend
	{
	public:
		[[nodiscard]] bool Update(unsigned weapon, bool striking, bool guarding, float dt,
			const std::vector<Math::PoseJoint>& pose,
			const std::array<int, kDrivenLocomotionBones.size()>& joints,
			const LegChainIndices& left, const LegChainIndices& right) noexcept
		{
			const bool begin = m_striking && guarding && !striking && weapon && weapon == m_weapon;
			if (!weapon || weapon != m_weapon || striking || !(dt >= 0.f && dt <= .1f)) m_elapsed = kEnd;
			m_striking = striking;
			m_weapon = weapon;
			if (begin && dt >= 0.f && dt <= .1f) {
				for (std::size_t i = 0; i < joints.size(); ++i) {
					const auto index = static_cast<std::size_t>(joints[i]);
					if (index >= pose.size()) continue;
					std::copy_n(pose[index].rot, 4, m_start.rotations[i]);
					if (i == 0) std::copy_n(pose[index].pos, 3, m_start.com);
				}
				m_source = ComputeFootPositions(pose, left, right);
				m_elapsed = 0.f;
			}
			if (m_elapsed >= kEnd) return false;
			m_elapsed += dt;
			return m_elapsed < kEnd;
		}

		void Apply(const MeleeClip& guard, std::vector<Math::PoseJoint>& pose,
			const std::array<int, kDrivenLocomotionBones.size()>& joints, std::size_t com,
			const LegChainIndices& left, const LegChainIndices& right) const noexcept
		{
			if (m_elapsed >= kEnd) return;
			const MeleeSample block{ &guard, m_elapsed * guard.fps };
			block.LayerUpper(pose, joints, 1.f - Math::Smoothstep(kEnter, kEnd, m_elapsed));
			const StepSample from{ .a = &m_start, .b = &m_start, .weight = 1.f - Math::Smoothstep(0.f, kEnter, m_elapsed) };
			if (from.weight <= 0.f) return;
			const auto target = ComputeFootPositions(pose, left, right);
			float l{}, r{};
			from.Blend(pose, joints, com, l, r);
			if (!left.Valid() || !right.Valid()) return;
			const bool leftFirst = m_source.left.z >= m_source.right.z;
			const auto step = [&](const LegChainIndices& chain, RigMath::Vec3 start, RigMath::Vec3 end, bool first) {
				if (RigMath::LengthXY(end - start) <= .1f) return;
				const auto fk = ComputeLegFk(pose, chain);
				const auto ankle = GuardStep(fk.footPos, start, end, m_elapsed / kEnter, first);
				SolveTwoBoneLeg(pose, chain, ankle, nullptr, &fk);
			};
			step(left, m_source.left, target.left, leftFirst);
			step(right, m_source.right, target.right, !leftFirst);
		}

		// The airborne boot steps first. Keep the curved path through a
		// large hip turn and add clearance only for a change of stance.
		[[nodiscard]] static RigMath::Vec3 GuardStep(RigMath::Vec3 blended, RigMath::Vec3 start,
			RigMath::Vec3 end, float phase, bool first) noexcept
		{
			const auto offset = end - start;
			const float travel = Math::Smoothstep(.10f, .30f, RigMath::LengthXY(offset));
			const float progress = first ? Math::Smoothstep(0.f, .8f, phase) : Math::Smoothstep(.2f, 1.f, phase);
			auto target = blended + offset * ((progress - Math::Smoothstep(0.f, 1.f, phase)) * travel);
			const float height = std::lerp(start.z, end.z, progress) + .36f * progress * (1.f - progress);
			target.z = std::lerp(blended.z, height, travel);
			return target;
		}

	private:
		static constexpr float kEnter = .15f;
		static constexpr float kEnd = kEnter + .12f;
		StepFrame m_start{};
		FootPositions m_source{};
		unsigned m_weapon = 0;
		float m_elapsed = kEnd;
		bool m_striking = false;
	};

	class MeleePlayback
	{
	public:
		static constexpr float kLeadFrame = kMeleeLeadFrame;
		static constexpr float kSprintReturnSec = .16f;

		[[nodiscard]] bool ReturningFromSprint() const noexcept { return m_returnSec > 0.f; }

		// Advance once per simulation tick. AFX sets the lead on frame one and
		// replaces it at contact. Two power attacks share tail 6, never start on a tail.
		[[nodiscard]] MeleeSample Update(const MeleeMotions* motions, unsigned audience, unsigned weapon,
			int marker, int lock, float dt, bool guard = false) noexcept
		{
			if (motions != m_motions || audience != m_audience || weapon != m_weapon) {
				*this = {};
				m_motions = motions;
				m_audience = audience;
				m_weapon = weapon;
			}
			if (!motions || !weapon) return {};
			const bool locked = lock > 0 && lock <= 2;
			const bool lead = marker > 10 && (locked || motions->IsFreeLight(marker)) && marker != m_lastMarker;
			m_lastMarker = marker;
			if (lead) {
				m_previous = m_clip && m_contact && motions->IsFreeLight(marker) ? motions->Directional(m_clip->lead) : nullptr;
				m_previousFrame = m_frame;
			}
			const bool entering = lead && (m_clip = motions->Find(audience, marker));
			if (entering || locked || !(dt >= 0.f && dt <= .1f)) m_returnSec = 0.f;
			else m_returnSec = std::max(0.f, m_returnSec - dt);
			if (!m_clip) return {};
			const auto& clip = *m_clip;
			const bool freeLight = motions->IsFreeLight(clip.lead);
			if ((freeLight && (guard || locked)) || !std::isfinite(dt) || dt < 0 || dt > 0.1f || marker < 0 ||
				(marker != 0 && marker != static_cast<int>(clip.lead) && marker != static_cast<int>(clip.Tail()))) {
				m_clip = nullptr;
				return {};
			}
			if (entering) {
				m_contact = false;
				// The graph samples frame one between two pose updates.
				m_frame = kLeadFrame;
				// The sprint uses the same weapon clock as both power attacks.
				// At 30 fps it was still two frames short when the hit arrived.
				m_rate = (clip.lead == 16 || clip.lead == 17 || clip.lead == 22) ? 1.25f : 1.0f;
			} else {
				m_frame += dt * clip.fps * m_rate;
			}
			if (!m_contact && marker == static_cast<int>(clip.Tail())) {
				m_contact = true;
				m_frame = static_cast<float>(clip.hit);
			}
			// A cleared wind-up was cancelled. Recovery can outlast both the
			// tail event and the lock; return movement at the authored free frame.
			const bool groundedSprint = motions->timedLights && clip.lead == 17;
			if ((!m_contact && ((!locked && !freeLight) || marker == 0 || m_frame > clip.hit + 3)) || m_frame >= clip.free) {
				if (groundedSprint && m_contact) m_returnSec = kSprintReturnSec;
				m_clip = nullptr;
				return {};
			}
			const float step = dt * clip.fps * m_rate;
			// The strike is dispatched before the following compose can see
			// the new tail. Show contact on the last wind-up tick as well.
			const float pose = m_contact ? m_frame : std::min(m_frame + step, static_cast<float>(clip.hit));
			if (freeLight) return { &clip, pose, m_rate, 0.f, 0.f, entering, true, m_previous, m_previousFrame };
			// ApplyMovement consumes this after compose, before the next pose.
			// Approach the hit, hold with the pose, then send the first recovery
			// stride as soon as the tail arrives. Never repay a marker jump.
			const float next = std::min(pose + step, static_cast<float>(m_contact ? clip.free : clip.hit));
			const auto speed = [&](unsigned axis) {
				return dt > 0.0001f ? (clip.Root(next, axis) - clip.Root(pose, axis)) / dt : 0.0f;
			};
			return { .clip = &clip, .frame = pose, .rate = m_rate, .rightMps = speed(0), .forwardMps = speed(1),
				.entering = entering, .groundedSprint = groundedSprint };
		}

	private:
		const MeleeMotions* m_motions = nullptr;
		const DirectionalLight* m_previous = nullptr;
		float m_previousFrame = 0.f;
		const MeleeClip* m_clip = nullptr;
		unsigned m_audience = 0;
		unsigned m_weapon = 0;
		int m_lastMarker = 0;
		bool m_contact = false;
		float m_rate = 1.0f;
		float m_frame = 0.0f;
		float m_returnSec = 0.f;
	};
}
