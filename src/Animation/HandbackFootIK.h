#pragma once

#include "Animation/TwoBoneLegIK.h"

#include <algorithm>

namespace OSF::Locomotion::Animation
{
	// The incoming clip's contacts describe a different stride from the outgoing
	// full-body pose. Carry a low, bent support leg across that first blend only.
	class HandbackFootIK
	{
	public:
		void Begin(float blendSec) noexcept
		{
			*this = {};
			if (blendSec >= 0.080f) m_duration = std::min(blendSec, 0.20f);
		}

		// Only the supporting ankle stays on its world mark as a travel
		// step takes over. The rolling toe and the free boot stay animated.
		void BeginStep(bool right) noexcept
		{
			Begin(.18f);
			m_step = true;
			m_rightSupport = right;
		}

		// A hit marker can hold a pose for several simulation ticks while
		// the actor is still travelling. Anchor once on support acquisition
		// and ease out during the boot's lift, even if the marker is late.
		void TrackStrike(bool supporting, bool right) noexcept
		{
			if (supporting && (!m_step || right != m_rightSupport)) {
				BeginStep(right);
				m_strike = true;
				m_duration = .25f;
			} else if (!supporting && m_step) {
				m_elapsed = std::max(m_elapsed, m_duration * .5f);
			}
		}

		void CancelStep() noexcept
		{
			if (m_step) Begin(0.f);
		}

		void Apply(std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices& left, const LegChainIndices& right,
			const RigMath::Transform& root, float deltaTime) noexcept
		{
			if (m_elapsed >= m_duration) return;
			if (!root.IsValid() || !(deltaTime > 0.0f && deltaTime <= 0.07f) ||
			    (m_elapsed > 0.0f && RigMath::Length(root.pos - m_lastRoot) > 0.50f)) {
				Begin(0.0f);
				return;
			}
			m_lastRoot = root.pos;
			const float fade = 1.0f - Math::Smoothstep(0.42f, 1.0f, m_elapsed / m_duration);
			auto applyFoot = [&](Pin& pin, const LegChainIndices& chain) {
				if (!chain.HasToe() || static_cast<std::size_t>(chain.toe) >= pose.size() ||
				    (!pin.active && m_elapsed > 0.0f)) return;
				const auto fk = ComputeLegFk(pose, chain);
				const auto& offset = pose[static_cast<std::size_t>(chain.toe)].pos;
				const auto toe = fk.footPos + RigMath::QuatRotate(fk.footRot, { offset[0], offset[1], offset[2] });
				const auto anchor = m_step ? fk.footPos : toe;
				const float reach = fk.upperLen + fk.lowerLen;
				if (m_elapsed == 0.0f) {
					// Acquire on the first displayed frame. A toe in swing must
					// never acquire a lock later just because it passes the floor.
					pin.active = m_step ? fk.footPos.z < (m_strike ? .17f : .15f) :
						toe.z >= -0.055f && toe.z <= 0.060f && fk.footPos.z < 0.17f &&
						RigMath::Length(fk.footPos - fk.thighPos) < 0.94f * reach;
					pin.world = RigMath::TransformPoint(root, anchor);
					return;
				}

				// Preserve the animated ankle roll and lift. Limit backward travel
				// before toe-off and ease away from the anchor as the knee extends.
				auto delta = RigMath::InversePoint(root, pin.world) - anchor;
				const float distance = RigMath::LengthXY(delta);
				if (distance > 0.20f) {
					const float scale = Math::SoftClampKnee(distance, 0.20f, 0.26f) / distance;
					delta.x *= scale;
					delta.y *= scale;
				}
				delta.z = std::clamp(delta.z, 0.0f, 0.055f);
				const float extension = RigMath::Length(fk.footPos - fk.thighPos) / std::max(0.1f, reach);
				const float weight = fade * (m_step ? 1.0f - Math::Smoothstep(m_strike ? .17f : .15f, .22f, fk.footPos.z) :
					1.0f - Math::Smoothstep(0.93f, 0.976f, extension));
				if (weight * RigMath::Length(delta) > 0.0001f) {
					SolveTwoBoneLeg(pose, chain, fk.footPos + delta * weight, nullptr, &fk);
				}
			};
			if (!m_step || !m_rightSupport) applyFoot(m_left, left);
			if (!m_step || m_rightSupport) applyFoot(m_right, right);
			m_elapsed += deltaTime;
		}

	private:
		struct Pin
		{
			bool active = false;
			RigMath::Vec3 world{};
		};
		Pin m_left{}, m_right{};
		bool m_step = false;
		bool m_strike = false;
		bool m_rightSupport = false;
		RigMath::Vec3 m_lastRoot{};
		float m_elapsed = 0.0f;
		float m_duration = 0.0f;
	};
}
