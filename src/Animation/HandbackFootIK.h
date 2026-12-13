#pragma once

#include "Animation/FootLockIK.h"

namespace OSF::Locomotion::Animation
{
	// The incoming clip's contacts describe a different stride from the outgoing
	// full-body pose. Carry a low, bent support leg across that first blend only.
	class HandbackFootIK
	{
	public:
		void Begin(float a_blendSec) noexcept
		{
			*this = {};
			if (a_blendSec >= 0.080f) _duration = std::min(a_blendSec, 0.20f);
		}

		void Apply(std::vector<Matching::InertialPoseJoint>& a_pose,
			const LegChainIndices& a_left, const LegChainIndices& a_right,
			const RigMath::Transform& a_root, float a_dt) noexcept
		{
			if (_elapsed >= _duration) return;
			if (!a_root.IsValid() || !(a_dt > 0.0f && a_dt <= 0.07f) ||
			    (_elapsed > 0.0f && RigMath::Length(a_root.pos - _lastRoot) > 0.50f)) {
				Begin(0.0f);
				return;
			}
			_lastRoot = a_root.pos;
			const float fade = 1.0f - Math::Smoothstep(0.42f, 1.0f, _elapsed / _duration);
			auto applyFoot = [&](Pin& pin, const LegChainIndices& chain) {
				if (!chain.HasToe() || static_cast<std::size_t>(chain.toe) >= a_pose.size() ||
				    (!pin.active && _elapsed > 0.0f)) return;
				const auto fk = ComputeLegFk(a_pose, chain);
				const auto& offset = a_pose[static_cast<std::size_t>(chain.toe)].pos;
				const auto toe = fk.footPos + ik_detail::QuatRotate(fk.footRot, { offset[0], offset[1], offset[2] });
				const float reach = fk.upperLen + fk.lowerLen;
				if (_elapsed == 0.0f) {
					// Acquire on the first displayed frame. A toe in swing must
					// never acquire a lock later just because it passes the floor.
					pin.active = toe.z >= -0.055f && toe.z <= 0.060f &&
						fk.footPos.z < 0.17f && RigMath::Length(fk.footPos - fk.thighPos) < 0.94f * reach;
					pin.world = RigMath::TransformPoint(a_root, toe);
					return;
				}

				// Preserve the animated ankle roll and lift. Limit backward travel
				// before toe-off and ease away from the anchor as the knee extends.
				auto delta = RigMath::InversePoint(a_root, pin.world) - toe;
				const float distance = RigMath::LengthXY(delta);
				if (distance > 0.20f) {
					const float scale = Math::SoftClampKnee(distance, 0.20f, 0.26f) / distance;
					delta.x *= scale;
					delta.y *= scale;
				}
				delta.z = std::clamp(delta.z, 0.0f, 0.055f);
				const float extension = RigMath::Length(fk.footPos - fk.thighPos) / std::max(0.1f, reach);
				const float weight = fade * (1.0f - Math::Smoothstep(0.93f, 0.976f, extension));
				if (weight * RigMath::Length(delta) > 0.0001f) {
					SolveTwoBoneLeg(a_pose, chain, fk.footPos + delta * weight, nullptr, &fk);
				}
			};
			applyFoot(_left, a_left);
			applyFoot(_right, a_right);
			_elapsed += a_dt;
		}

	private:
		struct Pin
		{
			bool active = false;
			RigMath::Vec3 world{};
		};
		Pin _left{}, _right{};
		RigMath::Vec3 _lastRoot{};
		float _elapsed = 0.0f;
		float _duration = 0.0f;
	};
}
