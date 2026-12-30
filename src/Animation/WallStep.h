#pragma once

#include "Animation/TwoBoneLegIK.h"
#include "Telemetry/MovementTrace.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	// A start aborted at a wall blends the trailing boot straight through the
	// floor. Carry its toe briefly, then step across as the other foot lands.
	// All state belongs to the current player binding. No root or input writes.
	class WallStep
	{
	public:
		void Reset() noexcept { *this = {}; }
		[[nodiscard]] bool Active() const noexcept { return m_side >= 0; }

		void Apply(std::vector<Matching::InertialPoseJoint>& pose, const LegChainIndices& left,
			const LegChainIndices& right, const RigMath::Transform& root, bool eligible, bool planted,
			float dt, Telemetry::WallStepTrace* trace, bool sprint = false, bool braking = false, bool runApproach = false) noexcept
		{
			if (!eligible || !(dt > 0 && dt <= .15f) || !Valid(left, pose.size()) || !Valid(right, pose.size())) {
				Reset();
				return;
			}
			// At impact the capsule can still advance a few millimetres while
			// a planted toe recoils by centimetres. Require consecutive low
			// samples of the same toe before accepting a partial stall.
			if (braking && m_side >= 0 && m_fade == 1.f) planted = true;
			if (!planted && m_side < 0 && (sprint || runApproach) && dt <= .035f) {
				const auto l = Toe(pose, left, ComputeLegFk(pose, left));
				const auto r = Toe(pose, right, ComputeLegFk(pose, right));
				const int side = l.z <= r.z ? 0 : 1;
				const auto toe = side == 0 ? l : r;
				const auto point = RigMath::TransformPoint(root, toe);
				if (braking && m_candidate == side && toe.z < .035f && RigMath::Length(point - m_contact) < .085f) {
					planted = true;
				} else {
					m_candidate = toe.z < .025f ? side : -1;
					m_contact = point;
					return;
				}
			}
			if (!planted) {
				if (m_side < 0 || m_elapsed >= kEnd) {
					Reset();
					return;
				}
				// Decay the already displayed correction. Never hold an anchor through a turn.
				m_fade = std::max(0.f, m_fade - dt / .085f);
				if (m_fade <= 0.f) { Reset(); return; }
				const auto& leg = m_side == 0 ? left : right;
				const auto fk = ComputeLegFk(pose, leg);
				const float weight = Math::Smoothstep(0.f, 1.f, m_fade);
				const auto target = fk.footPos + m_last * weight;
				(void)SolveTwoBoneLeg(pose, leg, target, nullptr, &fk);
				if (m_clearance > 0.f) {
					const auto& incoming = m_side == 0 ? right : left;
					Lift(pose, incoming, ComputeLegFk(pose, incoming), m_clearance * weight);
				}
				return;
			}
			if (m_elapsed >= kEnd) return;
			const auto fkL = ComputeLegFk(pose, left);
			const auto fkR = ComputeLegFk(pose, right);
			const auto l = Toe(pose, left, fkL), r = Toe(pose, right, fkR);
			if (m_side < 0 || m_fade < 1.f) {
				m_side = l.z <= r.z ? 0 : 1;
				m_anchor = RigMath::TransformPoint(root, m_side == 0 ? l : r);
				const float height = std::min(l.z, r.z);
				m_grounded = height < .055f;
				const bool recent = (sprint || braking) && m_candidate == m_side && height < .035f && dt <= .035f &&
					RigMath::Length(m_contact - m_anchor) < .085f;
				if (recent)
					m_anchor = m_contact;
				m_candidate = -1;
				// Blend the horizontal correction only while the sprint foot
				// still has air to travel through. Sample height once.
				m_xyBlend = recent ? 0.f : (sprint ? .041f * Math::Smoothstep(.055f, .155f, height) : .041f);
				m_stride = 0.f;
				m_elapsed = 0.f;
				m_fade = 1.f;
				m_swing = m_clearance = m_speed = 0.f;
				m_previous = RigMath::TransformPoint(root, m_side == 0 ? r : l);
				m_airborne = false;
			}
			const auto& leg = m_side == 0 ? left : right;
			const auto& fk = m_side == 0 ? fkL : fkR;
			const auto foot = m_side == 0 ? l : r;
			const auto other = m_side == 0 ? r : l;
			const auto offset = RigMath::InversePoint(root, m_anchor) - foot;
			if (!offset.IsFinite() || RigMath::LengthXY(offset) > .88f) { Reset(); return; }

			m_elapsed += dt;
			// Some starts lower the incoming toe while it is still crossing the
			// floor. Measure the unmodified swing in world space, so our own
			// adjustment cannot feed back as a second lift next frame.
			const auto next = RigMath::TransformPoint(root, other);
			// A steep descent may precede the horizontal part of the step.
			const float travel = RigMath::Length(next - m_previous);
			if (!next.IsFinite() || !std::isfinite(travel)) { Reset(); return; }
			m_previous = next;
			const float speed = std::min(travel / dt, 9.f);
			m_speed += (speed - m_speed) * Math::ExpAlpha(dt, .018f);
			m_airborne |= other.z > .10f;
			const bool landing = m_airborne && m_swing <= 0.f && m_elapsed < .37f;
			const float floorZ = .016f + .054f * Math::Smoothstep(.40f, 2.75f, m_speed);
			const float needed = landing ? std::clamp(floorZ - other.z, 0.f, .084f) : 0.f;
			m_clearance = std::max(needed, m_clearance - dt * 1.4f);
			if (m_clearance > 0.f)
				Lift(pose, m_side == 0 ? right : left, m_side == 0 ? fkR : fkL, m_clearance);

			// Keep the support foot down until the landing leg decelerates.
			// Bound the wait even if the incoming clip never reaches its plant.
			const bool landed = other.z + m_clearance < .035f && (!landing || m_speed < 1.20f);
			if (m_swing > 0.f || (landed && m_elapsed > .025f) || m_elapsed >= .37f) m_swing += dt;
			const float phase = std::clamp(m_swing / .158f, 0.f, 1.f);
			const float settle = Math::Smoothstep(0.f, 1.f, phase);
			const float enter = Math::Smoothstep(0.f, .041f, m_elapsed);
			const float hold = enter * (1.f - settle);
			const float drift = RigMath::LengthXY(offset);
			// The incoming sprint can move the raised heel through nearly half
			// a metre with its toe still on the ground. Bound the correction
			// separately for that stride. The two-bone solve also clamps reach.
			// The long sprint pivot peaks near .49 m. Allow the extra
			// travel only if this support began with a low toe.
			const float limit = !sprint ? .235f : (m_grounded ? .52f : .46f);
			const float xyEnter = m_xyBlend > 0.f ? Math::Smoothstep(0.f, m_xyBlend, m_elapsed) : 1.f;
			const float carry = xyEnter * (1.f - settle) * std::min(1.f, limit / std::max(.001f, drift));
			m_stride = std::max(m_stride, drift);
			const float arc = std::sin(Math::kPi * phase);
			const float lift = .047f * arc * arc * Math::Smoothstep(.035f, .15f, m_stride);
			// Correct sub-floor toes while the leg bears weight. Retain the
			// larger authored arc when the boot is already clear.
			const float floor = .012f + lift;
			const float dz = std::clamp(floor - foot.z, m_grounded ? -.135f * hold : 0.f, .078f) * enter *
				(1.f - Math::Smoothstep(.8f, 1.f, phase));
			m_last = {offset.x * carry, offset.y * carry, dz};
			if (RigMath::Length(m_last) > .0001f)
				(void)SolveTwoBoneLeg(pose, leg, fk.footPos + m_last, nullptr, &fk);
			if (!trace) return;
			trace->side = float(m_side + 1);
			trace->phase = phase;
			trace->holdXY = RigMath::LengthXY(m_last);
			trace->dz = dz;
			trace->supportToeZ = foot.z;
			trace->otherToeZ = other.z;
		}

	private:
		static constexpr float kEnd = .56f;
		static RigMath::Vec3 Toe(const std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices& leg, const LegFkSnapshot& fk) noexcept
		{
			const auto& p = pose[leg.toe].pos;
			return fk.footPos + RigMath::QuatRotate(fk.footRot, {p[0], p[1], p[2]});
		}

		static void Lift(std::vector<Matching::InertialPoseJoint>& pose, const LegChainIndices& leg,
			const LegFkSnapshot& fk, float height) noexcept
		{
			auto target = fk.footPos;
			target.z += height;
			(void)SolveTwoBoneLeg(pose, leg, target, nullptr, &fk);
		}

		static bool Valid(const LegChainIndices& leg, std::size_t n) noexcept {
			return leg.HasToe() && static_cast<std::size_t>(std::max({leg.com, leg.hips, leg.thigh,
				leg.calf, leg.foot, leg.toe})) < n;
		}
		RigMath::Vec3 m_anchor{}, m_last{}, m_previous{}, m_contact{};
		int m_side = -1, m_candidate = -1;
		bool m_grounded = false, m_airborne = false;
		float m_clearance = 0.f, m_speed = 0.f, m_xyBlend = 0.f;
		float m_elapsed = 0, m_swing = 0, m_fade = 0, m_stride = 0;
	};
}
