#pragma once

#include "Animation/FootLockIK.h"

namespace OSF::Locomotion::Animation
{
	// A start aborted at a wall blends the trailing boot straight through the
	// floor. Carry its toe briefly, then step across as the other foot lands.
	// All state belongs to the current player binding. No root or input writes.
	class WallStep
	{
	public:
		void Reset() noexcept { *this = {}; }

		void Apply(std::vector<Matching::InertialPoseJoint>& pose, const LegChainIndices& left,
			const LegChainIndices& right, const RigMath::Transform& root, bool eligible, bool planted,
			float dt, float* trace, bool sprint = false, bool braking = false, bool runApproach = false) noexcept
		{
			if (!eligible || !(dt > 0 && dt <= .15f) || !Valid(left, pose.size()) || !Valid(right, pose.size())) {
				Reset();
				return;
			}
			// At impact the capsule can still advance a few millimetres while
			// a planted toe recoils by centimetres. Require consecutive low
			// samples of the same toe before accepting a partial stall.
			if (braking && _side >= 0 && _fade == 1.f) planted = true;
			if (!planted && _side < 0 && (sprint || runApproach) && dt <= .035f) {
				const auto l = Toe(pose, left, ComputeLegFk(pose, left));
				const auto r = Toe(pose, right, ComputeLegFk(pose, right));
				const int side = l.z <= r.z ? 0 : 1;
				const auto toe = side == 0 ? l : r;
				const auto point = RigMath::TransformPoint(root, toe);
				if (braking && _candidate == side && toe.z < .035f && RigMath::Length(point - _contact) < .085f) {
					planted = true;
				} else {
					_candidate = toe.z < .025f ? side : -1;
					_contact = point;
					return;
				}
			}
			if (!planted) {
				if (_side < 0 || _elapsed >= kEnd) {
					Reset();
					return;
				}
				// Decay the already displayed correction. Never hold an anchor through a turn.
				_fade = std::max(0.f, _fade - dt / .085f);
				if (_fade <= 0.f) { Reset(); return; }
				const auto& leg = _side == 0 ? left : right;
				const auto fk = ComputeLegFk(pose, leg);
				const float weight = Math::Smoothstep(0.f, 1.f, _fade);
				const auto target = fk.footPos + _last * weight;
				(void)SolveTwoBoneLeg(pose, leg, target, nullptr, &fk);
				if (_clearance > 0.f) {
					const auto& incoming = _side == 0 ? right : left;
					Lift(pose, incoming, ComputeLegFk(pose, incoming), _clearance * weight);
				}
				return;
			}
			if (_elapsed >= kEnd) return;
			const auto fkL = ComputeLegFk(pose, left);
			const auto fkR = ComputeLegFk(pose, right);
			const auto l = Toe(pose, left, fkL), r = Toe(pose, right, fkR);
			if (_side < 0 || _fade < 1.f) {
				_side = l.z <= r.z ? 0 : 1;
				_anchor = RigMath::TransformPoint(root, _side == 0 ? l : r);
				const float height = std::min(l.z, r.z);
				_grounded = height < .055f;
				const bool recent = (sprint || braking) && _candidate == _side && height < .035f && dt <= .035f &&
					RigMath::Length(_contact - _anchor) < .085f;
				if (recent)
					_anchor = _contact;
				_candidate = -1;
				// Blend the horizontal correction only while the sprint foot
				// still has air to travel through. Sample height once.
				_xyBlend = recent ? 0.f : (sprint ? .041f * Math::Smoothstep(.055f, .155f, height) : .041f);
				_stride = 0.f;
				_elapsed = 0.f;
				_fade = 1.f;
				_swing = _clearance = _speed = 0.f;
				_previous = RigMath::TransformPoint(root, _side == 0 ? r : l);
				_airborne = false;
			}
			const auto& leg = _side == 0 ? left : right;
			const auto& fk = _side == 0 ? fkL : fkR;
			const auto foot = _side == 0 ? l : r;
			const auto other = _side == 0 ? r : l;
			const auto offset = RigMath::InversePoint(root, _anchor) - foot;
			if (!offset.IsFinite() || RigMath::LengthXY(offset) > .88f) { Reset(); return; }

			_elapsed += dt;
			// Some starts lower the incoming toe while it is still crossing the
			// floor. Measure the unmodified swing in world space, so our own
			// adjustment cannot feed back as a second lift next frame.
			const auto next = RigMath::TransformPoint(root, other);
			// A steep descent may precede the horizontal part of the step.
			const float travel = RigMath::Length(next - _previous);
			if (!next.IsFinite() || !std::isfinite(travel)) { Reset(); return; }
			_previous = next;
			const float speed = std::min(travel / dt, 9.f);
			_speed += (speed - _speed) * Math::ExpAlpha(dt, .018f);
			_airborne |= other.z > .10f;
			const bool landing = _airborne && _swing <= 0.f && _elapsed < .37f;
			const float floorZ = .016f + .054f * Math::Smoothstep(.40f, 2.75f, _speed);
			const float needed = landing ? std::clamp(floorZ - other.z, 0.f, .084f) : 0.f;
			_clearance = std::max(needed, _clearance - dt * 1.4f);
			if (_clearance > 0.f)
				Lift(pose, _side == 0 ? right : left, _side == 0 ? fkR : fkL, _clearance);

			// Keep the support foot down until the landing leg decelerates.
			// Bound the wait even if the incoming clip never reaches its plant.
			const bool landed = other.z + _clearance < .035f && (!landing || _speed < 1.20f);
			if (_swing > 0.f || (landed && _elapsed > .025f) || _elapsed >= .37f) _swing += dt;
			const float phase = std::clamp(_swing / .158f, 0.f, 1.f);
			const float settle = Math::Smoothstep(0.f, 1.f, phase);
			const float enter = Math::Smoothstep(0.f, .041f, _elapsed);
			const float hold = enter * (1.f - settle);
			const float drift = RigMath::LengthXY(offset);
			// The incoming sprint can move the raised heel through nearly half
			// a metre with its toe still on the ground. Bound the correction
			// separately for that stride. The two-bone solve also clamps reach.
			// The long sprint pivot peaks near .49 m. Allow the extra
			// travel only if this support began with a low toe.
			const float limit = !sprint ? .235f : (_grounded ? .52f : .46f);
			const float xyEnter = _xyBlend > 0.f ? Math::Smoothstep(0.f, _xyBlend, _elapsed) : 1.f;
			const float carry = xyEnter * (1.f - settle) * std::min(1.f, limit / std::max(.001f, drift));
			_stride = std::max(_stride, drift);
			const float arc = std::sin(Math::kPi * phase);
			const float lift = .047f * arc * arc * Math::Smoothstep(.035f, .15f, _stride);
			// Correct sub-floor toes while the leg bears weight. Retain the
			// larger authored arc when the boot is already clear.
			const float floor = .012f + lift;
			const float dz = std::clamp(floor - foot.z, _grounded ? -.135f * hold : 0.f, .078f) * enter *
				(1.f - Math::Smoothstep(.8f, 1.f, phase));
			_last = {offset.x * carry, offset.y * carry, dz};
			if (RigMath::Length(_last) > .0001f)
				(void)SolveTwoBoneLeg(pose, leg, fk.footPos + _last, nullptr, &fk);
			trace[0] = float(_side + 1);
			trace[1] = phase;
			trace[2] = RigMath::LengthXY(_last);
			trace[3] = dz;
			trace[4] = foot.z;
			trace[5] = other.z;
		}

	private:
		static constexpr float kEnd = .56f;
		static RigMath::Vec3 Toe(const std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices& leg, const LegFkSnapshot& fk) noexcept
		{
			const auto& p = pose[leg.toe].pos;
			return fk.footPos + ik_detail::QuatRotate(fk.footRot, {p[0], p[1], p[2]});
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
		RigMath::Vec3 _anchor{}, _last{}, _previous{}, _contact{};
		int _side = -1, _candidate = -1;
		bool _grounded = false, _airborne = false;
		float _clearance = 0.f, _speed = 0.f, _xyBlend = 0.f;
		float _elapsed = 0, _swing = 0, _fade = 0, _stride = 0;
	};
}
