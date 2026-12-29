#include "Animation/WalkStopPlant.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Animation
{
	void StrideRestart::Begin(const RigMath::Transform& root, Vec3 left, Vec3 right, float bodyShift) noexcept
	{
		start[0] = RigMath::TransformPoint(root, left);
		start[1] = RigMath::TransformPoint(root, right);
		forward = root.row1;
		originalShift = bodyShift;
		lifted[0] = lifted[1] = false;
		age = 0.0f;
		active = true;
		fadeSec = 0.0f;
	}

	void StrideRestart::Fade(float dt) noexcept
	{
		if (!active) return;
		const float prev = 1.0f - Math::Smoothstep(0.0f, 0.30f, fadeSec);
		fadeSec += dt;
		if (fadeSec >= 0.30f || prev <= 0.0001f) {
			*this = {};
			return;
		}
		const float decay = (1.0f - Math::Smoothstep(0.0f, 0.30f, fadeSec)) / prev;
		for (auto& v : offset) v = v * decay;
		shift *= decay;
	}

	void StrideRestart::Update(bool resume, const RigMath::Transform& root, float dt, Vec3 left, Vec3 right, Vec3 hips,
		float contactL, float contactR, float releaseThreshold, float liftUnlockHeightZ) noexcept
	{
		age += dt;
		const auto hipsOrigin = RigMath::InversePoint(root, hipsStart);
		// A running plant can start well ahead of the hips. Check how
		// far each planted ankle trails the body before dropping its pin.
		const auto leftPin = RigMath::InversePoint(root, anchor[0]);
		const auto rightPin = RigMath::InversePoint(root, anchor[1]);
		const bool overextended = (!lifted[0] && leftPin.y < -0.60f) || (!lifted[1] && rightPin.y < -0.60f);
		if (fadeSec > 0.0f || !resume || age > 1.25f || RigMath::Dot(forward, root.row1) < 0.98f ||
		    overextended || hipsOrigin.y < -1.4f || hipsOrigin.y > 0.25f ||
		    std::abs(hipsOrigin.x) > 0.35f || std::abs(hipsOrigin.z - hips.z) > 0.35f) {
			Fade(dt);
			return;
		}
		// Smoothstep has a maximum slope of 1.5. Spread the correction
		// over more travel than that so the result keeps moving forward.
		auto remaining = [](float travel, float delta) {
			return 1.0f - Math::Smoothstep(0.0f, std::max(0.30f, 1.8f * std::abs(delta)), travel);
		};
		const float bodyTravel = hips.y - hipsOrigin.y;
		// An interrupted stop may still be leaning forward. Absorb its
		// recovery within the same 18 cm budget as the standing pose.
		shift = std::min(0.18f, originalShift * remaining(bodyTravel, originalShift) - std::min(0.0f, bodyTravel));
		bool clearOfStance = true;
		for (int i = 0; i < 2; ++i) {
			const auto foot = i == 0 ? left : right;
			const auto pin = i == 0 ? leftPin : rightPin;
			// An ankle can pass through zero correction at toe-off
			// and roll back another centimetre before swinging forward.
			clearOfStance &= foot.y > pin.y + 0.035f;
			// The ordinary IK tether can give way before toe-off. Keep
			// the displayed contact and measure travel from actual lift.
			if (!lifted[i]) {
				if ((i == 0 ? contactL : contactR) >= releaseThreshold && foot.z <= liftUnlockHeightZ) {
					start[i] = RigMath::TransformPoint(root, foot);
					offset[i] = { pin.x - foot.x, pin.y - foot.y, 0.0f };
					continue;
				}
				lifted[i] = true;
			}
			const auto origin = RigMath::InversePoint(root, start[i]);
			const float travel = foot.y - origin.y;
			const float delta = pin.y - origin.y;
			const float w = remaining(travel, delta);
			offset[i] = { (pin.x - foot.x) * w, std::max(pin.y - foot.y, delta * w), 0.0f };
		}
		if (clearOfStance && lifted[0] && lifted[1] && shift == 0.0f &&
		    RigMath::Dot(offset[0], offset[0]) < 1e-8f && RigMath::Dot(offset[1], offset[1]) < 1e-8f)
			*this = {};
	}

	void WalkPlant::TrackToe(const RigMath::Transform& root, RigMath::Vec3 left, RigMath::Vec3 right,
		RigMath::Vec3 toeL, RigMath::Vec3 toeR) noexcept
	{
		const bool isLeft = left.z + toeL.z < right.z + toeR.z;
		const auto ankle = isLeft ? left : right;
		const auto toe = ankle + (isLeft ? toeL : toeR);
		if (ankle.y < 0.0f && ankle.z < 0.17f && toe.z <= 0.025f && toe.y > ankle.y) {
			toeSide = isLeft ? 0 : 1;
			toeWorld = RigMath::TransformPoint(root, toe);
		}
	}

	void WalkPlant::RollToe(const WalkStopConfig& input, const RigMath::Transform& root, RigMath::Vec3 toe,
		RigMath::Vec3& trail, bool& solveTrail) noexcept
	{
		const auto anchor = RigMath::InversePoint(root, toeWorld);
		if (support == toeSide || std::abs(anchor.x) > 0.30f || anchor.y < -0.50f || anchor.y > 0.18f ||
		    std::abs(anchor.z) > 0.06f || RigMath::Dot(forward, root.row1) < 0.98f ||
		    (input.framesLeft >= 0.0f && input.framesLeft <= 6.0f)) {
			toeSide = -1;
			return;
		}
		// The loop still expects forward travel while the capsule brakes.
		// Roll about the ball, leaving room to step into the recorded
		// stance. The swing can pass this bound freely on its way there.
		const float limit = input.landing.z > 0.0f ? std::min(input.landing.y - 0.01f, 0.0f) : 0.0f;
		const float pivot = anchor.y - std::max(0.04f, toe.y);
		const float minY = std::lerp(pivot, std::min(limit, pivot), Math::Smoothstep(0.155f, 0.18f, trail.z));
		if (minY > trail.y) {
			trail.y = minY;
			solveTrail = true;
		}
	}

	void WalkPlant::HoldHeel(int landingSide, const RigMath::Transform& root, RigMath::Vec3& lead, bool& solveLead) const noexcept
	{
		if (landingSide < 0 || previousSide != landingSide || lead.z > 0.145f) return;
		const auto last = RigMath::InversePoint(root, world);
		if (last.z <= 0.145f && last.y > lead.y && last.y - lead.y < 0.08f && last.y <= 0.42f) {
			lead.y = last.y;
			solveLead = true;
		}
	}

	void WalkPlant::Track(const RigMath::Transform& root, RigMath::Vec3 left, RigMath::Vec3 right,
		float dt, int landingSide, float actualSpeedMps) noexcept
	{
		// Contact curves lag heel strike. Check actual world speed too:
		// a low ankle on its way forward is still in swing.
		const bool isLeft = landingSide >= 0 ? landingSide == 0 : left.y > right.y;
		const auto lead = isLeft ? left : right;
		const auto last = world;
		world = RigMath::TransformPoint(root, lead);
		forward = root.row1;
		const int side = isLeft ? 0 : 1;
		const auto trail = RigMath::TransformPoint(root, isLeft ? right : left);
		trailingBackMps = previousSide == side && dt > 0.0f ? std::max(0.0f, RigMath::Dot(trailingWorld - trail, forward) / dt) : 0.0f;
		trailingWorld = trail;
		const bool planted = previousSide == side && RigMath::LengthXY(world - last) <= 0.55f * dt;
		// During a straight stop, catch the first low heel as its forward
		// swing ends. Waiting for zero XY speed misses a sliding landing.
		const bool landed = landingSide >= 0 && previousSide == side && lead.z <= 0.145f &&
			RigMath::Dot(world - last, forward) <= 0.30f * dt;
		previousSide = side;
		// At faster walk speeds (1.69 m/s Matched vs 1.09 m/s Vanilla), require the
		// braking foot to be further ahead of the hips so braking stays within leg reach.
		const float minLeadY = std::lerp(0.07f, 0.15f, Math::Smoothstep(1.15f, 1.60f, actualSpeedMps));
		// Rolling the heel forward narrows the ankle gap at double support.
		const float minGap = landed && toeSide == 1 - side ? 0.13f : 0.18f;
		// A compressed ankle below the sole plane still needs to settle
		// before leveling the foot can preserve its contact.
		support = lead.z >= 0.102f && ((planted && lead.z <= 0.135f) || landed) && lead.y >= minLeadY && lead.y <= 0.42f &&
			lead.y - (isLeft ? right.y : left.y) >= minGap ? side : -1;
	}

	void WalkPlant::LevelSole(RigMath::Vec3 toe) noexcept
	{
		const auto v = RigMath::QuatRotate(heel, toe);
		constexpr float drop = 0.0956f;
		const float xy2 = RigMath::Dot(v, v) - drop * drop;
		if (xy2 <= 0.0f || RigMath::LengthXY(v) < 0.01f) return;
		const float k = std::sqrt(xy2) / RigMath::LengthXY(v);
		float tilt[4];
		RigMath::QuatFromVectors(v, { v.x * k, v.y * k, -drop }, tilt);
		Math::QuatMul(tilt, heel, sole);
	}

	void WalkPlant::BlendSole(float* rotation, float weight) const noexcept
	{
		float rolled[4];
		Math::QuatSlerp(heel, sole, Math::Smoothstep(0.0f, 0.12f, elapsed), rolled);
		Math::QuatSlerp(rotation, rolled, weight * pinWeight, rotation);
	}

	float WalkPlant::Release(float dt) noexcept
	{
		if (support >= 0) releaseSide = support;
		support = -1;
		if (elapsed == 0.0f) return 0.0f;
		releaseSec += dt;
		if (releaseSec >= 0.30f) {
			*this = {};
			return 0.0f;
		}
		return 1.0f - Math::Smoothstep(0.0f, 0.30f, releaseSec);
	}

	float WalkPlant::Update(const WalkStopConfig& input, bool flat, const RigMath::Transform& root, float dt,
		LegFkSnapshot& fkL, LegFkSnapshot& fkR, RigMath::Vec3& left, RigMath::Vec3& right,
		float& weightL, float& weightR) noexcept
	{
		auto pin = RigMath::InversePoint(root, world);
		if (!input.hold || !flat || support < 0 || RigMath::Dot(forward, root.row1) < 0.98f ||
		    pin.y < -0.28f || pin.y > 0.44f || std::abs(pin.x) > 0.27f || std::abs(pin.z - 0.12f) > 0.06f) {
			const float w = Release(dt);
			if (w > 0.0f) BlendSole(releaseSide == 0 ? fkL.footRot : fkR.footRot, w);
			left = left + offset[0] * w;
			right = right + offset[1] * w;
			return w;
		}
		const auto origL = left, origR = right;
		auto& lead = support == 0 ? left : right;
		auto& swing = support == 0 ? right : left;
		elapsed = std::min(1.0f, elapsed + dt);
		// Pause the return while the tap filter decides. If it rejects
		// the tap, catch up at walking speed instead of jumping ahead.
		float recovery = input.recovery;
		if ((input.directBrake || input.longBrake) && input.replant.z > 0.0f && recovery > 0.0f && pinWeight > 0.0f) {
			const float distance = std::max(0.10f, RigMath::LengthXY(input.replant - pin));
			const float step = input.pending ? 0.0f : 0.95f * dt / distance;
			recovery = std::min(recovery, 1.0f - pinWeight + step);
		}
		pinWeight = 1.0f - recovery;
		BlendSole(support == 0 ? fkL.footRot : fkR.footRot, 1.0f);
		pin.z = std::lerp(pin.z, 0.1154f, Math::Smoothstep(0.0f, 0.12f, elapsed));
		// Interpolate between fixed endpoints. Blending toward the moving
		// ankle here adds its backward velocity a second time.
		if (input.replant.z > 0.0f && pinWeight > 0.0f) {
			lead.x = std::lerp(pin.x, input.replant.x, recovery);
			lead.y = std::lerp(pin.y, input.replant.y, recovery);
			lead.z = std::lerp(pin.z, lead.z, Math::Smoothstep(0.0f, 0.25f, recovery));
		} else {
			lead = lead + (pin - lead) * pinWeight;
		}
		float gather = 0.0f;
		if (input.framesLeft >= 0.0f) {
			swingFrames = std::max(swingFrames, input.framesLeft);
			gather = 1.0f - Math::Smoothstep(0.0f, std::max(1.0f, swingFrames), input.framesLeft);
		}
		// Avoid carrying a fixed gathered stance into idle. The landing
		// foot takes the weight while the other returns to the clip.
		const auto landing = input.landing.z > 0.0f ? input.landing :
			RigMath::Vec3{ support == 0 ? 0.13f : -0.13f, pin.y - 0.035f, 0.1154f };
		// The outgoing loop expects more root travel. Don't let it pull
		// the trailing ankle behind its last contact during the gather.
		// After a slow step it is still moving back. Let it run out instead of halting in one frame.
		if (recovery == 0.0f) {
			constexpr float kRunOutSec = 0.02f;
			const float runOut = input.directBrake ? 0.0f : trailingBackMps * kRunOutSec * (1.0f - std::exp(-elapsed / kRunOutSec));
			swing.y = std::max(swing.y, RigMath::InversePoint(root, trailingWorld).y - runOut);
		}
		swing.x = std::lerp(swing.x, landing.x, gather * pinWeight);
		swing.y = std::lerp(swing.y, landing.y, gather * pinWeight);
		swing.z = std::lerp(swing.z, landing.z, Math::Smoothstep(0.80f, 1.0f, gather) * pinWeight);
		// The hips need to reach a long plant sooner when the capsule stops early.
		const float shiftSec = input.directBrake ? 0.36f : 0.52f;
		shift = std::clamp(pin.y - 0.02f, 0.0f, 0.10f) * Math::Smoothstep(0.06f, shiftSec, elapsed) * pinWeight;
		// Ease the hips back over the whole braking step as they pass
		// the heel. Following the ankle directly causes a second dip.
		if (input.longBrake)
			shift -= 0.06f * Math::Smoothstep(0.03f, 0.18f, -pin.y) *
				Math::Smoothstep(0.24f, 0.65f, elapsed) * pinWeight;
		offset[0] = left - origL;
		offset[1] = right - origR;
		weightL = (support == 0 ? 1.0f : gather) * pinWeight;
		weightR = (support == 1 ? 1.0f : gather) * pinWeight;
		return 1.0f;
	}
}
