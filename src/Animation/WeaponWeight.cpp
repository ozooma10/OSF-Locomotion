#include "Animation/WeaponWeight.h"

#include "Animation/ArmIK.h"
#include "Math/JointMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Pose = std::vector<Math::PoseJoint>;
		using RigMath::Vec3;

		// The arm follows at the pace of a stride (1.4 Hz) and sits out the steps, which are twice as fast.
		constexpr float kTrailHalfLifeSec = 0.157f;
		// A long curve is no reason to hold the arm behind or out. Only its beginning and end are.
		constexpr float kSteadyHalfLifeSec = 0.35f;
		constexpr float kSwingHz = 2.2f;
		constexpr float kSwingDamping = 0.45f;
		constexpr float kSwingRadPerMps2 = 0.017f;
		constexpr float kMaxAccelMps2 = 14.0f;  // A wall takes the speed away in one frame. That does not throw the arm at it.
		constexpr float kMaxTurnRadS = 15.0f;  // The view can be flicked round.
		constexpr float kMaxHeightM = 0.04f;
		constexpr float kMaxInwardM = 0.03f;  // The hands hang beside the thighs.
		// Share of the bounce that a bent arm sits out. The straighter it is, the more its elbow has to work for that, and a
		// straight one cannot reach down at all. By how far the elbow stands off the line from the shoulder to the hand.
		constexpr float kHeightShare = 0.3f;
		constexpr float kStraightElbowM = 0.03f;
		constexpr float kBentElbowM = 0.15f;

		struct Tuning
		{
			float trail;  // Share of the chest's turn that the arm trails.
			float swing;
			float maxRad;
		};
		constexpr Tuning kOneHand{ .trail = 0.6f, .swing = 1.0f, .maxRad = 0.35f };
		constexpr Tuning kTwoHands{ .trail = 0.35f, .swing = 0.45f, .maxRad = 0.26f };

		// Turns the whole arm about its shoulder, so that the elbow keeps its bend and the sleeve does not wring.
		void Turn(LegFkSnapshot& arm, const float turn[4]) noexcept
		{
			for (auto* joint : { &arm.calfPos, &arm.footPos }) *joint = arm.thighPos + RigMath::QuatRotate(turn, *joint - arm.thighPos);
			for (float* rot : { arm.thighRot, arm.calfRot, arm.footRot }) {
				const float before[4]{ rot[0], rot[1], rot[2], rot[3] };
				Math::QuatMul(turn, before, rot);
			}
		}

		[[nodiscard]] Vec3 SoftLimit(const Vec3& v, float limit) noexcept
		{
			const float length = RigMath::Length(v);
			return length > 1e-6f ? v * (Math::SoftClamp(length, limit) / length) : v;
		}

		[[nodiscard]] Vec3 Limit(const Vec3& v, float limit) noexcept
		{
			const float length = RigMath::Length(v);
			return length > limit ? v * (limit / length) : v;
		}

		[[nodiscard]] float ElbowOffset(const LegFkSnapshot& arm) noexcept
		{
			const Vec3 hand = arm.footPos - arm.thighPos;
			return RigMath::Length(RigMath::Cross(arm.calfPos - arm.thighPos, hand)) / std::max(1e-3f, RigMath::Length(hand));
		}

		// Follows a target that moves at `rate` and has moved at `steadyRate` for a while. `lag` is what it is behind by, and
		// `ownRate` how fast it moves. Exact for a steady rate, so all frame rates look alike.
		void Trail(float& lag, float& ownRate, float rate, float steadyRate, float dt) noexcept
		{
			const float settled = -(kTrailHalfLifeSec / Math::kLn2) * (rate - steadyRate);
			float offset = lag - settled;
			float speed = ownRate - rate;
			Math::DecayCriticallyDamped(offset, speed, kTrailHalfLifeSec, dt);
			lag = settled + offset;
			ownRate = rate + speed;
		}

		void Swing(float& x, float& v, float target, float dt) noexcept
		{
			constexpr float kOmega = 2.0f * Math::kPi * kSwingHz;
			constexpr float kDecay = kSwingDamping * kOmega;
			const float     damped = std::sqrt(kOmega * kOmega - kDecay * kDecay);
			const float     offset = x - target;
			const float     amplitude = (v + kDecay * offset) / damped;
			const float     fade = std::exp(-kDecay * dt);
			const float     c = std::cos(damped * dt);
			const float     s = std::sin(damped * dt);
			x = target + fade * (offset * c + amplitude * s);
			v = fade * (v * c - (kDecay * amplitude + damped * offset) * s);
		}
	}

	void WeaponWeight::Advance(const float chestWorld[4], const Vec3& right, float chestZ, const WeaponWeightInput& in) noexcept
	{
		const float vel[2]{ in.velX, in.velY };
		if (!m_started) {
			std::ranges::copy(std::span(chestWorld, 4), m_chest);
			std::ranges::copy(vel, m_vel);
			m_chestZ = chestZ;
			m_started = true;
			return;
		}
		const float dt = in.deltaTime;
		if (!(dt > 0.0f)) return;

		float before[4], step[4], turned[3];
		Math::QuatConj(m_chest, before);
		Math::QuatMul(chestWorld, before, step);
		Math::QuatToScaledAngleAxis(step, turned);
		std::ranges::copy(std::span(chestWorld, 4), m_chest);

		const float steadyAlpha = Math::ExpAlpha(dt, kSteadyHalfLifeSec);
		const Vec3  rate = Limit(Vec3{ turned[0], turned[1], turned[2] } * (1.0f / dt), kMaxTurnRadS);
		for (const auto axis : { &Vec3::x, &Vec3::y, &Vec3::z }) {
			m_steadyRate.*axis += (rate.*axis - m_steadyRate.*axis) * steadyAlpha;
			Trail(m_lag.*axis, m_turnRate.*axis, rate.*axis, m_steadyRate.*axis, dt);
		}

		Trail(m_lagZ, m_rateZ, (chestZ - m_chestZ) / dt, 0.0f, dt);
		m_chestZ = chestZ;

		const Vec3 accel = Limit(Vec3{ vel[0] - m_vel[0], vel[1] - m_vel[1], 0.0f } * (1.0f / dt), kMaxAccelMps2);
		std::ranges::copy(vel, m_vel);
		m_steadyAccel += (RigMath::Dot(accel, right) - m_steadyAccel) * steadyAlpha;
		Swing(m_swing[0], m_swingRate[0], (m_steadyAccel * right.x - accel.x) * kSwingRadPerMps2, dt);
		Swing(m_swing[1], m_swingRate[1], (m_steadyAccel * right.y - accel.y) * kSwingRadPerMps2, dt);
	}

	void WeaponWeight::Apply(Pose& pose, const ArmClearanceChainIndices& chain, const WeaponWeightInput& in) noexcept
	{
		const auto arms = ArmsOf(chain);
		const auto held = std::span(arms).first(in.bothArms ? 2u : 1u);
		if (!std::ranges::all_of(held, &LegChainIndices::Valid)) return;

		Math::PoseJoint chest = pose[chain.com];
		for (const int joint : chain.spine) {
			if (joint >= 0) chest = Compose(chest, pose[joint]);
		}
		std::array<LegFkSnapshot, 2> fk;
		for (std::size_t i = 0; i < held.size(); ++i) fk[i] = ComputeLegFk(pose, held[i], chest);

		float toWorld[4], toActor[4], chestWorld[4], unbind[4], turned[4];
		Math::QuatYawZ(-in.headingRad, toWorld);
		Math::QuatConj(toWorld, toActor);
		Math::QuatMul(toWorld, chest.rot, chestWorld);
		Math::QuatConj(chain.chestBindW, unbind);
		Math::QuatMul(chest.rot, unbind, turned);
		Vec3 right = RigMath::QuatRotate(turned, { 1.0f, 0.0f, 0.0f });
		right = RigMath::Normalize({ right.x, right.y, 0.0f }, { 1.0f, 0.0f, 0.0f });
		Advance(chestWorld, RigMath::QuatRotate(toWorld, right), chest.pos[2], in);

		// The arm hangs, so moving the hand by (x, y) turns it about (y, -x).
		const Tuning& tuning = in.bothArms ? kTwoHands : kOneHand;
		const Vec3    swing{ m_swing[1], -m_swing[0], 0.0f };
		const Vec3    pivot = in.bothArms ? (fk[0].thighPos + fk[1].thighPos) * 0.5f : fk[0].thighPos;
		Vec3          turn = SoftLimit(RigMath::QuatRotate(toActor, m_lag * tuning.trail + swing * tuning.swing), tuning.maxRad);
		for (std::size_t i = 0; i < held.size(); ++i) {
			const Vec3  outward = i == 0 ? right : right * -1.0f;
			const Vec3  hand = fk[i].footPos - pivot;
			const float inward = -RigMath::Dot(RigMath::Cross(turn, hand), outward);
			if (inward > 0.0f) {
				const Vec3 axis = RigMath::Cross(hand, outward);
				turn = turn + axis * ((inward - Math::SoftClamp(inward, kMaxInwardM)) / std::max(1e-3f, RigMath::Dot(axis, axis)));
			}
		}
		const float   turnAxis[3]{ turn.x, turn.y, turn.z };
		float         turnRot[4];
		Math::ScaledAngleAxisToQuat(turnAxis, turnRot);
		const float bend = Math::Smoothstep(kStraightElbowM, kBentElbowM, ElbowOffset(fk[0]));
		const float lift = Math::SoftClamp(m_lagZ * kHeightShare * bend, kMaxHeightM);
		if (!turn.IsFinite() || !std::isfinite(lift)) {
			Reset();
			return;
		}

		for (std::size_t i = 0; i < held.size(); ++i) {
			const Vec3 target = pivot + RigMath::QuatRotate(turnRot, fk[i].footPos - pivot) + Vec3{ 0.0f, 0.0f, lift };
			Turn(fk[i], turnRot);
			(void)SolveTwoBoneLeg(pose, held[i], target, nullptr, &fk[i]);
		}
	}
}
