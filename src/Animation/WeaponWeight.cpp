#include "Animation/WeaponWeight.h"

#include "Animation/TwoBoneLegIK.h"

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

		// Slower than the step of a jog (2.8 Hz), which the arm then mostly sits out.
		constexpr float kTrailHalfLifeSec = 0.157f;
		// A long curve is no reason to hold the arm behind. Only its beginning and end are.
		constexpr float kSteadyHalfLifeSec = 0.35f;
		constexpr float kAccelHalfLifeSec = 0.05f;
		constexpr float kSwingHz = 2.2f;
		constexpr float kSwingDamping = 0.45f;
		constexpr float kSwingRadPerMps2 = 0.021f;
		constexpr float kMaxAccelMps2 = 14.0f;
		constexpr float kMaxTurnRadS = 15.0f;
		constexpr float kMaxLagRad = 0.6f;
		constexpr float kHeightShare = 0.3f;
		constexpr float kMaxHeightM = 0.04f;
		constexpr float kMaxInwardM = 0.03f;  // One hand hangs beside the thigh.

		struct Tuning
		{
			float trail;  // Share of the chest's turn that the arm trails.
			float swing;
			float maxRad;
		};
		constexpr Tuning kOneHand{ .trail = 0.6f, .swing = 1.0f, .maxRad = 0.35f };
		constexpr Tuning kTwoHands{ .trail = 0.35f, .swing = 0.7f, .maxRad = 0.26f };

		struct Frame
		{
			Vec3  pos{};
			float rot[4]{ 0.0f, 0.0f, 0.0f, 1.0f };

			[[nodiscard]] Frame Compose(const Math::PoseJoint& child) const noexcept
			{
				Frame out;
				out.pos = pos + RigMath::QuatRotate(rot, { child.pos[0], child.pos[1], child.pos[2] });
				Math::QuatMul(rot, child.rot, out.rot);
				Math::QuatNormalize(out.rot);
				return out;
			}
		};

		// SolveTwoBoneLeg takes a clavicle for the hips.
		[[nodiscard]] LegFkSnapshot Arm(const Pose& pose, const Frame& chest, const LegChainIndices& arm) noexcept
		{
			const Frame clavicle = chest.Compose(pose[arm.hips]);
			const Frame shoulder = clavicle.Compose(pose[arm.thigh]);
			const Frame elbow = shoulder.Compose(pose[arm.calf]);
			const Frame wrist = elbow.Compose(pose[arm.foot]);
			LegFkSnapshot fk;
			fk.hipsPos = clavicle.pos;
			fk.thighPos = shoulder.pos;
			fk.calfPos = elbow.pos;
			fk.footPos = wrist.pos;
			std::ranges::copy(clavicle.rot, fk.hipsRot);
			std::ranges::copy(shoulder.rot, fk.thighRot);
			std::ranges::copy(elbow.rot, fk.calfRot);
			std::ranges::copy(wrist.rot, fk.footRot);
			fk.upperLen = RigMath::Length(fk.calfPos - fk.thighPos);
			fk.lowerLen = RigMath::Length(fk.footPos - fk.calfPos);
			return fk;
		}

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

	void WeaponWeight::Advance(const float chestWorld[4], const Vec3& right, float handZ, const WeaponWeightInput& in) noexcept
	{
		const float vel[2]{ in.velX, in.velY };
		if (!m_started) {
			std::ranges::copy(std::span(chestWorld, 4), m_chest);
			std::ranges::copy(vel, m_vel);
			m_handZ = handZ;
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
		Vec3        rate = Vec3{ turned[0], turned[1], turned[2] } * (1.0f / dt);
		if (const float fastest = RigMath::Length(rate); fastest > kMaxTurnRadS) rate = rate * (kMaxTurnRadS / fastest);
		for (const auto axis : { &Vec3::x, &Vec3::y, &Vec3::z }) {
			m_steadyRate.*axis += (rate.*axis - m_steadyRate.*axis) * steadyAlpha;
			Trail(m_lag.*axis, m_turnRate.*axis, rate.*axis, m_steadyRate.*axis, dt);
		}
		if (const float lag = RigMath::Length(m_lag); lag > kMaxLagRad) m_lag = m_lag * (kMaxLagRad / lag);

		Trail(m_lagZ, m_rateZ, (handZ - m_handZ) / dt, 0.0f, dt);
		m_handZ = handZ;

		const float accelAlpha = Math::ExpAlpha(dt, kAccelHalfLifeSec);
		for (std::size_t i = 0; i < 2; ++i) {
			const float accel = std::clamp((vel[i] - m_vel[i]) / dt, -kMaxAccelMps2, kMaxAccelMps2);
			m_vel[i] = vel[i];
			m_accel[i] += (accel - m_accel[i]) * accelAlpha;
		}
		m_steadyAccel[0] += (m_accel[0] * right.x + m_accel[1] * right.y - m_steadyAccel[0]) * steadyAlpha;
		m_steadyAccel[1] += (m_accel[1] * right.x - m_accel[0] * right.y - m_steadyAccel[1]) * steadyAlpha;
		const float steady[2]{
			m_steadyAccel[0] * right.x - m_steadyAccel[1] * right.y,
			m_steadyAccel[0] * right.y + m_steadyAccel[1] * right.x,
		};
		for (std::size_t i = 0; i < 2; ++i) {
			Swing(m_swing[i], m_swingRate[i], (steady[i] - m_accel[i]) * kSwingRadPerMps2, dt);
		}
	}

	void WeaponWeight::Apply(Pose& pose, const ArmClearanceChainIndices& chain, const WeaponWeightInput& in) noexcept
	{
		const std::array arms{
			LegChainIndices{ .com = chain.com, .hips = chain.rClavicle, .thigh = chain.rBiceps, .calf = chain.rForearm, .foot = chain.rWrist },
			LegChainIndices{ .com = chain.com, .hips = chain.lClavicle, .thigh = chain.lBiceps, .calf = chain.lForearm, .foot = chain.lWrist },
		};
		const auto held = std::span(arms).first(in.bothArms ? 2u : 1u);
		if (!std::ranges::all_of(held, &LegChainIndices::Valid)) return;

		Frame chest;
		chest = chest.Compose(pose[chain.com]);
		for (const int joint : chain.spine) {
			if (joint >= 0) chest = chest.Compose(pose[joint]);
		}
		std::array<LegFkSnapshot, 2> fk;
		for (std::size_t i = 0; i < held.size(); ++i) fk[i] = Arm(pose, chest, held[i]);

		float toWorld[4], toActor[4], chestWorld[4], unbind[4], turned[4];
		Math::QuatYawZ(-in.headingRad, toWorld);
		Math::QuatConj(toWorld, toActor);
		Math::QuatMul(toWorld, chest.rot, chestWorld);
		Math::QuatConj(chain.chestBindW, unbind);
		Math::QuatMul(chest.rot, unbind, turned);
		Vec3 right = RigMath::QuatRotate(turned, { 1.0f, 0.0f, 0.0f });
		right = RigMath::Normalize({ right.x, right.y, 0.0f }, { 1.0f, 0.0f, 0.0f });
		Advance(chestWorld, RigMath::QuatRotate(toWorld, right), fk[0].footPos.z, in);

		// The arm hangs, so moving the hand by (x, y) turns it about (y, -x).
		const Tuning& tuning = in.bothArms ? kTwoHands : kOneHand;
		const Vec3    swing{ m_swing[1], -m_swing[0], 0.0f };
		const Vec3    turn = SoftLimit(RigMath::QuatRotate(toActor, m_lag * tuning.trail + swing * tuning.swing), tuning.maxRad);
		const float   turnAxis[3]{ turn.x, turn.y, turn.z };
		float         turnRot[4];
		Math::ScaledAngleAxisToQuat(turnAxis, turnRot);
		const float lift = Math::SoftClamp(m_lagZ * kHeightShare, kMaxHeightM);
		if (!turn.IsFinite() || !std::isfinite(lift)) {
			Reset();
			return;
		}

		const Vec3 pivot = in.bothArms ? (fk[0].thighPos + fk[1].thighPos) * 0.5f : fk[0].thighPos;
		Vec3       missed{};
		for (std::size_t i = 0; i < held.size(); ++i) {
			// An arm that cannot reach its place keeps the other hand on the weapon.
			Vec3 target = pivot + RigMath::QuatRotate(turnRot, fk[i].footPos - pivot) + Vec3{ 0.0f, 0.0f, lift } + missed;
			if (!in.bothArms) {
				const float inward = -RigMath::Dot(target - fk[i].footPos, right);
				if (inward > 0.0f) target = target + right * (inward - Math::SoftClamp(inward, kMaxInwardM));
			}
			Turn(fk[i], turnRot);
			Vec3 reached;
			if (SolveTwoBoneLeg(pose, held[i], target, nullptr, &fk[i], &reached)) missed = missed + (reached - target);
		}
	}
}
