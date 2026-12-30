#include "Animation/TorsoLean.h"

#include "Animation/ArmIK.h"
#include "Math/JointMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Pose = std::vector<Math::PoseJoint>;
		using RigMath::Vec3;

		constexpr float kHalfLifeSec = 0.06f;
		// Starfield's armed hips stand up to 10 degrees from ours. That is no reason to lean, only a change is.
		constexpr float kSteadyHalfLifeSec = 0.6f;
		constexpr float kMaxChestRad = 0.21f;
		constexpr float kActiveRad = 0.002f;
		// How far each spine joint goes along with the hips, on top of its part of the lean. The chest does not.
		constexpr std::array kFollow{ 0.6f, 0.35f, 0.15f, 0.0f };

		// Turns the joint in actor space.
		void Turn(Pose& pose, int joint, const Math::PoseJoint& parent, Math::PoseJoint& frame, const Vec3& turn) noexcept
		{
			const float axis[3]{ turn.x, turn.y, turn.z };
			float       q[4], turned[4], back[4];
			Math::ScaledAngleAxisToQuat(axis, q);
			Math::QuatMul(q, frame.rot, turned);
			Math::QuatConj(parent.rot, back);
			auto& local = pose[static_cast<std::size_t>(joint)];
			Math::QuatMul(back, turned, local.rot);
			Math::QuatNormalize(local.rot);
			frame = Compose(parent, local);
		}
	}

	void TorsoLean::Bind(const Joints& joints, const float hipsRest[4]) noexcept
	{
		m_joints = joints;
		float back[4];
		Math::QuatConj(hipsRest, back);
		m_up = RigMath::QuatRotate(back, { 0.0f, 0.0f, 1.0f });
		Reset();
	}

	bool TorsoLean::CanLean(std::size_t jointCount) const noexcept
	{
		const auto known = [jointCount](int joint) { return joint >= 0 && static_cast<std::size_t>(joint) < jointCount; };
		const auto& [body, arms, waist] = m_joints;
		return known(body.com) && known(body.hips) && std::ranges::all_of(body.spine, known) && std::ranges::all_of(body.head, known) &&
			std::ranges::all_of(std::array{ arms.rClavicle, arms.rBiceps, arms.rForearm, arms.rWrist,
				arms.lClavicle, arms.lBiceps, arms.lForearm, arms.lWrist }, known);
	}

	Vec3 TorsoLean::HipsUp(const Pose& pose) const noexcept
	{
		return RigMath::QuatRotate(Compose(pose[m_joints.body.com], pose[m_joints.body.hips]).rot, m_up);
	}

	bool TorsoLean::Active() const noexcept
	{
		const auto& [hips, hipsRate, chest, chestRate, steady, started] = m_state;
		return std::max(Math::FastHypot(hips.right, hips.front), Math::FastHypot(chest.right, chest.front)) > kActiveRad;
	}

	void TorsoLean::Advance(const Tilt& hips, float share, float deltaTime) noexcept
	{
		if (!m_state.started) {
			m_state.steady = hips;
			m_state.started = true;
			return;
		}
		if (!(deltaTime > 0.0f)) return;
		const float alpha = Math::ExpAlpha(deltaTime, kSteadyHalfLifeSec);
		Tilt        change;
		for (const auto axis : { &Tilt::right, &Tilt::front }) {
			m_state.steady.*axis += (hips.*axis - m_state.steady.*axis) * alpha;
			change.*axis = share > 0.0f ? hips.*axis - m_state.steady.*axis : 0.0f;
		}
		const float wanted = Math::FastHypot(change.right, change.front) * share;
		const float allowed = wanted > 1e-6f ? share * Math::SoftClamp(wanted, kMaxChestRad) / wanted : 0.0f;
		for (const auto axis : { &Tilt::right, &Tilt::front }) {
			Math::ApproachCriticallyDamped(m_state.hips.*axis, m_state.hipsRate.*axis, change.*axis, kHalfLifeSec, deltaTime);
			Math::ApproachCriticallyDamped(m_state.chest.*axis, m_state.chestRate.*axis, change.*axis * allowed, kHalfLifeSec, deltaTime);
		}
	}

	void TorsoLean::Apply(Pose& pose, const Pose& starfield, float share, float deltaTime) noexcept
	{
		if (!CanLean(std::min(pose.size(), starfield.size()))) return;
		const Vec3 tilt = HipsUp(pose) - HipsUp(starfield);
		Advance({ tilt.x, tilt.y }, share, deltaTime);
		if (!Active()) return;

		const auto& [body, armJoints, waist] = m_joints;
		const auto& com = pose[body.com];
		// Leaning towards (x, y) turns the torso about (-y, x).
		const Vec3 hipsTurn{ -m_state.hips.front, m_state.hips.right, 0.0f };
		const Vec3 chestTurn{ -m_state.chest.front, m_state.chest.right, 0.0f };

		std::array<Math::PoseJoint, 4> spine;
		std::array<Math::PoseJoint, 3> head;
		Math::PoseJoint                last = com;
		for (std::size_t i = 0; i < spine.size(); ++i) last = spine[i] = Compose(last, pose[body.spine[i]]);
		for (std::size_t i = 0; i < head.size(); ++i) last = head[i] = Compose(last, pose[body.head[i]]);
		const auto arms = ArmsOf(armJoints);
		const std::array held{ ComputeLegFk(pose, arms[0], spine.back()), ComputeLegFk(pose, arms[1], spine.back()) };

		const auto turnOf = [&](std::size_t i) { return hipsTurn * kFollow[i] + chestTurn * (static_cast<float>(i + 1) / spine.size()); };
		if (waist >= 0) {
			Math::PoseJoint frame = Compose(com, pose[waist]);
			Turn(pose, waist, com, frame, turnOf(0));
		}
		last = com;
		for (std::size_t i = 0; i < spine.size(); ++i) {
			Turn(pose, body.spine[i], last, spine[i], turnOf(i));
			last = spine[i];
		}
		for (std::size_t i = 0; i < head.size(); ++i) {
			Turn(pose, body.head[i], last, head[i], chestTurn * (1.0f - static_cast<float>(i + 1) / head.size()));
			last = head[i];
		}

		// The gun goes along with the shoulders but keeps its direction, and both hands keep their place on it.
		std::array leaned{ ComputeLegFk(pose, arms[0], spine.back()), ComputeLegFk(pose, arms[1], spine.back()) };
		Vec3       shift = (leaned[0].thighPos - held[0].thighPos + leaned[1].thighPos - held[1].thighPos) * 0.5f;
		for (std::size_t i = 0; i < arms.size(); ++i) {
			std::ranges::copy(held[i].footRot, leaned[i].footRot);
			const Vec3 target = held[i].footPos + shift;
			Vec3       reached;
			// An arm that cannot reach its place keeps the other hand on the gun.
			if (SolveTwoBoneLeg(pose, arms[i], target, nullptr, &leaned[i], &reached)) shift = shift + (reached - target);
		}
	}
}
