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

		[[nodiscard]] bool SameRotation(const float a[4], const float b[4]) noexcept
		{
			constexpr float kTiny = 1e-5f;
			const float     sign = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0.0f ? -1.0f : 1.0f;
			return std::equal(a, a + 4, b, [sign](float x, float y) { return std::abs(x - sign * y) < kTiny; });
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

	Vec3 TorsoLean::HipsLean(const Pose& pose) const noexcept
	{
		// Leaning towards (x, y) turns the hips about (-y, x).
		const Vec3 up = RigMath::QuatRotate(Compose(pose[m_joints.body.com], pose[m_joints.body.hips]).rot, m_up);
		return { -up.y, up.x, 0.0f };
	}

	bool TorsoLean::Active() const noexcept
	{
		return std::max(RigMath::Length(m_state.hips), RigMath::Length(m_state.chest)) > kActiveRad;
	}

	void TorsoLean::Advance(const Vec3& ours, const Vec3& starfield, float share, float deltaTime) noexcept
	{
		auto& [hips, hipsRate, chest, chestRate, steady, starfieldSteady, shownHips, started] = m_state;
		if (!started) {
			steady = ours;
			starfieldSteady = starfield;
			started = true;
		}
		const float alpha = Math::ExpAlpha(deltaTime, kSteadyHalfLifeSec);
		steady = steady + (ours - steady) * alpha;
		starfieldSteady = starfieldSteady + (starfield - starfieldSteady) * alpha;

		Vec3 change;
		if (share > 0.0f) {
			const Vec3 lean = ours - steady;
			const Vec3 further = lean - (starfield - starfieldSteady);
			// A lean that Starfield plays itself takes away from ours. It never adds to it or turns it round.
			for (const auto axis : { &Vec3::x, &Vec3::y }) {
				change.*axis = std::clamp(further.*axis, std::min(lean.*axis, 0.0f), std::max(lean.*axis, 0.0f));
			}
		}
		const Vec3 chestChange = RigMath::SoftLimit(change * share, kMaxChestRad);
		for (const auto axis : { &Vec3::x, &Vec3::y }) {
			Math::ApproachCriticallyDamped(hips.*axis, hipsRate.*axis, change.*axis, kHalfLifeSec, deltaTime);
			Math::ApproachCriticallyDamped(chest.*axis, chestRate.*axis, chestChange.*axis, kHalfLifeSec, deltaTime);
		}
	}

	void TorsoLean::Apply(Pose& pose, const Pose& starfield, float share, float deltaTime) noexcept
	{
		if (!CanLean(std::min(pose.size(), starfield.size()))) return;
		const auto hips = m_joints.body.hips;
		// Until Starfield writes a new pose, the rig holds the one we made. Leaning that again would fold the torso.
		if (!m_state.started || !SameRotation(starfield[hips].rot, m_state.shownHips)) {
			Advance(HipsLean(pose), HipsLean(starfield), share, deltaTime);
			if (Active()) Lean(pose);
		}
		std::ranges::copy(pose[hips].rot, m_state.shownHips);
	}

	void TorsoLean::Lean(Pose& pose) const noexcept
	{
		const auto& [body, armJoints, waist] = m_joints;
		const auto& com = pose[body.com];

		std::array<Math::PoseJoint, 4> spine;
		std::array<Math::PoseJoint, 3> head;
		Math::PoseJoint                last = com;
		for (std::size_t i = 0; i < spine.size(); ++i) last = spine[i] = Compose(last, pose[body.spine[i]]);
		for (std::size_t i = 0; i < head.size(); ++i) last = head[i] = Compose(last, pose[body.head[i]]);
		const auto arms = ArmsOf(armJoints);
		const std::array held{ ComputeLegFk(pose, arms[0], spine.back()), ComputeLegFk(pose, arms[1], spine.back()) };

		const auto turnOf = [&](std::size_t i) { return m_state.hips * kFollow[i] + m_state.chest * (static_cast<float>(i + 1) / spine.size()); };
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
			Turn(pose, body.head[i], last, head[i], m_state.chest * (1.0f - static_cast<float>(i + 1) / head.size()));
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
