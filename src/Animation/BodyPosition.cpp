#include "Animation/BodyPosition.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <ranges>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		using Pose = std::vector<Matching::InertialPoseJoint>;

		struct Quat
		{
			std::array<float, 4> q{ 0.f, 0.f, 0.f, 1.f };

			[[nodiscard]] static Quat Of(const Matching::InertialPoseJoint& joint) noexcept
			{
				return { { joint.rot[0], joint.rot[1], joint.rot[2], joint.rot[3] } };
			}

			[[nodiscard]] static Quat About(const std::array<float, 3>& axis, float degrees) noexcept
			{
				Quat out;
				Math::QuatAxisAngle(axis.data(), degrees * Math::kDegToRad, out.q.data());
				return out;
			}

			[[nodiscard]] Quat operator*(const Quat& rhs) const noexcept
			{
				Quat out;
				Math::QuatMul(q.data(), rhs.q.data(), out.q.data());
				return out;
			}

			[[nodiscard]] Quat Inverse() const noexcept { return { { -q[0], -q[1], -q[2], q[3] } }; }

			[[nodiscard]] std::array<float, 3> Rotate(const std::array<float, 3>& v) const noexcept
			{
				std::array<float, 3> out;
				Math::QuatRotVec(q.data(), v.data(), out.data());
				return out;
			}
		};

		constexpr std::array kRight{ 1.f, 0.f, 0.f };
		constexpr std::array kForward{ 0.f, 1.f, 0.f };
		constexpr std::array kUp{ 0.f, 0.f, 1.f };

		// How much of the chest's tilt each spine bone has reached, and of the head's each neck bone.
		constexpr std::array kSpineShare{ 0.22f, 0.48f, 0.76f, 1.f };
		constexpr std::array kHeadShare{ 0.35f, 0.70f, 1.f };

		void SetLocal(Matching::InertialPoseJoint& joint, const Quat& parent, const Quat& world) noexcept
		{
			std::ranges::copy((parent.Inverse() * world).q, joint.rot);
		}
	}

	void BodyPositionController::Bind(
		const Pose& restPose, const UpperBodyChainIndices& torso, const ArmClearanceChainIndices& arms) noexcept
	{
		const auto inPose = [&](int idx) { return static_cast<std::size_t>(idx) < restPose.size(); };
		m_torso = torso;
		m_arms = arms;
		m_bound = inPose(torso.com) && std::ranges::all_of(torso.spine, inPose) && std::ranges::all_of(torso.head, inPose) &&
			std::ranges::all_of(std::array{ arms.lClavicle, arms.lBiceps, arms.rClavicle, arms.rBiceps }, inPose);
		Reset();
		if (!m_bound) return;

		auto world = Quat::Of(restPose[torso.com]);
		for (int idx : torso.spine) world = world * Quat::Of(restPose[idx]);
		m_invChestBind = world.Inverse().q;
		for (int idx : torso.head) world = world * Quat::Of(restPose[idx]);
		m_invHeadBind = world.Inverse().q;
	}

	void BodyPositionController::Reset() noexcept
	{
		m_initialized = false;
		m_entryElapsed = m_entryDuration = 0.f;
	}

	void BodyPositionController::BeginEntry(float blendSec) noexcept
	{
		m_entryDuration = blendSec > 0.001f ? std::clamp(blendSec, 0.05f, 0.45f) : 0.f;
		m_entryElapsed = 0.f;
	}

	void BodyPositionController::UpdateAndApply(
		Pose& ioPose, const Config::BodyPosition& target, float deltaTime, bool yieldHeadNeck, float strength) noexcept
	{
		const float dt = std::clamp(deltaTime, 0.f, 0.1f);
		if (!m_initialized) {
			m_current = target;
			m_initialized = true;
		} else if (m_current != target) {
			const float alpha = Math::ExpAlpha(dt, 0.10f);
			for (const auto& setting : Config::kPositionSettings) {
				float& value = m_current.*setting.field;
				const float goal = target.*setting.field;
				value += (goal - value) * alpha;
				if (std::abs(goal - value) < 1e-2f) value = goal;
			}
		}
		float influence = strength;
		if (m_entryElapsed < m_entryDuration) {
			m_entryElapsed += dt;
			influence *= Math::QuinticSmoothstep(std::min(m_entryElapsed / m_entryDuration, 1.f));
		}
		if (!m_bound || m_current == Config::BodyPosition{}) return;

		const auto com = Quat::Of(ioPose[m_torso.com]);
		std::array<Quat, 4> spine;
		std::array<Quat, 3> head;
		auto world = com;
		for (std::size_t i = 0; i < spine.size(); ++i) spine[i] = world = world * Quat::Of(ioPose[m_torso.spine[i]]);
		for (std::size_t i = 0; i < head.size(); ++i) head[i] = world = world * Quat::Of(ioPose[m_torso.head[i]]);

		// The body's own axes, which already include any lean, turn or look.
		const auto chest = spine.back();
		const auto chestTurn = chest * Quat{ m_invChestBind };
		const auto headTurn = head.back() * Quat{ m_invHeadBind };
		const auto chestRight = chestTurn.Rotate(kRight);
		const auto headRight = headTurn.Rotate(kRight);

		// Turning about the right axis tips backward, so forward is negative.
		const float chestTilt = -m_current.chestTilt * influence;
		const float headTilt = -m_current.headTilt * influence;
		auto parent = com;
		for (std::size_t i = 0; i < spine.size(); ++i) {
			const auto tilted = Quat::About(chestRight, chestTilt * kSpineShare[i]) * spine[i];
			SetLocal(ioPose[m_torso.spine[i]], parent, tilted);
			parent = tilted;
		}
		const auto newChest = parent;
		if (!yieldHeadNeck) {
			for (std::size_t i = 0; i < head.size(); ++i) {
				const auto tilted = Quat::About(headRight, headTilt * kHeadShare[i]) *
					Quat::About(chestRight, chestTilt * (1.f - kHeadShare[i])) * head[i];
				SetLocal(ioPose[m_torso.head[i]], parent, tilted);
				parent = tilted;
			}
		}

		const auto moveShoulder = [&](int clavicleIdx, int bicepsIdx, float side) {
			const auto clavicle = chest * Quat::Of(ioPose[clavicleIdx]);
			const auto upperArm = clavicle * Quat::Of(ioPose[bicepsIdx]);
			const auto moved = Quat::About(chestRight, chestTilt) *
				Quat::About(chestTurn.Rotate(kForward), -side * m_current.shoulderHeight * influence) *
				Quat::About(chestTurn.Rotate(kUp), side * m_current.shoulderForward * influence) * clavicle;
			SetLocal(ioPose[clavicleIdx], newChest, moved);
			SetLocal(ioPose[bicepsIdx], moved, upperArm);
		};
		moveShoulder(m_arms.lClavicle, m_arms.lBiceps, -1.f);
		moveShoulder(m_arms.rClavicle, m_arms.rBiceps, 1.f);
	}
}
