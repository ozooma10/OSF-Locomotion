#include "Animation/VanillaIdle.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string_view>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		// How much of our own aim each neck bone keeps when the chest moves under it. The head keeps all of it.
		constexpr std::array kGazeShare{ 0.35f, 0.70f, 1.0f };

		void Ease(float& value, float goal, bool settle, float deltaTime, float halfLifeSec) noexcept
		{
			value = settle ? goal : value + (goal - value) * Math::ExpAlpha(std::clamp(deltaTime, 0.0f, 0.1f), halfLifeSec);
			if (std::abs(goal - value) < 1e-3f) value = goal;
		}
	}

	void VanillaIdle::Bind(const std::vector<std::string>& names)
	{
		const auto find = [&](std::string_view name) {
			const auto it = std::ranges::find(names, name);
			return it != names.end() ? static_cast<int>(it - names.begin()) : -1;
		};
		m_waist = {
			.com = find("com"),
			.hips = find("c_hips"),
			.waist = find("c_waist"),
			.spine0 = find("c_spine"),
			.spine1 = find("c_spine1"),
			.spine2 = find("c_spine2"),
			.chest = find("c_chest"),
		};
		m_head = { find("c_neck"), find("c_neck1"), find("c_head") };
		m_bound = m_waist.HasFullFourBoneSpine() && m_waist.hips >= 0 && std::ranges::none_of(m_head, [](int idx) { return idx < 0; });

		m_arms.clear();
		for (std::size_t i = 0; i < names.size(); ++i) {
			const auto& name = names[i];
			if (BlendTier(name) == 2 && !IsWaistBridgeBoneName(name) && !name.starts_with("c_neck") && name != "c_head") {
				m_arms.push_back(static_cast<std::uint16_t>(i));
			}
		}
	}

	void VanillaIdle::Update(bool wanted, bool entering, float deltaTime) noexcept
	{
		Ease(m_amount, wanted && m_bound ? 1.0f : 0.0f, entering, deltaTime, 0.10f);
	}

	void VanillaIdle::Follow(float settledWeight, bool entering, float deltaTime) noexcept
	{
		Ease(m_weight, std::clamp(settledWeight, 0.0f, 1.0f) * m_amount, entering, deltaTime, 0.04f);
	}

	void VanillaIdle::Apply(
		std::vector<Math::PoseJoint>& ioPose, const std::vector<Math::PoseJoint>& vanilla, float settled) const noexcept
	{
		const float amount = m_amount * settled;
		if (amount <= 0.0f || vanilla.size() != ioPose.size()) return;

		const std::array spine{ m_waist.spine0, m_waist.spine1, m_waist.spine2, m_waist.chest };
		const auto chestTurn = [&](float out[4]) {
			std::ranges::copy(ioPose[m_waist.com].rot, out);
			for (int idx : spine) Math::QuatMul(out, ioPose[idx].rot, out);
		};
		float oldChest[4];
		chestTurn(oldChest);
		float ownAim[3][4];
		const float* parent = oldChest;
		for (std::size_t i = 0; i < m_head.size(); ++i) {
			Math::QuatMul(parent, ioPose[m_head[i]].rot, ownAim[i]);
			parent = ownAim[i];
		}

		const std::array torso{ m_waist.spine0, m_waist.spine1, m_waist.spine2, m_waist.chest, m_waist.waist };
		std::array<Math::PoseJoint, torso.size()> ours{};
		for (std::size_t i = 0; i < torso.size(); ++i) {
			if (torso[i] >= 0) ours[i] = ioPose[torso[i]];
		}
		// Vanilla stands side on. Turn its torso to face the way our hips do, or the spine would twist.
		auto& com = ioPose[m_waist.com].rot;
		float ownCom[4], ownHips[4], vanillaHips[4], facing[4];
		std::ranges::copy(com, ownCom);
		Math::QuatMul(com, ioPose[m_waist.hips].rot, ownHips);
		Math::QuatMul(vanilla[m_waist.com].rot, vanilla[m_waist.hips].rot, vanillaHips);
		Math::QuatYawZ(-SignedTwistZRad(ownHips, vanillaHips), facing);
		Math::QuatMul(facing, com, com);
		ApplyUpperBodyPreservation(ioPose, vanilla, m_waist);
		std::ranges::copy(ownCom, com);
		for (std::size_t i = 0; i < torso.size(); ++i) {
			if (torso[i] >= 0) Math::QuatSlerp(ours[i].rot, ioPose[torso[i]].rot, amount, ioPose[torso[i]].rot);
		}
		for (auto idx : m_arms) Math::QuatSlerp(ioPose[idx].rot, vanilla[idx].rot, amount, ioPose[idx].rot);

		// Leave the head aimed where our clip aims it and spread the difference along the neck.
		float below[4], inverse[4], moved[4];
		chestTurn(below);
		Math::QuatConj(oldChest, inverse);
		Math::QuatMul(below, inverse, moved);
		for (std::size_t i = 0; i < m_head.size(); ++i) {
			float aim[4];
			Math::QuatMul(moved, ownAim[i], aim);
			Math::QuatSlerp(aim, ownAim[i], kGazeShare[i], aim);
			Math::QuatConj(below, inverse);
			Math::QuatMul(inverse, aim, ioPose[m_head[i]].rot);
			std::ranges::copy(aim, below);
		}
	}
}
