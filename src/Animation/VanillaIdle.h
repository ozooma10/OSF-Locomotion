#pragma once

// Starfield's own standing idle over our legs.

#include "Animation/LowerBodyMask.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Gives our standing idle, and the clips that settle into it, the torso and arms Starfield is animating on the
	// live rig. The legs and hips stay ours, because vanilla stands with its feet elsewhere, and the torso faces the
	// way they do. The gaze stays ours too, in case vanilla turns the head.
	class VanillaIdle
	{
	public:
		// Lower-case joint names in pose order.
		void Bind(const std::vector<std::string>& names);

		// Eases in or out, so a settings change never pops. An entry blends the whole pose, so it starts settled.
		void Update(bool wanted, bool entering, float deltaTime) noexcept;
		[[nodiscard]] bool Active() const noexcept { return m_amount > 0.0f; }

		// How far a clip has settled. Our stops pitch the chest forward as the body halts and take another second or
		// two to stand up. The torso straightens through the braking instead, so the shoulders never dip and snap back.
		[[nodiscard]] static float Settled(float clipSec, float restSec) noexcept
		{
			return Math::Smoothstep(-0.9f, 0.4f, clipSec - restSec);
		}

		void Apply(std::vector<Math::PoseJoint>& ioPose, const std::vector<Math::PoseJoint>& vanilla,
			float settled = 1.0f) const noexcept;

		// Follows how much of the blended pose is Starfield's, without jumping when a clip is cut short.
		void Follow(float settledWeight, bool entering, float deltaTime) noexcept;
		[[nodiscard]] float Weight() const noexcept { return m_weight; }

	private:
		WaistBridgeIndices         m_waist{};
		std::array<int, 3>         m_head{ -1, -1, -1 };  // C_Neck, C_Neck1, C_Head
		std::vector<std::uint16_t> m_arms;
		bool                       m_bound = false;
		float                      m_amount = 0.0f;
		float                      m_weight = 0.0f;
	};
}
