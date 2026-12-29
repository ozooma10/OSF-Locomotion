#pragma once

#include "SaberFight.h"

#include <array>
#include <vector>

namespace OSF::Locomotion::Offline
{
	// How Genesis's animation graph poses the player: the slashes laid over the stance or the run. A light one leaves the
	// hips and the legs alone. What SaberHips may do with them is kept beside the pose.
	class SaberPose
	{
	public:
		struct Hips
		{
			float share = 0.0f;  // Of the light slashes in the pose.
			float com[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // Under their chest.
			float turnRad = 0.0f;
			float sinkM = 0.0f;
		};

		// `isLeg` marks the hips and the legs. `arm` leads from the chest to the hand with the saber.
		SaberPose(const SaberMoves& moves, std::vector<std::uint8_t> isLeg, int com, const std::array<int, 4>& arm)
			: m_moves(moves)
			, m_isLeg(std::move(isLeg))
			, m_com(static_cast<std::size_t>(com))
			, m_arm(arm)
		{}

		// The game blends the saber apart from the hand, and it can flip over when two slashes are far apart. `inHand` is
		// how much it stays in the hand instead.
		void Update(const std::vector<Math::PoseJoint>& body, const Math::PoseJoint& saber, const std::vector<SaberFight::Layer>& layers, float inHand);

		[[nodiscard]] const std::vector<Math::PoseJoint>& Joints() const noexcept { return m_body; }
		[[nodiscard]] const Math::PoseJoint& Saber() const noexcept { return m_saber; }
		[[nodiscard]] const Hips& SlashHips() const noexcept { return m_hips; }

	private:
		// From the chest.
		[[nodiscard]] Math::PoseJoint Hand(const std::vector<Math::PoseJoint>& pose) const noexcept;

		const SaberMoves&               m_moves;
		const std::vector<std::uint8_t> m_isLeg;
		const std::size_t               m_com;
		const std::array<int, 4>        m_arm;
		std::vector<Math::PoseJoint>    m_body;
		std::vector<Math::PoseJoint>    m_sample;
		Math::PoseJoint                 m_saber{};
		Hips                            m_hips{};
	};
}
