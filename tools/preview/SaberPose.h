#pragma once

#include "SaberFight.h"

#include <vector>

namespace OSF::Locomotion::Offline
{
	// How Genesis's animation graph poses the player: the slashes laid over the stance or the run. A light one leaves the
	// hips and the legs alone.
	class SaberPose
	{
	public:
		// `isLeg` marks the hips and the legs.
		SaberPose(const SaberMoves& moves, std::vector<std::uint8_t> isLeg)
			: m_moves(moves)
			, m_isLeg(std::move(isLeg))
		{}

		void Update(const std::vector<Math::PoseJoint>& body, const Math::PoseJoint& saber, const std::vector<SaberFight::Layer>& layers);

		[[nodiscard]] const std::vector<Math::PoseJoint>& Joints() const noexcept { return m_body; }
		[[nodiscard]] const Math::PoseJoint& Saber() const noexcept { return m_saber; }

	private:
		const SaberMoves&               m_moves;
		const std::vector<std::uint8_t> m_isLeg;
		std::vector<Math::PoseJoint>    m_body;
		std::vector<Math::PoseJoint>    m_sample;
		Math::PoseJoint                 m_saber{};
	};
}
