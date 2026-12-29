#include "SaberPose.h"

#include "JointMath.h"

#include <algorithm>
#include <cmath>

namespace OSF::Locomotion::Offline
{
	void SaberPose::Update(const std::vector<Math::PoseJoint>& body, const Math::PoseJoint& saber, const std::vector<SaberFight::Layer>& layers, float inHand)
	{
		auto grip = Relative(Hand(body), saber);
		m_body = body;
		m_saber = saber;
		m_hips = {};
		std::copy_n(m_body[m_com].rot, 4, m_hips.com);
		for (const auto& layer : layers) {
			m_moves.Sample(*layer.strike, layer.sec, m_sample);
			const float share = layer.Share();
			const auto blend = [share](Math::PoseJoint& joint, const Math::PoseJoint& to) { Blend(joint, to, share); };
			const bool wholeBody = layer.strike->wholeBody;
			for (std::size_t i = 0; i < m_body.size(); ++i) {
				if (wholeBody || !m_isLeg[i]) blend(m_body[i], m_sample[i]);
			}
			blend(m_saber, m_sample.back());
			blend(grip, Relative(Hand(m_sample), m_sample.back()));

			const auto hips = layer.strike->HipsAt(layer.sec);
			m_hips.share = std::lerp(m_hips.share, wholeBody ? 0.0f : 1.0f, share);
			m_hips.turnRad = std::lerp(m_hips.turnRad, hips.turnRad, share);
			m_hips.sinkM = std::lerp(m_hips.sinkM, hips.sinkM, share);
			Math::QuatSlerp(m_hips.com, m_sample[m_com].rot, share, m_hips.com);
		}
		if (inHand > 0.0f) Blend(m_saber, Compose(Hand(m_body), grip), inHand);
	}

	Math::PoseJoint SaberPose::Hand(const std::vector<Math::PoseJoint>& pose) const noexcept
	{
		Math::PoseJoint hand;
		for (const int joint : m_arm) hand = Compose(hand, pose[static_cast<std::size_t>(joint)]);
		return hand;
	}
}
