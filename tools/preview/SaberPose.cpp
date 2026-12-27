#include "SaberPose.h"

#include <cmath>

namespace OSF::Locomotion::Offline
{
	void SaberPose::Update(const std::vector<Math::PoseJoint>& body, const Math::PoseJoint& saber, const std::vector<SaberFight::Layer>& layers)
	{
		m_body = body;
		m_saber = saber;
		for (const auto& layer : layers) {
			m_moves.Sample(*layer.strike, layer.sec, m_sample);
			const float share = layer.Share();
			const auto blend = [&](Math::PoseJoint& joint, const Math::PoseJoint& to) {
				for (int axis = 0; axis < 3; ++axis) joint.pos[axis] = std::lerp(joint.pos[axis], to.pos[axis], share);
				Math::QuatSlerp(joint.rot, to.rot, share, joint.rot);
			};
			for (std::size_t i = 0; i < m_body.size(); ++i) {
				if (layer.strike->wholeBody || !m_isLeg[i]) blend(m_body[i], m_sample[i]);
			}
			blend(m_saber, m_sample.back());
		}
	}
}
