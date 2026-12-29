#pragma once

// Drives a light slash from the hips without taking the legs from the player. The hips turn and drop over legs that go on
// with their steps, and the clip hurries or waits a little so that the blade lands as a foot comes down.

#include "SaberPose.h"

#include "Animation/ClipSelection.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/TwoBoneLegIK.h"

#include <vector>

namespace OSF::Locomotion::Offline
{
	class SaberHips
	{
	public:
		SaberHips(const Animation::LegChainIndices& left, const Animation::LegChainIndices& right, const Animation::WaistBridgeIndices& waist)
			: m_left(left)
			, m_right(right)
			, m_waist(waist)
		{}

		// Moves the hips of `pose` the way of the slash and keeps its feet where they are. The chest goes where the clip has
		// it and `aimRad` further clockwise, as far as a waist can turn from the hips. Returns how far the hips leaned over.
		Vec2 Apply(std::vector<Math::PoseJoint>& pose, const SaberPose& slash, float speedMps, float aimRad, Vec2 lean);

	private:
		const Animation::LegChainIndices   m_left, m_right;
		const Animation::WaistBridgeIndices m_waist;
		std::vector<Math::PoseJoint>       m_chest;  // The pose that the waist leads to.
	};

	class SaberTempo
	{
	public:
		// How fast to play the rest of a windup. `left` is what the clip has until its hit.
		[[nodiscard]] float Pace(const Animation::ClipSelectionState& legs, float left, float dt);
		void Reset() noexcept { *this = {}; }

	private:
		bool  m_runs = false;
		float m_pace = 1.0f;
		float m_stepInSec = -1.0f;  // Until the step that the hit is meant for.
	};
}
