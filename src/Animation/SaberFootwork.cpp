#include "Animation/SaberFootwork.h"

namespace OSF::Locomotion::Animation
{
	SaberFootwork::End SaberFootwork::HandBack(const Body& body, const Movement::CutSteps* steps)
	{
		if (!m_legs.Active()) return End::kNone;
		const bool adrift = !steps && !m_legs.Leaves() && body.speedMps > kMovesMps;
		const auto end = !body.canStep || adrift ? End::kLeft : m_legs.Done() ? End::kDone : m_legs.Strained() ? End::kStrained : End::kNone;
		if (end != End::kNone) {
			m_legs.Release();
			return end;
		}
		if (steps && m_legs.Leaves()) {
			const auto on = steps->onward.After(m_legs.LeftSec());
			m_legs.Follow(on.at, on.velocity.Length() > 0.1f ? on.velocity.Heading() : body.heading);
		} else if (steps && steps->cut == m_cut && steps->plants && steps->hitSec >= 0.0f) {
			m_legs.Follow(steps->way.to, steps->facing);
		}
		return End::kNone;
	}

	SaberFootwork::Begin SaberFootwork::Plan(const SaberLegs::Pose& shown, const Body& body, const Movement::CutSteps* steps)
	{
		constexpr float kShortestSec = 0.10f;  // Of a plan until the hit.

		m_legs.Watch(shown, body.at, body.heading, body.dt);
		if (!body.canStep || !steps || !m_legs.Ready()) return Begin::kNone;
		const bool begins = std::exchange(m_cut, steps->cut) != steps->cut;
		const bool steppedIn = m_legs.Active() && !m_legs.Leaves(), beforeHit = steps->hitSec >= 0.0f;
		if (beforeHit && steps->plants) {
			// A run that turns into a stop in the middle of a cut still gets its steps.
			if (steps->hitSec < kShortestSec || (steppedIn && !begins)) return Begin::kNone;
			m_legs.Start(steps->way, steps->facing, steps->hitSec, steps->nextSec, steps->endSec);
			return Begin::kCut;
		}
		if (steppedIn && (beforeHit || (body.speedMps > kMovesMps && !steps->plants))) {
			m_legs.Leave(steps->onward);
			return Begin::kRun;
		}
		return Begin::kNone;
	}
}
