#pragma once

// Decides from frame to frame whether the legs under a lightsaber cut are those of the clips or the planned ones of
// SaberLegs. The saber arena runs the same code.

#include "Animation/SaberLegs.h"

#include <cstdint>
#include <utility>

namespace OSF::Locomotion::Animation
{
	class SaberFootwork
	{
	public:
		struct Body
		{
			Math::Vec2 at{};
			float      heading = 0.0f;
			float      speedMps = 0.0f;
			float      dt = 0.0f;
			bool       canStep = false;  // It stands or runs on the ground, and the clips pose no more than its legs.
		};

		enum class End
		{
			kNone,
			kDone,
			kStrained,  // Something held the body back.
			kLeft,      // Nobody steers the body any more, or it left the ground.
		};
		enum class Begin
		{
			kNone,
			kCut,  // Into a cut and back into the stance.
			kRun,  // Out of it into a run.
		};

		explicit SaberFootwork(SaberLegs legs) noexcept : m_legs(std::move(legs)) {}

		// Before the clips of a frame are chosen. `steps` is empty while nobody steers cuts. Any end but kNone means that the
		// clips have to take over from the pose on screen.
		[[nodiscard]] End HandBack(const Body& body, const Movement::CutSteps* steps);

		// Once the pose of the frame is final.
		Begin Plan(const SaberLegs::Pose& shown, const Body& body, const Movement::CutSteps* steps);

		[[nodiscard]] SaberLegs&       Legs() noexcept { return m_legs; }
		[[nodiscard]] const SaberLegs& Legs() const noexcept { return m_legs; }

	private:
		static constexpr float kMovesMps = 0.5f;

		SaberLegs     m_legs;
		std::uint32_t m_cut = 0;  // The latest one seen.
	};
}
