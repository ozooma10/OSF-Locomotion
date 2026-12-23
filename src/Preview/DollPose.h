#pragma once

// Poses the character on the body preview page inside Starfield's own skeleton update.

#include "Preview/BodyControls.h"

namespace RE
{
	class BGSModelNode;
}

namespace OSF::Locomotion::Preview::DollPose
{
	struct Look
	{
		Motion              motion = Motion::kStand;
		Config::FeelProfile feel;
		bool                female = false;
		bool                spacesuit = false;
		float               bulk = 0.0f;
	};

	// Call each frame while the page shows this character, and Stop before the character is destroyed.
	void Show(RE::BGSModelNode* model, const Look& look);

	// Waits for a pose in progress, so the character is safe to destroy afterwards.
	void Stop() noexcept;

	// True once the character has moved since the last Stop.
	[[nodiscard]] bool Moving() noexcept;

	// Skeleton updates run on several threads. This only compares a pointer.
	[[nodiscard]] bool IsDoll(const RE::BGSModelNode* model) noexcept;

	// Writes the pose to use for this update.
	void Pose(RE::BGSModelNode* model) noexcept;
}
