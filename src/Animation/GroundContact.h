#pragma once

// Engine-free rules for putting the selected pose on the ground: how far the body may trail the
// capsule, how much it leans, and how firmly each foot holds. PoseWarpingPass.cpp adds the terrain.
// The movement tests call the same functions, so they measure what the game shows.

#include "Animation/ClipSelection.h"
#include "Animation/FootLockIK.h"

namespace OSF::Locomotion::Animation
{
	struct GroundContactInput
	{
		const Config::FeelProfile& feelCfg;
		const AirborneStepResult&  airStep;
		RigMath::Vec3              capsulePos{};
		float                      headingRad = 0.0f;
		float                      deltaTime = 0.0f;
		float                      travelSlopeRad = 0.0f;  // Uphill is positive.
		bool                       isSneaking = false;
		bool                       combatMode = false;
		bool                       lowerBodyOnly = false;
		bool                       wearingSpacesuit = false;
	};

	// Smoothed braking of the grounded body, which the pelvis spring leans into.
	class BrakeTracker
	{
	public:
		void Reset() noexcept { *this = {}; }
		void Update(float speedMps, float deltaTime) noexcept;

		[[nodiscard]] float DecelMps2() const noexcept { return m_decelMps2; }

	private:
		float m_prevSpeedMps = 0.0f;
		float m_decelMps2 = 0.0f;
		bool  m_hasPrev = false;
	};

	// Let the displayed body trail the capsule where the clip's own travel differs from it.
	// Returns the offset in metres.
	float ApplyRootTranslation(
		ClipSelectionState&            state,
		const GroundContactInput&      in,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled) noexcept;

	// Share of the additive leans that suits the pose. Clips that lean by themselves take less.
	[[nodiscard]] float LeanWeight(
		const AirborneStepResult&      airStep,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled,
		float                          wallBrace = 0.0f) noexcept;

	// How much of the pose comes from clips made for a slope.
	struct SlopeClipWeights
	{
		float up = 0.0f;
		float down = 0.0f;
	};
	[[nodiscard]] SlopeClipWeights ComputeSlopeClipWeights(const ClipSelectionState& state, const Matching::ClipEntry& activeClip) noexcept;

	// Foot lock settings for a pose on the ground. The caller adds the terrain.
	[[nodiscard]] FootLockController::Config MakeFootLockConfig(
		const ClipSelectionState&      state,
		const GroundContactInput&      in,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled) noexcept;

	// Actor-local unit direction the stride is stretched along.
	[[nodiscard]] RigMath::Vec3 StrideDirection(
		const ClipSelectionState&      state,
		float                          headingRad,
		const Matching::QueryFeatures& query,
		float                          offsetRootCw) noexcept;

	[[nodiscard]] PelvisDynamicsInput MakePelvisInput(
		const GroundContactInput&      in,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     activeClip,
		const SampledFrame&            sampled,
		float                          brakeDecelMps2) noexcept;
}
