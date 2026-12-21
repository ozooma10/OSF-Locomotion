#pragma once

// OrientationWarper aligns the stride to actual travel and counter-rotates the spine.

#include "Matching/Inertializer.h"

#include <array>
#include <optional>
#include <vector>

namespace OSF::Locomotion::Animation
{
	struct SpineChainIndices
	{
		int com = -1;
		int hips = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && hips >= 0 && spine[0] >= 0;
		}
	};

	class OrientationWarper
	{
	public:
		struct Config
		{
			float minSpeedMps = 0.65f;          // fade orientation warp in smoothly above walk threshold
			float fullSpeedMps = 1.60f;         // full warp alpha above this speed
			float maxWarpRad = 0.44f;           // ~25 deg max subtle lower-body orientation warp (no sideways twist)
			float spineCounterFraction = 0.80f; // counter-rotate spine by 80% so chest/head stay facing target
			float interpHalfLifeSec = 0.085f;   // lower-body warp smoothing
		};

		void Reset() noexcept
		{
			m_warpAngleCw = 0.0f;
		}

		// Pure stateless target orientation-warp angle (CW rad) for a single clip slot.
		[[nodiscard]] static float ComputeTargetWarpCw(
			float         actualVelX,
			float         actualVelY,
			float         visualWorldHeading,
			float         clipLocalVelX,
			float         clipLocalVelY,
			float         enableWeight,
			const Config& cfg = {}) noexcept;

		// Advances a per-slot orientation-warp angle smoothly toward ComputeTargetWarpCw().
		static float StepWarpAngle(
			float&                ioWarpAngleCw,
			float                 actualVelX,
			float                 actualVelY,
			float                 visualWorldHeading,
			float                 clipLocalVelX,
			float                 clipLocalVelY,
			float                 enableWeight,
			float                 deltaTime,
			const Config&         cfg = {},
			std::optional<float>* hipWarpCw = nullptr,
			bool                  cameraSteering = false) noexcept;

		// Applies a known orientation-warp angle directly to COM + spine chain joints (shared by AoS & SoA paths).
		static void ApplyWarpAngleToChain(
			Matching::InertialPoseJoint&       ioCom,
			Matching::InertialPoseJoint* const ioSpines[],
			int                                spineCount,
			float                              warpAngleCw,
			const Config&                      cfg = {}) noexcept;

		static void ApplyWarpAngleToPose(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const SpineChainIndices&                  chain,
			float                                     warpAngleCw,
			const Config&                             cfg = {}) noexcept;

		// Computes and applies lower-body orientation warping + actor-space Z spine counter-rotation.
		float UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const SpineChainIndices&                  chain,
			float                                     actualVelX,
			float                                     actualVelY,
			float                                     visualWorldHeading,
			float                                     clipLocalVelX,
			float                                     clipLocalVelY,
			float                                     enableWeight,
			float                                     deltaTime,
			const Config&                             cfg = {}) noexcept;

		[[nodiscard]] float WarpAngleCw() const noexcept { return m_warpAngleCw; }

	private:
		float m_warpAngleCw = 0.0f;
	};
}
