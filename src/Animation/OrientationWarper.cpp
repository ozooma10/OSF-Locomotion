#include "Animation/OrientationWarper.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace OSF::Locomotion::Animation
{
	float OrientationWarper::ComputeTargetWarpCw(
		float         actualVelX,
		float         actualVelY,
		float         visualWorldHeading,
		float         clipLocalVelX,
		float         clipLocalVelY,
		float         enableWeight,
		const Config& cfg) noexcept
	{
		if (enableWeight <= 0.01f) {
			return 0.0f;
		}
		const float speedSq = actualVelX * actualVelX + actualVelY * actualVelY;
		if (speedSq <= cfg.minSpeedMps * cfg.minSpeedMps) {
			return 0.0f;
		}
		if ((clipLocalVelX * clipLocalVelX + clipLocalVelY * clipLocalVelY) <= (0.06f * 0.06f)) {
			return 0.0f;
		}
		const float speed = std::sqrt(speedSq);
		const float speedAlpha = std::clamp(
			(speed - cfg.minSpeedMps) / std::max(0.05f, cfg.fullSpeedMps - cfg.minSpeedMps),
			0.0f, 1.0f);
		// Starfield CW heading of actual world velocity -> actor-local angle relative to visual facing.
		const float actualVelYaw = std::atan2(actualVelX, actualVelY);
		const float actualLocalCw = Math::WrapPi(actualVelYaw - visualWorldHeading);
		// Clip's authored travel direction in actor-local space (+X right, +Y forward => CW atan2(x, y)).
		const float clipLocalCw = std::atan2(clipLocalVelX, clipLocalVelY);
		const float rawErrCw = Math::WrapPi(actualLocalCw - clipLocalCw);

		// Fade out near exact +-180 deg opposing error so we never snap left/right across the seam.
		const float absErr = std::abs(rawErrCw);
		const float seamFade = (absErr > 2.2f)
			? std::clamp((Math::kPi - absErr) / (Math::kPi - 2.2f), 0.0f, 1.0f)
			: 1.0f;

		return std::clamp(rawErrCw, -cfg.maxWarpRad, cfg.maxWarpRad) *
		       speedAlpha * seamFade * std::clamp(enableWeight, 0.0f, 1.0f);
	}

	float OrientationWarper::StepWarpAngle(
		float&                ioWarpAngleCw,
		float                 actualVelX,
		float                 actualVelY,
		float                 visualWorldHeading,
		float                 clipLocalVelX,
		float                 clipLocalVelY,
		float                 enableWeight,
		float                 deltaTime,
		const Config&         cfg,
		std::optional<float>* hipWarpCw,
		bool                  cameraSteering) noexcept
	{
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		const float targetWarpCw = ComputeTargetWarpCw(
			actualVelX, actualVelY, visualWorldHeading,
			clipLocalVelX, clipLocalVelY, enableWeight, cfg);
		const float hipTarget = cameraSteering ? targetWarpCw : 0.0f;
		const float hipOld = hipWarpCw ? hipWarpCw->value_or(cameraSteering ? ioWarpAngleCw : 0.0f) : 0.0f;
		if (targetWarpCw == ioWarpAngleCw && (!hipWarpCw || (hipWarpCw->has_value() && hipOld == hipTarget))) {
			return ioWarpAngleCw;
		}
		const float alpha = 1.0f - std::exp(-Math::kLn2 * dt / std::max(0.01f, cfg.interpHalfLifeSec));
		if (hipWarpCw) {
			// Split the same filtered correction between the root and hips.
			// Initialize a new slot from its entry warp. Keep the split smooth
			// through camera release and an immediate switch to key steering.
			const float hip = hipOld + (hipTarget - hipOld) * alpha;
			*hipWarpCw = std::abs(hip) < 1e-4f ? 0.0f : hip;
		}
		ioWarpAngleCw += (targetWarpCw - ioWarpAngleCw) * alpha;
		if (std::abs(ioWarpAngleCw) < 1e-4f) {
			ioWarpAngleCw = 0.0f;
		}
		return ioWarpAngleCw;
	}

	void OrientationWarper::ApplyWarpAngleToChain(
		Matching::InertialPoseJoint&       ioCom,
		Matching::InertialPoseJoint* const ioSpines[],
		int                                spineCount,
		float                              warpAngleCw,
		const Config&                      cfg) noexcept
	{
		if (std::abs(warpAngleCw) < 1e-4f) {
			return;
		}

		// Snapshot pre-warp actor-space world rotations along COM -> C_Spine -> C_Spine1 -> C_Spine2 -> C_Chest.
		// CRITICAL (Starfield skeleton_female.rig): C_Spine's parent is COM, NOT C_Hips.
		// C_Hips is a sibling branch under COM with a 180-deg flipped bind pose pointing downward (-Z).
		float comW[4];
		for (int k = 0; k < 4; ++k) comW[k] = ioCom.rot[k];

		float oldSpineW[4][4]{};
		float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
		for (int i = 0; i < spineCount; ++i) {
			Math::QuatMul(curW, ioSpines[i]->rot, oldSpineW[i]);
			for (int k = 0; k < 4; ++k) curW[k] = oldSpineW[i][k];
		}

		// 1. Rotate COM (pelvis + legs) toward actual travel direction around actor +Z.
		//    Reuse half-angle sin/cos directly via double-angle identity for XY rotation (zero extra trig)
		//    and specialized pure-Z left quaternion multiply `(0, 0, sz, cw) * q`.
		const float warpCcw = -warpAngleCw;
		const float halfWarp = 0.5f * warpCcw;
		const float wz = std::sin(halfWarp);
		const float ww = std::cos(halfWarp);
		{
			const float c = ww * ww - wz * wz;
			const float s = 2.0f * ww * wz;
			const float x = ioCom.pos[0];
			const float y = ioCom.pos[1];
			ioCom.pos[0] = x * c - y * s;
			ioCom.pos[1] = x * s + y * c;
		}
		auto mulYawZLeft = [](float sz, float cw, const float q[4], float out[4]) noexcept {
			out[0] = cw * q[0] - sz * q[1];
			out[1] = cw * q[1] + sz * q[0];
			out[2] = cw * q[2] + sz * q[3];
			out[3] = cw * q[3] - sz * q[2];
		};
		float newComW[4];
		mulYawZLeft(wz, ww, comW, newComW);
		for (int k = 0; k < 4; ++k) ioCom.rot[k] = newComW[k];

		// 2. Counter-rotate spine chain evenly in actor-space +Z so upper torso & head stay facing forward.
		//    Step residual yaw incrementally via complex multiply (1 sin/cos for the entire chain instead of 4).
		if (spineCount <= 0) {
			return;
		}
		const float halfStep = -0.5f * warpCcw * (cfg.spineCounterFraction / static_cast<float>(spineCount));
		const float stepZ = std::sin(halfStep);
		const float stepW = std::cos(halfStep);
		float resZ = wz;
		float resW = ww;

		float newParentW[4]{ newComW[0], newComW[1], newComW[2], newComW[3] };
		for (int i = 0; i < spineCount; ++i) {
			const float nextZ = resZ * stepW + resW * stepZ;
			const float nextW = resW * stepW - resZ * stepZ;
			resZ = nextZ;
			resW = nextW;

			float desiredW[4];
			mulYawZLeft(resZ, resW, oldSpineW[i], desiredW);

			const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
			Math::QuatMul(invParent, desiredW, ioSpines[i]->rot);
			for (int k = 0; k < 4; ++k) newParentW[k] = desiredW[k];
		}
	}

	void OrientationWarper::ApplyWarpAngleToPose(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const SpineChainIndices&                  chain,
		float                                     warpAngleCw,
		const Config&                             cfg) noexcept
	{
		if (std::abs(warpAngleCw) < 1e-4f || !chain.Valid() ||
		    static_cast<std::size_t>(chain.com) >= ioPose.size()) {
			return;
		}
		Matching::InertialPoseJoint* spines[4]{};
		int spineCount = 0;
		for (int idx : chain.spine) {
			if (idx >= 0 && static_cast<std::size_t>(idx) < ioPose.size()) {
				spines[spineCount++] = &ioPose[static_cast<std::size_t>(idx)];
			}
		}
		ApplyWarpAngleToChain(ioPose[static_cast<std::size_t>(chain.com)], spines, spineCount, warpAngleCw, cfg);
	}

	float OrientationWarper::UpdateAndApply(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const SpineChainIndices&                  chain,
		float                                     actualVelX,
		float                                     actualVelY,
		float                                     visualWorldHeading,
		float                                     clipLocalVelX,
		float                                     clipLocalVelY,
		float                                     enableWeight,
		float                                     deltaTime,
		const Config&                             cfg) noexcept
	{
		const float w = StepWarpAngle(
			m_warpAngleCw, actualVelX, actualVelY, visualWorldHeading,
			clipLocalVelX, clipLocalVelY, enableWeight, deltaTime, cfg);
		ApplyWarpAngleToPose(ioPose, chain, w, cfg);
		return w;
	}
}
