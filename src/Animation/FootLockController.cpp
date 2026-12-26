#include "Animation/FootLockIK.h"

#include "Math/LocomotionMath.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace OSF::Locomotion::Animation
{
	namespace
	{
		void ShiftForward(LegFkSnapshot& fk, float shift) noexcept
		{
			fk.hipsPos.y += shift;
			fk.thighPos.y += shift;
			fk.calfPos.y += shift;
			fk.footPos.y += shift;
		}

		// Adds a turn about the ankle under the tilt that fits the sole to the ground.
		void TurnBoot(float yaw, float ioTilt[4]) noexcept
		{
			const float turn[4]{ 0.0f, 0.0f, std::sin(0.5f * yaw), std::cos(0.5f * yaw) };
			Math::QuatMul(ioTilt, turn, ioTilt);
		}

		void ReleaseHeading(float& offset, float& velocity, float deltaTime) noexcept
		{
			Math::DecayCriticallyDamped(offset, velocity, 0.06f, deltaTime);
			if (std::abs(offset) < 0.002f && std::abs(velocity) < 0.02f) offset = velocity = 0.0f;
		}
	}

	void FootLockController::ApplyAirborneRelease(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    left,
		const LegChainIndices&                    right,
		const RigMath::Transform&                 actorWorld,
		float                                     deltaTime) noexcept
	{
		const float dt = std::clamp(deltaTime, 0.0f, 0.1f);
		m_prevCapZ = actorWorld.pos.z;
		m_hasPrevCapZ = actorWorld.IsValid();
		const float decay = Math::ExpDecay(dt, 0.028f);
		const float footRotDecay = Math::ExpDecay(dt, 0.036f);
		m_restart.ready = false;
		m_restart.Fade(dt);
		m_walk.toeSide = -1;
		const float walkWeight = m_walk.Release(dt);
		m_strideScale += (1.0f - m_strideScale) * Math::ExpAlpha(dt, 0.040f);

		const bool needAny =
			m_restart.active ||
			walkWeight > 0.0f ||
			m_pelvisDrop > 1e-4f ||
			std::abs(m_pelvisDropVel) > 1e-3f ||
			m_pelvisLift > 1e-4f ||
			std::abs(m_pelvisLiftVel) > 1e-3f ||
			m_pelvisDyn.HasResidual() ||
			m_feet[0].locked || m_feet[1].locked ||
			m_feet[0].hasReleaseOffset || m_feet[1].hasReleaseOffset ||
			m_feet[0].pivotOffset != 0.f || m_feet[1].pivotOffset != 0.f ||
			m_feet[0].swingLift != 0.f || m_feet[1].swingLift != 0.f ||
			m_feet[0].headingOffset != 0.f || m_feet[1].headingOffset != 0.f ||
			m_feet[0].weight > 0.005f || m_feet[1].weight > 0.005f ||
			m_feet[0].terrain.HasResidual() || m_feet[1].terrain.HasResidual() ||
			std::abs(m_feet[0].toeBendRad) > 0.002f || std::abs(m_feet[1].toeBendRad) > 0.002f;
		if (!needAny) {
			m_pelvisDrop = 0.0f;
			m_pelvisDropVel = 0.0f;
			m_pelvisLift = 0.0f;
			m_pelvisLiftVel = 0.0f;
			m_uphillMove = 0.0f;
			m_pelvisDyn.Reset();
			for (auto& st : m_feet) {
				st.terrain.ResetToFlat();
				st.awaitingLift = false;
				st.softReleasePending = false;
				st.toeBendRad = 0.0f;
			}
			return;
		}

		const bool chainsValid = left.Valid() && right.Valid() && actorWorld.IsValid();
		const auto fks = chainsValid ? ComputeLegPairFk(ioPose, left, right) : std::array<LegFkSnapshot, 2>{};
		const LegChainIndices* chains[2]{ &left, &right };

		for (std::size_t i = 0; i < 2; ++i) {
			auto& st = m_feet[i];
			st.stopReturnDistance = 0.0f;
			if (st.locked && st.hasWorldPin && chainsValid) {
				auto pinLocal = RigMath::InversePoint(actorWorld, st.worldPin);
				pinLocal.y += st.rollForward;
				st.releaseLocalOffset = {
					std::clamp((pinLocal.x - fks[i].footPos.x) * st.weight, -0.25f, 0.25f),
					std::clamp((pinLocal.y - fks[i].footPos.y) * st.weight, -0.25f, 0.25f),
					0.0f,
				};
				st.hasReleaseOffset = (RigMath::LengthXY(st.releaseLocalOffset) > 0.002f);
			} else if (st.pivotOffset != 0.f) {
				st.releaseLocalOffset.y += st.pivotOffset;
				st.hasReleaseOffset = true;
			}
			st.pivotOffset = 0.f;
			st.hasPinYaw = false;
			ReleaseHeading(st.headingOffset, st.headingOffsetVel, dt);
			st.locked = false;
			st.hasWorldPin = false;
			st.softReleasePending = false;
			st.awaitingLift = false;
			st.releaseLocalVel = {};
			st.hasPrevToe = false;
			st.swingLift = st.swingLift > 0.0015f ? st.swingLift * decay : 0.f;
			st.swingLiftVel = 0.f;

			st.weight *= decay;
			if (st.weight < 0.005f) st.weight = 0.0f;
			st.toeBendRad *= footRotDecay;
			if (std::abs(st.toeBendRad) < 0.002f) st.toeBendRad = 0.0f;
			if (st.hasReleaseOffset) {
				st.releaseLocalOffset.x *= decay;
				st.releaseLocalOffset.y *= decay;
				st.releaseLocalOffset.z = 0.0f;
				if (RigMath::LengthXY(st.releaseLocalOffset) < 0.0015f) {
					st.releaseLocalOffset = {};
					st.hasReleaseOffset = false;
				}
			}
			st.terrain.DecayAirborne(dt, decay, footRotDecay);
		}

		Math::DecayCriticallyDamped(m_pelvisDrop, m_pelvisDropVel, 0.036f, dt);
		if (m_pelvisDrop < 0.001f && std::abs(m_pelvisDropVel) < 0.01f) {
			m_pelvisDrop = 0.0f;
			m_pelvisDropVel = 0.0f;
		}
		m_pelvisDrop = std::max(0.0f, m_pelvisDrop);

		Math::DecayCriticallyDamped(m_pelvisLift, m_pelvisLiftVel, 0.036f, dt);
		if (m_pelvisLift < 0.001f && std::abs(m_pelvisLiftVel) < 0.01f) {
			m_pelvisLift = 0.0f;
			m_pelvisLiftVel = 0.0f;
		}
		m_pelvisLift = std::max(0.0f, m_pelvisLift);
		m_uphillMove *= Math::ExpDecay(dt, 0.045f);
		if (m_uphillMove < 1e-3f) {
			m_uphillMove = 0.0f;
		}

		m_pelvisDyn.DecayAirborne(dt);

		if (!chainsValid) {
			return;
		}
		const float totalComShiftZ = (m_pelvisLift - m_pelvisDrop) + m_pelvisDyn.OffsetZ();
		const float forwardShift = m_walk.shift * walkWeight + m_restart.shift;
		ioPose[static_cast<std::size_t>(left.com)].pos[1] += forwardShift;
		if (std::abs(totalComShiftZ) > 1e-4f) {
			ioPose[static_cast<std::size_t>(left.com)].pos[2] += totalComShiftZ;
		}
		for (std::size_t i = 0; i < 2; ++i) {
			const auto& st = m_feet[i];
			const bool hasTilt = (st.terrain.terrainNormal.z < 0.9995f);
			const bool isTurned = st.headingOffset != 0.0f;
			const bool solveFoot = m_restart.active || walkWeight > 0.0f || st.hasReleaseOffset ||
			                       st.swingLift > 0.f || std::abs(st.terrain.terrainZ) > 0.0015f ||
			                       hasTilt || isTurned || (std::abs(totalComShiftZ) > 0.002f && st.weight > 0.05f);
			float finalFootRot[4]{ fks[i].footRot[0], fks[i].footRot[1], fks[i].footRot[2], fks[i].footRot[3] };
			if (solveFoot) {
				LegFkSnapshot fkPost = fks[i];
				ShiftForward(fkPost, forwardShift);
				if (walkWeight > 0.0f && m_walk.releaseSide == static_cast<int>(i))
					m_walk.BlendSole(fkPost.footRot, walkWeight);
				if (std::abs(totalComShiftZ) > 1e-4f) {
					fkPost.hipsPos.z += totalComShiftZ;
					fkPost.thighPos.z += totalComShiftZ;
					fkPost.calfPos.z += totalComShiftZ;
					fkPost.footPos.z += totalComShiftZ;
				}
				const RigMath::Vec3 tgt{
					fks[i].footPos.x + st.releaseLocalOffset.x,
					fks[i].footPos.y + st.releaseLocalOffset.y,
					fks[i].footPos.z + st.terrain.terrainZ + st.swingLift,
				};
				float ankleTiltQ[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				if (hasTilt) {
					RigMath::QuatFromVectors({ 0.0f, 0.0f, 1.0f }, st.terrain.terrainNormal, ankleTiltQ);
				}
				if (isTurned) TurnBoot(st.headingOffset, ankleTiltQ);
				SolveTwoBoneLeg(
					ioPose, *chains[i], tgt + m_walk.offset[i] * walkWeight + m_restart.offset[i], hasTilt || isTurned ? ankleTiltQ : nullptr, &fkPost,
					nullptr, finalFootRot);
			}
			if (std::abs(st.toeBendRad) > 0.002f && chains[i]->HasToe()) {
				ApplyToeBendActorSpace(ioPose, *chains[i], finalFootRot, st.terrain.terrainNormal, st.toeBendRad, &m_feet[i].lastToeHingeFootLocal);
			}
		}
	}

	FootLockController::DebugState FootLockController::Apply(
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    left,
		const LegChainIndices&                    right,
		const RigMath::Transform&                 actorWorld,
		const ApplyParams&                        params) noexcept
	{
		static constexpr Config kDefaultCfg{};
		static constexpr TerrainInput kDefaultTerrain{};
		static constexpr PelvisDynamicsInput kDefaultDyn{};
		const Config& cfg = params.cfg ? *params.cfg : kDefaultCfg;
		const TerrainInput& terrain = params.terrain ? *params.terrain : kDefaultTerrain;
		const PelvisDynamicsInput& dyn = params.dyn ? *params.dyn : kDefaultDyn;
		const float contactL = params.contactL;
		const float contactR = params.contactR;
		const float actualSpeedMps = params.actualSpeedMps;
		const float effectiveClipSpeedMps = params.effectiveClipSpeedMps;

		DebugState dbg{};
		if (!left.Valid() || !right.Valid() || !actorWorld.IsValid()) {
			m_walk = {};
			m_restart = {};
			return dbg;
		}
		const float dt = std::clamp(params.deltaTime, 0.0f, 0.1f);

		// Smooth stride warp ratio (compares actual capsule speed against clip speed * playRate).
		// Gated by effectiveClipSpeedMps (NOT actualSpeedMps) so low-speed A/D oscillation or
		// wall-blocked movement compresses stride cleanly instead of reverting to 1.00x full stride.
		float targetStride = 1.0f;
		if (effectiveClipSpeedMps > 0.55f) {
			const float clipBlend = std::clamp((effectiveClipSpeedMps - 0.55f) / 0.85f, 0.0f, 1.0f);
			const float rawRatio = std::clamp(actualSpeedMps / effectiveClipSpeedMps,
				cfg.minStrideScale, cfg.maxStrideScale);
			targetStride = 1.0f + (rawRatio - 1.0f) * clipBlend;
		}
		const float strideEase = std::min(1.0f, dt * 10.0f);
		m_strideScale += (targetStride - m_strideScale) * strideEase;
		m_shortSteps += ((cfg.shortSteps ? 1.0f : 0.0f) - m_shortSteps) * strideEase;

		// Normalize & smoothly track horizontal stride direction in actor-local space.
		RigMath::Vec3 targetDir = params.strideDirLocal;
		targetDir.z = 0.0f;
		const float dirLen = RigMath::LengthXY(targetDir);
		if (dirLen > 1e-4f) {
			targetDir.x /= dirLen;
			targetDir.y /= dirLen;
		} else {
			targetDir = { 0.0f, 1.0f, 0.0f };
		}
		const RigMath::Vec3 signedMoveDir = targetDir;
		if (!m_hasStrideDir) {
			m_strideDirLocal = targetDir;
			m_hasStrideDir = true;
		} else {
			if ((targetDir.x * m_strideDirLocal.x + targetDir.y * m_strideDirLocal.y) < 0.0f) {
				targetDir.x = -targetDir.x;
				targetDir.y = -targetDir.y;
			}
			if (std::abs(targetDir.x - m_strideDirLocal.x) > 1e-5f ||
			    std::abs(targetDir.y - m_strideDirLocal.y) > 1e-5f) {
				const float dirAlpha = Math::ExpAlpha(dt, 0.065f);
				m_strideDirLocal.x += (targetDir.x - m_strideDirLocal.x) * dirAlpha;
				m_strideDirLocal.y += (targetDir.y - m_strideDirLocal.y) * dirAlpha;
				const float smLen = RigMath::LengthXY(m_strideDirLocal);
				if (smLen > 1e-4f) {
					m_strideDirLocal.x /= smLen;
					m_strideDirLocal.y /= smLen;
				} else {
					m_strideDirLocal = targetDir;
				}
			} else {
				m_strideDirLocal = targetDir;
			}
		}
		const RigMath::Vec3 strideDir = m_strideDirLocal;
		const bool strideWarpActive = std::abs(m_strideScale - 1.0f) > 0.015f;

		// 1. Evaluate initial FK for both legs (reuse caller snapshots when provided).
		LegFkSnapshot fkL = params.preFkL ? *params.preFkL : ComputeLegFk(ioPose, left);
		LegFkSnapshot fkR = params.preFkR ? *params.preFkR : ComputeLegFk(ioPose, right);

		// 2. Smooth native Starfield terrain ground height & surface normal per foot.
		const float deltaCapZ = m_hasPrevCapZ ? (actorWorld.pos.z - m_prevCapZ) : 0.0f;
		const bool validCapZStep = m_hasPrevCapZ && (std::abs(deltaCapZ) < 0.50f);
		m_prevCapZ = actorWorld.pos.z;
		m_hasPrevCapZ = true;

		const TerrainFilterParams terrParams{
			.deltaTime = dt,
			.deltaCapZ = deltaCapZ,
			.validCapZStep = validCapZStep,
			.rapidDescentBlend = cfg.rapidDescentBlend,
			.maxWalkableDropOffM = cfg.maxWalkableDropOffM,
			.cliffDropOffFadeEndM = cfg.cliffDropOffFadeEndM,
			.maxTerrainFootOffsetM = cfg.maxTerrainFootOffsetM,
			.maxAnkleTiltRad = cfg.maxAnkleTiltRad,
			.actualSpeedMps = actualSpeedMps,
			.uphillMove = m_uphillMove,
			.clampAnkleFloor = cfg.clampAnkleFloor,
		};
		UpdateTerrainFootSample(m_feet[0].terrain, terrain.left, contactL, m_feet[0].weight, terrParams);
		UpdateTerrainFootSample(m_feet[1].terrain, terrain.right, contactR, m_feet[1].weight, terrParams);

		const float effSlopeW = std::clamp(cfg.slopeClipWeight, 0.0f, 1.0f);
		const bool hasTerrainZ =
			std::abs(m_feet[0].terrain.terrainZ) > 0.004f || std::abs(m_feet[1].terrain.terrainZ) > 0.004f ||
			(effSlopeW > 1e-3f);
		const bool hasTerrainTilt =
			m_feet[0].terrain.terrainNormal.z < 0.9995f || m_feet[1].terrain.terrainNormal.z < 0.9995f;
		const bool terrainActive = hasTerrainZ || hasTerrainTilt;

		// 3. Update each foot's world-space lock pin + terrain Z placement and compute desired local target.
		const auto toeOffset = [&](const LegChainIndices& leg, const LegFkSnapshot& fk) -> RigMath::Vec3 {
			if (!leg.HasToe() || static_cast<std::size_t>(leg.toe) >= ioPose.size()) return {};
			const auto& toe = ioPose[leg.toe];
			return RigMath::QuatRotate(fk.footRot, { toe.pos[0], toe.pos[1], toe.pos[2] });
		};
		const auto swingToeL = toeOffset(left, fkL);
		const auto swingToeR = toeOffset(right, fkR);
		const bool usesToes = !terrainActive &&
			(cfg.walkStop.rollToe || cfg.followToeRoll || cfg.pinForefoot || cfg.pivotToeClearance != 0.f);
		const auto toeL = usesToes ? swingToeL : RigMath::Vec3{};
		const auto toeR = usesToes ? swingToeR : RigMath::Vec3{};
		const FootTargetFrame targetFrame{
			.actorWorld = actorWorld,
			.cfg = cfg,
			.actualSpeedMps = actualSpeedMps,
			.deltaTime = dt,
			.effSlopeW = effSlopeW,
			.strideDirLocal = strideDir,
			.signedMoveDirLocal = signedMoveDir,
			.strideWarpActive = strideWarpActive,
		};
		auto [targetL, effWeightL, shouldSolveL] = UpdateFootTarget(0, fkL, contactL, toeL, targetFrame);
		auto [targetR, effWeightR, shouldSolveR] = UpdateFootTarget(1, fkR, contactR, toeR, targetFrame);

		if (!terrainActive) {
			auto adjustRecovery = [&](int i, RigMath::Vec3& target, bool& solve) {
				if (m_feet[i].locked || RigMath::LengthXY(cfg.recoveryOffset[i]) < 0.0001f) return;
				target = target + cfg.recoveryOffset[i];
				solve = true;
			};
			adjustRecovery(0, targetL, shouldSolveL);
			adjustRecovery(1, targetR, shouldSolveR);
		}

		// The walk pin spans three clips. Apply it after ordinary clip locks
		// and before the common reach, pelvis and knee constraints.
		const bool flat = effSlopeW < 0.01f && !hasTerrainTilt &&
			std::abs(m_feet[0].terrain.terrainZ) < 0.015f && std::abs(m_feet[1].terrain.terrainZ) < 0.015f;
		dbg.flatWallFloor = flat;
		const bool resume = flat && cfg.walkStop.resume;
		if (resume && m_restart.ready && RigMath::Dot(m_restart.forward, actorWorld.row1) >= 0.98f &&
		    RigMath::LengthXY(RigMath::InversePoint(actorWorld, m_restart.hipsStart)) < 0.55f) {
			m_restart.Begin(actorWorld, targetL, targetR, m_walk.shift);
			// Keep the existing heel rotation and vertical release. Horizontal
			// offsets now belong to the two independent first steps.
			m_walk.shift = 0.0f;
			for (auto& v : m_walk.offset) v.x = v.y = 0.0f;
		}
		float forwardShift = 0.0f;
		if (m_restart.active) {
			m_restart.Update(resume, actorWorld, dt, targetL, targetR, fkL.hipsPos,
				contactL, contactR, cfg.releaseThreshold, cfg.liftUnlockHeightZ);
			targetL = targetL + m_restart.offset[0];
			targetR = targetR + m_restart.offset[1];
			forwardShift = m_restart.shift;
			shouldSolveL = shouldSolveR = true;
		}
		if (m_walk.support >= 0 || m_walk.elapsed > 0.0f) {
			if (cfg.walkStop.hold && m_walk.support >= 0 && m_walk.elapsed == 0.0f) {
				const auto& leg = m_walk.support == 0 ? left : right;
				if (leg.HasToe() && static_cast<std::size_t>(leg.toe) < ioPose.size()) {
					const auto& toe = ioPose[leg.toe];
					m_walk.LevelSole({ toe.pos[0], toe.pos[1], toe.pos[2] });
				}
			}
			const float weight = m_walk.Update(cfg.walkStop, flat, actorWorld, dt,
				fkL, fkR, targetL, targetR, effWeightL, effWeightR);
			// The plant starts at the displayed ankle, so its height already includes any lift.
			if (m_walk.support >= 0) m_feet[m_walk.support].swingLift = m_feet[m_walk.support].swingLiftVel = 0.0f;
			if (weight > 0.0f) {
				forwardShift += m_walk.shift * weight;
				shouldSolveL = shouldSolveR = true;
			}
		}
		if (!cfg.walkStop.rollToe || !flat || m_restart.active || cfg.walkStop.resume) {
			m_walk.toeSide = -1;
		} else if (m_walk.toeSide >= 0) {
			const bool isLeft = m_walk.toeSide == 0;
			m_walk.RollToe(cfg.walkStop, actorWorld, isLeft ? toeL : toeR,
				isLeft ? targetL : targetR, isLeft ? targetR : targetL,
				isLeft ? shouldSolveL : shouldSolveR, isLeft ? shouldSolveR : shouldSolveL);
		}
		if (forwardShift != 0.0f) {
			ioPose[static_cast<std::size_t>(left.com)].pos[1] += forwardShift;
			ShiftForward(fkL, forwardShift);
			ShiftForward(fkR, forwardShift);
		}

		float effTerrainDeltaL = 0.0f;
		float effTerrainDeltaR = 0.0f;
		float proxL = 0.0f;
		float proxR = 0.0f;
		float ankleTiltQL[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		float ankleTiltQR[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
		bool  hasTiltL = false;
		bool  hasTiltR = false;

		// Project each foot along actor-local horizontal travel direction and resolve separate
		// uphill vs downhill Slope clip weights before terrain ankle alignment and pelvis height.
		const float fwdL = (fkL.footPos.x - fkL.hipsPos.x) * strideDir.x +
		                   (fkL.footPos.y - fkL.hipsPos.y) * strideDir.y;
		const float fwdR = (fkR.footPos.x - fkR.hipsPos.x) * strideDir.x +
		                   (fkR.footPos.y - fkR.hipsPos.y) * strideDir.y;
		const float sepXY = std::abs(fwdL - fwdR);
		const float frontTerrZ = (fwdL >= fwdR) ? m_feet[0].terrain.terrainZ : m_feet[1].terrain.terrainZ;
		const float rearTerrZ  = (fwdL >= fwdR) ? m_feet[1].terrain.terrainZ : m_feet[0].terrain.terrainZ;
		const float frontMinusRearTerrZ = frontTerrZ - rearTerrZ;

		// A flat clip can carry explicit slope weights, but contributes no inferred slope.
		float effUphillSlopeW = std::clamp(cfg.uphillSlopeClipWeight, 0.0f, 1.0f);
		float effDownhillSlopeW = std::clamp(cfg.downhillSlopeClipWeight, 0.0f, 1.0f);
		if (effSlopeW > 0.0f) {
			const float spread = Math::Smoothstep(0.06f, 0.18f, sepXY);
			const auto slopeWeight = [&](float angle, float height) {
				return std::max(Math::Smoothstep(0.06f, 0.16f, angle),
					Math::Smoothstep(0.04f, 0.14f, height) * spread);
			};
			effUphillSlopeW = std::max(effUphillSlopeW, effSlopeW * slopeWeight(cfg.travelSlopeRad, frontMinusRearTerrZ));
			const float remaining = std::max(0.0f, effSlopeW - effUphillSlopeW);
			effDownhillSlopeW = std::max(effDownhillSlopeW, remaining * slopeWeight(-cfg.travelSlopeRad, -frontMinusRearTerrZ));
		}

		auto applyTerrainToTarget = [&](
			std::size_t idx, const LegChainIndices& chain, const LegFkSnapshot& fk, float contact, float fwd,
			RigMath::Vec3& ioTarget, bool& ioShouldSolve,
			float& outDeltaZ, float& outProx, float outTiltQ[4], bool& outHasTilt) noexcept
		{
			outDeltaZ = 0.0f;
			const float c = std::clamp(contact, 0.0f, 1.0f);
			const float flatProx = std::max(c, std::clamp((0.26f - fk.footPos.z) / 0.14f, 0.0f, 1.0f));
			outProx = flatProx + (c - flatProx) * effSlopeW;
			outHasTilt = false;
			if (!terrainActive) return;

			constexpr float kSfAnkleZ = 0.1154f;
			const auto& terr = m_feet[idx].terrain;
			const float prox = outProx;

			const float uphillTrailFade = 1.0f - Math::Smoothstep(0.06f, 0.24f, -fwd);
			const float bakedSlopeRad = 0.26f * (effUphillSlopeW * uphillTrailFade) -
			                            0.49f * effDownhillSlopeW;
			const float touchdownProx = (effSlopeW > 1e-3f)
				? (1.0f - Math::Smoothstep(0.13f, 0.24f, fk.footPos.z - terr.terrainZ))
				: 0.0f;
			const float alignW = std::max(prox, touchdownProx * effSlopeW);
			if (alignW > 0.05f && (terr.terrainNormal.z < 0.9995f || std::abs(bakedSlopeRad) > 0.01f)) {
				const RigMath::Vec3 blendedLiveN = RigMath::Normalize({
					terr.terrainNormal.x * alignW,
					terr.terrainNormal.y * alignW,
					1.0f + (terr.terrainNormal.z - 1.0f) * alignW,
				}, { 0.0f, 0.0f, 1.0f });
				RigMath::Vec3 blendedBakedN{ 0.0f, 0.0f, 1.0f };
				if (std::abs(bakedSlopeRad) > 0.01f) {
					const float effBakedRad = bakedSlopeRad * alignW;
					const float sB = std::sin(effBakedRad);
					const float cB = std::cos(effBakedRad);
					blendedBakedN = RigMath::Normalize({
						-strideDir.x * sB,
						-strideDir.y * sB,
						cB,
					}, { 0.0f, 0.0f, 1.0f });
				}
				RigMath::QuatFromVectors(blendedBakedN, blendedLiveN, outTiltQ);
				if (std::abs(outTiltQ[3]) < 0.99995f) {
					outHasTilt = true;
					ioShouldSolve = true;
				}
			}

			const float stepZ = terr.terrainZ;
			const float swingClearPad = (1.0f - c) *
				Math::Smoothstep(0.01f, 0.16f, stepZ) *
				(1.0f - Math::Smoothstep(0.28f, 0.36f, stepZ)) * 0.035f;

			float flatDesiredZ = ioTarget.z;
			if (hasTerrainZ) {
				if (stepZ > 0.0f) {
					const float additiveZ = ioTarget.z + stepZ * flatProx;
					const float clearZ = std::min(ioTarget.z, kSfAnkleZ) + stepZ + swingClearPad;
					flatDesiredZ = std::max(additiveZ, clearZ);
				} else {
					const float zBlend = std::max(flatProx, 0.35f);
					flatDesiredZ = ioTarget.z + stepZ * zBlend;
				}
			}
			float slopeDesiredZ = ioTarget.z;
			if (effSlopeW > 1e-3f) {
				float soleAnkleZ = kSfAnkleZ;
				if (chain.HasToe() && static_cast<std::size_t>(chain.toe) < ioPose.size()) {
					float tiltedFootRot[4]{ fk.footRot[0], fk.footRot[1], fk.footRot[2], fk.footRot[3] };
					if (outHasTilt) {
						Math::QuatMul(outTiltQ, fk.footRot, tiltedFootRot);
					}
					const auto& jToe = ioPose[static_cast<std::size_t>(chain.toe)];
					const RigMath::Vec3 ballRel = RigMath::QuatRotate(
						tiltedFootRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
					const RigMath::Vec3 surfN = RigMath::Normalize(terr.terrainNormal, { 0.0f, 0.0f, 1.0f });
					const float ballPlaneDropZ = -RigMath::Dot(ballRel, surfN) / std::max(surfN.z, 0.55f);
					soleAnkleZ = std::max(kSfAnkleZ, std::clamp(ballPlaneDropZ + 0.018f, kSfAnkleZ, 0.215f));
				}
				const float livePlantZ = soleAnkleZ + stepZ;
				const float slopeSwingZ = std::clamp(ioTarget.z, livePlantZ + swingClearPad, livePlantZ + 0.22f);
				slopeDesiredZ = slopeSwingZ + (livePlantZ - slopeSwingZ) * terr.slopeContact;
				if (stepZ > 0.02f) {
					slopeDesiredZ = std::max(slopeDesiredZ, livePlantZ);
				}
			}
			const float desiredZ = flatDesiredZ + (slopeDesiredZ - flatDesiredZ) * effSlopeW;

			outDeltaZ = desiredZ - ioTarget.z;
			if (std::abs(outDeltaZ) > 0.002f) {
				ioTarget.z = desiredZ;
				ioShouldSolve = true;
			}
		};

		applyTerrainToTarget(0, left, fkL, contactL, fwdL, targetL, shouldSolveL, effTerrainDeltaL, proxL, ankleTiltQL, hasTiltL);
		applyTerrainToTarget(1, right, fkR, contactR, fwdR, targetR, shouldSolveR, effTerrainDeltaR, proxR, ankleTiltQR, hasTiltR);

		// 3b. Grounded ankle floor-clearance guard.
		const float minFloorZ = cfg.clampAnkleFloor ? 0.108f : cfg.minAnkleFloorZ;
		const float solidFloorL = m_feet[0].terrain.terrainZ;
		const float solidFloorR = m_feet[1].terrain.terrainZ;
		if (minFloorZ > 0.0f) {
			const auto pivotLift = [&](float weight, float toeZ, float ankleZ) {
				if (!flat || cfg.pivotToeClearance <= 0.f) return 0.f;
				const float free = 1.f - Math::Smoothstep(.35f, 1.f, weight);
				return std::max(0.f, std::lerp(ankleZ, cfg.pivotToeClearance - toeZ, free) - minFloorZ);
			};
			const float minZL = minFloorZ + solidFloorL + pivotLift(effWeightL, toeL.z, targetL.z - solidFloorL);
			const float minZR = minFloorZ + solidFloorR + pivotLift(effWeightR, toeR.z, targetR.z - solidFloorR);
			if (targetL.z < minZL) {
				targetL.z = minZL;
				shouldSolveL = true;
			}
			if (targetR.z < minZR) {
				targetR.z = minZR;
				shouldSolveR = true;
			}
		}

		const auto turnBoot = [&](std::size_t idx, const RigMath::Vec3& toe, float ioTilt[4], bool& ioHasTilt, bool& ioShouldSolve) {
			HoldHeading(idx, toe, actorWorld, cfg, dt);
			if (m_feet[idx].headingOffset == 0.0f) return;
			TurnBoot(m_feet[idx].headingOffset, ioTilt);
			ioHasTilt = ioShouldSolve = true;
		};
		turnBoot(0, swingToeL, ankleTiltQL, hasTiltL, shouldSolveL);
		turnBoot(1, swingToeR, ankleTiltQR, hasTiltR, shouldSolveR);

		// A carried plant and the first steps after it place both boots themselves.
		const bool placed = m_restart.active || m_walk.support >= 0 || m_walk.elapsed > 0.0f;
		const auto heldDown = [&](std::size_t idx, float weight) { return cfg.holdStance && !m_feet[idx].locked ? 0.0f : weight; };
		ClearMovingBoot(0, terrainActive || hasTiltL ? RigMath::QuatRotate(ankleTiltQL, swingToeL) : swingToeL, heldDown(0, effWeightL), !placed, targetFrame, targetL, shouldSolveL);
		ClearMovingBoot(1, terrainActive || hasTiltR ? RigMath::QuatRotate(ankleTiltQR, swingToeR) : swingToeR, heldDown(1, effWeightR), !placed, targetFrame, targetR, shouldSolveR);

		// 4. Unified pelvis vertical height (drop + uphill lift).
		const float footProxL = proxL;
		const float footProxR = proxR;

		const float moveW = Math::Smoothstep(0.35f, 1.05f, actualSpeedMps);
		const auto uphillWeight = [&] {
			if (cfg.isCrouching || moveW == 0.0f) return 0.0f;
			const float slopeEstUphillW = Math::Smoothstep(0.10f, 0.22f, cfg.travelSlopeRad);
			const float geomUphillW = Math::Smoothstep(0.05f, 0.16f, frontMinusRearTerrZ) *
			                          Math::Smoothstep(0.06f, 0.22f, sepXY);
			const float maxFootTerrZ = std::max(m_feet[0].terrain.terrainZ, m_feet[1].terrain.terrainZ);
			const float minFootTerrZ = std::min(m_feet[0].terrain.terrainZ, m_feet[1].terrain.terrainZ);
			const float highTreadUphillW = (cfg.travelSlopeRad >= -0.06f && frontMinusRearTerrZ >= -0.04f)
				? (Math::Smoothstep(0.04f, 0.14f, maxFootTerrZ) *
				   Math::Smoothstep(-0.02f, 0.06f, maxFootTerrZ + minFootTerrZ))
				: 0.0f;
			return moveW * std::max({ effUphillSlopeW, slopeEstUphillW, geomUphillW, highTreadUphillW });
		};
		const float rawUphillMove = uphillWeight();
		if (rawUphillMove != m_uphillMove) {
			const float uphillHl = (rawUphillMove >= m_uphillMove) ? 0.035f : 0.160f;
			m_uphillMove += (rawUphillMove - m_uphillMove) * Math::ExpAlpha(dt, uphillHl);
			if (m_uphillMove < 1e-3f && rawUphillMove < 1e-3f) {
				m_uphillMove = 0.0f;
			}
		}

		const float avgLegReach = 0.5f * ((fkL.upperLen + fkL.lowerLen) + (fkR.upperLen + fkR.lowerLen));
		const float rigScale = (avgLegReach > 0.20f) ? std::clamp(avgLegReach / 0.835f, 0.70f, 1.35f) : 1.0f;
		const float maxUphillLiftM = 0.135f * rigScale;
		float desiredPelvisLift = 0.0f;
		if (!cfg.isCrouching && (m_uphillMove > 1e-3f || effUphillSlopeW > 1e-3f)) {
			const float uprightRefZ = 1.032f * rigScale;
			const float crouchDeficit = std::clamp(uprightRefZ - fkL.hipsPos.z, 0.0f, 0.24f * rigScale);
			const float slopeRestoreLift = std::clamp(
				crouchDeficit * 0.65f, 0.042f * rigScale, 0.125f * rigScale) * effUphillSlopeW;
			const float tanUp = std::tan(std::clamp(cfg.travelSlopeRad, 0.0f, 0.65f));
			const float lagL = m_feet[0].terrain.terrainZ - std::max(0.0f, fwdL) * tanUp;
			const float lagR = m_feet[1].terrain.terrainZ - std::max(0.0f, fwdR) * tanUp;
			const float wL = Math::Smoothstep(0.10f, 0.70f, footProxL);
			const float wR = Math::Smoothstep(0.10f, 0.70f, footProxR);
			const float wSum = wL + wR;
			float supportLagZ = 0.0f;
			if (wSum > 1e-3f) {
				const float wBoth = wL * wR;
				const float avgLag = (lagL * wL + lagR * wR) / wSum;
				const float minLag = std::min(lagL, lagR);
				supportLagZ = avgLag + (minLag - avgLag) * wBoth;
			}
			const float highTreadLift = (supportLagZ > 0.025f)
				? std::min((supportLagZ - 0.025f) * 0.55f, 0.045f * rigScale) * m_uphillMove
				: 0.0f;
			desiredPelvisLift = std::min(slopeRestoreLift + highTreadLift, maxUphillLiftM);
		}

		// Uphill trailing-foot push-off heel lift.
		auto applyUphillHeelLift = [&](
			std::size_t idx, const LegFkSnapshot& fk, float fwd, float prox,
			RigMath::Vec3& ioTarget, bool& ioShouldSolve) noexcept
		{
			if (m_uphillMove <= 1e-3f) return;
			const auto& terr = m_feet[idx].terrain;
			const float trailW = m_uphillMove *
				Math::Smoothstep(-0.08f, 0.12f, -fwd) *
				Math::Smoothstep(0.015f, 0.08f, -terr.terrainZ) *
				Math::Smoothstep(0.05f, 0.35f, prox);
			if (trailW <= 1e-3f) return;

			const float legReach = fk.upperLen + fk.lowerLen;
			if (legReach <= 0.20f) return;
			const RigMath::Vec3 uprightThigh{
				fk.thighPos.x,
				fk.thighPos.y,
				fk.thighPos.z + desiredPelvisLift,
			};
			const float dist = RigMath::Length(ioTarget - uprightThigh);
			const float softReach = legReach * 0.940f;
			if (dist <= softReach) return;

			const float dx = ioTarget.x - uprightThigh.x;
			const float dy = ioTarget.y - uprightThigh.y;
			const float dz = uprightThigh.z - ioTarget.z;
			const float targetDz = std::sqrt(std::max(0.0f, softReach * softReach - (dx * dx + dy * dy)));
			const float neededLift = std::max(0.0f, dz - targetDz);
			const float heelLift = std::min(neededLift * 0.95f, 0.145f * rigScale) * trailW;
			if (heelLift <= 0.002f) return;

			ioTarget.z += heelLift;
			ioShouldSolve = true;
		};
		applyUphillHeelLift(0, fkL, fwdL, footProxL, targetL, shouldSolveL);
		applyUphillHeelLift(1, fkR, fwdR, footProxR, targetR, shouldSolveR);

		float targetPelvisLift = desiredPelvisLift;
		if (targetPelvisLift > 1e-4f) {
			auto boundLiftByLeg = [&](const LegFkSnapshot& fk, const RigMath::Vec3& tgt, float prox) noexcept {
				const float legReach = fk.upperLen + fk.lowerLen;
				if (prox <= 0.05f || legReach <= 0.20f) return;
				const float maxR = legReach * 0.945f;
				const float dx = tgt.x - fk.thighPos.x;
				const float dy = tgt.y - fk.thighPos.y;
				const float maxDz = std::sqrt(std::max(0.0f, maxR * maxR - (dx * dx + dy * dy)));
				const float curDz = fk.thighPos.z - tgt.z;
				const float availLift = std::max(0.0f, maxDz - curDz);
				const float legCap = maxUphillLiftM + (availLift - maxUphillLiftM) * prox;
				targetPelvisLift = std::min(targetPelvisLift, std::max(0.0f, legCap));
			};
			boundLiftByLeg(fkL, targetL, footProxL);
			boundLiftByLeg(fkR, targetR, footProxR);
		}
		// Feet that land closer together let the hips ride higher. Otherwise short steps walk on bent knees.
		constexpr float kShortStepLiftM = 0.10f;
		targetPelvisLift = std::max(targetPelvisLift,
			kShortStepLiftM * rigScale * m_shortSteps * std::max(0.0f, 1.0f - m_strideScale));
		Math::ApproachCriticallyDamped(m_pelvisLift, m_pelvisLiftVel, targetPelvisLift, 0.070f, dt);
		m_pelvisLift = std::clamp(m_pelvisLift, 0.0f, maxUphillLiftM);

		float terrainNeededDrop = 0.0f;
		if (hasTerrainZ) {
			const float effDownL = (effTerrainDeltaL * footProxL) * (1.0f - effSlopeW) +
			                       (m_feet[0].terrain.terrainZ * proxL) * effSlopeW;
			const float effDownR = (effTerrainDeltaR * footProxR) * (1.0f - effSlopeW) +
			                       (m_feet[1].terrain.terrainZ * proxR) * effSlopeW;
			const float minFootDelta = std::min(effDownL, effDownR);
			if (minFootDelta < -0.004f) {
				const float slopeDropScale = (1.0f - 0.65f * effSlopeW) * (1.0f - m_uphillMove);
				terrainNeededDrop = std::min(-minFootDelta * slopeDropScale, cfg.maxTerrainPelvisDropM);
			}
		}
		float reachDrop = 0.0f;
		const float longStep = Math::Smoothstep(1.05f, 1.10f, m_strideScale);
		const bool braking = dyn.isStopping || dyn.inReversalBrake || cfg.stopSupport >= 0;
		const float walking = braking ? 0.0f : moveW * (1.0f - Math::Smoothstep(1.80f, 2.75f, actualSpeedMps));
		const auto measureDrop = [&](const LegFkSnapshot& fk, const RigMath::Vec3& target,
		                             float weight, float terrainDelta, bool solve) {
			const float support = std::max({ weight, std::abs(terrainDelta) > 0.002f ? 1.0f : 0.0f, solve ? longStep : 0.0f });
			if (support <= 0.01f) return;
			const float reach = fk.upperLen + fk.lowerLen;
			const float dist = RigMath::Length(target - fk.thighPos);
			const float trailing = Math::Smoothstep(0.10f, 0.30f, fk.thighPos.y - target.y);
			const float bentReach = reach * (0.940f - 0.025f * trailing * longStep);
			// The clip can only raise this limit. Only walking can use that extra reach.
			if (dist <= bentReach) return;
			float softLimit = bentReach;
			if (walking > 0.0f) {
				const float clipReach = RigMath::Length(fk.footPos - fk.thighPos);
				const float moved = Math::Smoothstep(0.04f, 0.10f, RigMath::Length(target - fk.footPos));
				const float bent = std::max({ longStep, moved, effSlopeW, 1.0f - walking });
				softLimit = std::max(bentReach, std::lerp(clipReach, bentReach, bent));
			}
			if (dist > softLimit) {
				reachDrop = std::max(reachDrop, (dist - softLimit) * support);
			}
		};
		measureDrop(fkL, targetL, effWeightL, effTerrainDeltaL, shouldSolveL);
		measureDrop(fkR, targetR, effWeightR, effTerrainDeltaR, shouldSolveR);
		const float absMaxPelvisDrop = std::max(cfg.maxPelvisDropM, cfg.maxTerrainPelvisDropM);
		const float baseReachCap = std::lerp(cfg.maxPelvisDropM, 0.075f, m_uphillMove);
		const float maxReachDrop = std::min(
			absMaxPelvisDrop,
			baseReachCap + terrainNeededDrop);
		float maxAnatomicalDrop = absMaxPelvisDrop;
		{
			const float minAnatFloor = cfg.isCrouching ? 0.0f : cfg.maxPelvisDropM;
			const float crouchFrac = cfg.isCrouching ? 0.34f : 0.60f;
			const float crouchPad = cfg.isCrouching ? 0.14f : 0.26f;
			const float legReachL = fkL.upperLen + fkL.lowerLen;
			const float legReachR = fkR.upperLen + fkR.lowerLen;
			if (footProxL > 0.05f && legReachL > 0.20f) {
				const float minLenL = std::max(std::abs(fkL.upperLen - fkL.lowerLen) + crouchPad, legReachL * crouchFrac);
				const float availL = std::max(0.0f, (fkL.thighPos.z - targetL.z) - minLenL);
				const float limL = absMaxPelvisDrop + (availL - absMaxPelvisDrop) * footProxL;
				maxAnatomicalDrop = std::min(maxAnatomicalDrop, std::max(minAnatFloor, limL));
			}
			if (footProxR > 0.05f && legReachR > 0.20f) {
				const float minLenR = std::max(std::abs(fkR.upperLen - fkR.lowerLen) + crouchPad, legReachR * crouchFrac);
				const float availR = std::max(0.0f, (fkR.thighPos.z - targetR.z) - minLenR);
				const float limR = absMaxPelvisDrop + (availR - absMaxPelvisDrop) * footProxR;
				maxAnatomicalDrop = std::min(maxAnatomicalDrop, std::max(minAnatFloor, limR));
			}
		}
		const float clampedDrop = std::min(
			maxAnatomicalDrop,
			std::max(terrainNeededDrop, std::min(reachDrop, maxReachDrop)));
		float dropHalfLife = 0.060f;
		if (terrainNeededDrop > 0.004f || m_pelvisDrop > 0.004f) {
			if (clampedDrop >= m_pelvisDrop) {
				dropHalfLife = (terrainNeededDrop > 0.004f) ? 0.048f : 0.060f;
			} else {
				const float moveSmooth = Math::Smoothstep(1.2f, 3.2f, actualSpeedMps);
				dropHalfLife = 0.048f + 0.028f * moveSmooth;
			}
		}
		if (clampedDrop > m_pelvisDrop && terrainNeededDrop <= 0.004f) {
			dropHalfLife = std::lerp(dropHalfLife, 0.038f, longStep);
		}
		Math::ApproachCriticallyDamped(m_pelvisDrop, m_pelvisDropVel, clampedDrop, dropHalfLife, dt);
		m_pelvisDrop = std::clamp(m_pelvisDrop, 0.0f, absMaxPelvisDrop);

		// 4b. Secondary Pelvis Impact Dynamics Spring.
		const float appliedDynZ = m_pelvisDyn.Update(dyn, PelvisDynamicsFrame{
			.contactL = contactL,
			.contactR = contactR,
			.actualSpeedMps = actualSpeedMps,
			.deltaTime = dt,
			.pelvisDynamicsScale = cfg.pelvisDynamicsScale,
			.maxDynamicPelvisDipM = cfg.maxDynamicPelvisDipM,
			.pelvisDrop = m_pelvisDrop,
			.pelvisLift = m_pelvisLift,
			.uphillMove = m_uphillMove,
			.fkL = fkL,
			.fkR = fkR,
			.targetL = targetL,
			.targetR = targetR,
			.groundProxL = footProxL,
			.groundProxR = footProxR,
		});

		const float totalComShiftZ = (m_pelvisLift - m_pelvisDrop) + appliedDynZ;
		const float absComShiftZ = std::abs(totalComShiftZ);
		if (absComShiftZ > 1e-4f) {
			ioPose[static_cast<std::size_t>(left.com)].pos[2] += totalComShiftZ;
			auto bridgeFootForComShift = [&](
				std::size_t idx, float prox, float lockW, float solidFloorZ,
				RigMath::Vec3& ioTarget, bool& ioShouldSolve) noexcept
			{
				const float stTerrZ = std::max(m_feet[idx].terrain.terrainZ, solidFloorZ);
				const float riserAnchor = (stTerrZ > 0.01f)
					? Math::Smoothstep(0.01f, 0.06f, stTerrZ)
					: 0.0f;
				const float slopeLiftAnchor = (totalComShiftZ > 0.0f) ? effSlopeW : 0.0f;
				const float anchor = std::clamp(std::max({ prox, lockW, riserAnchor, slopeLiftAnchor }), 0.0f, 1.0f);
				if (ioShouldSolve) {
					ioTarget.z += totalComShiftZ * (1.0f - anchor);
				} else if (absComShiftZ > 0.0015f && anchor > 0.01f) {
					ioTarget.z += totalComShiftZ * (1.0f - anchor);
					ioShouldSolve = true;
				}
				if (minFloorZ > 0.0f && ioShouldSolve && anchor > 0.05f) {
					const float minZ = minFloorZ + solidFloorZ;
					if (ioTarget.z < minZ) {
						ioTarget.z = minZ;
					}
				}
			};
			bridgeFootForComShift(0, footProxL, effWeightL, solidFloorL, targetL, shouldSolveL);
			bridgeFootForComShift(1, footProxR, effWeightR, solidFloorR, targetR, shouldSolveR);
		}

		// 5. Solve analytical 2-bone leg IK in one unified pass.
		RigMath::Vec3 finalFootPosL = fkL.footPos;
		RigMath::Vec3 finalFootPosR = fkR.footPos;
		if (absComShiftZ > 1e-4f) {
			finalFootPosL.z += totalComShiftZ;
			finalFootPosR.z += totalComShiftZ;
		}
		float finalFootRotL[4]{ fkL.footRot[0], fkL.footRot[1], fkL.footRot[2], fkL.footRot[3] };
		float finalFootRotR[4]{ fkR.footRot[0], fkR.footRot[1], fkR.footRot[2], fkR.footRot[3] };

		// The working snapshots are private to this solve. Keep hipsPos at its
		// original height for the restart anchor below. IK uses thigh, calf and ankle.
		const auto solveLeg = [&](LegFkSnapshot& fk, const LegChainIndices& chain, const RigMath::Vec3& target,
		                          const float* tilt, RigMath::Vec3& pos, float rot[4]) {
			if (absComShiftZ > 1e-4f) {
				fk.thighPos.z += totalComShiftZ;
				fk.calfPos.z += totalComShiftZ;
				fk.footPos.z += totalComShiftZ;
			}
			SolveTwoBoneLeg(ioPose, chain, target, tilt, &fk, &pos, rot);
		};
		if (shouldSolveL) solveLeg(fkL, left, targetL, hasTiltL ? ankleTiltQL : nullptr, finalFootPosL, finalFootRotL);
		if (shouldSolveR) solveLeg(fkR, right, targetR, hasTiltR ? ankleTiltQR : nullptr, finalFootPosR, finalFootRotR);

		// 6. Slope & Push-Off Toe Articulation.
		const float toeDegL = UpdateAndApplyToeArticulation(
			0, ioPose, left, finalFootPosL, finalFootRotL, contactL, actualSpeedMps, dt, cfg);
		const float toeDegR = UpdateAndApplyToeArticulation(
			1, ioPose, right, finalFootPosR, finalFootRotR, contactR, actualSpeedMps, dt, cfg);

		dbg.lockWeightL = effWeightL;
		dbg.lockWeightR = effWeightR;
		dbg.strideScale = m_strideScale;
		dbg.pelvisDrop = m_pelvisDrop;
		dbg.pelvisLift = m_pelvisLift;
		dbg.pelvisDynZ = appliedDynZ;
		dbg.terrainOffL = effTerrainDeltaL;
		dbg.terrainOffR = effTerrainDeltaR;
		dbg.toeBendDegL = toeDegL;
		dbg.toeBendDegR = toeDegR;
		dbg.lockedL = m_feet[0].locked || (m_walk.support == 0 && m_walk.elapsed > 0.0f && m_walk.pinWeight == 1.0f);
		dbg.lockedR = m_feet[1].locked || (m_walk.support == 1 && m_walk.elapsed > 0.0f && m_walk.pinWeight == 1.0f);
		// A player can resume just before the clip's double-contact flag.
		// Use the solved stance, including an early landing during the blend.
		const bool low = std::min(finalFootPosL.z, finalFootPosR.z) <= 0.145f;
		const bool gathered = cfg.walkStop.framesLeft >= 0.0f &&
			((cfg.walkStop.framesLeft <= 6.0f && low) ||
			 (std::max(finalFootPosL.z, finalFootPosR.z) <= 0.145f && std::abs(finalFootPosL.y - finalFootPosR.y) <= 0.075f));
		m_restart.ready = flat && !m_restart.active && (gathered || (cfg.walkStop.jogRecovery && low));
		if (m_restart.ready) {
			m_restart.forward = actorWorld.row1;
			m_restart.anchor[0] = RigMath::TransformPoint(actorWorld, finalFootPosL);
			m_restart.anchor[1] = RigMath::TransformPoint(actorWorld, finalFootPosR);
			auto hips = fkL.hipsPos;
			hips.y -= forwardShift;
			m_restart.hipsStart = RigMath::TransformPoint(actorWorld, hips);
		}
		if (flat && (cfg.walkStop.track || cfg.walkStop.landingSide >= 0) && m_walk.elapsed == 0.0f) {
			if (cfg.walkStop.rollToe && cfg.walkStop.resume && !m_restart.active)
				m_walk.TrackToe(actorWorld, finalFootPosL, finalFootPosR, toeL, toeR);
			m_walk.Track(actorWorld, finalFootPosL, finalFootPosR, dt, cfg.walkStop.landingSide, actualSpeedMps);
			if (m_walk.support >= 0) {
				std::copy_n(m_walk.support == 0 ? finalFootRotL : finalFootRotR, 4, m_walk.heel);
				std::copy_n(m_walk.heel, 4, m_walk.sole);
			}
		} else {
			m_walk.previousSide = -1;
		}
		return dbg;
	}

	float FootLockController::UpdateAndApplyToeArticulation(
		std::size_t                               idx,
		std::vector<Matching::InertialPoseJoint>& ioPose,
		const LegChainIndices&                    chain,
		const RigMath::Vec3&                      footPos,
		const float                               footWRot[4],
		float                                     contact,
		float                                     actualSpeedMps,
		float                                     deltaTime,
		const Config&                             cfg) noexcept
	{
		auto& st = m_feet[idx];
		if (!chain.HasToe() || static_cast<std::size_t>(chain.toe) >= ioPose.size()) {
			st.toeBendRad = 0.0f;
			return 0.0f;
		}

		auto& jToe = ioPose[static_cast<std::size_t>(chain.toe)];
		std::optional<ToeOrientation> toe;
		float targetBendRad = 0.0f;
		// Stationary kneeling Crouch_Idle_Loop rests its trailing knee & toes naturally on the floor;
		// skip aggressive push-off/tip-clearance curling while crouched and still.
		const bool stationaryCrouchIdle = cfg.isCrouching && (actualSpeedMps < 0.25f);
		if (cfg.enableToeArticulation && !stationaryCrouchIdle) {
			constexpr float kSfAnkleZ = 0.1154f;
			constexpr float kToeLenM = 0.105f;          // Starfield boot forefoot length (ball -> toe tip)
			constexpr float kMinTipClearanceM = 0.0115f;// floor sole thickness margin (leaves flat Idle 0.00 deg untouched)
			constexpr float kNeutralSolePitch = -0.066f;// ~-3.8 deg Starfield bind sole angle
			constexpr float kPushOffTangentPitch = -0.035f; // ~-2.0 deg flush surface tangent during push-off roll

			const RigMath::Vec3 toePos = footPos + RigMath::QuatRotate(
				footWRot, { jToe.pos[0], jToe.pos[1], jToe.pos[2] });
			const RigMath::Vec3 nrm =
				(st.terrain.terrainNormal.x == 0.0f && st.terrain.terrainNormal.y == 0.0f &&
				 st.terrain.terrainNormal.z >= 0.99999f)
					? RigMath::Vec3{ 0.0f, 0.0f, 1.0f }
					: RigMath::Normalize(st.terrain.terrainNormal, { 0.0f, 0.0f, 1.0f });
			const RigMath::Vec3 planeOrigin{ footPos.x, footPos.y, st.terrain.terrainZ };
			const float ballClearance = RigMath::Dot(toePos - planeOrigin, nrm);
			const float nearGround = 1.0f - Math::Smoothstep(0.055f, 0.115f, ballClearance);
			if (nearGround > 1e-3f) {
				const float ankleHeight = RigMath::Dot(footPos - planeOrigin, nrm);
				const float heelLift = ankleHeight - kSfAnkleZ;

				toe.emplace(footWRot, jToe.rot);
				const float sinCur = std::clamp(RigMath::Dot(toe->forward, nrm), -0.999f, 0.999f);
				const float minTipSin = std::clamp((kMinTipClearanceM - ballClearance) / kToeLenM, -0.95f, 0.15f);
				constexpr float kSinPushOffTangentPitch = -0.034992855f; // sin(-0.035f)
				constexpr float kSinDownhillPitchThresh = 0.059964006f;  // sin(0.06f)

				const bool needTipClamp = (sinCur < minTipSin);
				const bool needRoll = (heelLift > 0.008f && ballClearance < 0.068f && sinCur < kSinPushOffTangentPitch);
				const bool needDownhill = (nrm.z < 0.992f && contact >= 0.45f && ballClearance < 0.042f && sinCur > kSinDownhillPitchThresh);
				if (needTipClamp || needRoll || needDownhill) {
					const float curPitch = std::asin(sinCur);
					float desiredPitch = curPitch;
					if (needTipClamp) {
						const float minTipPitch = std::asin(minTipSin);
						desiredPitch = std::max(desiredPitch, curPitch + (minTipPitch - curPitch) * nearGround);
					}
					if (needRoll) {
						const float rollWeight =
							Math::Smoothstep(0.008f, 0.038f, heelLift) *
							(1.0f - Math::Smoothstep(0.028f, 0.068f, ballClearance));
						if (rollWeight > 1e-3f) {
							const float rollPitch = curPitch + (kPushOffTangentPitch - curPitch) * rollWeight;
							desiredPitch = std::max(desiredPitch, rollPitch);
						}
					}
					if (needDownhill) {
						const float slopeWeight =
							(1.0f - Math::Smoothstep(0.955f, 0.992f, nrm.z)) *
							(1.0f - Math::Smoothstep(0.024f, 0.042f, ballClearance)) *
							std::clamp(contact, 0.0f, 1.0f);
						if (slopeWeight > 1e-3f) {
							desiredPitch = curPitch + (kNeutralSolePitch - curPitch) * slopeWeight;
						}
					}
					targetBendRad = std::clamp(
						desiredPitch - curPitch,
						-cfg.maxToePlantarFlexRad,
						cfg.maxToeDorsiflexRad);
				}
			}
		}

		// Asymmetric attack/release smoother with physiological slew-rate cap.
		if (targetBendRad != st.toeBendRad) {
			const float toeHl = (targetBendRad > st.toeBendRad) ? 0.024f : 0.026f;
			const float smoothAlpha = (deltaTime > 1e-5f) ? Math::ExpAlpha(deltaTime, toeHl) : 1.0f;
			float deltaBend = (targetBendRad - st.toeBendRad) * smoothAlpha;
			if (deltaTime > 1e-5f) {
				const float maxUpStep = 7.5f * deltaTime;
				const float maxDownStep = 9.2f * deltaTime;
				deltaBend = std::clamp(deltaBend, -maxDownStep, maxUpStep);
			}
			st.toeBendRad += deltaBend;
		}
		if (std::abs(st.toeBendRad) < 0.002f && std::abs(targetBendRad) < 0.002f) {
			st.toeBendRad = 0.0f;
			return 0.0f;
		}

		if (std::abs(st.toeBendRad) >= 0.002f) {
			// A bend can still be easing out after the foot has left the ground.
			if (!toe) toe.emplace(footWRot, jToe.rot);
			toe->Bend(jToe.rot, footWRot, st.terrain.terrainNormal, st.toeBendRad, &st.lastToeHingeFootLocal);
		}
		return st.toeBendRad * Math::kRadToDeg;
	}

	float FootLockController::SoleHeight(
		std::size_t                                     idx,
		const std::vector<Matching::InertialPoseJoint>& pose,
		const LegChainIndices&                          chain,
		const LegFkSnapshot&                            fk) const noexcept
	{
		constexpr float kAnkleHeightM = 0.1154f;
		constexpr float kToeJointHeightM = 0.021f;
		const auto& ground = m_feet[idx].terrain;
		const auto  normal = RigMath::Normalize(ground.terrainNormal, { 0.0f, 0.0f, 1.0f });
		// Measured from the floor under the ankle.
		const auto height = [&](const RigMath::Vec3& offset) {
			return RigMath::Dot(offset + RigMath::Vec3{ 0.0f, 0.0f, fk.footPos.z - ground.terrainZ }, normal);
		};
		if (!chain.HasToe() || static_cast<std::size_t>(chain.toe) >= pose.size()) {
			return height({}) - kAnkleHeightM;
		}
		// The foot bone points at the toe joint. The heel is on the floor, 6 cm behind the ankle of a standing foot.
		const auto& toe = pose[static_cast<std::size_t>(chain.toe)].pos;
		const RigMath::Vec3 heel{ toe[0] * 0.080f, toe[0] * (idx == 0u ? 0.755f : -0.755f), 0.0f };
		return std::min(
			height(RigMath::QuatRotate(fk.footRot, heel)),
			height(RigMath::QuatRotate(fk.footRot, { toe[0], toe[1], toe[2] })) - kToeJointHeightM);
	}

	void FootLockController::HoldHeading(
		std::size_t               idx,
		const RigMath::Vec3&      toeOffset,
		const RigMath::Transform& actorWorld,
		const Config&             cfg,
		float                     deltaTime) noexcept
	{
		constexpr float kMaxTurnRad = 0.9f;
		auto& st = m_feet[idx];
		if (!cfg.holdStance || !st.locked || RigMath::LengthXY(toeOffset) < 0.02f) {
			st.hasPinYaw = false;
			ReleaseHeading(st.headingOffset, st.headingOffsetVel, deltaTime);
			return;
		}
		const auto toe = RigMath::TransformPoint(actorWorld, toeOffset) - actorWorld.pos;
		const float clipYaw = std::atan2(toe.y, toe.x);
		if (!st.hasPinYaw) {
			st.hasPinYaw = true;
			st.pinYaw = clipYaw + st.headingOffset;
		}
		const float previous = std::exchange(st.headingOffset, std::clamp(Math::WrapPi(st.pinYaw - clipYaw), -kMaxTurnRad, kMaxTurnRad));
		if (deltaTime > 1e-4f) st.headingOffsetVel = (st.headingOffset - previous) / deltaTime;
	}

	// Blending two strides, losing a pin or following a slope can carry a boot along the ground. Measure
	// how fast the toe really travels and keep a moving one clear, whichever clips are involved.
	void FootLockController::ClearMovingBoot(
		std::size_t            idx,
		const RigMath::Vec3&   toeOffset,
		float                  lockWeight,
		bool                   mayLift,
		const FootTargetFrame& frame,
		RigMath::Vec3&         target,
		bool&                  shouldSolve) noexcept
	{
		auto& st = m_feet[idx];
		const float dt = frame.deltaTime;
		const auto toe = target + toeOffset;
		// The smoothed height trails a boot that swings up or down a slope. Take the fresh probe as far as
		// the slope explains the difference; the rest is a stair edge, which the smoothing should absorb.
		const auto& ground = st.terrain;
		const RigMath::Vec3 slope = ground.terrainNormal * (-1.f / std::max(ground.terrainNormal.z, 0.45f));
		const float catchUp = 0.4f * RigMath::LengthXY(slope);
		const float groundZ = std::clamp(ground.rawTerrainZ, ground.terrainZ - catchUp, ground.terrainZ + catchUp) +
			slope.x * toeOffset.x + slope.y * toeOffset.y;
		const float height = toe.z - groundZ;
		const auto toeWorld = RigMath::TransformPoint(frame.actorWorld, toe);
		const float step = RigMath::LengthXY(toeWorld - st.prevToeWorld);
		float raise = 0.f;
		// More than a metre in one frame is a teleport.
		if (mayLift && st.hasPrevToe && dt > 0.f && step < 1.f) {
			const float moving = Math::Smoothstep(1.f, 3.f, step / dt) * (1.f - lockWeight);
			if (frame.cfg.swingClearance * moving > 0.f) {
				// Start gently, a little above the clearance.
				const float ease = 0.04f * moving;
				const float shortfall = frame.cfg.swingClearance * moving - height;
				const float eased = std::clamp(shortfall + ease, 0.f, 2.f * ease);
				raise = std::min(eased * eased / (4.f * ease) + std::max(shortfall - ease, 0.f), 0.12f);
				// A boot coming down to land is low on purpose. Raising it then snaps the nearly straight knee.
				raise *= 1.f - frame.cfg.landing[idx] * Math::Smoothstep(1.f, 2.f, (st.prevToeHeight - height) / dt);
			}
		}
		st.prevToeWorld = toeWorld;
		st.prevToeHeight = height;
		st.hasPrevToe = true;
		if (raise <= 0.f && st.swingLift <= 0.f) {
			return;
		}
		// Lift quickly, then set the boot down more gently.
		Math::ApproachCriticallyDamped(st.swingLift, st.swingLiftVel, raise, raise > st.swingLift ? 0.012f : 0.030f, dt);
		st.swingLift = std::max(st.swingLift, 0.f);
		if (raise <= 0.f && st.swingLift < 0.001f) {
			st.swingLift = st.swingLiftVel = 0.f;
			return;
		}
		target.z += st.swingLift;
		shouldSolve = true;
	}

	FootLockController::FootTargetResult FootLockController::UpdateFootTarget(
		std::size_t            idx,
		const LegFkSnapshot&   fk,
		float                  contact,
		const RigMath::Vec3&   toeOffset,
		const FootTargetFrame& frame) noexcept
	{
		const auto& actorWorld = frame.actorWorld;
		const auto& cfg = frame.cfg;
		const float actualSpeedMps = frame.actualSpeedMps;
		const float deltaTime = frame.deltaTime;
		const float effSlopeW = frame.effSlopeW;
		const auto& strideDirLocal = frame.strideDirLocal;
		const auto& signedMoveDirLocal = frame.signedMoveDirLocal;
		const bool strideWarpActive = frame.strideWarpActive;
		auto& st = m_feet[idx];

		// Ground-weighted horizontal Stride Warping.
		const float groundProximity = std::clamp((0.20f - fk.footPos.z) / 0.10f, 0.0f, 1.0f);
		float strideWeight = groundProximity;
		if (m_strideScale < 1.0f) {
			const float swingCompress = (1.0f - Math::Smoothstep(0.50f, 0.88f, m_strideScale)) * 0.75f;
			strideWeight = std::max({ groundProximity, swingCompress, m_shortSteps });
		}
		const float effStrideDelta = strideWarpActive ? ((m_strideScale - 1.0f) * strideWeight) : 0.0f;
		RigMath::Vec3 baseLocal = fk.footPos;
		// A cancelled turn must not drop the entire stride correction in one tick.
		const float offset = -baseLocal.y * cfg.pivotProjection;
		const float pivotStep = 6.f * deltaTime;
		st.pivotOffset = std::clamp(offset, st.pivotOffset - pivotStep, st.pivotOffset + pivotStep);
		baseLocal.y += st.pivotOffset;
		const bool adjustedStride = std::abs(st.pivotOffset) > .0005f || std::abs(effStrideDelta) > .008f;
		if (std::abs(effStrideDelta) > 0.008f) {
			const float dx = fk.footPos.x - fk.hipsPos.x;
			const float dy = fk.footPos.y - fk.hipsPos.y;
			const float proj = dx * strideDirLocal.x + dy * strideDirLocal.y;
			const float warpDelta = proj * effStrideDelta;
			baseLocal.x += strideDirLocal.x * warpDelta;
			baseLocal.y += strideDirLocal.y * warpDelta;
		}

		// Boost partial contact when stationary with foot near ground so idle/stop stance feet stay solid.
		float effContact = contact;
		if (fk.footPos.z <= .13f)
			effContact = std::max(effContact, cfg.crossoverContact[idx]);
		if (actualSpeedMps < 0.25f && contact >= 0.45f && fk.footPos.z <= 0.145f) {
			effContact = 1.0f;
		}

		const RigMath::Vec3 fkWorld = RigMath::TransformPoint(actorWorld, baseLocal);

		// Guard against teleports (>2m jump in a single frame).
		if (st.hasWorldPin && RigMath::Length(fkWorld - st.worldPin) > 2.0f) {
			st.locked = false;
			st.hasWorldPin = false;
			st.hasReleaseOffset = false;
			st.softReleasePending = false;
			st.awaitingLift = false;
			st.weight = 0.0f;
			st.releaseLocalOffset = {};
			st.releaseLocalVel = {};
		}

		const bool stopSupport = cfg.stopSupport == static_cast<int>(idx);
		const float runBlend = stopSupport ? 0.0f : Math::Smoothstep(1.80f, 2.75f, actualSpeedMps);
		const float slopeHeightMargin = effSlopeW * 0.48f;
		const float baseLiftUnlockZ = cfg.liftUnlockHeightZ + slopeHeightMargin;
		const float pushOffMargin = Math::Smoothstep(0.65f, 0.90f, effContact) * 0.042f;
		const float effLiftUnlockZ = baseLiftUnlockZ + pushOffMargin;
		const bool lifted = (effContact < cfg.releaseThreshold || fk.footPos.z > effLiftUnlockZ);
		if (st.awaitingLift) {
			if (lifted || (actualSpeedMps < 0.20f && st.weight <= 0.01f && !st.hasReleaseOffset)) {
				st.awaitingLift = false;
			}
		}

		const float maxLockW = std::clamp(stopSupport ? cfg.stopSupportStrength : cfg.lockStrength, 0.0f, 1.0f);
		if (!stopSupport || !st.hasReleaseOffset) st.stopReturnDistance = 0.0f;
		const float driftStart = std::min(cfg.maxHorizontalDriftM * 0.76f, cfg.maxHorizontalDriftM - 0.04f);
		if (!st.locked && !st.awaitingLift && !st.softReleasePending && st.weight <= 0.05f &&
		    st.stopReturnDistance == 0.0f &&
		    maxLockW >= (stopSupport ? cfg.acquireThreshold : 0.15f) &&
		    (!stopSupport || (cfg.stopReturnDistance > 0.01f &&
		        RigMath::LengthXY(baseLocal - cfg.stopPlantLocal) < driftStart - 0.01f)) &&
		    effContact >= cfg.acquireThreshold && fk.footPos.z <= baseLiftUnlockZ) {
			st.locked = true;
			st.worldPin = fkWorld;
			if (stopSupport) st.weight = maxLockW;
			st.hasToePin = stopSupport && cfg.pinForefoot && RigMath::LengthXY(toeOffset) > 0.02f;
			if (st.hasToePin) st.toePinWorld = RigMath::TransformPoint(actorWorld, baseLocal + toeOffset);
			st.pinnedToeReach = cfg.followToeRoll ? std::min(toeOffset.y, 0.125f) : 0.0f;
			st.rollForward = 0.0f;
			st.pinOffset = {};
			st.pinOffsetVel = {};
			st.hasWorldPin = true;
			st.pivotReleaseHalfLife = 0.f;
			st.hasReleaseOffset = false;
			st.releaseLocalOffset = {};
			st.releaseLocalVel = {};
		}

		if (st.locked && st.hasWorldPin) {
			RigMath::Vec3 pinLocal = RigMath::InversePoint(actorWorld, st.worldPin);
			if (st.hasToePin && stopSupport && cfg.pinForefoot && RigMath::LengthXY(toeOffset) > 0.02f) {
				const auto toeAnkle = RigMath::InversePoint(actorWorld, st.toePinWorld) - toeOffset;
				const float shift = RigMath::LengthXY(toeAnkle - pinLocal);
				if (shift < 0.06f) {
					pinLocal = toeAnkle;
					st.worldPin = RigMath::TransformPoint(actorWorld, pinLocal);
				} else {
					st.hasToePin = false;
				}
			} else if (st.pinnedToeReach > 0.0f && toeOffset.y > 0.0f) {
				// A walking boot pivots on its ball until the toe leaves. A running one follows part of the way.
				const float heelRise = std::max(st.pinnedToeReach - toeOffset.y, 0.0f);
				const float roll = std::lerp(heelRise, std::min(heelRise * 0.65f, 0.036f), runBlend);
				const float step = std::lerp(1.5f * deltaTime, std::min(0.006f, 0.36f * deltaTime), runBlend);
				st.rollForward += std::clamp(roll - st.rollForward, -step, step);
			}
			pinLocal.y += st.rollForward;
			pinLocal.z = fk.footPos.z;
			const float errXY = RigMath::LengthXY(pinLocal - baseLocal);
			const float effPelvisMargin = std::lerp(
				cfg.maxPelvisDropM,
				std::min(cfg.maxPelvisDropM, m_pelvisDrop + 0.008f),
				runBlend);
			const RigMath::Vec3 droppedThigh{ fk.thighPos.x, fk.thighPos.y, fk.thighPos.z - effPelvisMargin };
			const float hipDist = RigMath::Length(pinLocal - droppedThigh);
			const float fkHipDist = RigMath::Length(baseLocal - droppedThigh);
			const float legReach = fk.upperLen + fk.lowerLen;
			const float effMaxReachFrac = std::lerp(cfg.maxReachFraction, 0.988f, runBlend);
			const float maxReach = legReach * effMaxReachFrac;
			const float effMaxReach = std::max(maxReach, fkHipDist + 0.010f);

			const float reachFrac = (legReach > 0.1f) ? (hipDist / legReach) : 0.0f;
			const float pinStretching = Math::Smoothstep(0.012f, 0.035f, std::max(errXY, hipDist - fkHipDist));
			const float stretchAtten =
				(1.0f - Math::Smoothstep(0.09f, 0.15f, errXY)) *
				(1.0f - pinStretching * Math::Smoothstep(0.945f, 0.976f, reachFrac));
			const float lockedLiftUnlockZ = baseLiftUnlockZ + pushOffMargin * stretchAtten;
			const bool lockedLifted = (effContact < cfg.releaseThreshold || fk.footPos.z > lockedLiftUnlockZ);

			const float reachFadeStart = std::lerp(0.978f, 0.928f, runBlend);
			const float rawReachFade = 1.0f - Math::Smoothstep(legReach * reachFadeStart, maxReach, hipDist);
			const float reachFade = std::lerp(1.0f, rawReachFade, (runBlend > 1e-3f) ? pinStretching : 1.0f);
			const float driftFade = 1.0f - Math::Smoothstep(driftStart, cfg.maxHorizontalDriftM, errXY);
			float pushOffPreFade = 1.0f;
			bool runningHeelRoll = false;
			if (runBlend > 1e-3f && effSlopeW < 0.15f) {
				const float sprintTrailShift = Math::Smoothstep(4.2f, 6.2f, actualSpeedMps) * 0.04f;
				const float trailStart = 0.28f + sprintTrailShift;
				const float behindHips =
					(fk.hipsPos.x - fk.footPos.x) * signedMoveDirLocal.x +
					(fk.hipsPos.y - fk.footPos.y) * signedMoveDirLocal.y;
				if (behindHips > (trailStart - 0.02f)) {
					const float trailFade = 1.0f - Math::Smoothstep(trailStart, trailStart + 0.18f, behindHips);
					const float heelFade = 1.0f - Math::Smoothstep(0.128f, 0.178f, fk.footPos.z);
					const float rollTarget = std::min(trailFade, heelFade);
					const float rollInfluence = runBlend * (1.0f - effSlopeW / 0.15f);
					pushOffPreFade = std::lerp(1.0f, rollTarget, rollInfluence);
					runningHeelRoll = (rollInfluence > 0.25f && rollTarget < 0.99f);
				}
			} else if (fk.footPos.z > baseLiftUnlockZ && errXY > 0.06f) {
				pushOffPreFade = 1.0f - 0.45f * Math::Smoothstep(baseLiftUnlockZ, std::max(baseLiftUnlockZ + 0.012f, lockedLiftUnlockZ), fk.footPos.z) *
				                 Math::Smoothstep(0.06f, 0.13f, errXY);
			}
			const float targetLockW = maxLockW * reachFade * driftFade * pushOffPreFade;

			float boundedScale = 1.0f;
			auto boundOffset = [&](RigMath::Vec3 off, float reachFraction) noexcept -> RigMath::Vec3 {
				boundedScale = 1.0f;
				off.z = 0.0f;
				if (runBlend > 0.05f) {
					const float offLen = RigMath::LengthXY(off);
					if (offLen > driftStart && offLen > 1e-5f) {
						const float clampedLen = Math::SoftClampKnee(offLen, driftStart, cfg.maxHorizontalDriftM);
						const float s = std::lerp(1.0f, clampedLen / offLen, runBlend);
						off.x *= s;
						off.y *= s;
						boundedScale *= s;
					}
					const RigMath::Vec3 actualThigh{ fk.thighPos.x, fk.thighPos.y, fk.thighPos.z - m_pelvisDrop };
					const float actualFkDist = RigMath::Length(baseLocal - actualThigh);
					const float safeReach = std::max(actualFkDist, legReach * reachFraction);
					const RigMath::Vec3 cand{ baseLocal.x + off.x, baseLocal.y + off.y, baseLocal.z };
					const float candDist = RigMath::Length(cand - actualThigh);
					if (candDist > safeReach && candDist > actualFkDist + 1e-4f) {
						const float bx = baseLocal.x - actualThigh.x;
						const float by = baseLocal.y - actualThigh.y;
						const float bz = baseLocal.z - actualThigh.z;
						const float aQ = off.x * off.x + off.y * off.y;
						const float bQ = 2.0f * (bx * off.x + by * off.y);
						const float cQ = (bx * bx + by * by + bz * bz) - safeReach * safeReach;
						if (aQ > 1e-7f) {
							const float disc = std::max(0.0f, bQ * bQ - 4.0f * aQ * cQ);
							const float s = std::clamp((-bQ + std::sqrt(disc)) / (2.0f * aQ), 0.0f, 1.0f);
							const float effS = std::lerp(1.0f, s, runBlend);
							off.x *= effS;
							off.y *= effS;
							boundedScale *= effS;
						}
					}
				}
				return off;
			};

			constexpr float kHeldReach = 0.962f;
			constexpr float kReleasedReach = 0.972f;
			const auto pinnedOffset = [&] { return boundOffset((pinLocal - baseLocal) * st.weight, kHeldReach); };
			const auto release = [&](bool setAwaitingLift, bool returning = false) {
				if (lockedLifted && !returning && !st.softReleasePending && maxLockW >= 0.05f) {
					// A lifting foot keeps the pin's last offset and velocity. Let go from rest, it jerks the knee.
					st.releaseLocalOffset = boundOffset(st.pinOffset, kReleasedReach);
					st.releaseLocalVel = st.pinOffsetVel;
				} else {
					// A boot still on the ground eases off, wherever a clip switch has put the clip's own foot.
					st.releaseLocalOffset = pinnedOffset();
					st.releaseLocalVel = {};
				}
				const float distance = RigMath::LengthXY(st.releaseLocalOffset);
				st.pivotReleaseHalfLife = cfg.pivotProjection > .20f ? .07f * Math::Smoothstep(.20f, .50f, distance) : 0.f;
				// The weight still has to fade. It also holds the boot down against the swing clearance.
				st.hasReleaseOffset = distance > 0.002f;
				if (!st.hasReleaseOffset) st.releaseLocalOffset = st.releaseLocalVel = {};
				st.locked = false;
				st.hasWorldPin = false;
				st.softReleasePending = false;
				if (setAwaitingLift) {
					st.awaitingLift = true;
				}
			};
			if (errXY > cfg.maxHorizontalDriftM || hipDist > effMaxReach) {
				release(/*setAwaitingLift=*/true);
			} else if (cfg.pivotProjection > .20f && errXY > .25f && targetLockW < st.weight - .02f) {
				release(!lifted);
			} else if (st.softReleasePending || lockedLifted || maxLockW < 0.05f) {
				const bool returning = stopSupport && !st.softReleasePending && actualSpeedMps < 0.14f &&
					effContact < cfg.releaseThreshold && cfg.stopReturnDistance > 0.01f;
				const bool earlyStretchRelease = !st.softReleasePending && (maxLockW >= 0.05f) && lockedLifted && !lifted;
				release(earlyStretchRelease, returning);
				if (returning && st.hasReleaseOffset) st.stopReturnDistance = cfg.stopReturnDistance;
			} else {
				if (maxLockW >= 0.05f && st.weight > targetLockW) {
					const bool briskUnwind = runningHeelRoll ||
						(runBlend > 0.25f && (reachFade < 0.98f || driftFade < 0.98f));
					if (briskUnwind) {
						const float maxDrop = std::max(0.05f, 15.0f * deltaTime);
						st.weight = std::max(targetLockW, st.weight - maxDrop);
					} else {
						const float easeDecay = Math::ExpDecay(deltaTime, cfg.runReleaseHalfLife);
						st.weight = targetLockW + (st.weight - targetLockW) * easeDecay;
					}
				} else if (st.weight < targetLockW) {
					st.weight = std::min(targetLockW, st.weight + deltaTime * cfg.lockAcquireRate);
				}
				const RigMath::Vec3 boundedOff = pinnedOffset();
				if (deltaTime > 1e-4f) {
					st.pinOffsetVel = (boundedOff - st.pinOffset) * (1.0f / deltaTime);
				}
				st.pinOffset = boundedOff;
				const bool pushOffKneeGuard = cfg.followToeRoll && !cfg.clampAnkleFloor &&
				                              (fk.footPos.z <= 0.22f) &&
				                              (RigMath::Length(baseLocal - fk.thighPos) > legReach * 0.968f);
				return {
					.target = baseLocal + boundedOff,
					.effWeight = st.weight * boundedScale,
					.shouldSolve = (st.weight > 0.005f) || adjustedStride || pushOffKneeGuard,
				};
			}
		}
		st.softReleasePending = false;

		if (st.stopReturnDistance > 0.0f) {
			const float remaining = std::min(st.stopReturnDistance, cfg.stopReturnDistance);
			const float fraction = remaining / st.stopReturnDistance;
			st.releaseLocalOffset = st.releaseLocalOffset * fraction;
			st.weight *= fraction;
			st.stopReturnDistance = remaining;
			if (remaining <= 0.001f) {
				st.releaseLocalOffset = {};
				st.hasReleaseOffset = false;
				st.weight = 0.0f;
				st.stopReturnDistance = 0.0f;
			}
			return {
				.target = baseLocal + st.releaseLocalOffset,
				.effWeight = st.weight,
				.shouldSolve = st.hasReleaseOffset,
			};
		}

		if (st.weight > 0.0f || st.hasReleaseOffset) {
			const float releaseHalfLife = (!lifted && st.awaitingLift)
				? cfg.groundedTetherHalfLife
				: ((actualSpeedMps > 0.80f)
					? cfg.runReleaseHalfLife
					: ((!lifted && maxLockW < 0.05f)
						? std::max(cfg.lockReleaseHalfLife, 0.085f)
						: cfg.lockReleaseHalfLife));
			const float halfLife = std::max(st.pivotReleaseHalfLife, releaseHalfLife);
			const float decay = Math::ExpDecay(deltaTime, halfLife);
			st.weight *= decay;
			const bool resting = !lifted && maxLockW < 0.05f && actualSpeedMps < 0.08f;
			if (st.weight < (resting ? 0.0005f : 0.005f)) st.weight = 0.0f;
			if (st.hasReleaseOffset) {
				const auto cRel = Math::CritDampCoeffs::Make(halfLife, deltaTime);
				Math::ApproachCriticallyDamped(st.releaseLocalOffset.x, st.releaseLocalVel.x, 0.0f, cRel);
				Math::ApproachCriticallyDamped(st.releaseLocalOffset.y, st.releaseLocalVel.y, 0.0f, cRel);
				st.releaseLocalOffset.z = 0.0f;
				st.releaseLocalVel.z = 0.0f;
				if (RigMath::LengthXY(st.releaseLocalOffset) < (resting ? 0.0005f : 0.004f) || st.weight == 0.0f) {
					st.releaseLocalOffset = {};
					st.releaseLocalVel = {};
					st.hasReleaseOffset = false;
				}
			}
		}

		const float unlockedLegReach = fk.upperLen + fk.lowerLen;
		const bool pushOffKneeGuard = cfg.followToeRoll && !cfg.clampAnkleFloor &&
		                              (fk.footPos.z <= 0.22f) &&
		                              (unlockedLegReach > 0.1f) &&
		                              (RigMath::Length(baseLocal - fk.thighPos) > unlockedLegReach * 0.968f);
		return {
			.target = st.hasReleaseOffset ? (baseLocal + st.releaseLocalOffset) : baseLocal,
			.effWeight = st.weight,
			.shouldSolve = st.hasReleaseOffset || adjustedStride || pushOffKneeGuard,
		};
	}
}
