#include "Animation/LocomotionDriverInternal.h"

#include "API/CharacterBus.h"
#include "Movement/DirectionalController.h"

// Connects engine-free clip selection (ClipSelection.cpp) to the live rig,
// movement hooks and Character Bus.

namespace OSF::Locomotion::Animation
{
#if OSF_LOCOMOTION_DEV_TELEMETRY
	void LocomotionDriver::Impl::LogSelection(
		const PosePassInput&           pass,
		const Matching::QueryFeatures& query,
		const Matching::ClipEntry&     clip,
		SwitchReason                   switchReason,
		bool                           stanceChanged) noexcept
	{
		if (switchReason != SwitchReason::kNone) {
			REX::DEBUG("[Locomotion] Switch to '{}' ({})", clip.name, ToString(switchReason));
		}
		const auto& ctx = pass.ctx;
		const auto& airStep = pass.airStep;
		const auto& slideStep = pass.slideStep;
		if (airStep.ownsPose) {
			if (airStep.phase != diag.prevAirPhase && diag.airborneCount < 24u) {
				++diag.airborneCount;
				REX::INFO("[Airborne] {} -> clip='{}' (js={}, inJ={}, air={}, gnd={}, lnd={}, g={:.2f}G, rate={:.2f}x, vz={:+.2f}, imp={:.2f}, drop={:.2f}m, heavy={})",
					AirborneController::PhaseName(airStep.phase),
					clip.name,
					ctx.hasSyncJumpState ? ctx.syncJumpState : -1,
					ctx.inJumpState ? 1 : 0,
					ctx.isInAir ? 1 : 0,
					ctx.isTouchingGround ? 1 : 0,
					ctx.isLandingGraph ? 1 : 0,
					airStep.effectiveGravityG,
					airStep.playRate,
					airStep.verticalVelMps,
					airStep.peakImpactSpeedMps,
					airStep.fallDropM,
					airStep.isHeavyLanding ? 1 : 0);
			}
		} else if (slideStep.ownsPose) {
			if (slideStep.phase != diag.prevSlidePhase && diag.slideCount < 24u) {
				++diag.slideCount;
				REX::INFO("[Slide] {} -> clip='{}' (sliding={}, sneak={}, spd={:.2f} m/s, rate={:.2f}x, slopePitch={:+.1f}d)",
					SlideController::PhaseName(slideStep.phase),
					clip.name,
					ctx.isSliding ? 1 : 0,
					ctx.isSneaking ? 1 : 0,
					query.actualSpeedXY,
					slideStep.playRate,
					slideStep.slopePitchRad * Math::kRadToDeg);
			}
		} else if (stanceChanged && diag.stanceCount < 12) {
			++diag.stanceCount;
			REX::INFO("[Locomotion] Stance -> {} (mode={}, spd={:.2f} m/s, clip='{}', f={:.1f})",
				ctx.isSneaking ? "CROUCH" : "STAND",
				pass.combatMode ? "combat" : "holstered",
				query.actualSpeedXY, clip.name, localTimeSec * clip.fps);
		}
		diag.prevAirPhase = airStep.ownsPose ? airStep.phase : AirbornePhase::kGrounded;
		diag.prevSlidePhase = !airStep.ownsPose && slideStep.ownsPose ? slideStep.phase : SlidePhase::kInactive;
	}
#endif

	const Matching::ClipEntry* LocomotionDriver::Impl::SelectClip(
		const PosePassInput&     pass,
		Matching::QueryFeatures& query,
		SampledFrame&            out) noexcept
	{
		const auto& ctx = pass.ctx;
		const bool fromVanilla = mode == DriveMode::kInactive;
		const bool useExternalHandback =
			fromVanilla &&
			handback.hasPose &&
			(handback.timestampSec >= 0.0) &&
			((ctx.nowSec - handback.timestampSec) <= 0.15) &&
			(handback.pose.size() == displayedPose.size());

		if (CopyFootPoseFeatures(query)) {
			hasPrevLiveFk = false;
		} else if (useExternalHandback && handback.feet.valid) {
			handback.feet.CopyTo(query);
			hasPrevLiveFk = false;
		} else {
			ComputeLiveFootFeatures(pass.modelNode, ctx, pass.deltaTime, query);
		}

		std::optional<float> entryBlendSec;
		if (useExternalHandback) {
			float hintSec = -1.0f;
			if (API::CharacterBus::GetSingleton().ConsumeExitBlendSec(hintSec)) {
				entryBlendSec = hintSec;
			}
		} else if (fromVanilla) {
			CaptureLivePose(pass.localBuf);
		}

		const ClipSelectionInput in{
			.feelCfg = pass.feelCfg,
			.airStep = pass.airStep,
			.slideStep = pass.slideStep,
			.nowSec = ctx.nowSec,
			.deltaTime = pass.deltaTime,
			.capsulePos = ctx.capsulePos,
			.headingRad = ctx.headingRad,
			.preVisualHeading = pass.preVisualHeading,
			.cameraYawRad = ctx.cameraYawRad,
			.moveX = ctx.input.moveX,
			.moveY = ctx.input.moveY,
			.moveMag = pass.moveMag,
			.lastInputChangeNs = ctx.input.lastChangeNs,
			.isSneaking = ctx.isSneaking,
			.effectiveSprint = pass.effectiveSprint,
			.walkMode = pass.walkMode,
			.inReversalPivot = pass.inReversalPivot,
			.combatMode = pass.combatMode,
			.lowerBodyOnly = pass.lowerBodyOnly,
			.loweredWeapon = (ctx.weaponState != 0u) && ctx.isWeaponLowered,
			.cameraFreeOrbiting = Movement::Directional::IsCameraFreeOrbiting(),
			.combatSnapAlign = Movement::Directional::IsCombatSnapAlignActive(),
			.wallBlocked = wall.Blocked(),
			.wallPlanted = wall.Planted() && wall.CanReach(),
			.entryPose = useExternalHandback ? &handback.pose : &livePose,
			.entryBlendSec = entryBlendSec,
			.recordJoints = IsLowerBodyOnlyBankMode(activeBankMode)
				? binding.lowerAndWaistOzzIndices
				: binding.drivenOzzIndices,
		};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		const bool stanceChanged = mode == DriveMode::kActive && ctx.isSneaking != prevIsSneaking;
#endif
		const auto* clip = SelectAndSampleClips(*this, in, query, out);
		if (!clip) return nullptr;

		if (out.entering) {
			const float handbackSec = useExternalHandback && !pass.lowerBodyOnly ? out.entryBlendSec : 0.0f;
			armClearance.BeginHandback(handbackSec);
			handbackFeet.Begin(handbackSec);
			handback.ClearAvailability();
			leanAndLook.Reset();
			footstepCtrl.Reset();
		}
		Movement::Directional::UpdateRootMotionDrive(out.rootMotion);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		LogSelection(pass, query, *clip, out.switchReason, stanceChanged);
#endif
		return clip;
	}
}
