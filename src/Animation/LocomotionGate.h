#pragma once

// Engine-free single source of truth for per-frame locomotion ownership, bank
// selection, SmoothMover authorization, wall-probe gating, additive flight
// eligibility, and diagnostic yield reasons.

#include "Animation/AerialBodyDynamics.h"
#include "Animation/AirborneController.h"
#include "Movement/DirectionalMath.h"
#include "Movement/FacingBlockers.h"
#include "OSF/LocomotionAPI.h"
#include "State/FurnitureStage.h"

#include <cstdint>

namespace OSF::Locomotion::Animation
{
	enum class BankMode : std::uint8_t
	{
		kNone = 0,
		kHolsteredFullBody = 1,
		kCombatLowerBody = 2,
		kHolsteredStrafeFullBody = 3,
		kWeaponLowered360LowerBody = 4,
	};

	[[nodiscard]] inline bool IsStrafeBankMode(BankMode mode) noexcept
	{
		return mode == BankMode::kCombatLowerBody || mode == BankMode::kHolsteredStrafeFullBody;
	}

	[[nodiscard]] inline bool IsFullBodyBankMode(BankMode mode) noexcept
	{
		return mode == BankMode::kHolsteredFullBody || mode == BankMode::kHolsteredStrafeFullBody;
	}

	[[nodiscard]] inline bool IsLowerBodyOnlyBankMode(BankMode mode) noexcept
	{
		return mode == BankMode::kCombatLowerBody || mode == BankMode::kWeaponLowered360LowerBody;
	}

	// Starfield's weapon state once the draw has finished. 1 and 2 are drawing, 4 and 5 sheathing.
	inline constexpr std::uint8_t kWeaponDrawn = 3;

	// Genesis can leave iAttackState0 at zero for the entire swing. Its clips
	// lock blocking from the start through contact. Keep the feet with the
	// attack across the short unlocked intervals between cuts (up to 117 ms).
	class MeleeAttackWindow
	{
	public:
		[[nodiscard]] bool Update(std::uint32_t weapon, double nowSec, bool attacking, std::int32_t blockLock) noexcept
		{
			if (weapon != m_weapon || nowSec < m_lastAttack) m_lastAttack = -1.0;
			m_weapon = weapon;
			if (!weapon) return false;
			if (attacking || blockLock > 0) m_lastAttack = nowSec;
			return m_lastAttack >= 0.0 && nowSec - m_lastAttack < 0.20;
		}

	private:
		std::uint32_t m_weapon = 0;
		double        m_lastAttack = -1.0;
	};

	// The same travel with the clips posing the arms as well.
	[[nodiscard]] inline BankMode FullBodyBankMode(BankMode mode) noexcept
	{
		switch (mode) {
		case BankMode::kCombatLowerBody: return BankMode::kHolsteredStrafeFullBody;
		case BankMode::kWeaponLowered360LowerBody: return BankMode::kHolsteredFullBody;
		default: return mode;
		}
	}

	struct PoseRelease
	{
		BankMode bank;
		float duration;
	};

	// A directional attack and the carry between cuts can own the arms
	// even though the matching bank is labelled lower body only.
	[[nodiscard]] inline PoseRelease SelectPoseRelease(BankMode bank, bool melee, bool nativeCancel,
		bool stampedUpper, bool externalFullBody) noexcept
	{
		if (nativeCancel && stampedUpper && !externalFullBody) return { FullBodyBankMode(bank), .11f };
		return { melee ? FullBodyBankMode(bank) : bank, .14f };
	}

	[[nodiscard]] inline std::uint8_t ToPublicBankMode(BankMode mode) noexcept
	{
		switch (mode) {
		case BankMode::kHolsteredFullBody:
		case BankMode::kHolsteredStrafeFullBody:
			return static_cast<std::uint8_t>(kOSFBank_HolsteredFull);
		case BankMode::kCombatLowerBody:
		case BankMode::kWeaponLowered360LowerBody:
			return static_cast<std::uint8_t>(kOSFBank_CombatLowerBody);
		default:
			return static_cast<std::uint8_t>(kOSFBank_None);
		}
	}

	struct LocomotionGateInput
	{
		// Feature / bank capability flags
		bool driverEnabled = false;
		bool enableMotionMatching = false;
		bool enableCombatLocomotion = false;
		bool directionalEnabled = false;
		bool loweredWeapon360Active = false;
		bool holsteredBankLoaded = false;
		bool combatBankLoaded = false;
		bool hasPlayer = false;
		bool hasAuthVelocity = false;

		// Camera & equipment
		bool         isThirdPerson = false;
		bool         isFirstPerson = false;
		bool         firstPersonPose = false;  // kOSFLease_FirstPersonPose held in first person.
		std::uint8_t weaponState = 0;
		bool         freeArms = false;  // Drawn with nothing to aim: fists, or a one-handed melee weapon at the side.

		// Interaction, scene, and Character Bus leases
		bool          isSittingOrSleeping = false;
		State::FurnitureStage furnitureStage{};
		bool          starfieldShowsBody = false;  // In first person, as in a pilot seat.
		bool          isScannerOpen = false;
		bool          isCarryingObject = false;
		bool          isFurnitureExit = false;
		bool          isPairedAnim = false;
		bool          isBleedingOut = false;
		bool          isStaggered = false;
		bool          isParalyzed = false;
		bool          fullBodyActionHeld = false;
		bool          animObjHeld = false;
		bool          powerCastHeld = false;
		bool          isPowerTargetAim = false;
		bool          osfBlocksLocomotion = false;
		std::uint32_t externalLeaseMask = 0u;
		bool          extDriveActive = false;

		// Movement & traversal state
		bool         rawHasMoveInput = false;
		float        smoothedSpeedXY = 0.0f;
		bool         isSneaking = false;
		bool         jumpKeyHeld = false;
		bool         activateKeyHeld = false;
		bool         inJumpState = false;
		bool         isInAir = false;
		bool         hasSyncJumpState = false;
		std::int32_t syncJumpState = 0;
		bool         hasIsTouchingGround = false;
		bool         isTouchingGround = true;
		bool         isLandingGraph = false;
		bool         isMantling = false;
		bool         isZeroG = false;
		bool         isSwimming = false;
		bool         isClimbingLadder = false;
		bool         isInCover = false;
		bool         isSliding = false;
		bool         isGravDashing = false;
		bool         isExternalGlide = false;
	};

	struct BankGateDecision
	{
		bool     stationaryAnimObj = false;
		bool     stationaryPowerCast = false;
		bool     leaseYieldMovement = false;
		bool     leaseYieldFullBody = false;
		bool     leaseYieldAirborne = false;
		bool     externalMoveYield = false;
		bool     baseCommon = false;
		BankMode movementMode = BankMode::kNone;    // How the player travels, whoever animates the body.
		BankMode targetBankMode = BankMode::kNone;  // The bank that owns the pose. None with motion matching off.
		bool     combatMode = false;
		bool     lowerBodyOnly = false;
	};

	struct LocomotionGateDecision
	{
		bool               wantsActive = false;
		bool               combatSmoothActive = false;
		bool               allow360Smooth = false;
		bool               allowCombatSmooth = false;
		bool               realNativeOverride = false;
		bool               allowPowerTargetAim = false;
		bool               blockLowered360Special = false;
		std::uint32_t      facingBlockers = 0;  // Movement::FacingBlocker
		bool               allowDirectionalStops = false;
		bool               additiveFlightEligible = false;
		AerialDynamicsMode yieldAirMode = AerialDynamicsMode::kOff;
		const char*        yieldReason = "none";
	};

	[[nodiscard]] inline BankGateDecision EvaluateBankGate(const LocomotionGateInput& in) noexcept
	{
		BankGateDecision out{};
		out.stationaryAnimObj = in.animObjHeld && !in.rawHasMoveInput && (in.smoothedSpeedXY < 0.25f);
		out.stationaryPowerCast = (in.weaponState == 0) && in.powerCastHeld &&
		                          !in.rawHasMoveInput && (in.smoothedSpeedXY < 0.25f);
		out.leaseYieldMovement = (in.externalLeaseMask & kOSFLease_YieldMovement) != 0u;
		out.leaseYieldFullBody = (in.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u;
		out.leaseYieldAirborne = (in.externalLeaseMask & kOSFLease_YieldAirbornePose) != 0u;
		out.externalMoveYield = out.leaseYieldMovement || in.extDriveActive || in.isGravDashing || in.isExternalGlide;

		out.baseCommon =
			in.driverEnabled &&
			(in.firstPersonPose || (in.isThirdPerson && !in.isFirstPerson)) &&
			!in.isSittingOrSleeping &&
			!in.fullBodyActionHeld &&
			!out.stationaryAnimObj &&
			!out.stationaryPowerCast &&
			!in.osfBlocksLocomotion &&
			!out.leaseYieldFullBody;

		const bool forceTargetStrafe = in.isPowerTargetAim && in.powerCastHeld;
		if (in.firstPersonPose) {
			// The strafe legs back away and hold the view. TravelFacing turns the body for the rest. The engine's upper body
			// is frozen here, so drive all of it.
			if (out.baseCommon && in.combatBankLoaded) {
				out.movementMode = BankMode::kHolsteredStrafeFullBody;
			}
		} else if (out.baseCommon && in.weaponState != 0) {
			// Starfield holds a carried object in front of the body, so turning toward travel would swing it around the player.
			const auto weaponPolicy = Movement::ResolveWeaponDrawnMotionPolicy(
				in.enableCombatLocomotion,
				in.loweredWeapon360Active,
				forceTargetStrafe || in.isCarryingObject,
				in.holsteredBankLoaded,
				in.combatBankLoaded);
			if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kLowered360LowerBody) {
				out.movementMode = BankMode::kWeaponLowered360LowerBody;
			} else if (weaponPolicy == Movement::WeaponDrawnMotionPolicy::kCombatStrafeLowerBody) {
				out.movementMode = BankMode::kCombatLowerBody;
			}
		} else if (out.baseCommon && in.weaponState == 0) {
			const bool forceHolsteredTargetStrafe = forceTargetStrafe && in.combatBankLoaded;
			const auto holsteredPolicy = Movement::ResolveHolsteredMotionPolicy(
				in.directionalEnabled && !forceHolsteredTargetStrafe && !in.isCarryingObject,
				in.combatBankLoaded);
			// Starfield poses the arms that hold the scanner, as it does with a drawn weapon.
			if (holsteredPolicy == Movement::HolsteredMotionPolicy::kFree360FullBody) {
				out.movementMode = in.isScannerOpen ? BankMode::kWeaponLowered360LowerBody : BankMode::kHolsteredFullBody;
			} else if (holsteredPolicy == Movement::HolsteredMotionPolicy::kCameraStrafeFullBody) {
				out.movementMode = in.isScannerOpen ? BankMode::kCombatLowerBody : BankMode::kHolsteredStrafeFullBody;
			}
		}

		if (in.enableMotionMatching) {
			// Starfield swings free arms in time with its own legs, which clashes with our stride.
			out.targetBankMode = in.freeArms ? FullBodyBankMode(out.movementMode) : out.movementMode;
		}
		out.combatMode = IsStrafeBankMode(out.targetBankMode);
		out.lowerBodyOnly = IsLowerBodyOnlyBankMode(out.targetBankMode);
		return out;
	}

	// Starfield stops animating the player model in first person. There are no clips for furniture, so the last pose
	// that Starfield gave the player there stands in for them. It sits the player down in third person and returns to
	// first person as soon as they are seated, so the pose has to be recorded on the way in.
	enum class FurniturePose : std::uint8_t
	{
		kForget,
		kKeep,
		kCapture,
		kHold,
	};

	[[nodiscard]] inline FurniturePose EvaluateFurniturePose(const LocomotionGateInput& in, const BankGateDecision& bank) noexcept
	{
		if (in.furnitureStage == State::FurnitureStage::kNone || in.furnitureStage == State::FurnitureStage::kGettingUp) return FurniturePose::kForget;
		const bool wanted = in.driverEnabled && in.enableMotionMatching && (in.externalLeaseMask & kOSFLease_FirstPersonPose) != 0u;
		if (!wanted || in.fullBodyActionHeld || in.osfBlocksLocomotion || bank.leaseYieldFullBody) return FurniturePose::kKeep;
		if (in.firstPersonPose) {
			return in.furnitureStage == State::FurnitureStage::kSeated && !in.starfieldShowsBody ? FurniturePose::kHold : FurniturePose::kKeep;
		}
		return in.isFirstPerson ? FurniturePose::kKeep : FurniturePose::kCapture;
	}

	[[nodiscard]] inline bool EvaluateWallProbeAllowed(
		const LocomotionGateInput& in,
		const BankGateDecision&    bank,
		bool                       activeBankAirborneOrLanding) noexcept
	{
		return bank.targetBankMode == BankMode::kHolsteredFullBody && in.weaponState == 0 &&
			in.hasPlayer && in.hasAuthVelocity &&
			!bank.leaseYieldMovement && !bank.leaseYieldAirborne && !in.extDriveActive &&
			!(in.externalLeaseMask & (kOSFLease_YieldUpperBody | kOSFLease_PreserveTeleportVel)) &&
			!in.animObjHeld && !in.powerCastHeld &&
			!in.isSneaking && !in.jumpKeyHeld && !in.activateKeyHeld &&
			!activeBankAirborneOrLanding && !in.inJumpState && !in.isInAir &&
			(!in.hasSyncJumpState || in.syncJumpState == 0) &&
			(!in.hasIsTouchingGround || in.isTouchingGround) &&
			!in.isLandingGraph && !in.isMantling && !in.isZeroG && !in.isSwimming &&
			!in.isClimbingLadder && !in.isInCover && !in.isSliding &&
			!in.isGravDashing && !in.isExternalGlide;
	}

	[[nodiscard]] inline const char* ResolveYieldReason(
		const LocomotionGateInput& in,
		AirborneYieldReason        airYieldReason) noexcept
	{
		if (!in.driverEnabled) return "disabled(F6)";
		if (!in.enableMotionMatching) return "motionMatchingOff";
		if (!in.firstPersonPose) {
			if (!in.isThirdPerson) return "cameraState";
			if (in.isFirstPerson) return "firstPerson";
		}
		if (in.weaponState != 0 && !in.enableCombatLocomotion) return "combatLocomotionOff";
		if (in.weaponState != 0 && !in.loweredWeapon360Active && !in.combatBankLoaded) return "weaponDrawn(noCombatBank)";
		if (in.isSittingOrSleeping) return "sitting";
		if (in.isFurnitureExit) return "furnitureExit";
		if (in.isPairedAnim) return "pairedAnim";
		if (in.isBleedingOut) return "bleedout";
		if (in.isStaggered) return "staggered";
		if (in.fullBodyActionHeld) return "interactionHold";
		if (in.animObjHeld) return "animObjStationary";
		if (in.powerCastHeld) return "powerCastStationary";
		if (in.osfBlocksLocomotion) return "osfScene";
		if ((in.externalLeaseMask & kOSFLease_YieldFullBodyPose) != 0u) return "externalFullBodyLease";
		if (airYieldReason != AirborneYieldReason::kNone) return AirborneController::YieldReasonName(airYieldReason);
		return "other";
	}

	[[nodiscard]] inline LocomotionGateDecision EvaluateLocomotionGate(
		const LocomotionGateInput& in,
		const BankGateDecision&    bank,
		const AirborneStepResult&  airStep,
		bool                       wallBlocked,
		bool                       hasDirectionalStops) noexcept
	{
		LocomotionGateDecision out{};
		out.wantsActive =
			(bank.targetBankMode != BankMode::kNone) &&
			!airStep.shouldYieldToVanilla;

		// 360 travel keeps its speeds and style over vanilla animations. Strafing stays native there.
		const bool drives360 =
			bank.movementMode == BankMode::kHolsteredFullBody ||
			bank.movementMode == BankMode::kWeaponLowered360LowerBody ||
			(bank.movementMode == BankMode::kHolsteredStrafeFullBody && in.directionalEnabled);
		out.combatSmoothActive = out.wantsActive && !drives360 && bank.combatMode;

		out.realNativeOverride =
			airStep.isAirbornePose ||
			airStep.shouldYieldToVanilla ||
			bank.externalMoveYield ||
			in.isSittingOrSleeping ||
			in.fullBodyActionHeld ||
			bank.stationaryAnimObj ||
			bank.stationaryPowerCast ||
			in.osfBlocksLocomotion ||
			bank.leaseYieldFullBody;

		out.allowPowerTargetAim =
			in.driverEnabled && (in.weaponState == 0) &&
			!in.isFirstPerson &&
			in.isThirdPerson &&
			!in.isSittingOrSleeping &&
			!in.fullBodyActionHeld &&
			!in.osfBlocksLocomotion &&
			!bank.leaseYieldFullBody &&
			!bank.externalMoveYield &&
			!airStep.isAirbornePose &&
			!airStep.shouldYieldToVanilla &&
			in.isPowerTargetAim &&
			in.powerCastHeld;

		const bool isBoostOrGlide =
			(in.hasSyncJumpState && in.syncJumpState == 3) ||
			in.isExternalGlide ||
			airStep.yieldReason == AirborneYieldReason::kBoostPack ||
			airStep.yieldReason == AirborneYieldReason::kModdedJetpack ||
			airStep.yieldReason == AirborneYieldReason::kExternalGlide;

		out.blockLowered360Special =
			in.isInCover || in.isSliding || in.isZeroG || in.isSwimming ||
			in.isClimbingLadder || in.isMantling || in.isGravDashing ||
			isBoostOrGlide || in.isFurnitureExit || in.isPairedAnim ||
			in.isStaggered || in.isBleedingOut || in.fullBodyActionHeld;

		// Floating turns the body and camera together, so 360 has to hand back the camera as well as the pose.
		using namespace Movement;
		out.facingBlockers =
			BlockIf(bank.stationaryAnimObj, kBlockAnimatedObject) |
			BlockIf(bank.stationaryPowerCast && !out.allowPowerTargetAim, kBlockPowerCast) |
			BlockIf(in.isInCover, kBlockCover) |
			BlockIf(in.isSliding, kBlockSlide) |
			BlockIf(in.isMantling, kBlockMantle) |
			BlockIf(in.isClimbingLadder, kBlockLadder) |
			BlockIf(in.isZeroG, kBlockZeroG) |
			BlockIf(in.isCarryingObject, kBlockCarriedObject);
		if (in.fullBodyActionHeld) {
			const auto action =
				BlockIf(in.isFurnitureExit, kBlockFurnitureExit) |
				BlockIf(in.isPairedAnim, kBlockPairedAnimation) |
				BlockIf(in.isStaggered, kBlockStagger) |
				BlockIf(in.isBleedingOut, kBlockBleedout) |
				BlockIf(in.isParalyzed, kBlockParalysis);
			out.facingBlockers |= action != 0u ? action : kBlockInteractionEnd;
		}

		// Pre-authorize the paired weapon-drawn SmoothMover mode while grounded so
		// 360 <-> combat-strafe carries velocity with zero 1-frame gap, also when a weapon is drawn.
		const bool smoothGrounded = !in.firstPersonPose && !airStep.isAirbornePose && !bank.externalMoveYield;
		out.allow360Smooth =
			(drives360 || (bank.movementMode == BankMode::kCombatLowerBody && in.holsteredBankLoaded)) &&
			!airStep.shouldYieldToVanilla &&
			smoothGrounded;
		out.allowCombatSmooth =
			(out.combatSmoothActive ||
			 (out.wantsActive && drives360 && in.combatBankLoaded)) &&
			smoothGrounded;

		out.allowDirectionalStops =
			!wallBlocked && out.wantsActive && out.allow360Smooth && !bank.combatMode &&
			!out.realNativeOverride && !out.blockLowered360Special &&
			!out.allowPowerTargetAim && !airStep.ownsPose &&
			hasDirectionalStops;

		out.additiveFlightEligible = IsAdditiveFlightEligible({
			.masterEnabled = in.driverEnabled,
			.motionMatchingEnabled = in.enableMotionMatching,
			.isThirdPerson = in.isThirdPerson,
			.isFirstPerson = in.isFirstPerson,
			.weaponDrawn = (in.weaponState != 0),
			.isSittingOrSleeping = in.isSittingOrSleeping,
			.isFurnitureExit = in.isFurnitureExit,
			.isPairedAnim = in.isPairedAnim,
			.isBleedingOut = in.isBleedingOut,
			.isStaggered = in.isStaggered,
			.fullBodyActionHeld = in.fullBodyActionHeld,
			.animObjHeld = in.animObjHeld,
			.powerCastHeld = in.powerCastHeld,
			.osfBlocksLocomotion = in.osfBlocksLocomotion,
			.externalLeaseMask = in.externalLeaseMask,
			.blockingLeaseMask = kOSFLease_YieldFullBodyPose | kOSFLease_YieldAirbornePose | kOSFLease_YieldUpperBody,
		});

		if (out.additiveFlightEligible) {
			switch (airStep.yieldReason) {
			case AirborneYieldReason::kBoostPack:
			case AirborneYieldReason::kModdedJetpack:
				out.yieldAirMode = AerialDynamicsMode::kBoost;
				break;
			case AirborneYieldReason::kGravDash:
				out.yieldAirMode = AerialDynamicsMode::kGravDash;
				break;
			case AirborneYieldReason::kExternalGlide:
				out.yieldAirMode = AerialDynamicsMode::kGlide;
				break;
			default:
				break;
			}
		}

		out.yieldReason = out.wantsActive ? "none" : ResolveYieldReason(in, airStep.yieldReason);
		return out;
	}
}
