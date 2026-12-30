#pragma once

// Match and write the player's local pose before BGSModelNode::Update
// composes world transforms for skinning.

#include "BuildConfig.h"
#include "Input/InputObserver.h"
#include "OSF/LocomotionAPI.h"
#include "Movement/DirectionalController.h"
#include "State/FurnitureStage.h"
#include "Telemetry/RigMath.h"
#if OSF_LOCOMOTION_DEV_TELEMETRY
#	include "Telemetry/BoneTrace.h"
#endif

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

namespace RE
{
	class BGSModelNode;
	class PlayerCharacter;
}

namespace OSF::Locomotion::Animation
{
#if OSF_LOCOMOTION_DEV_TELEMETRY
	// What F7 steps through: the packs in Packs, those in ComparePacks and Starfield without us.
	enum class CompareSet : std::uint8_t { kPacks, kComparePacks, kVanilla };

	[[nodiscard]] constexpr std::string_view ToString(CompareSet set) noexcept
	{
		return set == CompareSet::kPacks ? "NEW" : set == CompareSet::kComparePacks ? "EARLIER" : "VANILLA";
	}
#endif

	struct FrameContext
	{
		double            nowSec = 0.0;
		Movement::MovementFrame movement{};
		RigMath::Vec3     capsulePos{};
		float             headingRad = 0.0f;
		float             cameraYawRad = 0.0f;
		float             cameraPitchRad = 0.0f;
		std::uint32_t     cameraState = 0;
		std::uint8_t      weaponState = 0;
		bool              isWeaponLowered = false; // weapon unholstered in Relaxed (iSyncRelaxedReadyAlert==0) or GunDown (iIsGunDown>0) while not ADS
		bool              isGunPoseRaised = false; // Starfield holds the gun up, which can outlast isWeaponLowered turning true
		bool              isSighted = false;       // iIsSighted: aiming down the sights
		bool              isFirstPerson = false;
		bool              inJumpState = false;
		bool              hasSyncJumpState = false;
		std::int32_t      syncJumpState = 0;       // iSyncJumpState: 0=JumpLand, 1=JumpStart, 2=JumpFall, 3=JumpBoost
		bool              hasIsTouchingGround = false;
		bool              isTouchingGround = true; // bIsTouchingGround
		bool              isInAir = false;         // bIsInAir
		bool              isLandingGraph = false;  // bIsLanding
		bool              hasGravityScale = false;
		float             nativeGravityScale = 1.0f;  // fGravityScale = Actor::GetGravityScale() (Earth G's)
		bool              hasNativeSpeed = false;
		float             nativeSpeed = 0.0f;         // Speed graph var (m/s target speed; drops on ADS/walk)
		bool              isMantling = false;      // bIsMantling
		bool              isZeroG = false;         // iSyncGravity == 1 || iState == 7
		bool              isSwimming = false;      // iState == 8 || iSyncSwimState != 0
		bool              isClimbingLadder = false;// Movement::LadderClimb
		bool              isInCover = false;       // bIsInCover
		bool              isSliding = false;       // Guarded slide graph flag and event fallback
		bool              isEvading = false;       // A roll another mod plays in the player graph
		bool              isGravDashing = false;   // GravDashStart_Short/Medium/Long graph event
		bool              isExternalGlide = false; // ORLFlightGlideOn -> ORLFlightGlideOff graph event
		std::uint32_t     externalLeaseMask = 0u;  // OSFLocomotionLeaseFlags aggregate from CharacterBus
		bool              isSneaking = false;
		bool              isSprinting = false;
		bool              isSittingOrSleeping = false;
		State::FurnitureStage furnitureStage{};
		bool              isFurnitureExit = false; // bIsFurnitureExit
		bool              isPairedAnim = false;    // Either participant in a native paired animation
		bool              isBleedingOut = false;   // bIsBleedingOut || iState == 6
		bool              isStaggered = false;     // bIsStaggered
		bool              isAttackingOrBlocking = false; // iAttackState0 or iAttackState2 != 0, or bIsBlocking
		bool              animObjActive = false;   // AnimObjActive != 0 || bHasAnimObjectVisible != 0 (aid/food/helmet/prop PlayIdles)
		bool              isPowerCasting = false;  // Starborn Power cast active (bLeftHandCasting / CastSelfStart / CastTargetStart -> CastEnd)
		bool              isPowerTargetAim = false;// Aimed Starborn Power cast windup+fire window (CastTargetStart -> SpellFireLeftHand + follow-through)
		bool              isScannerOpen = false;   // MonocleMenu / ControlMap kMonocle active
		bool              isCarryingObject = false;// State::IsCarryingObject
		bool              isWearingSpacesuit = false;
		bool              osfBlocksLocomotion = false;
		bool              hasPreRoot = false;
		RE::PlayerCharacter* player = nullptr;
		RigMath::Transform preRoot{};
		Input::Snapshot   input{};
#if OSF_LOCOMOTION_DEV_TELEMETRY
		Telemetry::BoneTraceFrame* boneTrace = nullptr;
#endif
	};

	// Per-frame secondary-motion diagnostics for CSV telemetry (dev builds only; all zero in release
	// and on frames where the layer was not applied to the stamped pose).
	struct SecondaryMotionDebug
	{
		float pelvisDynMm = 0.0f;          // secondary pelvis impact spring offset (mm, negative = dip)
		float toeBendDegL = 0.0f;          // applied toe articulation (+ = dorsiflex up)
		float toeBendDegR = 0.0f;
		float posturePitchDeg = 0.0f;      // applied slope forward/downhill torso pitch
		float slopeRollDeg = 0.0f;         // applied cross-slope torso roll
		bool  isMicroStep = false;         // active clip is a 0.6 m precision micro-step
#if OSF_LOCOMOTION_DEV_TELEMETRY
		float wallBrace = 0.0f;
		bool  wallBlocked = false;
		Telemetry::WallStudyTrace wallStudy{};
#endif
	};

	struct DriverStatus
	{
		bool          loaded = false;
		bool          enabled = true;
		bool          active = false;      // stamping MM pose (or inertialized release)
		std::int16_t  clipIndex = -1;
		float         localFrame = 0.0f;
		float         localTimeSec = 0.0f;
		float         playRate = 1.0f;
		float         smoothedVelX = 0.0f;
		float         smoothedVelY = 0.0f;
		float         verticalVelZ = 0.0f;
		float         horizontalSpeedMps = 0.0f;
		float         desiredSpeedMps = 0.0f;
		float         effectiveGravityG = 1.0f;
		float         groundDistanceM = -1.0f;
		std::uint8_t  bankMode = 0u;       // OSFLocomotionBankMode
		std::uint8_t  airbornePhase = 0u;  // OSFLocomotionAirbornePhase
		std::uint8_t  gait = 0u;           // OSFLocomotionGait
		bool          inReversalPivot = false;
		bool          boostPackActive = false;
		bool          justTouchedDown = false;
		bool          isHeavyLanding = false;
		float         landingImpactSpeedMps = 0.0f;
		float         speedScale = 1.0f;
		float         groundNormal[3]{ 0.0f, 0.0f, 1.0f };
		std::int8_t   slopeGrade = 0;
		float         visualHeadingRad = 0.0f;
		const char*   lowerOwner = "vanilla";
		const char*   upperOwner = "vanilla";
		const char*   yieldReason = "none";
		SecondaryMotionDebug secondary{};
	};

	struct LocomotionPack;

	class LocomotionDriver
	{
	public:
		static LocomotionDriver& GetSingleton();

		// Releases require the complete pack. Development uses loose source assets.
		[[nodiscard]] bool LoadDefaultDatabase(const std::filesystem::path& pluginDir);

		[[nodiscard]] bool IsLoaded() const noexcept;

		// Called on SaveLoadEvent / TESLoadGameEvent to clear history, rig cache, and spring state.
		void OnWorldReset();

		// Called inside BGSModelNode::Update on the player BEFORE original compose.
		// Stamps rig->local->data in-place when active or smoothly releasing.
		// The driver may project the caller's private pose inputs along a wall.
		DriverStatus PreComposeUpdate(RE::BGSModelNode* modelNode, FrameContext& ctx);

		// Replays can write a fresh local buffer, but must never bind a new rig or advance state.
		[[nodiscard]] bool RestampCachedPose(RE::BGSModelNode* modelNode,
			const OSFLocomotionBlackboardV1& replay) noexcept;

		// Captures an externally authored full-body pose from rig->local (e.g. from a
		// PostLocomotion layer holding kOSFLease_YieldFullBodyPose) so releasing the lease
		// dead-blends smoothly from that exact pose & foot phase back into GASP locomotion.
		void CaptureExternalHandbackPose(RE::BGSModelNode* modelNode, double nowSec, float deltaTime) noexcept;

#if OSF_LOCOMOTION_DEV_TELEMETRY
		// Steps to the next set for the rest of the session. The next composed frame blends to it.
		// Call from the input callback only.
		CompareSet NextCompareSet() noexcept;
		[[nodiscard]] CompareSet CurrentCompareSet() const noexcept;
		// IDs of the loaded packs. Empty for a set that plays the built-in animations.
		[[nodiscard]] std::string_view PackNames(CompareSet set) const noexcept;
#endif

		struct Impl;

	private:
		LocomotionDriver();
		~LocomotionDriver();

		void InstallHolstered(const std::filesystem::path& source, LocomotionPack& assets,
			const std::filesystem::path& pluginDir);
		bool InstallCombat(const std::filesystem::path& source, LocomotionPack& assets);

		void RefreshCombatIdle();
		bool SelectPlayerPacks(const FrameContext& ctx, bool combat, bool firstPerson, std::string_view surface);

		std::unique_ptr<Impl> m_impl;
	};
}
