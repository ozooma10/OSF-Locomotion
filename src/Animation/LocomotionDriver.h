#pragma once

// Runtime Phase 1 continuous motion-matching driver & BGSModelNode::rig->local stamper.
// Evaluates synchronously on the player's BGSModelNode::Update compose hook before original
// compose runs, so rig->world (and downstream telemetry/skinning) reflects the stamped pose
// with zero one-frame lag.

#include "Input/InputObserver.h"
#include "Telemetry/RigMath.h"

#include <cstdint>
#include <filesystem>
#include <string>

namespace RE
{
	class BGSModelNode;
	class PlayerCharacter;
}

namespace OSF::Locomotion::Animation
{
	struct FrameContext
	{
		double            nowSec = 0.0;
		std::uint32_t     engineFrameStamp = 0;
		bool              hasEngineFrameStamp = false;
		bool              isPaused = false;
		RigMath::Vec3     capsulePos{};
		float             headingRad = 0.0f;
		float             cameraYawRad = 0.0f;
		float             cameraPitchRad = 0.0f;
		std::uint32_t     cameraState = 0;
		std::uint8_t      weaponState = 0;
		bool              isWeaponLowered = false; // weapon unholstered in Relaxed (iSyncRelaxedReadyAlert==0) or GunDown (iIsGunDown>0) while not ADS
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
		bool              isClimbingLadder = false;// iLadderClimbState != 0
		bool              isInCover = false;       // bIsInCover
		bool              isSliding = false;       // SlideStart -> SneakStart graph event
		bool              isGravDashing = false;   // GravDashStart_Short/Medium/Long graph event
		bool              isExternalGlide = false; // ORLFlightGlideOn -> ORLFlightGlideOff graph event
		std::uint32_t     externalLeaseMask = 0u;  // OSFLocomotionLeaseFlags aggregate from CharacterBus
		bool              isSneaking = false;
		bool              isSprinting = false;
		bool              isSittingOrSleeping = false;
		bool              isFurnitureExit = false; // bIsFurnitureExit
		bool              isPairedAnim = false;    // bPairedLead
		bool              isBleedingOut = false;   // bIsBleedingOut || iState == 6
		bool              isStaggered = false;     // bIsStaggered
		bool              animObjActive = false;   // AnimObjActive != 0 || bHasAnimObjectVisible != 0 (aid/food/helmet/prop PlayIdles)
		bool              isPowerCasting = false;  // Starborn Power cast active (bLeftHandCasting / CastSelfStart / CastTargetStart -> CastEnd)
		bool              isPowerTargetAim = false;// Aimed Starborn Power cast windup+fire window (CastTargetStart -> SpellFireLeftHand + follow-through)
		bool              isScannerOpen = false;   // MonocleMenu / ControlMap kMonocle active
		bool              isWearingSpacesuit = false;
		bool              hasVitalExertion = false;
		float             vitalExertion = 0.0f;    // [0..1] Starfield live O2/CO2 depletion score
		bool              osfBlocksLocomotion = false;
		bool              hasPreRoot = false;
		bool              terrainProbeAllowed = false;
		RE::PlayerCharacter* player = nullptr;
		RigMath::Transform preRoot{};
		Input::Snapshot   input{};
	};

	// Per-frame secondary-motion diagnostics for CSV telemetry (dev builds only; all zero in release
	// and on frames where the layer was not applied to the stamped pose).
	struct SecondaryMotionDebug
	{
		float pelvisDynMm = 0.0f;          // secondary pelvis impact spring offset (mm, negative = dip)
		float toeBendDegL = 0.0f;          // applied toe articulation (+ = dorsiflex up)
		float toeBendDegR = 0.0f;
		float exertion = 0.0f;             // [0..1] smoothed exertion (tracked even while the pose layer yields)
		float breathChestPitchDeg = 0.0f;  // applied breathing chest pitch (+ = inhale)
		float posturePitchDeg = 0.0f;      // applied gravity/slope/fatigue forward torso pitch
		float slopeRollDeg = 0.0f;         // applied cross-slope torso roll
		float clavicleLiftDeg = 0.0f;      // applied shoulder rise (+) / sag (-)
		float tuckLeft = 0.0f;             // [0..1] applied corridor tuck intensity per side
		float tuckRight = 0.0f;
		float tuckProxLeft = 0.0f;         // [0..1] latest filtered wall proximity per side (pre-smoothing)
		float tuckProxRight = 0.0f;
		float tuckYawDeg = 0.0f;           // applied corridor torso yaw (+CW)
		float tuckRollDeg = 0.0f;          // applied corridor torso roll
		bool  isMicroStep = false;         // active clip is a 0.6 m precision micro-step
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
		const char*   lowerOwner = "vanilla";
		const char*   upperOwner = "vanilla";
		const char*   yieldReason = "none";
		SecondaryMotionDebug secondary{};
	};

	class LocomotionDriver
	{
	public:
		static LocomotionDriver& GetSingleton();

		// Loads holstered.mmdb + optional combat.mmdb from <plugin_dll_dir>/OSF/Locomotion/.
		bool LoadDefaultDatabase();
		bool LoadDatabaseFrom(const std::filesystem::path& a_mmdbPath);
		bool LoadCombatDatabaseFrom(const std::filesystem::path& a_mmdbPath);

		void SetEnabled(bool a_enabled) noexcept;
		[[nodiscard]] bool IsEnabled() const noexcept;
		[[nodiscard]] bool IsLoaded() const noexcept;

		// Called on SaveLoadEvent / TESLoadGameEvent to clear history, rig cache, and spring state.
		void OnWorldReset();

		// Called inside BGSModelNode::Update on the player BEFORE original compose.
		// Stamps rig->local->data in-place when active or smoothly releasing.
		DriverStatus PreComposeUpdate(RE::BGSModelNode* a_modelNode, const FrameContext& a_ctx);

		// Captures an externally authored full-body pose from rig->local (e.g. from a
		// PostLocomotion layer holding kOSFLease_YieldFullBodyPose) so releasing the lease
		// dead-blends smoothly from that exact pose & foot phase back into GASP locomotion.
		void CaptureExternalHandbackPose(RE::BGSModelNode* a_modelNode, double a_nowSec, float a_dt) noexcept;

	private:
		LocomotionDriver();
		~LocomotionDriver();

		struct Impl;
		std::unique_ptr<Impl> _impl;
	};
}
