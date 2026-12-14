#pragma once

// ============================================================================
// OSF Locomotion — Public Zero-Dependency C-ABI Interop Header (v1.1)
// ============================================================================
// Drop this single header into any Starfield 1.16.244+ SFSE plugin (zero build
// or link dependency on OSF Locomotion or CommonLibSF).
//
// Runtime discovery:
//   HMODULE mod = GetModuleHandleW(L"OSF Locomotion.dll");
//   if (mod) {
//       auto fn = reinterpret_cast<OSF_RequestLocomotionAPI_t>(
//           GetProcAddress(mod, "OSF_RequestLocomotionAPI"));
//       if (fn) {
//           const auto* api = fn(OSF_LOCOMOTION_API_VERSION_1);
//           // check api != nullptr && (api->apiVersion >> 16) == 1
//       }
//   }
//
// Design principles:
//   1. Shared Read-Only Blackboard: one per-frame player movement, input, ground,
//      and pose snapshot so parkour, camera, aerial, facial/breathing, and
//      headtracking mods do not each re-reverse Starfield offsets or hooks.
//   2. Priority-Free Bitmask Control Leases: cleanly yield specific OSF Locomotion
//      responsibilities (movement, airborne pose, full-body pose, upper body,
//      head/neck, teleport velocity guard) with TTL auto-expiry and load safety.
//   3. Hook-Free External Movement Drive: submit prioritized, TTL-guarded 3D
//      velocity and heading drives (slides, vaults, ledge climbs, wall-runs,
//      dodge rolls) straight through OSF Locomotion's verified Havok movement
//      hooks, with automatic exit-velocity carry back into SmoothMover.
//   4. Ordered Pre-Compose Pose Layers + Two-Way Inertialized Handoff:
//        - kOSFPoseStage_ActionOverride (50)  : full-body actions (Parkour/Dodge)
//          with automatic Locomotion -> Action and Action -> Locomotion Dead
//          Blending + exact foot-phase matching on return.
//        - kOSFPoseStage_PostLocomotion (100) : breathing, headtracking, recoil,
//          upper-body overlays (layer cleanly over BOTH Locomotion and Parkour).
//        - kOSFPoseStage_PreComposeFinal (200): MetaHuman / final rig consumers.
//   5. Shared World Raycast Probes & AnimGraph Event / Footstep Audio Bus:
//      batch player-ignoring Havok raycasts, AnimGraph tag listeners, and native
//      surface-material footstep/landing emission with zero duplicate engine hooks.
// ============================================================================

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Semantic version encoded as (major << 16) | minor.
#define OSF_LOCOMOTION_API_MAJOR       1u
#define OSF_LOCOMOTION_API_MINOR       1u
#define OSF_LOCOMOTION_API_VERSION_1   ((OSF_LOCOMOTION_API_MAJOR << 16) | 0u)
#define OSF_LOCOMOTION_API_VERSION_1_1 ((OSF_LOCOMOTION_API_MAJOR << 16) | OSF_LOCOMOTION_API_MINOR)

typedef uint64_t OSFLocomotionLeaseHandle;
typedef uint64_t OSFPoseLayerHandle;
typedef uint64_t OSFMovementDriveHandle;
typedef uint64_t OSFGraphEventHandle;

#define OSF_LOCOMOTION_INVALID_HANDLE  0ull

// ----------------------------------------------------------------------------
// Control Lease Flags (combine with bitwise OR)
// ----------------------------------------------------------------------------
enum OSFLocomotionLeaseFlags : uint32_t
{
	kOSFLease_None                 = 0u,

	// Yield OSF Locomotion's SmoothMover & built-in 360-degree facing redirection
	// so the caller (e.g. Glide, Blink, Grav Dash, custom movement mode) owns
	// capsule velocity/heading without fighting grounded movement hooks.
	// Note: If you instead drive velocity through SubmitMovementDrive, you do NOT
	// need to set kOSFLease_YieldMovement (active drives take precedence cleanly).
	kOSFLease_YieldMovement        = 1u << 0,

	// Yield OSF Locomotion's entire pose driver (triggers smooth Dead Blending
	// release into the engine or kOSFPoseStage_ActionOverride pose, and automatically
	// caches the external pose + foot FK for zero-pop inertialized return when released).
	kOSFLease_YieldFullBodyPose    = 1u << 1,

	// Yield ONLY OSF Locomotion's AirborneController (JumpStart / StepOff / FallLoop /
	// PreLand / Landing) while keeping grounded motion matching active. Ideal for
	// custom glide/fall mods (e.g. Glide, Stop Flailing While Falling).
	kOSFLease_YieldAirbornePose    = 1u << 2,

	// Suppress OSF Locomotion's C_Neck / C_Neck_Twist / C_Neck1 / C_Head stamping
	// and built-in head look-at so an external headtracking / facial behavior graph
	// or vanilla dialogue look-at owns the neck & head cleanly.
	kOSFLease_YieldHeadNeck        = 1u << 3,

	// Suppress SmoothMover's >2.0m single-frame teleport velocity zeroing so
	// momentum-preserving teleports (e.g. Blink) carry speed through smoothly.
	kOSFLease_PreserveTeleportVel  = 1u << 4,

	// Reserve upper body above C_Spine1 for an external upper-body/action layer
	// while keeping OSF Locomotion's lower-body motion matching + mathematically
	// exact 4-bone C_Spine..C_Chest waist bridge active.
	kOSFLease_YieldUpperBody          = 1u << 5,

	// Keep Starfield's hidden native AnimGraph footsteps suppressed while this lease is
	// held (e.g. during OSF Parkour vaults/mantles/slides/rolls that emit their own
	// Foley-timed footsteps via EmitFootstep).
	kOSFLease_SuppressVanillaFootsteps = 1u << 6,

	// Take over Starfield's native PlayerCharacter::TryStartMantle trigger while held
	// (recommended as a persistent lease for an active parkour/traversal plugin so there
	// is one unified traversal system instead of competing vanilla mantle triggers; when
	// released or disabled, vanilla mantle immediately resumes untouched).
	kOSFLease_TakeOverVanillaMantle    = 1u << 7,
};

// Optional lease lifecycle flags.
enum OSFLocomotionLeaseOptions : uint32_t
{
	// Default: lease is automatically cleared on SaveLoadEvent / TESLoadGameEvent
	// (safe default for transient abilities like Parkour maneuvers, Blink, Glide).
	kOSFLeaseOpt_Default             = 0u,

	// Keep the lease active across save/load transitions (recommended for always-on
	// systemic mods such as a headtracking or facial behavior graph).
	kOSFLeaseOpt_PersistAcrossLoads  = 1u << 0,
};

// ----------------------------------------------------------------------------
// Blackboard Enums & Bitfields
// ----------------------------------------------------------------------------
enum OSFLocomotionBankMode : uint8_t
{
	kOSFBank_None             = 0u,
	kOSFBank_HolsteredFull    = 1u,
	kOSFBank_CombatLowerBody  = 2u,
};

enum OSFLocomotionAirbornePhase : uint8_t
{
	kOSFAir_Grounded  = 0u,
	kOSFAir_JumpStart = 1u,
	kOSFAir_StepOff   = 2u,
	kOSFAir_FallLoop  = 3u,
	kOSFAir_PreLand   = 4u,
	kOSFAir_Landing   = 5u,
};

enum OSFLocomotionGait : uint8_t
{
	kOSFGait_Idle   = 0u,
	kOSFGait_Walk   = 1u,
	kOSFGait_Run    = 2u,
	kOSFGait_Sprint = 3u,
	kOSFGait_Crouch = 4u,
};

enum OSFBlackboardFlags : uint8_t
{
	kOSFBB_FirstPerson = 1u << 0,
	kOSFBB_Sneaking    = 1u << 1,
	kOSFBB_Sprinting   = 1u << 2,
	kOSFBB_InAir       = 1u << 3,
	kOSFBB_ZeroG       = 1u << 4,
	kOSFBB_Swimming    = 1u << 5,
	kOSFBB_InCover     = 1u << 6,
	kOSFBB_Mantling    = 1u << 7,
};

enum OSFBlackboardExtFlags : uint8_t
{
	kOSFBBExt_Sliding         = 1u << 0,
	kOSFBBExt_GravDashing     = 1u << 1,
	kOSFBBExt_ExternalGlide   = 1u << 2,
	kOSFBBExt_SittingOrSleep  = 1u << 3,
	kOSFBBExt_WearingSpacesuit= 1u << 4,
	kOSFBBExt_InReversalPivot = 1u << 5,
	kOSFBBExt_Paused          = 1u << 6,
	kOSFBBExt_OSFSceneActive  = 1u << 7,
};

enum OSFBlackboardExtFlags2 : uint32_t
{
	kOSFBBExt2_None                = 0u,
	kOSFBBExt2_BoostPackActive     = 1u << 0, // Native boostpack or modded jetpack thrust active
	kOSFBBExt2_TeleportCarryActive = 1u << 1, // Active NotifyTeleportCarry (Blink) window or PreserveTeleportVel lease
	kOSFBBExt2_HeavyLanding        = 1u << 2, // Heavy landing impact (set on touchdown and throughout kOSFAir_Landing)
	kOSFBBExt2_ScannerOpen         = 1u << 3, // Hand Scanner (MonocleMenu / kMonocle) active
	kOSFBBExt2_JustTouchedDown     = 1u << 4, // 1-frame rising-edge pulse on touchdown from airborne
	kOSFBBExt2_ClimbingLadder      = 1u << 5, // Native ladder climb active (iLadderClimbState != 0)
	kOSFBBExt2_Staggered           = 1u << 6, // Player staggered (bIsStaggered)
	kOSFBBExt2_BleedingOut         = 1u << 7, // Player bleeding out (bIsBleedingOut || iState == 6)
	kOSFBBExt2_AnimObjActive       = 1u << 8, // Native AnimObject active (aid/helmet/food/prop)
	kOSFBBExt2_ExternalPoseActive  = 1u << 9, // External full-body pose lease (kOSFLease_YieldFullBodyPose) active
	kOSFBBExt2_PowerCasting        = 1u << 10,// Starborn Power cast active (bLeftHandCasting / CastSelf / CastTarget)
	kOSFBBExt2_FurnitureExit       = 1u << 11,// Native furniture exit transition active (bIsFurnitureExit)
	kOSFBBExt2_PairedAnim          = 1u << 12,// Native paired animation active (bPairedLead)
	kOSFBBExt2_WeaponLowered       = 1u << 13,// Weapon is drawn but in relaxed/lowered gun-down posture
};

// Starfield 1.16.244+ PlayerCamera::CameraState constant for standard third-person gameplay.
#define OSF_CAMERA_STATE_THIRD_PERSON  20u

enum OSFBlackboardInputFlags : uint32_t
{
	kOSFInput_None         = 0u,
	kOSFInput_UsingGamepad = 1u << 0, // Analog left stick active
	kOSFInput_SprintHeld   = 1u << 1, // Live ControlMap Sprint binding held
	kOSFInput_JumpHeld     = 1u << 2, // Live ControlMap Jump binding held
	kOSFInput_CrouchHeld   = 1u << 3, // Live ControlMap Sneak/Crouch binding held
	kOSFInput_ActivateHeld = 1u << 4, // Live ControlMap Activate binding held
	kOSFInput_DrawHeld     = 1u << 5, // Live ControlMap ReadyWeapon/Draw binding held
};

// Per-frame read-only player movement, input, ground & animation state snapshot.
// Always set structSize = sizeof(OSFLocomotionBlackboardV1) before calling GetPlayerBlackboard.
typedef struct OSFLocomotionBlackboardV1
{
	uint32_t structSize;              // sizeof(OSFLocomotionBlackboardV1)
	uint32_t engineFrameStamp;        // Starfield BGSModelNode frame stamp
	double   timestampSec;            // Monotonic steady clock seconds

	float    capsulePos[3];           // World XYZ (meters, Starfield RH Z-up)
	float    capsuleVel[3];           // Smoothed world velocity XYZ (m/s)
	float    horizontalSpeedMps;      // Measured horizontal speed (m/s)
	float    desiredSpeedMps;         // Input-requested target horizontal speed (m/s)

	float    headingRad;              // Player world yaw (radians, CW from +Y)
	float    cameraYawRad;            // World camera yaw (radians, CW from +Y)
	float    cameraPitchRad;          // World camera pitch (+ up, - down)
	float    gravityScaleG;           // Effective gravity in Earth G's (<= 0.02 = Zero-G)
	float    groundDistanceM;         // Downward clearance (m), or -1.0f when not probed

	float    playRate;                // Active motion-matched clip play rate
	float    localTimeSec;            // Active motion-matched clip local time (s)
	int32_t  clipIndex;               // Active clip index in current bank, or -1

	uint8_t  locomotionActive;        // 1 while OSF Locomotion is stamping or releasing pose
	uint8_t  bankMode;                // OSFLocomotionBankMode
	uint8_t  airbornePhase;           // OSFLocomotionAirbornePhase
	uint8_t  gait;                    // OSFLocomotionGait
	uint8_t  weaponState;             // 0 = holstered, >0 = weapon drawn/ready
	uint8_t  cameraState;             // Starfield PlayerCamera state enum value
	uint8_t  flags;                   // OSFBlackboardFlags bitmask
	uint8_t  extFlags;                // OSFBlackboardExtFlags bitmask

	uint32_t activeLeaseMask;         // Bitwise OR of all currently active external leases
	float    simDtSec;                // Authoritative physics FilterMovementData dt (s), or 0.0f if unavailable
	float    landingImpactSpeedMps;   // Peak downward impact speed (m/s) on touchdown / kOSFAir_Landing, else 0.0f
	uint32_t extFlags2;               // OSFBlackboardExtFlags2 bitmask

	// Live player controls & ground context (eliminates duplicate InputObserver / TerrainProbe hooks)
	float    inputMoveX;              // Normalized camera-relative strafe input [-1, +1] (+right)
	float    inputMoveY;              // Normalized camera-relative forward input [-1, +1] (+forward)
	uint32_t inputFlags;              // OSFBlackboardInputFlags bitmask
	float    speedScale;              // Effective Starfield SpeedMult ratio (1.0 = normal, >1.0 = buffed)
	float    groundNormal[3];         // Latest walkable world ground normal XYZ (defaults to {0, 0, 1})
	int8_t   slopeGrade;              // Filtered travel slope grade (-1 downhill, 0 flat, +1 uphill)
	uint8_t  externalMoveDriveActive; // 1 while an external SubmitMovementDrive override is active
	uint8_t  havokWallContact;        // v1.1: 1 when bhkCharacterController+0x4B3 wall-contact/mantle flag is set
	uint8_t  reserved0;               // Zero-filled alignment padding
	float    havokCapsuleRadiusM;     // v1.1: live bhkCharacterController+0x3B0 capsule radius (m; default 0.35f)
	uint32_t reserved2;               // Zero-filled for forward ABI compatibility
	float    havokWallNormal[3];      // v1.1 tail: outward world wall normal from bhkCharacterController+0x120 (unit XYZ, or {0,0,0})
	float    reserved3;               // Zero-filled alignment padding
} OSFLocomotionBlackboardV1;

// ----------------------------------------------------------------------------
// External Movement Drive (Hook-Free Parkour / Traversal / Dodge Velocity)
// ----------------------------------------------------------------------------
enum OSFMovementDriveFlags : uint32_t
{
	kOSFMoveDrive_None             = 0u,

	// Replace actor horizontal XY velocity with velWorld[0..1] (m/s) inside
	// Starfield's ApplyMovement / ArbiterSetDelta (preserves Havok world collision).
	kOSFMoveDrive_OverrideXY       = 1u << 0,

	// Replace actor vertical Z velocity with velWorld[2] (m/s) (vault arc, climb, wall-run).
	kOSFMoveDrive_OverrideZ        = 1u << 1,

	// Add velWorld[2] * dt onto Starfield's existing vertical delta instead of replacing it.
	// Ignored if kOSFMoveDrive_OverrideZ is also set.
	kOSFMoveDrive_AdditiveZ        = 1u << 2,

	// Smoothly steer player yaw toward targetHeadingRad at up to maxYawRateRadS (rad/s).
	kOSFMoveDrive_TargetHeading    = 1u << 3,

	// Directly apply angular yaw velocity yawRateRadS (rad/s, CW positive).
	// Takes precedence over kOSFMoveDrive_TargetHeading if both are set.
	kOSFMoveDrive_YawRate          = 1u << 4,

	// When this drive ends/releases, seed SmoothMover with the drive's final XY velocity
	// so exiting a slide, vault, roll, or dash flows seamlessly into Sprint/Run.
	kOSFMoveDrive_SeedExitVelocity = 1u << 5,
};

typedef struct OSFMovementDriveV1
{
	uint32_t structSize;        // sizeof(OSFMovementDriveV1)
	uint32_t flags;             // OSFMovementDriveFlags bitmask
	int32_t  priority;          // Higher priority wins when multiple drives are live
	uint32_t ttlMs;             // Heartbeat expiry in ms (clamped to [16, 2000] ms; never infinite)
	float    velWorld[3];       // World velocity XYZ (m/s; clamped to +-35 m/s XY, +-25 m/s Z)
	float    targetHeadingRad;  // Desired world yaw (radians, CW from +Y) for TargetHeading
	float    maxYawRateRadS;    // Max yaw speed (rad/s; <= 0 uses 12.0 rad/s) for TargetHeading
	float    yawRateRadS;       // Direct angular velocity (rad/s, CW+) for YawRate
} OSFMovementDriveV1;

// ----------------------------------------------------------------------------
// Ordered Pre-Compose Pose Layer Pipeline
// ----------------------------------------------------------------------------
// Callbacks execute synchronously on the player's BGSModelNode::Update.
// A compatible OSF Animation owns this hook when both plugins are installed.
enum OSFPoseLayerStage : uint32_t
{
	// Runs BEFORE OSF Locomotion's pose driver, immediately after Starfield's
	// native AnimGraph writes base rig->local. Ideal for full-body Parkour,
	// Dodge, or Traversal pose drivers holding kOSFLease_YieldFullBodyPose:
	//   - On entry: OSF Locomotion automatically dead-blends FROM GASP INTO
	//     your ActionOverride pose (configurable via SetPoseHandoffBlend).
	//   - On exit:  OSF Locomotion automatically dead-blends FROM your final
	//     ActionOverride pose back INTO the foot-phase-matched GASP clip
	//     (zero 1-frame vanilla pop!).
	//   - PostLocomotion layers (breathing/headtracking) still layer on top!
	kOSFPoseStage_ActionOverride  = 50u,

	// Runs immediately after OSF Locomotion stamps rig->local (or leaves engine /
	// ActionOverride pose when yielded). Ideal for breathing additives,
	// headtracking / neck look-at, procedural recoil, or upper-body overlays.
	kOSFPoseStage_PostLocomotion  = 100u,

	// Runs after PostLocomotion and any shared Animation blend/contact edits.
	// OSFComposeAPI.h offers paired callbacks after this stage and after native
	// composition. Legacy Animation hook chains cannot guarantee final ordering.
	kOSFPoseStage_PreComposeFinal = 200u,
};

typedef struct OSFPoseLayerContextV1
{
	uint32_t                         structSize;         // sizeof(OSFPoseLayerContextV1)
	uint32_t                         stage;              // OSFPoseLayerStage
	void*                            playerActor;        // RE::PlayerCharacter*
	void*                            bgsModelNode;       // RE::BGSModelNode*
	float*                           rigLocalTransforms; // rig->local->data (rigBoneCount * 16 floats)
	uint16_t                         rigBoneCount;       // Number of 4x4 NiTransform slots in rigLocalTransforms
	uint8_t                          hasActorRootWorld;  // 1 if actorRootWorld contains the valid pre-compose root transform
	uint8_t                          reserved0;
	uint32_t                         reserved1;
	const OSFLocomotionBlackboardV1* blackboard;         // Current frame's read-only blackboard
	float                            actorRootWorld[16]; // Pre-compose actor root NiTransform ([0..11]=3x3 rows, [12..14]=XYZ, [15]=scale)
} OSFPoseLayerContextV1;

typedef void(__cdecl* OSFPoseLayerCallbackV1)(const OSFPoseLayerContextV1* a_ctx, void* a_userData);

// ----------------------------------------------------------------------------
// World / Obstacle Havok Raycast Probes (Player-Ignoring, Batch-Friendly)
// ----------------------------------------------------------------------------
enum OSFWorldRayFlags : uint32_t
{
	kOSFRay_None          = 0u,
	// Enable Starfield's 8-point stair/ledge multi-ray fallback (best for downward
	// ground or ledge-top probes; leave unset for crisp horizontal obstacle/wall rays).
	kOSFRay_AllowMultiRay = 1u << 0,
};

typedef struct OSFWorldRayRequestV1
{
	float    startWorld[3];   // Ray start in world XYZ (meters, Starfield RH Z-up)
	float    endWorld[3];     // Ray end in world XYZ (meters; segment length clamped to <= 32.0 m)
	uint32_t flags;           // OSFWorldRayFlags bitmask
	float    minNormalZ;      // Reject hits with hitNormal[2] < minNormalZ (-1.0f accepts all surfaces incl. walls/ceilings)
} OSFWorldRayRequestV1;

typedef struct OSFWorldRayHitV1
{
	uint8_t  hit;             // 1 if a valid hit satisfied minNormalZ, else 0
	uint8_t  hitSingleRay;    // 1 if primary single ray hit, 0 if multi-ray fallback hit
	uint8_t  reserved[2];
	float    hitPos[3];       // World hit point XYZ (meters)
	float    hitNormal[3];    // Unit world surface normal XYZ
	float    distanceM;       // Distance from startWorld to hitPos (meters)
	float    fraction;        // Normalized hit fraction along ray segment [0, 1]
} OSFWorldRayHitV1;

// Native Havok sphere-sweep probes (v1.1) — backed by Starfield's hknpWorld::castShape
// with vanilla TryStartMantle's player-ignoring collision filter so obstacle clearance and
// ledge-top landings validate the real 3D Havok capsule volume instead of thin 1D rays.
enum OSFWorldSweepFlags : uint32_t
{
	kOSFSweep_None                  = 0u,
	// Accept only static or keyframed bodies ((body+0x54) & 5), matching vanilla TryStartMantle
	// so loose clutter props cannot trigger climbs or ledges.
	kOSFSweep_StaticOrKeyframedOnly = 1u << 0,
};

typedef struct OSFWorldSphereSweepRequestV1
{
	float    startWorld[3];   // Sphere center start in world XYZ (meters, RH Z-up)
	float    endWorld[3];     // Sphere center end in world XYZ (meters; segment length clamped to <= 16.0 m)
	float    radiusM;         // Sphere radius (meters; clamped to [0.05, 0.75]; <= 0 uses live player capsule radius)
	float    minNormalZ;      // Reject non-penetrating hits with hitNormal[2] < minNormalZ (-1.0f accepts all surfaces)
	uint32_t flags;           // OSFWorldSweepFlags bitmask
	uint32_t reserved;        // Zero-filled
} OSFWorldSphereSweepRequestV1;

typedef struct OSFWorldSphereSweepHitV1
{
	uint8_t  hit;                 // 1 if sweep hit a valid surface (or started penetrating), else 0
	uint8_t  initialPenetration;  // 1 if sphere started already intersecting solid geometry (fraction <= 0)
	uint8_t  isStaticOrKeyframed; // 1 if hit Havok body is static or keyframed ((body+0x54) & 5)
	uint8_t  reserved;
	float    hitPos[3];           // Contact point on obstacle surface (world XYZ, meters)
	float    hitNormal[3];        // Unit outward surface normal XYZ
	float    centerAtHit[3];      // Sphere center position at contact (start + delta * fraction)
	float    distanceM;           // Traveled distance from startWorld to centerAtHit (meters)
	float    fraction;            // Normalized hit fraction along segment [0, 1]
} OSFWorldSphereSweepHitV1;

// ----------------------------------------------------------------------------
// Shared AnimGraph Event Bus & Native Footstep / Surface Audio
// ----------------------------------------------------------------------------
enum OSFGraphEventSource : uint32_t
{
	kOSFGraphEvent_Notify = 1u << 0, // Incoming NotifyAnimationGraphImpl trigger sent to player
	kOSFGraphEvent_Sink   = 1u << 1, // Outgoing BSAnimationGraphEvent emitted by player's graph
	kOSFGraphEvent_All    = kOSFGraphEvent_Notify | kOSFGraphEvent_Sink,
};

typedef struct OSFGraphEventV1
{
	uint32_t    structSize;  // sizeof(OSFGraphEventV1)
	uint32_t    source;      // kOSFGraphEvent_Notify or kOSFGraphEvent_Sink
	const char* tag;         // Null-terminated event tag (e.g. "JumpStart", "JumpLand", "SlideStart")
	const char* payload;     // Null-terminated payload (empty string "" if none)
} OSFGraphEventV1;

typedef void(__cdecl* OSFGraphEventCallbackV1)(const OSFGraphEventV1* a_event, void* a_userData);

enum OSFFootstepSoundKind : uint32_t
{
	kOSFFootstep_Left        = 1u, // FootLeft
	kOSFFootstep_Right       = 2u, // FootRight
	kOSFFootstep_SprintLeft  = 3u, // FootSprintLeft (vault/wall-run heavy step)
	kOSFFootstep_SprintRight = 4u, // FootSprintRight
	kOSFFootstep_SneakLeft   = 5u, // FootSneakLeft (soft crouch/scuff)
	kOSFFootstep_SneakRight  = 6u, // FootSneakRight
	kOSFFootstep_JumpUp      = 7u, // JumpUp (vault push-off / wall-kick)
	kOSFFootstep_JumpLand    = 8u, // JumpLand (vault land / roll impact)
};

// ----------------------------------------------------------------------------
// Exported C Function Table (v1.1)
// ----------------------------------------------------------------------------
typedef struct OSFLocomotionAPIv1
{
	uint32_t structSize;   // sizeof(OSFLocomotionAPIv1)
	uint32_t apiVersion;   // OSF_LOCOMOTION_API_VERSION_1_1

	// --- 1. Blackboard ------------------------------------------------------
	// Copies the latest player blackboard snapshot into *a_out.
	// Caller must set a_out->structSize = sizeof(OSFLocomotionBlackboardV1).
	// Returns 1 if a valid snapshot was copied, 0 before the first player frame.
	uint8_t(__cdecl* GetPlayerBlackboard)(OSFLocomotionBlackboardV1* a_out);

	// --- 2. Control Leases --------------------------------------------------
	// Acquires a control lease with the requested OSFLocomotionLeaseFlags.
	//   a_ownerTag : short ASCII owner label for diagnostics (e.g. "OSFParkour.Vault")
	//   a_flags    : bitwise OR of OSFLocomotionLeaseFlags
	//   a_ttlMs    : 0 = manual release only; >0 = auto-expire after a_ttlMs milliseconds
	//   a_options  : OSFLocomotionLeaseOptions (0 = clear on save/load; bit 0 = persist)
	// Returns non-zero handle on success, or OSF_LOCOMOTION_INVALID_HANDLE on failure.
	OSFLocomotionLeaseHandle(__cdecl* AcquireLease)(
		const char* a_ownerTag,
		uint32_t    a_flags,
		uint32_t    a_ttlMs,
		uint32_t    a_options);

	// Updates flags and/or refreshes TTL on an active lease without reallocating.
	// Returns 1 if the lease is still valid and was updated, 0 if expired/unknown.
	uint8_t(__cdecl* RefreshLease)(
		OSFLocomotionLeaseHandle a_handle,
		uint32_t                 a_flags,
		uint32_t                 a_ttlMs);

	// Releases a previously acquired lease. Safe to call with invalid/expired handles.
	void(__cdecl* ReleaseLease)(OSFLocomotionLeaseHandle a_handle);

	// Returns the current aggregate OSFLocomotionLeaseFlags mask across all live leases.
	uint32_t(__cdecl* GetActiveLeaseMask)(void);

	// --- 3. External Movement Drive & Teleport Carry ------------------------
	// One-shot convenience for momentum-preserving teleports (e.g. Blink).
	// For a_durationMs (clamped to [16, 1000] ms), suppresses SmoothMover's >2.0m
	// teleport velocity reset and optionally seeds SmoothMover with (a_velX, a_velY)
	// when a_hasVelocity != 0.
	void(__cdecl* NotifyTeleportCarry)(
		float    a_velX,
		float    a_velY,
		uint8_t  a_hasVelocity,
		uint32_t a_durationMs);

	// Submits a prioritized, TTL-guarded movement drive routed through OSF Locomotion's
	// verified ApplyMovement / ArbiterSetDelta / FilterMovementData hooks (zero hooks
	// needed in the caller). Returns non-zero handle on success.
	OSFMovementDriveHandle(__cdecl* SubmitMovementDrive)(
		const char*               a_ownerTag,
		const OSFMovementDriveV1* a_drive);

	// Updates velocity, heading, flags, priority, and heartbeat TTL on an existing drive.
	// Returns 1 if active and updated, 0 if expired/unknown.
	uint8_t(__cdecl* UpdateMovementDrive)(
		OSFMovementDriveHandle    a_handle,
		const OSFMovementDriveV1* a_drive);

	// Releases an active movement drive immediately (honoring kOSFMoveDrive_SeedExitVelocity).
	void(__cdecl* ReleaseMovementDrive)(OSFMovementDriveHandle a_handle);

	// --- 4. Ordered Pre-Compose Pose Layers & Inertialized Handoff ----------
	// Registers a deterministic pre-compose callback on the player's BGSModelNode::Update.
	//   a_ownerTag : short ASCII owner label for diagnostics (e.g. "OSFParkour.Pose")
	//   a_stage    : OSFPoseLayerStage (ActionOverride=50, PostLocomotion=100, PreComposeFinal=200)
	//   a_priority : ascending tie-breaker within the same stage (smaller runs earlier)
	//   a_callback : function pointer invoked synchronously before rig->world compose
	//   a_userData : opaque caller pointer forwarded untouched to a_callback
	// Returns non-zero handle on success, or OSF_LOCOMOTION_INVALID_HANDLE on failure.
	OSFPoseLayerHandle(__cdecl* RegisterPoseLayer)(
		const char*            a_ownerTag,
		uint32_t               a_stage,
		int32_t                a_priority,
		OSFPoseLayerCallbackV1 a_callback,
		void*                  a_userData);

	// Unregisters a pose layer. Must be called before the owning DLL unloads.
	void(__cdecl* UnregisterPoseLayer)(OSFPoseLayerHandle a_handle);

	// Optional hint configuring Dead-Blending inertialization durations for the next
	// Locomotion -> External (entry) and External -> Locomotion (exit) full-body handoff.
	//   a_entryBlendSec : [0.0, 0.50] s (0.0 = instant cut; < 0 = keep default 0.14s)
	//   a_exitBlendSec  : [0.0, 0.60] s (0.0 = instant cut; < 0 = keep default 0.22s/0.16s)
	//   a_ttlMs         : auto-expiry window in ms (clamped to [50, 10000] ms)
	void(__cdecl* SetPoseHandoffBlend)(
		float    a_entryBlendSec,
		float    a_exitBlendSec,
		uint32_t a_ttlMs);

	// --- 5. Rig Helpers (no CommonLibSF/BGSModelNode layout needed) ---------
	// Case-insensitive lookup of a bone's rigIndex inside a_bgsModelNode->nodes.
	// Returns [0, rigBoneCount-1] on match, or -1 if not found.
	int32_t(__cdecl* FindBoneRigIndex)(const void* a_bgsModelNode, const char* a_boneName);

	// Returns the parent bone's rigIndex in [0, rigBoneCount-1], or -1 for root/invalid.
	int32_t(__cdecl* GetBoneParentIndex)(const void* a_bgsModelNode, uint16_t a_rigIndex);

	// Copies the null-terminated name of bone a_rigIndex into a_outName (up to a_outCapacity).
	// Returns 1 on success, 0 if not found or invalid buffer.
	uint8_t(__cdecl* GetBoneName)(
		const void* a_bgsModelNode,
		uint16_t    a_rigIndex,
		char*       a_outName,
		uint32_t    a_outCapacity);

	// Copies the 3x3 rotation (and translation when a_copyTranslation != 0) from
	// rig->local->data[a_rigIndex] into the matching NiAVObject::local so fallback
	// BSFadeNode::Update paths stay in sync without 1-frame vanilla pops.
	// Preserves scale (slot[15]). Returns 1 on success, 0 otherwise.
	uint8_t(__cdecl* MirrorBoneLocalToNode)(
		void*    a_bgsModelNode,
		uint16_t a_rigIndex,
		uint8_t  a_copyTranslation);

	// --- 6. World / Obstacle Havok Raycast Probes ---------------------------
	// Casts up to 32 player-ignoring Havok world rays in a single batch (resolves
	// bhkWorld* once per call; safe inside BGSModelNode::Update worker threads).
	// Returns the number of rays in [0, a_count] that produced a valid hit.
	uint32_t(__cdecl* CastWorldRays)(
		const OSFWorldRayRequestV1* a_requests,
		OSFWorldRayHitV1*           a_outHits,
		uint32_t                    a_count);

	// --- 7. Shared AnimGraph Event Bus & Native Footstep Audio --------------
	// Subscribes to player AnimGraph events (NotifyAnimationGraphImpl and/or
	// BSAnimationGraphEvent sink). Callbacks execute with internal mutexes unlocked.
	//   a_sourceMask : bitwise OR of OSFGraphEventSource (Notify / Sink / All)
	// Returns non-zero handle on success, or OSF_LOCOMOTION_INVALID_HANDLE on failure.
	OSFGraphEventHandle(__cdecl* RegisterGraphEventListener)(
		const char*             a_ownerTag,
		uint32_t                a_sourceMask,
		OSFGraphEventCallbackV1 a_callback,
		void*                   a_userData);

	// Unregisters a graph event listener. Must be called before the owning DLL unloads.
	void(__cdecl* UnregisterGraphEventListener)(OSFGraphEventHandle a_handle);

	// Emits a native surface-material Starfield footstep or jump/land sound event
	// on the player (bypasses OSF Locomotion's vanilla-step suppressor safely).
	// Returns 1 if dispatched, 0 if audio bridge is unavailable.
	uint8_t(__cdecl* EmitFootstep)(uint32_t a_soundKind);

	// Sends a native NotifyAnimationGraph event tag to the player's animation graph.
	// Returns 1 if dispatched, 0 if unavailable or invalid tag.
	uint8_t(__cdecl* NotifyPlayerAnimGraph)(const char* a_eventTag);

	// --- 8. Native Havok Sphere Sweeps (v1.1; guard with structSize check) --
	// Sweeps up to 32 player-ignoring Havok spheres in a single batch using
	// Starfield's exact hknpWorld::castShape + TryStartMantle collision filter.
	// Returns the number of sweeps in [0, a_count] that produced a hit.
	uint32_t(__cdecl* SweepWorldSpheres)(
		const OSFWorldSphereSweepRequestV1* a_requests,
		OSFWorldSphereSweepHitV1*           a_outHits,
		uint32_t                            a_count);
} OSFLocomotionAPIv1;

typedef const OSFLocomotionAPIv1* (__cdecl* OSF_RequestLocomotionAPI_t)(uint32_t a_requestedVersion);

#ifdef __cplusplus
}  // extern "C"
#endif
