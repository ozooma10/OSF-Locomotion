#pragma once

// OSF Locomotion API v1 for Starfield 1.16.244.0.
// Call OSF_FindLocomotionAPIv1 after SFSE startup. Without CommonLib, resolve OSF_RequestLocomotionAPI from
// OSF Locomotion.dll and check OSF_IsLocomotionAPIv1 before using the table.
// Set structSize on every sized input.
// See docs/LOCOMOTION_BUS_SPEC.md for a working example.
//
// World positions use meters. Heading increases clockwise from +Y, with +Z up.
// Pointers passed to callbacks are valid only for the duration of the call.

#include <stddef.h>
#include <stdint.h>

#if defined(__cplusplus) && __has_include("REX/W32/KERNEL32.h")
#include "REX/W32/KERNEL32.h"
#define OSF_LOCOMOTION_API_HAS_REX_W32 1
#endif

#ifdef __cplusplus
extern "C" {
#endif

// Request this exact interface. All members belong to the same contract.
#define OSF_LOCOMOTION_API_VERSION_1 1u

typedef uint64_t OSFLocomotionLeaseHandle;
typedef uint64_t OSFPoseLayerHandle;
typedef uint64_t OSFMovementDriveHandle;
typedef uint64_t OSFGraphEventHandle;
typedef uint64_t OSFActionOwnerHandle;
typedef uint64_t OSFActionHandle;
typedef uint64_t OSFSurfaceHandle;
typedef uint64_t OSFLookTargetHandle;

#define OSF_LOCOMOTION_INVALID_HANDLE  0ull

// ----------------------------------------------------------------------------
// Control Lease Flags (combine with bitwise OR)
// ----------------------------------------------------------------------------
enum OSFLocomotionLeaseFlags : uint32_t
{
	kOSFLease_None                 = 0u,

	// Yield velocity and facing to an external controller.
	// SubmitMovementDrive already takes precedence over native movement smoothing.
	kOSFLease_YieldMovement        = 1u << 0,

	// Yield the full pose. The driver caches the outgoing pose and foot positions
	// to blend back into locomotion on release.
	kOSFLease_YieldFullBodyPose    = 1u << 1,

	// Yield jump, fall and landing poses. Grounded matching remains active.
	kOSFLease_YieldAirbornePose    = 1u << 2,

	// Leave C_Neck, C_Neck_Twist, C_Neck1 and C_Head to the caller or graph.
	kOSFLease_YieldHeadNeck        = 1u << 3,

	// Keep velocity across a single-frame displacement greater than 2 m.
	kOSFLease_PreserveTeleportVel  = 1u << 4,

	// Reserve the upper body above C_Spine1. Keep lower-body matching and the waist blend.
	kOSFLease_YieldUpperBody          = 1u << 5,

	// Suppress native graph steps while the caller supplies its own timing via EmitFootstep.
	kOSFLease_SuppressVanillaFootsteps = 1u << 6,

	// Suppress PlayerCharacter::TryStartMantle while the caller handles traversal.
	kOSFLease_TakeOverVanillaMantle    = 1u << 7,

	// Animate the third-person player model in first person, armed or not. Starfield keeps
	// movement, camera and its first-person arms, and leaves the model hidden. Footstep sounds
	// follow the model's feet while it is animated.
	// In furniture the model holds still in the pose it last had in third person.
	// Show it only while kOSFBB_FirstPerson and locomotionActive are both set.
	// No effect in third person. Does not conflict with exclusive actions.
	kOSFLease_FirstPersonPose          = 1u << 8,
};

// Optional lease lifecycle flags.
enum OSFLocomotionLeaseOptions : uint32_t
{
	// Clear this lease on SaveLoadEvent or TESLoadGameEvent.
	kOSFLeaseOpt_Default             = 0u,

	// Keep this lease across loads. Its expiry still applies.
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
	kOSFBBExt2_ClimbingLadder      = 1u << 5, // Native ladder climb active
	kOSFBBExt2_Staggered           = 1u << 6, // Player staggered (bIsStaggered)
	kOSFBBExt2_BleedingOut         = 1u << 7, // Player bleeding out (bIsBleedingOut || iState == 6)
	kOSFBBExt2_AnimObjActive       = 1u << 8, // Native AnimObject active (aid/helmet/food/prop)
	kOSFBBExt2_ExternalPoseActive  = 1u << 9, // External full-body pose lease (kOSFLease_YieldFullBodyPose) active
	kOSFBBExt2_PowerCasting        = 1u << 10,// Starborn Power cast active (bLeftHandCasting / CastSelf / CastTarget)
	kOSFBBExt2_FurnitureExit       = 1u << 11,// Native furniture exit transition active (bIsFurnitureExit)
	kOSFBBExt2_PairedAnim          = 1u << 12,// Participating in a native paired animation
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
	uint8_t  havokWallContact;        // 1 when bhkCharacterController+0x4B3 wall-contact/mantle flag is set
	uint8_t  reserved0;               // Zero-filled alignment padding
	float    havokCapsuleRadiusM;     // live bhkCharacterController+0x3B0 capsule radius (m; default 0.35f)
	uint32_t reserved2;               // Reserved, zero
	float    havokWallNormal[3];      // outward world wall normal from bhkCharacterController+0x120 (unit XYZ, or {0,0,0})
	float    visualHeadingRad;        // visual body world yaw after root-offset lag (radians, CW from +Y)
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
	// to carry momentum into the next gait.
	kOSFMoveDrive_SeedExitVelocity = 1u << 5,
};

typedef struct OSFMovementDriveV1
{
	uint32_t structSize;        // sizeof(OSFMovementDriveV1)
	uint32_t flags;             // OSFMovementDriveFlags bitmask
	int32_t  priority;          // Higher priority wins when multiple drives are live
	uint32_t ttlMs;             // Heartbeat in ms (16 to 2000, 0 selects 100)
	float    velWorld[3];       // World velocity XYZ (m/s; clamped to +-35 m/s XY, +-25 m/s Z)
	float    targetHeadingRad;  // Desired world yaw (radians, CW from +Y) for TargetHeading
	float    maxYawRateRadS;    // Max yaw speed (rad/s; <= 0 uses 12.0 rad/s) for TargetHeading
	float    yawRateRadS;       // Direct angular velocity (rad/s, CW+) for YawRate
} OSFMovementDriveV1;

// ----------------------------------------------------------------------------
// Ordered Pre-Compose Pose Layer Pipeline
// ----------------------------------------------------------------------------
// Callbacks execute synchronously on the player's BGSModelNode::Update.
enum OSFPoseLayerStage : uint32_t
{
	// Runs after the base graph pose and before the driver reads the lease mask.
	// Acquire or release kOSFLease_YieldFullBodyPose here for a same-update handoff.
	// SetPoseHandoffBlend controls the transition on entry and exit.
	kOSFPoseStage_ActionOverride  = 50u,

	// Edit the driver's output or the pose left by the graph or ActionOverride.
	kOSFPoseStage_PostLocomotion  = 100u,

	// Last ordered pose layer, after scene and contact edits and before compose callbacks.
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

// Composition of the third-person player model, including vanilla playback.
// Both views share an ID per model update. A frame can contain several updates.
// Buffers hold boneCount transforms of 16 floats each. Preserve scale at slot 15, except
// to hide your own joints. Use a small nonzero scale and restore it in post-compose.
// All pointers are borrowed for this call. Recheck bone indices after a model change.
typedef struct OSFPreComposeV1
{
	uint32_t        structSize;
	uint32_t        boneCount;
	uint64_t        composeId;
	const void*     player;
	const void*     modelNode;
	const float*    root;       // May be null
	const uint16_t* parents;    // May be null
	float*          locals;     // Write only your own joints
} OSFPreComposeV1;

typedef struct OSFPostComposeV1
{
	uint32_t     structSize;
	uint32_t     boneCount;     // Zero and both buffers null if the rig changed
	uint64_t     composeId;
	const void*  player;
	const void*  modelNode;
	const float* locals;        // Read-only, except to restore what your pre-compose changed
	const float* world;         // Null if unavailable
	uint64_t     result;        // Native model update result
} OSFPostComposeV1;

typedef void(__cdecl* OSFPreComposeCallbackV1)(const OSFPreComposeV1*, void*);
typedef void(__cdecl* OSFPostComposeCallbackV1)(const OSFPostComposeV1*, void*);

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

// Native Havok sphere-sweep probes — backed by Starfield's hknpWorld::castShape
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
// Exclusive player actions
// ----------------------------------------------------------------------------
// Leases with any of these flags or an independent movement drive
// conflict with exclusive actions. Existing claims keep their controls.
#define OSF_ACTION_CONFLICTING_LEASES (kOSFLease_YieldMovement | kOSFLease_YieldFullBodyPose | \
	kOSFLease_YieldAirbornePose | kOSFLease_YieldUpperBody | kOSFLease_YieldHeadNeck)

// Only these priorities are accepted. Higher wins, ties keep the incumbent.
// Pose layer ordering and independent movement drive priorities are independent.
enum OSFActionPriority : uint32_t
{
	kOSFActionPriority_Ambient   = 50u,   // Idle gestures
	kOSFActionPriority_Traversal = 100u,  // Vaults, climbs, slides
	kOSFActionPriority_Evasion   = 200u,  // Deliberate dodge
	kOSFActionPriority_Reaction  = 300u,  // Forced stagger or knockdown
	kOSFActionPriority_Scripted  = 400u,  // Scripted full-body sequence
};

enum OSFActionInterruptReason : uint32_t
{
	kOSFActionInterrupt_Preempted = 1u,
	kOSFActionInterrupt_Expired   = 2u,
	kOSFActionInterrupt_WorldReset = 3u,
	kOSFActionInterrupt_Scene     = 4u,
};

typedef struct OSFActionInterruptedV1
{
	uint32_t        structSize;
	uint32_t        reason;              // OSFActionInterruptReason
	OSFActionHandle action;              // Retired token, never the replacement
	uint32_t        priority;
	uint32_t        replacementPriority; // Zero unless preempted
} OSFActionInterruptedV1;

typedef void(__cdecl* OSFActionInterruptedCallbackV1)(const OSFActionInterruptedV1*, void*);

typedef struct OSFActionRequestV1
{
	uint32_t structSize;
	uint32_t priority;       // OSFActionPriority
	uint32_t ttlMs;          // Required heartbeat, 16..2000 ms
	uint32_t leaseFlags;     // Optional SuppressVanillaFootsteps and/or TakeOverVanillaMantle.
	                         // YieldFullBodyPose is always set by the host.
	float    entryBlendSec;  // Negative selects default. Zero cuts immediately.
	float    exitBlendSec;   // Applied only on successful completion.
} OSFActionRequestV1;

// ----------------------------------------------------------------------------
// Environmental surface modifiers
// ----------------------------------------------------------------------------
// Zero-initialize, then set structSize. The host copies the entire request.
// All scales default to 1. A zero gait scale inherits speedMultiplier.
// Providers own transitions. The host applies the latest accepted values directly.
typedef struct OSFSurfaceModifierV1
{
	uint32_t structSize;
	uint32_t ttlMs;             // 50..2000 ms, zero selects 300
	int32_t  priority;          // Highest named context wins, oldest handle breaks ties
	float    speedMultiplier;   // Uniform horizontal scale [0.30, 1]
	float    walkMultiplier;    // Optional gait overrides [0.30, 1]
	float    jogMultiplier;
	float    sprintMultiplier;
	float    accelMultiplier;   // Ground acceleration [0.30, 1]
	float    turnMultiplier;    // Ground turning and lateral response [0.30, 1]
	float    brakeMultiplier;   // Stopping force [1, 3]
	char     context[64];       // Empty or ASCII Provider.State, case-insensitive, NUL terminated
} OSFSurfaceModifierV1;

// ----------------------------------------------------------------------------
// Cooperative look targets
// ----------------------------------------------------------------------------
// Blend an external look direction into Locomotion's upper-body AimOffset
// (head, neck and cascaded upper torso). Unlike kOSFLease_YieldHeadNeck, a
// look target does not block exclusive actions or disable AimOffset smoothing.
// Locomotion yields it automatically during weapon-drawn/combat play, scenes,
// scanner, AnimObjects, power casts and conflicting pose/head leases.
enum OSFLookTargetMode : uint32_t
{
	kOSFLookTarget_None           = 0u,
	kOSFLookTarget_WorldPosition  = 1u, // Look at targetWorld[3] (meters, Starfield RH Z-up)
	kOSFLookTarget_RelativeAngles = 2u, // Body-relative yawRad (CW+ from visual forward) and pitchRad (+up)
	kOSFLookTarget_WorldAngles    = 3u, // World yawRad (CW+ from +Y) and pitchRad (+up)
};

// Zero-initialize, then set structSize and mode. Negative or nonfinite inputs
// reject the request. Weight clamps to [0, 1]; zero keeps the handle live
// without preempting lower-priority nonzero look targets.
typedef struct OSFLookTargetV1
{
	uint32_t structSize;        // sizeof(OSFLookTargetV1)
	uint32_t mode;              // OSFLookTargetMode
	int32_t  priority;          // Higher priority wins among nonzero weights; oldest live handle breaks ties
	uint32_t ttlMs;             // Heartbeat in ms (50..2000, zero selects 300)
	float    weight;            // Blend weight [0, 1] against Locomotion's camera/turn look
	float    yawRad;            // Relative or world yaw (radians, CW+) for angle modes
	float    pitchRad;          // Vertical pitch (radians, +up) for angle modes
	float    targetWorld[3];    // World target XYZ (meters) for WorldPosition mode
} OSFLookTargetV1;

// ----------------------------------------------------------------------------
// Exported C Function Table
// ----------------------------------------------------------------------------
typedef struct OSFLocomotionAPIv1
{
	uint32_t structSize;   // sizeof(OSFLocomotionAPIv1)
	uint32_t apiVersion;   // OSF_LOCOMOTION_API_VERSION_1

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

	// Stops new pose calls. Outside an API callback, also waits for active calls.
	// If removed inside a callback, unregister again outside it before freeing
	// user data or unloading the DLL. Hold no locks needed by the callback.
	void(__cdecl* UnregisterPoseLayer)(OSFPoseLayerHandle a_handle);

	// Runs after stage 200 (pre) and after native composition (post), in registration
	// order. Supply either or both. Repeated registrations succeed without duplicates.
	// Accepted from SFSE's kPostPostLoad on.
	// Keep code and user data alive until process exit. No unregister. Do not block,
	// throw, call engine services or retain pointers. Returns 1 on success, 0 on refusal.
	uint8_t(__cdecl* RegisterComposeCallbacks)(
		OSFPreComposeCallbackV1  a_pre,
		OSFPostComposeCallbackV1 a_post,
		void*                    a_userData);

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

	// Same lifetime rules as UnregisterPoseLayer. Only an unregister outside
	// API callbacks waits for all active calls before returning.
	void(__cdecl* UnregisterGraphEventListener)(OSFGraphEventHandle a_handle);

	// Emits a native surface-material Starfield footstep or jump/land sound event
	// on the player (bypasses OSF Locomotion's vanilla-step suppressor safely).
	// Returns 1 if dispatched, 0 if audio bridge is unavailable.
	uint8_t(__cdecl* EmitFootstep)(uint32_t a_soundKind);

	// Sends a native NotifyAnimationGraph event tag to the player's animation graph.
	// Returns 1 if dispatched, 0 if unavailable or invalid tag.
	uint8_t(__cdecl* NotifyPlayerAnimGraph)(const char* a_eventTag);

	// --- 8. Native Havok Sphere Sweeps --
	// Sweeps up to 32 player-ignoring Havok spheres in a single batch using
	// Starfield's exact hknpWorld::castShape + TryStartMantle collision filter.
	// Returns the number of sweeps in [0, a_count] that produced a hit.
	uint32_t(__cdecl* SweepWorldSpheres)(
		const OSFWorldSphereSweepRequestV1* a_requests,
		OSFWorldSphereSweepHitV1*           a_outHits,
		uint32_t                            a_count);

	// --- 9. Exclusive full-body actions -------------------------------
	// Register once. Interruptions can arrive on any calling thread, including
	// during an API call. Record the token without blocking or touching the rig.
	OSFActionOwnerHandle(__cdecl* RegisterActionOwner)(
		const char* a_ownerTag, OSFActionInterruptedCallbackV1 a_callback, void* a_userData);
	// Cancels an owned action. Same drain rules as UnregisterPoseLayer.
	void(__cdecl* UnregisterActionOwner)(OSFActionOwnerHandle a_owner);

	// Reserve pose and movement atomically. A drive is optional. Its priority and
	// TTL come from the action. Zero indicates refusal. Do not write on refusal.
	OSFActionHandle(__cdecl* AcquireAction)(
		OSFActionOwnerHandle a_owner, const OSFActionRequestV1* a_request, const OSFMovementDriveV1* a_drive);
	// Replace the drive, or clear it with null (e.g. pause). Never revives a lost token.
	uint8_t(__cdecl* UpdateAction)(
		OSFActionHandle a_action, uint32_t a_ttlMs, const OSFMovementDriveV1* a_drive);
	// Only normal completion (1) may seed exit velocity. Use 0 for cancellation.
	uint8_t(__cdecl* ReleaseAction)(OSFActionHandle a_action, uint8_t a_completed);
	// Zero handle queries the current priority. A stale token or no action returns 0.
	uint32_t(__cdecl* GetActionPriority)(OSFActionHandle a_action);

	// --- 10. Environmental surface modifiers --------------------------------
	// Min per gait/acceleration/turn, max braking across all active providers.
	// Expiry and world reset invalidate the handle. Zero on submission means refusal.
	OSFSurfaceHandle(__cdecl* SubmitSurfaceModifier)(
		const char*                 a_ownerTag,
		const OSFSurfaceModifierV1* a_modifier);
	// Replaces the entire request and refreshes the TTL on an active handle.
	// Returns 1 if active and updated, 0 if expired/unknown.
	uint8_t(__cdecl* UpdateSurfaceModifier)(
		OSFSurfaceHandle            a_handle,
		const OSFSurfaceModifierV1* a_modifier);
	// Releases an active surface modifier immediately. Safe with invalid/expired handles.
	void(__cdecl* ReleaseSurfaceModifier)(OSFSurfaceHandle a_handle);

	// --- 11. Cooperative look targets ---------------------------------------
	// Highest priority with nonzero weight wins; oldest live handle breaks ties.
	// Expiry and world reset invalidate the handle.
	OSFLookTargetHandle(__cdecl* SubmitLookTarget)(
		const char*            a_ownerTag,
		const OSFLookTargetV1* a_target);
	uint8_t(__cdecl* UpdateLookTarget)(
		OSFLookTargetHandle    a_handle,
		const OSFLookTargetV1* a_target);
	void(__cdecl* ReleaseLookTarget)(OSFLookTargetHandle a_handle);
} OSFLocomotionAPIv1;

// Validate the complete table before reading any function pointer.
static inline uint8_t OSF_IsLocomotionAPIv1(const OSFLocomotionAPIv1* api)
{
	return api && api->structSize == sizeof(*api) && api->apiVersion == OSF_LOCOMOTION_API_VERSION_1;
}

typedef const OSFLocomotionAPIv1* (__cdecl* OSF_RequestLocomotionAPI_t)(uint32_t a_requestedVersion);

#ifdef __cplusplus
}  // extern "C"
#endif

#ifdef OSF_LOCOMOTION_API_HAS_REX_W32
// Returns nullptr if OSF Locomotion is missing or does not serve version 1. The table stays valid until the game exits.
[[nodiscard]] inline const OSFLocomotionAPIv1* OSF_FindLocomotionAPIv1() noexcept
{
	const auto module = REX::W32::GetModuleHandleW(L"OSF Locomotion.dll");
	const auto request = module ? reinterpret_cast<OSF_RequestLocomotionAPI_t>(REX::W32::GetProcAddress(module, "OSF_RequestLocomotionAPI")) : nullptr;
	const auto* api = request ? request(OSF_LOCOMOTION_API_VERSION_1) : nullptr;
	return OSF_IsLocomotionAPIv1(api) ? api : nullptr;
}
#endif
