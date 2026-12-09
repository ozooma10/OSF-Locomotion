#pragma once

// ============================================================================
// OSF Locomotion — Public Zero-Dependency C-ABI Interop Header (v1.0)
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
//   1. Shared Read-Only Blackboard: one per-frame player movement/pose snapshot
//      so movement, aerial, facial/breathing, and headtracking mods do not each
//      re-reverse Starfield offsets or poll stale vanilla graph variables.
//   2. Priority-Free Bitmask Control Leases: any plugin can cleanly yield
//      specific OSF Locomotion responsibilities (movement, airborne pose,
//      full-body pose, upper body, head/neck, teleport velocity guard) with
//      optional TTL auto-expiry and world-reset safety.
//   3. Ordered Pre-Compose Pose Layers: deterministic single-pass evaluation
//      inside OSF Locomotion's BGSModelNode::Update hook right BEFORE Starfield
//      composes rig->world (0-frame lag, zero VFT hook fighting).
// ============================================================================

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Semantic version encoded as (major << 16) | minor.
#define OSF_LOCOMOTION_API_MAJOR       1u
#define OSF_LOCOMOTION_API_MINOR       0u
#define OSF_LOCOMOTION_API_VERSION_1   ((OSF_LOCOMOTION_API_MAJOR << 16) | OSF_LOCOMOTION_API_MINOR)

typedef uint64_t OSFLocomotionLeaseHandle;
typedef uint64_t OSFPoseLayerHandle;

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
	kOSFLease_YieldMovement        = 1u << 0,

	// Yield OSF Locomotion's entire pose driver (triggers smooth ~140ms inertialized
	// Dead Blending release back to live engine/external pose).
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
	// exact C_Spine/C_Spine1 waist bridge active.
	kOSFLease_YieldUpperBody       = 1u << 5,
};

// Optional lease lifecycle flags.
enum OSFLocomotionLeaseOptions : uint32_t
{
	// Default: lease is automatically cleared on SaveLoadEvent / TESLoadGameEvent
	// (safe default for transient abilities like Blink, Glide, Grav Dash).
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
};

// Per-frame read-only player movement & animation state snapshot.
// Always check structSize >= sizeof(OSFLocomotionBlackboardV1) if consuming
// future minor revisions.
typedef struct OSFLocomotionBlackboardV1
{
	uint32_t structSize;           // sizeof(OSFLocomotionBlackboardV1)
	uint32_t engineFrameStamp;     // Starfield BGSModelNode frame stamp
	double   timestampSec;         // Monotonic steady clock seconds

	float    capsulePos[3];        // World XYZ (meters, Starfield RH Z-up)
	float    capsuleVel[3];        // Smoothed world velocity XYZ (m/s)
	float    horizontalSpeedMps;   // Measured horizontal speed (m/s)
	float    desiredSpeedMps;      // Input-requested target horizontal speed (m/s)

	float    headingRad;           // Player world yaw (radians, CW from +Y)
	float    cameraYawRad;         // World camera yaw (radians, CW from +Y)
	float    cameraPitchRad;       // World camera pitch (+ up, - down)
	float    gravityScaleG;        // Effective gravity in Earth G's (<= 0.02 = Zero-G)
	float    groundDistanceM;      // Downward clearance (m), or -1.0f when not probed

	float    playRate;             // Active motion-matched clip play rate
	float    localTimeSec;         // Active motion-matched clip local time (s)
	int32_t  clipIndex;            // Active clip index in current bank, or -1

	uint8_t  locomotionActive;     // 1 while OSF Locomotion is stamping or releasing pose
	uint8_t  bankMode;             // OSFLocomotionBankMode
	uint8_t  airbornePhase;        // OSFLocomotionAirbornePhase
	uint8_t  gait;                 // OSFLocomotionGait
	uint8_t  weaponState;          // 0 = holstered, >0 = weapon drawn/ready
	uint8_t  cameraState;          // Starfield PlayerCamera state enum value
	uint8_t  flags;                // OSFBlackboardFlags bitmask
	uint8_t  extFlags;             // OSFBlackboardExtFlags bitmask

	uint32_t activeLeaseMask;      // Bitwise OR of all currently active external leases
	float    simDtSec;             // Authoritative physics FilterMovementData dt (s), or 0.0f if unavailable
	float    landingImpactSpeedMps;// Peak downward impact speed (m/s) on touchdown / kOSFAir_Landing, else 0.0f
	uint32_t extFlags2;            // OSFBlackboardExtFlags2 bitmask
	uint32_t reserved;             // Zero-filled for forward ABI compatibility
} OSFLocomotionBlackboardV1;

// ----------------------------------------------------------------------------
// Ordered Pre-Compose Pose Layer Pipeline
// ----------------------------------------------------------------------------
// Callbacks execute synchronously inside OSF Locomotion's BGSModelNode::Update
// hook on the player actor RIGHT BEFORE Starfield composes rig->world.
enum OSFPoseLayerStage : uint32_t
{
	// Runs immediately after OSF Locomotion stamps rig->local (or leaves engine
	// base pose when yielded). Ideal for breathing additives, headtracking / neck
	// look-at, recoil, or upper-body action overlays.
	kOSFPoseStage_PostLocomotion  = 100u,

	// Runs after all PostLocomotion layers, immediately before Starfield composes
	// rig->world. Ideal for external rig consumers (e.g. MetaHuman IK retargeters)
	// or final read-only pose observers.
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
	uint16_t                         reserved0;
	uint32_t                         reserved1;
	const OSFLocomotionBlackboardV1* blackboard;         // Current frame's read-only blackboard
} OSFPoseLayerContextV1;

typedef void(__cdecl* OSFPoseLayerCallbackV1)(const OSFPoseLayerContextV1* a_ctx, void* a_userData);

// ----------------------------------------------------------------------------
// Exported C Function Table (v1.0)
// ----------------------------------------------------------------------------
typedef struct OSFLocomotionAPIv1
{
	uint32_t structSize;   // sizeof(OSFLocomotionAPIv1)
	uint32_t apiVersion;   // OSF_LOCOMOTION_API_VERSION_1

	// --- 1. Blackboard ------------------------------------------------------
	// Copies the latest player blackboard snapshot into *a_out.
	// Caller should set a_out->structSize = sizeof(OSFLocomotionBlackboardV1).
	// Returns 1 if a valid snapshot was copied, 0 before the first player frame.
	uint8_t(__cdecl* GetPlayerBlackboard)(OSFLocomotionBlackboardV1* a_out);

	// --- 2. Control Leases --------------------------------------------------
	// Acquires a control lease with the requested OSFLocomotionLeaseFlags.
	//   a_ownerTag : short ASCII owner label for diagnostics (e.g. "FlightFramework.Glide")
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

	// --- 3. Blink / Momentum-Preserving Teleport Helper ---------------------
	// One-shot convenience for momentum-preserving teleports (e.g. Blink).
	// For a_durationMs (clamped to [16, 1000] ms), suppresses SmoothMover's >2.0m
	// teleport velocity reset and optionally seeds SmoothMover with (a_velX, a_velY)
	// when a_hasVelocity != 0.
	void(__cdecl* NotifyTeleportCarry)(
		float    a_velX,
		float    a_velY,
		uint8_t  a_hasVelocity,
		uint32_t a_durationMs);

	// --- 4. Ordered Pre-Compose Pose Layers ---------------------------------
	// Registers a deterministic pre-compose callback on the player's BGSModelNode::Update.
	//   a_ownerTag : short ASCII owner label for diagnostics (e.g. "OpenRigLogic.HeadTrack")
	//   a_stage    : OSFPoseLayerStage (kOSFPoseStage_PostLocomotion or kOSFPoseStage_PreComposeFinal)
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

	// --- 5. Rig Helpers (no CommonLibSF/BGSModelNode layout needed) ---------
	// Case-insensitive lookup of a bone's rigIndex inside a_bgsModelNode->nodes.
	// Returns [0, rigBoneCount-1] on match, or -1 if not found.
	int32_t(__cdecl* FindBoneRigIndex)(const void* a_bgsModelNode, const char* a_boneName);

	// Copies the 3x3 rotation (and translation when a_copyTranslation != 0) from
	// rig->local->data[a_rigIndex] into the matching NiAVObject::local so fallback
	// BSFadeNode::Update paths stay in sync without 1-frame vanilla pops.
	// Preserves scale (slot[15]). Returns 1 on success, 0 otherwise.
	uint8_t(__cdecl* MirrorBoneLocalToNode)(
		void*    a_bgsModelNode,
		uint16_t a_rigIndex,
		uint8_t  a_copyTranslation);
} OSFLocomotionAPIv1;

typedef const OSFLocomotionAPIv1* (__cdecl* OSF_RequestLocomotionAPI_t)(uint32_t a_requestedVersion);

#ifdef __cplusplus
}  // extern "C"
#endif
