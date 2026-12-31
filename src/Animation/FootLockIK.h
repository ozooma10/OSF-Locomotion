#pragma once

// Foot-lock IK controller combining:
//   - TwoBoneLegIK.h      : analytical 2-bone leg IK, leg FK, toe bend & crouch lift
//   - TerrainFootFilter.h : terrain ground-height & surface-normal filtering
//   - PelvisDynamics.h    : landing, braking & foot-strike vertical pelvis spring
//   - WalkStopPlant.h     : walk-stop foot planting & stride-restart handoff

#include "Animation/PelvisDynamics.h"
#include "Animation/TerrainFootFilter.h"
#include "Animation/TwoBoneLegIK.h"
#include "Animation/WalkStopPlant.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace OSF::Locomotion::Animation
{
	// Track each foot from plant through release and adjust the pelvis for terrain.
	class FootLockController
	{
	public:
		using WalkStop = WalkStopConfig;

		struct Config
		{
			WalkStop walkStop{};
			float acquireThreshold = 0.68f;      // mmdb contact curve threshold to pin foot
			float releaseThreshold = 0.42f;      // prompt unpin on push-off before swing lift
			float liftUnlockHeightZ = 0.175f;    // immediately release pin once animated ankle lifts into swing
			float lockAcquireRate = 18.0f;       // smooth ~55ms C1 lock-in on plant (no sharp knee snap)
			float lockReleaseHalfLife = 0.045f;      // smooth actor-local release decay when slow/idle
			float runReleaseHalfLife = 0.034f;       // faster release at running push-off
			float groundedTetherHalfLife = 0.075f;   // gentle floor ease-off when a still-planted foot breaks tether (prevents 4 m/s slingshot)
			float maxHorizontalDriftM = 0.25f;       // tether limit before smooth release (keeps pins solid without over-stretch)
			float maxReachFraction = 1.015f;     // allow natural heel-strike/standing reach while releasing before hyper-extension
			float maxPelvisDropM = 0.035f;       // subtle flat-ground pelvis dip so locked stance legs keep a soft athletic bend
			float maxTerrainPelvisDropM = 0.24f; // pelvis drop budget for stairs, curbs, and uneven terrain (anatomical flexion-guarded)
			float maxTerrainFootOffsetM = 0.42f; // clamp single-foot terrain ray offset so cliff edges never stretch legs
			float maxWalkableDropOffM = 0.28f;   // downward ray depth beyond a normal stair/curb riser begins fading as a cliff overhang
			float cliffDropOffFadeEndM = 0.44f;  // ray deeper than this beneath capsule fades smoothly to 0 (no cliff-edge squat or ray-miss snap)
			float rapidDescentBlend = 0.0f;      // [0..1] when capsule slides rapidly down a steep edge (attenuates downward terrain plunge)
			float maxAnkleTiltRad = 0.56f;       // ~32 deg max ankle pitch/roll alignment to terrain surface normal
			float minStrideScale = 0.35f;        // compress horizontal stride smoothly when actualSpeed << clipSpeed (UE5 StrideWarping)
			float maxStrideScale = 1.05f;        // Cover the remaining speed difference after cadence matching.
			bool  shortSteps = false;            // the stride is shorter by choice, so shorten the whole step and stand taller
			float lockStrength = 1.0f;           // [0..1] scale attenuated during high-speed skid braking (> 2.8 m/s)
			RigMath::Vec3 recoveryOffset[2]{}; // guide a trailing swing directly to the final stance
			bool  pinForefoot = false;         // allow a heel rise about a world-space ball contact
			int   stopSupport = -1;             // braking foot at rest (0 left, 1 right)
			float stopSupportStrength = 0.0f;
			RigMath::Vec3 stopPlantLocal{};     // where the clip's support ankle will be when the capsule stops
			float stopReturnDistance = 0.0f;    // authored XY distance to the final plant
			float travelSlopeRad = 0.0f;         // smoothed travel slope (+ uphill, - downhill) from SlopeEstimator
			bool  isCrouching = false;           // true while sneaking/crouching (protects kneeling knee headroom & toe idle pose)
			bool  clampAnkleFloor = false;       // true during landing blends so boots never sink below the floor plane (0.108m)
			float minAnkleFloorZ = 0.0f;         // optional general grounded floor-clearance guard (e.g. 0.095m against SLERP dip)
			float swingClearance = 0.f;          // toe height a fast-moving boot must keep over the ground, in metres
			float landing[2]{};                  // [0..1] how surely every blended clip is about to plant each boot
			float pivotProjection = 0.f;          // 1 - cosine of the residual sprint turn, weighted by phase
			float pivotToeClearance = 0.f;        // swing clearance for a pitched boot during a steered plant
			float crossoverContact[2]{};          // near-term primary contact through a sprint crossover
			// Secondary Pelvis Impact Spring & Toe Articulation limits:
			float pelvisDynamicsScale = 1.0f;    // [0..2] user/INI strength scale (0 disables cleanly, 1.0 = default)
			float maxDynamicPelvisDipM = 0.095f; // max secondary downward pelvis compression at 1.0x (9.5 cm ceiling)
			bool  enableToeArticulation = true;  // ground-plane heel-to-toe roll & slope toe conformance when toe chain is bound
			bool  holdStance = false;            // a pinned boot keeps its direction too, and one that loses its pin steps
			bool  turnOnBall = false;            // travel-facing full-body steps can turn on a single forefoot
			bool  followToeRoll = false;         // straight walking and running loops can roll onto the forefoot
			bool  keepShorterPin = false;        // a lateral plant that bends the knee needs no reach fade
			float maxToeDorsiflexRad = 0.62f;    // ~35.5 deg realistic max upward boot-toe flex during push-off / uphill ramps
			float maxToePlantarFlexRad = 0.22f;  // ~12.6 deg max downward toe bend to conform to downhill slopes

			void EnableBallPivots() noexcept
			{
				turnOnBall = holdStance = keepShorterPin = true;
				lockStrength = 1.f;
				acquireThreshold = .65f;
				releaseThreshold = .35f;
				maxHorizontalDriftM = .25f;
				lockAcquireRate = 40.f;
			}
		};

		struct DebugState
		{
			bool flatWallFloor = false;
			float lockWeightL = 0.0f;
			float lockWeightR = 0.0f;
			float strideScale = 1.0f;
			float pelvisDrop = 0.0f;
			float pelvisLift = 0.0f;             // upward uphill/high-tread pelvis restoration (m, positive = upward lift)
			float pelvisDynZ = 0.0f;             // secondary pelvis spring vertical offset (m, negative = downward dip)
			float terrainOffL = 0.0f;
			float terrainOffR = 0.0f;
			float toeBendDegL = 0.0f;            // applied actor-space toe pitch articulation (+ = dorsiflex up)
			float toeBendDegR = 0.0f;
			bool  lockedL = false;
			bool  lockedR = false;
		};

		struct ApplyParams
		{
			float                      contactL = 0.0f;
			float                      contactR = 0.0f;
			float                      actualSpeedMps = 0.0f;
			float                      effectiveClipSpeedMps = 0.0f;
			float                      deltaTime = 0.0f;
			const Config*              cfg = nullptr;
			RigMath::Vec3              strideDirLocal{ 0.0f, 1.0f, 0.0f };
			const TerrainInput*        terrain = nullptr;
			const LegFkSnapshot*       preFkL = nullptr;
			const LegFkSnapshot*       preFkR = nullptr;
			const PelvisDynamicsInput* dyn = nullptr;
		};

		void Reset() noexcept
		{
			*this = {};
		}

		// For feet that somebody else has placed on the same ground, with the hips this far from their height on level ground.
		void Restart(float hipsM) noexcept
		{
			const auto before = std::exchange(*this, {});
			for (std::size_t i = 0; i < m_feet.size(); ++i) m_feet[i].terrain = before.m_feet[i].terrain;
			m_pelvisDrop = std::max(-hipsM, 0.0f);
			m_pelvisLift = std::max(hipsM, 0.0f);
			m_uphillMove = before.m_uphillMove;
			m_onSlope = before.m_onSlope;
			m_onSlopeVel = before.m_onSlopeVel;
			m_prevActor = before.m_prevActor;
		}

		// How far the ground and the reach of the legs have moved the hips.
		[[nodiscard]] float HipsM() const noexcept { return m_pelvisLift - m_pelvisDrop; }

		[[nodiscard]] int WalkSupport() const noexcept { return m_walk.support; }
		[[nodiscard]] bool HasBallStance() const noexcept
		{
			return m_pivot.active && (m_feet[0].locked || m_feet[1].locked);
		}

		// Releases active ground locks smoothly (e.g. on clip switch) so the old clip's world pin
		// decays cleanly to FK and the incoming clip's planted foot can acquire a fresh world pin.
		void SoftReleasePins() noexcept
		{
			for (auto& f : m_feet) {
				f.stopReturnDistance = 0.0f;
				if (f.locked || f.weight > 0.02f) {
					f.softReleasePending = true;
				}
				f.awaitingLift = false;
			}
		}

		// Clears stale tether-break awaitingLift lockouts on phase-matched continuous stride switches
		// without dropping an actively locked planted stance foot.
		void ClearAwaitingLift() noexcept
		{
			for (auto& f : m_feet) {
				f.awaitingLift = false;
			}
		}

		[[nodiscard]] bool IsUphillClimbing() const noexcept
		{
			return m_uphillMove > 0.15f;
		}

		// The smoothed ground under foot 0 (left) or 1 (right).
		[[nodiscard]] const TerrainFootState& Terrain(std::size_t idx) const noexcept { return m_feet[idx].terrain; }

		// Current smoothed local terrain Z offset for foot 0 (left) or 1 (right).
		[[nodiscard]] float FootTerrainZ(std::size_t idx) const noexcept
		{
			return (idx < 2u) ? m_feet[idx].terrain.terrainZ : 0.0f;
		}

		// Height of the boot's lowest point, heel or ball, over the floor under foot 0 (left) or 1 (right).
		[[nodiscard]] float SoleHeight(
			std::size_t                                     idx,
			const std::vector<Matching::InertialPoseJoint>& pose,
			const LegChainIndices&                          chain,
			const LegFkSnapshot&                            fk) const noexcept;

		[[nodiscard]] std::optional<bool> SingleSupportRight() const noexcept
		{
			const auto planted = [](const auto& foot) {
				return foot.locked && foot.hasWorldPin && !foot.softReleasePending;
			};
			const bool left = planted(m_feet[0]);
			const bool right = planted(m_feet[1]);
			return left != right ? std::optional{ right } : std::nullopt;
		}

		// Returns the active world-space XY pin for a locked stance foot so terrain raycasts
		// probe the exact stair tread the foot is standing on.
		[[nodiscard]] bool TryGetLockedFootWorldXY(std::size_t idx, float& outX, float& outY) const noexcept
		{
			if (idx >= 2u || !m_feet[idx].locked || !m_feet[idx].hasWorldPin) {
				return false;
			}
			outX = m_feet[idx].worldPin.x;
			outY = m_feet[idx].worldPin.y;
			return true;
		}

		// Smoothly releases active world foot pins, pelvis drop, and terrain offsets when launching airborne.
		void ApplyAirborneRelease(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    left,
			const LegChainIndices&                    right,
			const RigMath::Transform&                 actorWorld,
			float                                     deltaTime) noexcept;

		// Applies stride warping + world-space foot-lock IK + native Starfield terrain foot placement
		// + ankle slope-normal alignment + secondary pelvis impact dynamics + slope/push-off toe
		// articulation in a single unified 2-bone IK pass onto ioPose.
		DebugState Apply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    left,
			const LegChainIndices&                    right,
			const RigMath::Transform&                 actorWorld,
			const ApplyParams&                        params) noexcept;

	private:
		struct FootState
		{
			bool             locked = false;
			bool             hasWorldPin = false;
			bool             hasReleaseOffset = false;
			bool             softReleasePending = false;
			bool             awaitingLift = false;  // prevents instant re-pin teleport after tether break or clip switch
			float            weight = 0.0f;
			bool             hasPinYaw = false;
			float            pinYaw = 0.0f;         // world direction of the pinned boot, CCW
			float            headingOffset = 0.0f;  // turns the clip's boot back to it
			float            headingOffsetVel = 0.0f;
			TerrainFootState terrain{};
			float            toeBendRad = 0.0f;     // smoothed actor-space toe pitch delta (+ = dorsiflex up)
			RigMath::Vec3    lastToeHingeFootLocal{}; // cached well-conditioned foot-local toe hinge axis
			RigMath::Vec3    worldPin{};
			RigMath::Vec3    toePinWorld{};
			bool             hasToePin = false;
			float            pinnedToeReach = 0.0f;
			float            rollForward = 0.0f;
			RigMath::Vec3    pinOffset{};     // actor-local offset the pin applied last frame
			RigMath::Vec3    pinOffsetVel{};
			float            pivotOffset = 0.f;
			float            pivotReleaseHalfLife = 0.f;
			float            stopReturnDistance = 0.0f;
			RigMath::Vec3    prevToeWorld{};
			float            prevToeHeight = 0.f;   // over the ground, before the lift
			bool             hasPrevToe = false;
			float            swingLift = 0.f;       // smoothed ankle raise that clears a moving boot
			float            swingLiftVel = 0.f;
			float            heelRoll = 0.0f;       // how far a heel has risen over the toe because the leg is too short
			float            heelRollVel = 0.0f;
			RigMath::Vec3    heelRollDir{};         // actor-local way it rolls
			RigMath::Vec3    releaseLocalOffset{};  // actor-local offset frozen at unlock
			RigMath::Vec3    releaseLocalVel{};     // C1 critically-damped release velocity
		};

		struct FootTargetFrame
		{
			const RigMath::Transform& actorWorld;
			const Config&             cfg;
			float                     actualSpeedMps = 0.0f;
			float                     deltaTime = 0.0f;
			RigMath::Vec3             strideDirLocal{ 0.0f, 1.0f, 0.0f };
			RigMath::Vec3             signedMoveDirLocal{ 0.0f, 1.0f, 0.0f };
			bool                      strideWarpActive = false;
		};

		struct Approach
		{
			RigMath::Vec3 previousWorld{};
			RigMath::Vec3 previousStep{};
			float previousHeight = 0.f;
			bool valid = false;

			RigMath::Vec3 Lead(const RigMath::Transform& actor, const RigMath::Vec3& toe, float dt, bool free) noexcept;
		};

		struct Pivot
		{
			bool active = false;
			int support = -1;
			float amount = 0.f;
			float shift = 0.f;
			float shiftVel = 0.f;
			float soleOffset[2]{};
			Approach approach[2]{};
		};

		void SelectPivot(const RigMath::Transform& actorWorld, const LegFkSnapshot& left, const LegFkSnapshot& right,
		                 float contactL, float contactR, const Config& cfg, float dt) noexcept;

		struct FootTargetResult
		{
			RigMath::Vec3 target{};
			float         effWeight = 0.0f;
			bool          shouldSolve = false;
		};

		float UpdateAndApplyToeArticulation(
			std::size_t                               idx,
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const LegChainIndices&                    chain,
			const RigMath::Vec3&                      footPos,
			const float                               footWRot[4],
			float                                     contact,
			float                                     actualSpeedMps,
			float                                     deltaTime,
			const Config&                             cfg) noexcept;

		[[nodiscard]] FootTargetResult UpdateFootTarget(
			std::size_t            idx,
			const LegFkSnapshot&   fk,
			float                  contact,
			const RigMath::Vec3&   toeOffset,
			const FootTargetFrame& frame) noexcept;

		void HoldHeading(
			std::size_t               idx,
			const RigMath::Vec3&      toeOffset,
			const RigMath::Transform& actorWorld,
			const Config&             cfg,
			float                     deltaTime) noexcept;

		void ClearMovingBoot(
			std::size_t            idx,
			const RigMath::Vec3&   toeOffset,
			float                  lockWeight,
			bool                   mayLift,
			const FootTargetFrame& frame,
			RigMath::Vec3&         target,
			bool&                  shouldSolve) noexcept;

		// Keeps the ground under the feet in place while the actor turns.
		// Returns how far the actor has risen since the last frame, or nothing after a teleport.
		[[nodiscard]] std::optional<float> FollowActor(const RigMath::Transform& actorWorld) noexcept;

		StrideRestart            m_restart{};
		Pivot                    m_pivot{};
		WalkPlant                m_walk{};
		PelvisDynamicsSpring     m_pelvisDyn{};
		std::array<FootState, 2> m_feet{};
		float                    m_strideScale = 1.0f;
		float                    m_shortSteps = 0.0f;
		float                    m_pelvisDrop = 0.0f;
		float                    m_pelvisDropVel = 0.0f;
		float                    m_pelvisLift = 0.0f;
		float                    m_pelvisLiftVel = 0.0f;
		float                    m_uphillMove = 0.0f;
		float                    m_onSlope = 0.0f;  // 0 on level ground and steps, 1 on a slope
		float                    m_onSlopeVel = 0.0f;
		RigMath::Vec3            m_strideDirLocal{ 0.0f, 1.0f, 0.0f };
		bool                     m_hasStrideDir = false;
		std::optional<RigMath::Transform> m_prevActor{};
	};
}
