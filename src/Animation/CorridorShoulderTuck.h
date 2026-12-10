#pragma once

// Engine-free AAA Throttled Corridor Shoulder-Tuck controller.
//
// Detects nearby vertical bulkheads, ship corridor walls, and narrow hatchway jambs via two
// throttled, forward-swept chest-height whisker rays (12 Hz moving / 8 Hz stationary — zero
// per-frame clutter hitching) and layers subtle, anti-clip-safe shoulder-tuck biomechanics:
//   - Single-side wall: tucks the near shoulder/arm cleanly inward & slightly forward-guarded,
//     slips the near shoulder slightly back (torso yaw ~6 deg) with subtle lean away (~3 deg),
//     and counter-rotates neck/head so gaze stays locked straight down the corridor.
//   - Narrow hatchway (walls on both sides): tucks both arms/shoulders symmetrically with gentle
//     protraction while centering torso yaw cleanly without left-right oscillation.
//   - Respects kOSFLease_YieldHeadNeck, spacesuit anti-clip arm clearance floor, and operates
//     strictly above COM/C_Hips so Foot-Lock IK & Terrain IK remain 100% untouched.
//
// Coordinate conventions (Starfield RH Z-up):
//   - Actor-local: +X = right, +Y = forward, +Z = up.
//   - Heading H is clockwise from +Y: forward(H) = (sin H, cos H), right(H) = (cos H, -sin H).
//   - QuatYawZ(-yawCw) rotates CW around +Z (pulls right shoulder -Y back, left shoulder +Y forward).
//   - QuatRollY(+roll) tilts +Z (torso) RIGHT (+X); QuatRollY(-roll) tilts torso LEFT (-X).

#include "Matching/Inertializer.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RigMath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	struct CorridorWhiskerRay
	{
		RigMath::Vec3 startWorld{};
		RigMath::Vec3 endWorld{};
		RigMath::Vec3 dirWorld{};  // unit ray direction in world XY
		float         lengthM = 0.72f;
	};

	struct CorridorWhiskerPair
	{
		CorridorWhiskerRay left{};
		CorridorWhiskerRay right{};
	};

	struct CorridorRaySample
	{
		bool          hit = false;
		float         distanceM = 0.0f;
		RigMath::Vec3 normalWorld{ 0.0f, 0.0f, 1.0f };
	};

	struct CorridorTuckChainIndices
	{
		int                com = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		std::array<int, 3> head{ -1, -1, -1 };       // C_Neck, C_Neck1, C_Head
		int                lClavicle = -1;
		int                lBiceps = -1;
		int                lForearm = -1;
		int                lWrist = -1;
		int                rClavicle = -1;
		int                rBiceps = -1;
		int                rForearm = -1;
		int                rWrist = -1;
		float              chestBindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && spine[0] >= 0 &&
			       lClavicle >= 0 && lBiceps >= 0 && lForearm >= 0 &&
			       rClavicle >= 0 && rBiceps >= 0 && rForearm >= 0;
		}
	};

	struct CorridorTuckState
	{
		float tuckLeft = 0.0f;         // [0..1] smoothed left-arm tuck intensity
		float tuckRight = 0.0f;        // [0..1] smoothed right-arm tuck intensity
		float torsoYawCwRad = 0.0f;    // +CW pulls right shoulder back (wall on right); -CCW pulls left back
		float torsoRollRad = 0.0f;     // +tilts torso right (away from left wall); -tilts left (away from right wall)
		float rawProxLeft = 0.0f;      // latest filtered lateral proximity [0..1]
		float rawProxRight = 0.0f;

		[[nodiscard]] bool IsNonZero() const noexcept
		{
			return tuckLeft > 1e-3f || tuckRight > 1e-3f ||
			       std::abs(torsoYawCwRad) > 1e-4f || std::abs(torsoRollRad) > 1e-4f;
		}
	};

	class CorridorShoulderTuckController
	{
	public:
		struct Config
		{
			// Throttled probe cadence (strictly caps Havok raycast overhead in dense clutter while
			// sampling briskly enough at jog/sprint speeds to catch narrow ship doorway jambs)
			float movingProbeIntervalSec = 1.0f / 20.0f;     // ~50 ms (20 Hz while moving)
			float stationaryProbeIntervalSec = 1.0f / 8.0f;  // ~125 ms (8 Hz while idle)
			float headingReprobeRad = 0.42f;                 // ~24 deg turn triggers immediate refresh
			float movingSpeedThreshMps = 0.20f;

			// Whisker ray geometry (chest/shoulder height safely above chairs, desks, and railings)
			float standChestHeightM = 1.32f;
			float crouchChestHeightM = 0.90f;
			float forwardOriginLeadM = 0.06f;
			float forwardSweepCos = 0.92718f;   // cos(22 deg) lateral component
			float forwardSweepSin = 0.37461f;   // sin(22 deg) forward anticipation component
			float rayLengthM = 1.05f;           // ~0.97 m lateral reach (catches 1.4-1.6 m ship hatchways)

			// Wall surface filter (vertical walls & chamfered ship bulkhead/doorway jambs;
			// rejects walkable floors/ramps/stairs nZ >= 0.55, flat ceilings, and nose-on front walls)
			float maxWallNormalAbsZ = 0.50f;    // <= 30 deg off vertical (catches octagonal ship jambs)
			float maxHitDotRay = -0.48f;        // rejects flat front walls (-0.375), keeps side & 45-deg bulkheads

			// Clearance envelope (lateral distance from chest centerline to wall surface;
			// inner edge calibrated above Starfield's 0.35 m Havok capsule + wall margin so brushing
			// a bulkhead actually reaches 1.0x proximity, and outer edge catches 1.4-1.6 m hatchways!)
			float outerClearanceClothM = 0.86f;
			float innerClearanceClothM = 0.46f;
			float outerClearanceSuitM = 0.94f;
			float innerClearanceSuitM = 0.50f;

			// Clutter/doorway responsiveness: first hit engages 70% cleanly through the critically-damped
			// spring so brief doorway jamb passes at jog speed trigger immediately; 2nd hit confirms 100%.
			float firstHitOnsetScale = 0.70f;

			// User / INI tuning scale ([0..2], 0 disables cleanly, 1.0 = default).
			float strengthScale = 1.0f;

			// Stationary idle tuck retention (prevents shoulder snapping back INTO a wall upon stopping)
			float stationaryScale = 0.65f;
			float crouchScale = 0.75f;

			// Biomechanical posture targets (clearly readable in 3rd-person while staying natural)
			float maxTorsoYawRad = 0.262f;      // ~15.0 deg shoulder-slip yaw away from single-side wall
			float maxTorsoRollRad = 0.122f;     // ~7.0 deg torso lean away from single-side wall
			float headCounterYawFrac = 0.85f;   // keeps head looking straight down the corridor
			float headCounterRollFrac = 0.75f;  // keeps horizon level

			// Arm/shoulder tuck magnitudes
			float maxClavicleProtractDeg = 10.0f;  // visible inward/forward shoulder narrowing
			float maxArmInwardDeg = 11.0f;         // inward upper-arm adduction (clamped by anti-clip floor!)
			float maxArmForwardDeg = 16.0f;        // protective forward-guard tuck (clip-free)
			float maxForearmFlexDeg = 22.0f;       // natural elbow flex so hand clears jambs visibly
			float minSafeAbductClothDeg = 4.0f;    // anti-clipping floor for regular outfits
			float minSafeAbductSuitDeg = 7.5f;     // anti-clipping floor for bulky spacesuits
			float armTaperLoDeg = 18.0f;
			float armTaperHiDeg = 46.0f;

			// Critically damped 2nd-order spring half-lives (C1 smooth, zero overshoot/jitter)
			float engageHalfLifeSec = 0.065f;
			float releaseHalfLifeSec = 0.135f;
		};

		void Reset() noexcept
		{
			_lastProbeSec = -1.0;
			_lastProbeHeading = 0.0f;
			_hasLastProbe = false;
			_hitStreakL = 0u;
			_hitStreakR = 0u;
			_targetProxL = 0.0f;
			_targetProxR = 0.0f;
			_tuckL = 0.0f;
			_tuckLVel = 0.0f;
			_tuckR = 0.0f;
			_tuckRVel = 0.0f;
			_torsoYawCw = 0.0f;
			_torsoYawVel = 0.0f;
			_torsoRoll = 0.0f;
			_torsoRollVel = 0.0f;
			_lastState = {};
		}

		// Returns true when the throttled whisker probe should fire on this frame.
		[[nodiscard]] bool ShouldProbe(
			double        a_nowSec,
			float         a_speedXY,
			float         a_visualHeadingRad,
			const Config& a_cfg = {}) const noexcept
		{
			if (!_hasLastProbe || a_nowSec < _lastProbeSec) {
				return true;
			}
			const double elapsed = a_nowSec - _lastProbeSec;
			const double interval = (a_speedXY >= a_cfg.movingSpeedThreshMps)
				? static_cast<double>(a_cfg.movingProbeIntervalSec)
				: static_cast<double>(a_cfg.stationaryProbeIntervalSec);
			if (elapsed >= interval) {
				return true;
			}
			// Fast heading turn (> ~24 deg) refreshes early, still rate-limited to >= 33 ms (~30 Hz cap).
			if (elapsed >= 0.033 &&
			    std::abs(Math::WrapPi(a_visualHeadingRad - _lastProbeHeading)) >= a_cfg.headingReprobeRad) {
				return true;
			}
			return false;
		}

		// Builds the two chest-height, forward-swept world-space whisker rays for Starfield's RH Z-up rig.
		[[nodiscard]] static CorridorWhiskerPair BuildWhiskerRays(
			const RigMath::Vec3& a_actorWorldPos,
			float                a_visualHeadingRad,
			bool                 a_isCrouching,
			const Config&        a_cfg = {}) noexcept
		{
			CorridorWhiskerPair pair{};
			const float sinH = std::sin(a_visualHeadingRad);
			const float cosH = std::cos(a_visualHeadingRad);
			const RigMath::Vec3 fwd{ sinH, cosH, 0.0f };
			const RigMath::Vec3 right{ cosH, -sinH, 0.0f };

			const float chestZ = a_actorWorldPos.z + (a_isCrouching ? a_cfg.crouchChestHeightM : a_cfg.standChestHeightM);
			const RigMath::Vec3 origin{
				a_actorWorldPos.x + fwd.x * a_cfg.forwardOriginLeadM,
				a_actorWorldPos.y + fwd.y * a_cfg.forwardOriginLeadM,
				chestZ,
			};

			const float c = a_cfg.forwardSweepCos;
			const float s = a_cfg.forwardSweepSin;
			const float len = std::max(0.20f, a_cfg.rayLengthM);

			const RigMath::Vec3 dirR{ right.x * c + fwd.x * s, right.y * c + fwd.y * s, 0.0f };
			const RigMath::Vec3 dirL{ -right.x * c + fwd.x * s, -right.y * c + fwd.y * s, 0.0f };

			pair.left = {
				.startWorld = origin,
				.endWorld = { origin.x + dirL.x * len, origin.y + dirL.y * len, origin.z },
				.dirWorld = dirL,
				.lengthM = len,
			};
			pair.right = {
				.startWorld = origin,
				.endWorld = { origin.x + dirR.x * len, origin.y + dirR.y * len, origin.z },
				.dirWorld = dirR,
				.lengthM = len,
			};
			return pair;
		}

		// Evaluates one whisker hit against vertical-wall and lateral-clearance criteria -> [0..1] proximity.
		[[nodiscard]] static float EvaluateWallProximity(
			const CorridorWhiskerRay& a_ray,
			const CorridorRaySample&  a_sample,
			bool                      a_wearingSpacesuit,
			const Config&             a_cfg = {}) noexcept
		{
			if (!a_sample.hit || !std::isfinite(a_sample.distanceM) || a_sample.distanceM <= 0.01f ||
			    !a_sample.normalWorld.IsFinite()) {
				return 0.0f;
			}
			// Reject floors, ramps, stairs, low clutter tops, and overhead ceilings.
			if (std::abs(a_sample.normalWorld.z) > a_cfg.maxWallNormalAbsZ) {
				return 0.0f;
			}
			// Surface normal must face back toward the actor along the whisker ray.
			const float dotRay = a_sample.normalWorld.x * a_ray.dirWorld.x +
			                     a_sample.normalWorld.y * a_ray.dirWorld.y;
			if (dotRay > a_cfg.maxHitDotRay) {
				return 0.0f;
			}
			// Project oblique 22-deg forward-swept hit distance onto lateral side clearance.
			const float lateralDistM = a_sample.distanceM * a_cfg.forwardSweepCos;
			const float outerM = a_wearingSpacesuit ? a_cfg.outerClearanceSuitM : a_cfg.outerClearanceClothM;
			const float innerM = a_wearingSpacesuit ? a_cfg.innerClearanceSuitM : a_cfg.innerClearanceClothM;
			if (lateralDistM >= outerM) {
				return 0.0f;
			}
			if (lateralDistM <= innerM) {
				return 1.0f;
			}
			// Smoothstep from outer (0) -> inner (1).
			return 1.0f - Math::Smoothstep(innerM, outerM, lateralDistM);
		}

		// Records a fresh throttled whisker probe pair and updates temporal clutter-rejection streaks.
		void IngestProbeSample(
			double                     a_nowSec,
			float                      a_visualHeadingRad,
			const CorridorWhiskerPair& a_rays,
			const CorridorRaySample&   a_leftSample,
			const CorridorRaySample&   a_rightSample,
			bool                       a_wearingSpacesuit,
			const Config&              a_cfg = {}) noexcept
		{
			_lastProbeSec = a_nowSec;
			_lastProbeHeading = Math::Wrap2Pi(a_visualHeadingRad);
			_hasLastProbe = true;

			const float rawL = EvaluateWallProximity(a_rays.left, a_leftSample, a_wearingSpacesuit, a_cfg);
			const float rawR = EvaluateWallProximity(a_rays.right, a_rightSample, a_wearingSpacesuit, a_cfg);

			auto updateSide = [&](float a_raw, std::uint8_t& a_streak, float& a_target) noexcept {
				if (a_raw > 0.02f) {
					if (a_streak < 255u) {
						++a_streak;
					}
					// First fresh hit ramps gently (0.35x) so 1-tick clutter poles don't twitch shoulders;
					// confirmed consecutive hits (streak >= 2) reach full 1.0x proximity cleanly.
					const float consensus = (a_streak >= 2u) ? 1.0f : std::clamp(a_cfg.firstHitOnsetScale, 0.1f, 1.0f);
					a_target = a_raw * consensus;
				} else {
					a_streak = 0u;
					a_target = 0.0f;
				}
			};
			updateSide(rawL, _hitStreakL, _targetProxL);
			updateSide(rawR, _hitStreakR, _targetProxR);
		}

		// Clears pending probe targets (e.g. when feature is disabled, airborne, or yielded) without
		// snapping the live springs so Update() decays smoothly back to 0.
		void ClearTargets() noexcept
		{
			_hitStreakL = 0u;
			_hitStreakR = 0u;
			_targetProxL = 0.0f;
			_targetProxR = 0.0f;
		}

		// Advances critically-damped springs for this frame (call every frame, even between probes).
		//   a_enableWeight : [0..1] overall contextual gate (e.g. 1.0 normal, 0.35 IdleBreak, 0.0 off/airborne)
		[[nodiscard]] CorridorTuckState Update(
			float         a_dt,
			float         a_speedXY,
			bool          a_isCrouching,
			float         a_enableWeight,
			const Config& a_cfg = {}) noexcept
		{
			const float dt = std::clamp(a_dt, 0.0f, 0.1f);
			const float strength = std::isfinite(a_cfg.strengthScale)
				? std::clamp(a_cfg.strengthScale, 0.0f, 2.0f)
				: 1.0f;
			const float gate = (strength <= 1e-4f) ? 0.0f : std::clamp(a_enableWeight, 0.0f, 1.0f);

			// Modulate by movement speed (full tuck while walking/jogging/sprinting past walls,
			// gentle retention when stopped right beside a bulkhead so shoulder never snaps into wall).
			const float speedBlend = Math::Smoothstep(0.12f, 0.85f, a_speedXY);
			const float moveScale = a_cfg.stationaryScale + (1.0f - a_cfg.stationaryScale) * speedBlend;
			const float stanceScale = a_isCrouching ? a_cfg.crouchScale : 1.0f;
			const float totalScale = gate * moveScale * stanceScale;

			const float wantL = std::clamp(_targetProxL * totalScale, 0.0f, 1.0f);
			const float wantR = std::clamp(_targetProxR * totalScale, 0.0f, 1.0f);

			// Asymmetric wall proximity drives shoulder-slip torso yaw & lean away from the closer wall;
			// symmetric doorway squeezes naturally cancel yaw/roll toward 0 while keeping both arms tucked!
			const float asym = wantR - wantL;  // + = wall on right, - = wall on left
			const float wantYawCw = std::clamp(asym * a_cfg.maxTorsoYawRad * strength, -0.52f, 0.52f);
			const float wantRoll = std::clamp(-asym * a_cfg.maxTorsoRollRad * strength, -0.25f, 0.25f);

			if (dt > 1e-5f) {
				const float hlL = (wantL >= _tuckL) ? a_cfg.engageHalfLifeSec : a_cfg.releaseHalfLifeSec;
				const float hlR = (wantR >= _tuckR) ? a_cfg.engageHalfLifeSec : a_cfg.releaseHalfLifeSec;
				const float hlYaw = (std::abs(wantYawCw) >= std::abs(_torsoYawCw)) ? a_cfg.engageHalfLifeSec : a_cfg.releaseHalfLifeSec;
				const float hlRoll = (std::abs(wantRoll) >= std::abs(_torsoRoll)) ? a_cfg.engageHalfLifeSec : a_cfg.releaseHalfLifeSec;

				Math::ApproachCriticallyDamped(_tuckL, _tuckLVel, wantL, std::max(0.02f, hlL), dt);
				Math::ApproachCriticallyDamped(_tuckR, _tuckRVel, wantR, std::max(0.02f, hlR), dt);
				Math::ApproachCriticallyDamped(_torsoYawCw, _torsoYawVel, wantYawCw, std::max(0.02f, hlYaw), dt);
				Math::ApproachCriticallyDamped(_torsoRoll, _torsoRollVel, wantRoll, std::max(0.02f, hlRoll), dt);
			}

			_tuckL = std::clamp(_tuckL, 0.0f, 1.0f);
			_tuckR = std::clamp(_tuckR, 0.0f, 1.0f);
			if (_tuckL < 1e-4f && std::abs(_tuckLVel) < 1e-3f) { _tuckL = 0.0f; _tuckLVel = 0.0f; }
			if (_tuckR < 1e-4f && std::abs(_tuckRVel) < 1e-3f) { _tuckR = 0.0f; _tuckRVel = 0.0f; }
			if (std::abs(_torsoYawCw) < 1e-4f && std::abs(_torsoYawVel) < 1e-3f) { _torsoYawCw = 0.0f; _torsoYawVel = 0.0f; }
			if (std::abs(_torsoRoll) < 1e-4f && std::abs(_torsoRollVel) < 1e-3f) { _torsoRoll = 0.0f; _torsoRollVel = 0.0f; }

			_lastState = {
				.tuckLeft = _tuckL,
				.tuckRight = _tuckR,
				.torsoYawCwRad = _torsoYawCw,
				.torsoRollRad = _torsoRoll,
				.rawProxLeft = _targetProxL,
				.rawProxRight = _targetProxR,
			};
			return _lastState;
		}

		// Applies the computed corridor shoulder-tuck onto an ozz-indexed pose strictly above COM/C_Hips.
		// Call AFTER ArmClearanceController and BEFORE FootLockIK.
		static void ApplyToPose(
			std::vector<Matching::InertialPoseJoint>& a_ioPose,
			const CorridorTuckChainIndices&           a_chain,
			const CorridorTuckState&                  a_state,
			bool                                      a_wearingSpacesuit,
			bool                                      a_yieldHeadNeck = false,
			const Config&                             a_cfg = {}) noexcept
		{
			const float strength = std::isfinite(a_cfg.strengthScale)
				? std::clamp(a_cfg.strengthScale, 0.0f, 2.0f)
				: 1.0f;
			if (!a_state.IsNonZero() || !a_chain.Valid() || strength <= 1e-4f) {
				return;
			}
			const std::size_t n = a_ioPose.size();
			if (static_cast<std::size_t>(a_chain.com) >= n ||
			    static_cast<std::size_t>(a_chain.lForearm) >= n ||
			    static_cast<std::size_t>(a_chain.rForearm) >= n) {
				return;
			}

			float comW[4];
			for (int k = 0; k < 4; ++k) {
				comW[k] = a_ioPose[static_cast<std::size_t>(a_chain.com)].rot[k];
			}
			Math::QuatNormalize(comW);

			// 1. Subtle upper-spine shoulder-slip yaw & lean away from single-side wall,
			//    with neck/head counter-rotation so gaze stays straight down the corridor.
			//    CRITICAL (Starfield rig): C_Spine's direct parent is COM (NOT C_Hips).
			if (std::abs(a_state.torsoYawCwRad) > 1e-4f || std::abs(a_state.torsoRollRad) > 1e-4f) {
				int chainIdx[7]{};
				float spineW[7]{};
				float headCounterW[7]{};
				int count = 0;

				constexpr float kSpineFrac[4]{ 0.12f, 0.36f, 0.68f, 1.00f };
				for (int i = 0; i < 4; ++i) {
					if (a_chain.spine[i] >= 0 && static_cast<std::size_t>(a_chain.spine[i]) < n) {
						chainIdx[count] = a_chain.spine[i];
						spineW[count] = kSpineFrac[i];
						headCounterW[count] = 0.0f;
						++count;
					}
				}
				constexpr float kHeadCounterFrac[3]{ 0.35f, 0.70f, 1.00f };
				if (!a_yieldHeadNeck) {
					for (int i = 0; i < 3; ++i) {
						if (a_chain.head[i] >= 0 && static_cast<std::size_t>(a_chain.head[i]) < n) {
							chainIdx[count] = a_chain.head[i];
							spineW[count] = 1.0f;
							headCounterW[count] = kHeadCounterFrac[i];
							++count;
						}
					}
				}

				if (count > 0) {
					float oldW[7][4]{};
					float curW[4]{ comW[0], comW[1], comW[2], comW[3] };
					for (int i = 0; i < count; ++i) {
						Math::QuatMul(curW, a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot, oldW[i]);
						Math::QuatNormalize(oldW[i]);
						for (int k = 0; k < 4; ++k) curW[k] = oldW[i][k];
					}

					float newParentW[4]{ comW[0], comW[1], comW[2], comW[3] };
					for (int i = 0; i < count; ++i) {
						const float yawCcw = -a_state.torsoYawCwRad *
						                     (spineW[i] - a_cfg.headCounterYawFrac * headCounterW[i]);
						const float roll = a_state.torsoRollRad *
						                   (spineW[i] - a_cfg.headCounterRollFrac * headCounterW[i]);
						float qYaw[4], qRoll[4], qAdd[4], desiredW[4], newLocal[4];
						Math::QuatYawZ(yawCcw, qYaw);
						Math::QuatRollY(roll, qRoll);
						Math::QuatMul(qYaw, qRoll, qAdd);
						Math::QuatMul(qAdd, oldW[i], desiredW);
						Math::QuatNormalize(desiredW);

						const float invParent[4]{ -newParentW[0], -newParentW[1], -newParentW[2], newParentW[3] };
						Math::QuatMul(invParent, desiredW, newLocal);
						Math::QuatNormalize(newLocal);
						for (int k = 0; k < 4; ++k) {
							a_ioPose[static_cast<std::size_t>(chainIdx[i])].rot[k] = newLocal[k];
							newParentW[k] = desiredW[k];
						}
					}
				}
			}

			// 2. Near-side shoulder/arm tuck in live chest space (respecting anti-clipping floor).
			if (a_state.tuckLeft <= 1e-3f && a_state.tuckRight <= 1e-3f) {
				return;
			}

			float chestW[4]{ comW[0], comW[1], comW[2], comW[3] };
			for (int idx : a_chain.spine) {
				if (idx >= 0 && static_cast<std::size_t>(idx) < n) {
					float nextW[4];
					Math::QuatMul(chestW, a_ioPose[static_cast<std::size_t>(idx)].rot, nextW);
					Math::QuatNormalize(nextW);
					for (int k = 0; k < 4; ++k) chestW[k] = nextW[k];
				}
			}

			const float invChestBind[4]{
				-a_chain.chestBindW[0], -a_chain.chestBindW[1], -a_chain.chestBindW[2], a_chain.chestBindW[3]
			};
			float dChest[4];
			Math::QuatMul(chestW, invChestBind, dChest);
			Math::QuatNormalize(dChest);

			constexpr float kAxisX[3]{ 1.0f, 0.0f, 0.0f };
			constexpr float kAxisY[3]{ 0.0f, 1.0f, 0.0f };
			constexpr float kAxisNegZ[3]{ 0.0f, 0.0f, -1.0f };
			float cRight[3], cFwd[3], cDown[3];
			Math::QuatRotVec(dChest, kAxisX, cRight);
			Math::QuatRotVec(dChest, kAxisY, cFwd);
			Math::QuatRotVec(dChest, kAxisNegZ, cDown);

			// Un-yaw cRight by the applied torso shoulder-slip yaw so forward-guard arm swing and
			// forearm flex pull the hand cleanly straight down the corridor instead of poking outward
			// along the wall-facing rotated chest normal!
			float guardRight[3]{ cRight[0], cRight[1], cRight[2] };
			if (std::abs(a_state.torsoYawCwRad) > 1e-4f) {
				float qUnYaw[4];
				Math::QuatYawZ(a_state.torsoYawCwRad, qUnYaw);
				Math::QuatRotVec(qUnYaw, cRight, guardRight);
			}

			const float minSafeAbdDeg = a_wearingSpacesuit ? a_cfg.minSafeAbductSuitDeg : a_cfg.minSafeAbductClothDeg;

			const auto applyArmSide = [&](int a_clavIdx, int a_biIdx, int a_faIdx, int a_wrIdx,
			                              float a_sideSign, float a_tuck) noexcept {
				if (a_tuck <= 1e-3f ||
				    a_clavIdx < 0 || static_cast<std::size_t>(a_clavIdx) >= n ||
				    a_biIdx < 0 || static_cast<std::size_t>(a_biIdx) >= n ||
				    a_faIdx < 0 || static_cast<std::size_t>(a_faIdx) >= n) {
					return;
				}

				float clavW[4], biW[4], faW[4];
				Math::QuatMul(chestW, a_ioPose[static_cast<std::size_t>(a_clavIdx)].rot, clavW);
				Math::QuatNormalize(clavW);
				Math::QuatMul(clavW, a_ioPose[static_cast<std::size_t>(a_biIdx)].rot, biW);
				Math::QuatNormalize(biW);
				Math::QuatMul(biW, a_ioPose[static_cast<std::size_t>(a_faIdx)].rot, faW);
				Math::QuatNormalize(faW);

				// 2a. Clavicle forward/inward narrowing around chest vertical axis.
				float newClavW[4]{ clavW[0], clavW[1], clavW[2], clavW[3] };
				const float protractRad = std::min(18.0f, a_cfg.maxClavicleProtractDeg * a_tuck * strength) * Math::kDegToRad;
				if (protractRad > 1e-5f) {
					// Rotating around cDown (-Z) by (-a_sideSign * theta) == (+a_sideSign * theta) around +Z:
					// pulls right shoulder (+X) forward toward +Y and left shoulder (-X) forward toward +Y.
					float qPro[4];
					Math::QuatAxisAngle(cDown, -a_sideSign * protractRad, qPro);
					Math::QuatMul(qPro, clavW, newClavW);
					Math::QuatNormalize(newClavW);

					const float invChest[4]{ -chestW[0], -chestW[1], -chestW[2], chestW[3] };
					Math::QuatMul(invChest, newClavW, a_ioPose[static_cast<std::size_t>(a_clavIdx)].rot);
					Math::QuatNormalize(a_ioPose[static_cast<std::size_t>(a_clavIdx)].rot);
				}

				// 2b. Measure live upper-arm abduction in chest space to guarantee zero torso clipping.
				float uRaw[3];
				Math::QuatRotVec(biW, a_ioPose[static_cast<std::size_t>(a_faIdx)].pos, uRaw);
				const float uLen = std::sqrt(uRaw[0] * uRaw[0] + uRaw[1] * uRaw[1] + uRaw[2] * uRaw[2]);
				if (uLen < 1e-4f) {
					return;
				}
				const float invLen = 1.0f / uLen;
				const float u[3]{ uRaw[0] * invLen, uRaw[1] * invLen, uRaw[2] * invLen };
				const float uOut = a_sideSign * (u[0] * cRight[0] + u[1] * cRight[1] + u[2] * cRight[2]);
				const float uDn = u[0] * cDown[0] + u[1] * cDown[1] + u[2] * cDown[2];
				const float dnGate = Math::Smoothstep(0.15f, 0.60f, uDn);
				const float abdDeg = std::atan2(uOut, std::max(1e-4f, uDn)) * Math::kRadToDeg;
				const float taper = 1.0f - Math::Smoothstep(a_cfg.armTaperLoDeg, a_cfg.armTaperHiDeg, abdDeg);

				// Clamp inward adduction strictly above minSafeAbdDeg so clothing/spacesuits never self-clip!
				// Compensate chest lean-away roll on the near arm so leaning the torso away from a wall
				// does not rigidly swing the hanging arm back outward toward the wall.
				const float leanAwayRollDeg = std::max(0.0f, -a_sideSign * a_state.torsoRollRad * Math::kRadToDeg);
				const float maxInwardAvail = std::max(0.0f, abdDeg - minSafeAbdDeg);
				const float wantInwardDeg = (a_cfg.maxArmInwardDeg * a_tuck * strength + leanAwayRollDeg) * taper * dnGate;
				const float inwardDeg = std::min(wantInwardDeg, maxInwardAvail);
				const float fwdDeg = std::min(28.0f, a_cfg.maxArmForwardDeg * a_tuck * strength) * dnGate;

				float qArmAdd[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				if (inwardDeg > 1e-4f) {
					// Opposite of ArmClearanceController abduction: (+a_sideSign * rad) around cFwd adducts inward.
					Math::QuatAxisAngle(cFwd, a_sideSign * inwardDeg * Math::kDegToRad, qArmAdd);
				}
				if (fwdDeg > 1e-4f) {
					// +theta around guardRight swings downward-hanging upper arm cleanly forward down the corridor.
					float qFwd[4], qComb[4];
					Math::QuatAxisAngle(guardRight, fwdDeg * Math::kDegToRad, qFwd);
					Math::QuatMul(qFwd, qArmAdd, qComb);
					Math::QuatNormalize(qComb);
					for (int k = 0; k < 4; ++k) qArmAdd[k] = qComb[k];
				}

				float newBiW[4];
				Math::QuatMul(qArmAdd, biW, newBiW);
				Math::QuatNormalize(newBiW);

				const float invNewClav[4]{ -newClavW[0], -newClavW[1], -newClavW[2], newClavW[3] };
				Math::QuatMul(invNewClav, newBiW, a_ioPose[static_cast<std::size_t>(a_biIdx)].rot);
				Math::QuatNormalize(a_ioPose[static_cast<std::size_t>(a_biIdx)].rot);

				// 2c. Protective forearm flex so the hand pulls cleanly in front of the hip past jambs.
				const float flexDeg = std::min(35.0f, a_cfg.maxForearmFlexDeg * a_tuck * strength) * dnGate;
				if (flexDeg > 1e-4f && a_wrIdx >= 0 && static_cast<std::size_t>(a_wrIdx) < n) {
					float newFaBaseW[4];
					Math::QuatMul(newBiW, a_ioPose[static_cast<std::size_t>(a_faIdx)].rot, newFaBaseW);
					Math::QuatNormalize(newFaBaseW);

					float qFlex[4], newFaW[4];
					Math::QuatAxisAngle(guardRight, flexDeg * Math::kDegToRad, qFlex);
					Math::QuatMul(qFlex, newFaBaseW, newFaW);
					Math::QuatNormalize(newFaW);

					const float invNewBi[4]{ -newBiW[0], -newBiW[1], -newBiW[2], newBiW[3] };
					Math::QuatMul(invNewBi, newFaW, a_ioPose[static_cast<std::size_t>(a_faIdx)].rot);
					Math::QuatNormalize(a_ioPose[static_cast<std::size_t>(a_faIdx)].rot);
				}
			};

			applyArmSide(a_chain.lClavicle, a_chain.lBiceps, a_chain.lForearm, a_chain.lWrist, -1.0f, a_state.tuckLeft);
			applyArmSide(a_chain.rClavicle, a_chain.rBiceps, a_chain.rForearm, a_chain.rWrist, +1.0f, a_state.tuckRight);
		}

		[[nodiscard]] const CorridorTuckState& LastState() const noexcept { return _lastState; }

	private:
		double            _lastProbeSec = -1.0;
		float             _lastProbeHeading = 0.0f;
		bool              _hasLastProbe = false;
		std::uint8_t      _hitStreakL = 0u;
		std::uint8_t      _hitStreakR = 0u;
		float             _targetProxL = 0.0f;
		float             _targetProxR = 0.0f;
		float             _tuckL = 0.0f;
		float             _tuckLVel = 0.0f;
		float             _tuckR = 0.0f;
		float             _tuckRVel = 0.0f;
		float             _torsoYawCw = 0.0f;
		float             _torsoYawVel = 0.0f;
		float             _torsoRoll = 0.0f;
		float             _torsoRollVel = 0.0f;
		CorridorTuckState _lastState{};
	};
}
