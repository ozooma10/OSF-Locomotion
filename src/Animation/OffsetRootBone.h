#pragma once

// OffsetRootBoneController lets the mesh follow a clip's turn around a
// planted foot while the capsule rotates independently.
//
// Coordinate conventions (Starfield RH Z-up):
//   - Actor-local +Y = forward, +X = right, +Z = up.
//   - Starfield heading H is CLOCKWISE from +Y: forward(H) = (sin H, cos H).
//   - RH quaternion q_z(theta) = (0, 0, sin(theta/2), cos(theta/2)) rotates CCW (+Z).
//     Therefore a CLOCKWISE heading offset `yawCw` corresponds to RH Z-angle `-yawCw`.
//   - osf_anim's MMDB writer stores MmdbFrame::rootYawRate as CCW rad/s (+Z):
//     left turn => rootYawRate > 0 => clipDeltaHeadingCw = -rootYawRate * playRate * dt < 0.

#include "Matching/Inertializer.h"
#include "Matching/MotionDatabase.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace OSF::Locomotion::Animation
{
	enum class OffsetRootMode : std::uint8_t
	{
		kInterpolate = 0,  // Cruise/stop: smoothly bleed offset back toward capsule heading
		kAccumulate = 1,   // Turns/pivots/starts/idle: follow clip's rootYawRate, absorb capsule delta
	};

	// The straight loop follows the capsule. Arcs and starts follow their
	// recorded yaw. Use the same root weights as the pose, including all
	// interrupted fades, so choosing a new primary cannot switch yaw in one tick.
	struct GroundedYawBlend
	{
		float authoredWeight = 0.0f;
		float authoredRateCcw = 0.0f;

		void Add(const Matching::ClipEntry& clip, float weight, float yawRateCcw,
			float timeSec, float remainingCw, bool steerArcs) noexcept;

		void Resolve(const Matching::ClipEntry& primary, bool reversal, bool moving, float speed,
			bool landing, float blendedRateCcw, bool preparingWalkCut, bool steerSprint,
			bool sprintPlant = false) noexcept;
	};

	// World-space travel of the turning clips in the blend. A turn's root swings wide of the capsule's
	// path, so matching its speed along that path would still drag the planted foot sideways.
	struct TurnTravel
	{
		float velX = 0.0f;    // m/s, already scaled by weight
		float velY = 0.0f;
		float weight = 0.0f;  // Share of the blend that turns

		// A sprint reversal travels over a metre wide. Trailing it part of the way only roughens the motion.
		[[nodiscard]] static bool Follows(const Matching::ClipRole& clip) noexcept
		{
			return clip.isTurn && !(clip.isTurn180 && clip.gait == Matching::ClipGait::kSprint);
		}

		void Add(float rightMps, float forwardMps, float headingRad, float slotWeight) noexcept;
		void Normalize(float weightSum) noexcept;
	};

	class OffsetRootBoneController
	{
	public:
		// Hard capsule-relative COM yaw envelope in Combat Stationary mode (~52 deg):
		// prevents unholstering or aiming 120-180 deg off-camera from twisting legs backwards
		// relative to Starfield's upper body. Shared by UpdateCombatStationary,
		// ClampCombatPelvisTwist, TrajectoryPredictor, and LocomotionDriver.
		static constexpr float kMaxCombatComFromCapRad = 0.91f;

		struct Config
		{
			float maxOffsetTurnRad = 1.35f;           // ~77 deg max visual yaw offset during 180-deg pivots
			float maxOffsetNormalRad = 0.78f;         // ~45 deg max visual yaw offset during starts/idle
			float accumulateHalfLifeSec = 0.26f;      // gentle elastic yaw convergence toward capsule during turns
			float interpolateHalfLifeSec = 0.11f;     // smooth yaw release back to 0 during straight/curved cruise
			float idleHalfLifeSec = 0.09f;            // brisk yaw settle back to capsule heading when idle/stopping
			// UE 5.8 AnimNode_OffsetRootBone XY translation decoupling parameters:
			float maxPosOffsetTurnM = 0.22f;          // 22 cm max soft-clamped XY offset during turns/starts/braking
			float maxPosOffsetNormalM = 0.14f;        // 14 cm max soft-clamped XY offset during steady cruise/transitions
			float maxPosOffsetIdleM = 0.08f;          // 8 cm tighter soft-clamped XY radius when settled in idle
			float posAccumulateHalfLifeSec = 0.14f;   // critically-damped elastic catch-up during moving transitions
			float posInterpolateHalfLifeSec = 0.09f;  // smooth spring release back to capsule center during cruise/Turn_180
			float posIdleStopHalfLifeSec = 0.075f;    // UE 5.8 Get_OffsetRootTranslationHalfLife crisp settle on idle/stops
			bool followTurnTravel = false;            // let turning clips carry the body along their own path
			float maxPosOffsetTravelM = 0.40f;        // room for them to do so
			float posTravelHalfLifeSec = 0.30f;       // catch-up meanwhile, and how fast that room closes afterwards
		};

		void Reset() noexcept
		{
			*this = {};
		}

		void SyncCapsuleHeading(float capsuleHeadingRad) noexcept
		{
			m_prevCapsuleHeading = Math::Wrap2Pi(capsuleHeadingRad);
			m_bodyYawRate = 0.0f;
			m_hasPrevHeading = true;
		}

		void SyncCapsulePosition(float capX, float capY) noexcept
		{
			m_prevCapX = capX;
			m_prevCapY = capY;
			m_hasPrevPos = true;
			m_prevCapDirX = 0.0f;
			m_prevCapDirY = 0.0f;
			m_prevCapSpeed = 0.0f;
			m_hasPrevCapMotion = false;
			m_wallSlideHoldSec = 0.0f;
		}

		// Advances visual yaw offset (CW rad relative to capsule heading) for this frame.
		float Update(
			float          capsuleHeadingRad,
			float          clipYawRateCcw,
			float          playRate,
			OffsetRootMode mode,
			bool           allowWideLimit,
			float          deltaTime,
			const Config&  cfg = {},
			bool           isIdleOrStopping = false,
			float          curveLagFraction = 0.0f) noexcept;

		// Yaw rate already includes each slot's playback rate and root weight.
		float UpdateBlended(float capsuleHeadingRad, float weightedYawRateCcw, float authoredWeight,
			bool allowWideLimit, float deltaTime, const Config& cfg, bool isIdleOrStopping, float curveLagFraction,
			bool limitYawAcceleration = false, bool cameraBrake = false) noexcept;

		// Combat Stationary / Turn-In-Place OffsetRootBone update.
		float UpdateCombatStationary(
			float capsuleHeadingRad,
			float camYawRad,
			float clipYawRateCcw,
			bool  isStandTurn,
			float camYawRateCw,
			float deltaTime,
			float maxWaistTwistRad = 1.31f,
			bool  freeOrbit = false,
			bool  useHeadingTwistRef = false) noexcept;

		// First person: turns the body to targetCw from the view. It keeps up with a turning view, so only its travel shows.
		float UpdateTravel(float capsuleHeadingRad, float targetCw, float deltaTime) noexcept;

		// Whether UpdateTravel still has the body turned off the view. Standing takes over once it is back.
		[[nodiscard]] bool TurnedByTravel() const noexcept { return m_turnedByTravel; }

		// Pelvis-aware waist-twist clamp for the frame of UpdateCombatStationary (call AFTER sampling displayedPose and BEFORE ApplyToPose).
		float ClampCombatPelvisTwist(
			float capsuleHeadingRad,
			float camYawRad,
			float clipHipsYawCw,
			float maxPelvisTwistRad = 0.84f) noexcept;

		// Advances world-space horizontal XY translation decoupling (UE 5.8 AnimNode_OffsetRootBone).
		float UpdateTranslation(
			float          capX,
			float          capY,
			float          clipRootSpeedMps,
			float          playRate,
			OffsetRootMode mode,
			bool           allowWideLimit,
			float          deltaTime,
			const Config&  cfg = {},
			bool           isIdleOrStopping = false,
			const TurnTravel& turn = {}) noexcept;

		// Applies visual yaw offset to COM (before OrientationWarper so lower-body warp rotates around pelvis).
		void ApplyToPose(std::vector<Matching::InertialPoseJoint>& ioPose, int comJoint) const noexcept;

		// Applies decoupled world-space XY translation offset to COM in capsule actor-local space.
		void ApplyTranslationToPose(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			int                                       comJoint,
			float                                     capsuleHeadingRad) const noexcept;

		[[nodiscard]] float VisualYawOffsetCw() const noexcept { return m_visualYawOffsetCw; }
		[[nodiscard]] float WorldPosOffsetX() const noexcept { return m_worldPosOffX; }
		[[nodiscard]] float WorldPosOffsetY() const noexcept { return m_worldPosOffY; }
		[[nodiscard]] float PosOffsetMagnitude() const noexcept { return Math::FastHypot(m_worldPosOffX, m_worldPosOffY); }
		[[nodiscard]] float ActivePosLimitM() const noexcept { return m_activePosLimitM; }

		[[nodiscard]] float VisualWorldHeading(float capsuleHeadingRad) const noexcept
		{
			return Math::Wrap2Pi(capsuleHeadingRad + m_visualYawOffsetCw);
		}

		// Preview of stationary offset after absorbing current frame's capsule delta (zero 1-frame
		// wind-up jitter when computing camErrCw before UpdateCombatStationary runs).
		[[nodiscard]] float AbsorbedYawOffsetCw(float capsuleHeadingRad) const noexcept
		{
			if (!m_hasPrevHeading) {
				return m_visualYawOffsetCw;
			}
			const float curHeading = Math::Wrap2Pi(capsuleHeadingRad);
			const float dCapsuleCw = Math::WrapPi(curHeading - m_prevCapsuleHeading);
			if (std::abs(dCapsuleCw) > 1.05f) {
				return 0.0f;
			}
			return Math::WrapPi(m_visualYawOffsetCw - dCapsuleCw);
		}

	private:
		static constexpr float kYawLimitKnee = 0.75f;  // Share of the moving limit up to which it leaves the offset alone.

		// A body can start to stand with its waist far past the limits, such as after a stop that the camera spun through.
		// It turns back as fast as Movement::ComputeCombatStationaryAimAngVel turns the capsule, and gains on a faster camera.
		static constexpr float kCatchUpRadS = 8.0f;
		static constexpr float kGainRadS = 4.0f;

		struct StandingWaist
		{
			// The limits that it has come within since. Those hold at once from then on.
			bool  bodyReached = false;
			bool  pelvisReached = false;
			// A turn clip has the hips trail behind the body. The body's limit knows it from the frame before.
			float clipHipsYawCw = 0.0f;
		};

		void LimitTwist(float headingRad, float upperBodyYawRad, float clipHipsYawCw, float maxTwistRad, float maxFromCapsuleRad,
			bool& reached) noexcept;

		float m_visualYawOffsetCw = 0.0f;
		float m_visualYawVelCw = 0.0f;
		float m_bodyYawRate = 0.0f;
		float m_activeYawLimitRad = 0.0f;
		float m_prevCapsuleHeading = 0.0f;
		bool  m_hasPrevHeading = false;
		bool  m_turnedByTravel = false;
		StandingWaist m_waist{};
		float m_turnLeftRad = 0.0f;  // How much further the limits may turn the body in this frame before they are reached.
		float m_worldPosOffX = 0.0f;
		float m_worldPosOffY = 0.0f;
		float m_worldPosVelX = 0.0f;
		float m_worldPosVelY = 0.0f;
		float m_prevCapX = 0.0f;
		float m_prevCapY = 0.0f;
		bool  m_hasPrevPos = false;
		float m_prevCapDirX = 0.0f;
		float m_prevCapDirY = 0.0f;
		float m_prevCapSpeed = 0.0f;
		bool  m_hasPrevCapMotion = false;
		float m_wallSlideHoldSec = 0.0f;
		float m_activePosLimitM = 0.0f;
		float m_turnRoom = 0.0f;  // Share of the turning allowance still open
	};
}
