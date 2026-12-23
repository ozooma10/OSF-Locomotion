#pragma once

// Runtime adaptive arm-carriage & spacesuit clearance controller.

#include "Matching/Inertializer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace OSF::Locomotion::Animation
{
	struct ArmClearanceChainIndices
	{
		int com = -1;
		std::array<int, 4> spine{ -1, -1, -1, -1 };  // C_Spine, C_Spine1, C_Spine2, C_Chest
		int lClavicle = -1;
		int lBiceps = -1;
		int lForearm = -1;
		int lWrist = -1;  // optional: enables elbow-flexion gating so bent Run/Sprint arms stay untouched
		int rClavicle = -1;
		int rBiceps = -1;
		int rForearm = -1;
		int rWrist = -1;  // optional: enables elbow-flexion gating so bent Run/Sprint arms stay untouched
		float chestBindW[4]{ 0.0f, 0.0f, 0.0f, 1.0f };  // actor-space bind world rotation of C_Chest

		[[nodiscard]] bool Valid() const noexcept
		{
			return com >= 0 && spine[0] >= 0 &&
			       lClavicle >= 0 && lBiceps >= 0 && lForearm >= 0 &&
			       rClavicle >= 0 && rBiceps >= 0 && rForearm >= 0;
		}
	};

	// Runtime adaptive arm-carriage & spacesuit clearance controller:
	//   1. Softly compresses overly wide hanging-arm splay (clothing knee 6.5 deg; spacesuit knee
	//      20.5 deg so bulky suit idle hangs clear of hip pouches while extreme walk flare still tucks),
	//      gating cleanly to 0 at running/sprinting speeds, bent elbows, and raised gestures.
	//   2. Applies spacesuit hip/torso clearance (+5.6 deg tapering over 14..27 deg) and subtle
	//      pauldron clavicle lift (+1.1 deg) so idle/walk hands clear bulky suit hip pouches & plates.
	//   3. Gives hanging arms of heavy bodies in clothing the same room as a spacesuit and widens their bent
	//      running arms in any outfit, so the arms stay out of the belly and hips.
	//   4. Smooths per-arm abduction corrections over time (zero single-frame shoulder snaps on sprint swing)
	//      and supports signed user ArmCarriageDeg (-6..+6 deg) with an outfit-aware anti-clipping floor.
	// Elbow/forearm/wrist/finger local rotations remain unchanged (0.0 deg elbow varus).
	class ArmClearanceController
	{
	public:
		struct Config
		{
			float strength = 1.0f;              // fades out every adjustment below while the arms are Starfield's own
			float userAbductDeg = 0.0f;         // signed user Arm Carriage offset (-6..+6 deg; negative = narrower, positive = wider)
			float suitClearanceScale = 1.0f;
			float bodyBulk = 0.0f;              // 0 = average or slim body, 1 = needs as much room as a spacesuit (see BodyBulk)
			float bulkBentAbductDeg = 6.0f;     // widening of bent Run/Sprint arms at full body bulk
			float extraAbductDeg = 5.6f;        // spacesuit clearance lift so hands clear bulky hip armor & pouches in idle/walk
			float clavicleLiftDeg = 1.1f;       // subtle upward pauldron lift in spacesuits
			float minSafeAbductDeg = 3.5f;      // anti-clipping floor for clothing
			float minSafeAbductSuitDeg = 14.5f; // anti-clipping floor for bulky spacesuits (clears hip pouches)
			float suitTaperLoDeg = 14.0f;       // full spacesuit clearance up to 14 deg (covers Stand_Idle_Loop 13-18 deg)
			float suitTaperHiDeg = 27.0f;       // fades spacesuit boost smoothly to 0 deg by 27 deg (never widens high swings)
			float splayKneeClothDeg = 6.5f;     // hanging-arm soft splay compression knee for clothing
			float splayKneeSuitDeg = 20.5f;     // spacesuit splay knee: zero inward tuck in Idle, gentle tuck on wide Walk flare
			float splaySmoothSpanDeg = 4.0f;    // C1 quadratic-to-linear onset span above splay knee
			float splayTuckRatio = 0.72f;       // fraction of excess hanging-arm splay tucked toward natural carriage
			float athleticSplayKneeDeg = 20.0f; // soft splay knee for bent/running arms in clothing (0 ratio = off)
			float athleticSplayRatio = 0.0f;    // fraction of excess bent-arm flare tucked in clothing
			float hangUdnLo = 0.62f;            // downward arm gate (~52 deg from vertical; 0 for raised/airborne arms)
			float hangUdnHi = 0.84f;            // full hanging gate (~33 deg from vertical; 1.0 across Idle & Walk)
			float hangElbowFlexLoDeg = 56.0f;   // full hanging-arm clearance/tuck below 56 deg elbow bend (covers Idle & Walk)
			float hangElbowFlexHiDeg = 78.0f;   // fades cleanly to 0 by 78 deg (preserves bent Run/Sprint & IdleBreak gestures)
			float taperLoDeg = 16.0f;           // user ArmCarriageDeg taper low knee
			float taperHiDeg = 44.0f;           // user ArmCarriageDeg taper high knee
			float blendHalfLifeSec = 0.10f;     // smooth transition on equip/hide-spacesuit or live slider change
			float perArmHalfLifeSec = 0.045f;   // per-side abduction smoothing (prevents +10 deg 1-frame sprint swing snaps)
			float maxBoostRateDegS = 110.0f;    // physiological shoulder correction slew cap (~1.8 deg/frame @ 60 Hz)

			// Leave the ~15 deg female idle and ~21 deg run alone and tuck only wider flare.
			// The 6.5 deg clothing knee would press the hands against the hips.
			[[nodiscard]] static Config Female() noexcept
			{
				Config cfg;
				cfg.splayKneeClothDeg = 15.0f;
				cfg.athleticSplayRatio = 0.55f;
				return cfg;
			}
		};

		// The game's body weights run from 0 to 1. Muscle takes up about half as much arm room as fat.
		[[nodiscard]] static float BodyBulk(float muscular, float fat) noexcept
		{
			const float bulk = fat + 0.5f * muscular;
			return std::isfinite(bulk) ? std::clamp(bulk, 0.0f, 1.0f) : 0.0f;
		}

		void Reset() noexcept
		{
			*this = {};
		}

		// A full-body lease supplies the exact outgoing arm pose. Reintroduce
		// clothing adjustments at the same pace as the incoming locomotion.
		void BeginHandback(float blendSec) noexcept
		{
			m_handbackDuration = blendSec > 0.001f ? std::clamp(blendSec, 0.05f, 0.45f) : 0.0f;
			m_handbackElapsed = 0.0f;
		}

		void UpdateAndApply(
			std::vector<Matching::InertialPoseJoint>& ioPose,
			const ArmClearanceChainIndices&           chain,
			bool                                      wearingSpacesuit,
			float                                     deltaTime,
			const Config&                             cfg = {},
			float                                     speedMps = 0.0f) noexcept;

		[[nodiscard]] float Weight() const noexcept { return m_weight; }
		[[nodiscard]] float SmoothedUserAbductDeg() const noexcept { return m_smoothedUserDeg; }

	private:
		float m_weight = 0.0f;
		float m_smoothedUserDeg = 0.0f;
		float m_suitClearanceScale = 1.0f;
		float m_bodyBulk = 0.0f;
		float m_smoothedBoostDeg[2]{ 0.0f, 0.0f };
		bool  m_armInit[2]{ false, false };
		float m_handbackElapsed = 0.0f;
		float m_handbackDuration = 0.0f;
		bool  m_initialized = false;
	};
}
