#pragma once

// Multi-clip walk-stop foot planting and stride-restart handoff helpers.

#include "Animation/TwoBoneLegIK.h"
#include "Telemetry/RigMath.h"

namespace OSF::Locomotion::Animation
{
	struct WalkStopConfig
	{
		bool rollToe = false;     // carry the last low forefoot through a crisp walk stop
		bool track = false;       // sample the displayed walk, before stop debounce
		bool hold = false;        // straight release, stop clip or its standing idle
		bool directBrake = false; // the capsule can stop before the walking stride finishes
		bool longBrake = false;   // the capsule can travel past the braking heel
		bool pending = false;     // a possible restart is still inside the tap filter
		bool resume = false;      // continuing forward from a gathered stance
		int landingSide = -1;     // braking ankle still in swing on release
		bool jogRecovery = false;
		float framesLeft = -1.0f; // until the trailing foot lands, negative during debounce
		RigMath::Vec3 landing{};
		RigMath::Vec3 replant{};
		float recovery = 0.0f;    // 0 until the braking toe releases, 1 at replant
	};

	// After a walk stop the displayed stance can be 30 cm ahead of the
	// start clip's own contacts. Each foot gives up its offset only while
	// that foot advances. A shared timer would slide the supporting foot.
	struct StrideRestart
	{
		using Vec3 = RigMath::Vec3;
		Vec3 anchor[2]{}, start[2]{}, offset[2]{};
		Vec3 hipsStart{}, forward{};
		float originalShift = 0.0f, shift = 0.0f, age = 0.0f, fadeSec = 0.0f;
		bool lifted[2]{};
		bool ready = false;
		bool active = false;

		void Begin(const RigMath::Transform& root, Vec3 left, Vec3 right, float bodyShift) noexcept;

		// Turning, jumping, uneven terrain or a cancelled start must not
		// keep chasing the old contacts.
		void Fade(float dt) noexcept;

		void Update(bool resume, const RigMath::Transform& root, float dt, Vec3 left, Vec3 right, Vec3 hips,
			float contactL, float contactR, float releaseThreshold, float liftUnlockHeightZ) noexcept;
	};

	struct WalkPlant
	{
		int support = -1;
		int previousSide = -1;
		int releaseSide = -1;
		RigMath::Vec3 world{}, forward{};
		RigMath::Vec3 trailingWorld{};
		float trailingBackMps = 0.0f;  // how fast the trailing foot still moves back as the other one lands
		int toeSide = -1;
		RigMath::Vec3 toeWorld{};
		RigMath::Vec3 offset[2]{};
		float heel[4]{}, sole[4]{};
		float elapsed = 0.0f;
		float releaseSec = 0.0f;
		float swingFrames = 0.0f;
		float pinWeight = 1.0f;
		float shift = 0.0f;

		void TrackToe(const RigMath::Transform& root, RigMath::Vec3 left, RigMath::Vec3 right,
			RigMath::Vec3 toeL, RigMath::Vec3 toeR) noexcept;

		void RollToe(const WalkStopConfig& input, const RigMath::Transform& root, RigMath::Vec3 toe,
			RigMath::Vec3& trail, bool& solveTrail) noexcept;

		// The body brakes under the landing heel, so the clip pulls it back before Track sees it slow down.
		// Keep its furthest low point.
		void HoldHeel(int landingSide, const RigMath::Transform& root, RigMath::Vec3& lead, bool& solveLead) const noexcept;

		void Track(const RigMath::Transform& root, RigMath::Vec3 left, RigMath::Vec3 right,
			float dt, int landingSide, float actualSpeedMps = 0.0f) noexcept;

		// Roll down about the ankle without turning the shoe sideways.
		// On the Starfield standing rig the ball is 9.56 cm below the ankle.
		void LevelSole(RigMath::Vec3 toe) noexcept;

		void BlendSole(float* rotation, float weight) const noexcept;

		// Release the residual pose after any restart handoff.
		float Release(float dt) noexcept;

		float Update(const WalkStopConfig& input, bool flat, const RigMath::Transform& root, float dt,
			LegFkSnapshot& fkL, LegFkSnapshot& fkR, RigMath::Vec3& left, RigMath::Vec3& right,
			float& weightL, float& weightR) noexcept;
	};
}
