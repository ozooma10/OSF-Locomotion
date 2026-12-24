// Engine-free unit tests for AerialBodyDynamicsController (mid-air velocity banking,
// high-speed forward pitch, trailing leg inertia, Boost/GravDash/Glide/Zero-G additive banking,
// head horizon-leveling, and kOSFLease_YieldHeadNeck preservation).

#include "Animation/AerialBodyDynamics.h"
#include "OSF/LocomotionAPI.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace
{
	int g_failures = 0;

	void Check(bool cond, const char* msg, int line)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL [line %d]: %s\n", line, msg);
			++g_failures;
		}
	}

#define EXPECT(cond) Check((cond), #cond, __LINE__)

	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;

	struct TestRig
	{
		// Indices: 0=COM, 1=C_Hips, 2..5=C_Spine..C_Chest, 6..8=C_Neck..C_Head, 9=L_Thigh, 10=R_Thigh
		std::vector<Matching::InertialPoseJoint> pose;
		AerialBodyChainIndices                   chain;

		TestRig()
		{
			pose.resize(11);
			for (auto& j : pose) {
				j.rot[0] = 0.0f; j.rot[1] = 0.0f; j.rot[2] = 0.0f; j.rot[3] = 1.0f;
			}
			chain.com = 0;
			chain.hips = 1;
			chain.spine = { 2, 3, 4, 5 };
			chain.head = { 6, 7, 8 };
			chain.lThigh = 9;
			chain.rThigh = 10;
		}

		// Computes actor-space world rotation of chest (5), head (8), and left thigh (9).
		void ComputeWorldRots(float chestW[4], float headW[4], float lThighW[4]) const noexcept
		{
			float cur[4]{ pose[0].rot[0], pose[0].rot[1], pose[0].rot[2], pose[0].rot[3] };
			for (int i = 2; i <= 5; ++i) {
				float next[4];
				Math::QuatMul(cur, pose[i].rot, next);
				for (int k = 0; k < 4; ++k) cur[k] = next[k];
			}
			for (int k = 0; k < 4; ++k) chestW[k] = cur[k];
			for (int i = 6; i <= 8; ++i) {
				float next[4];
				Math::QuatMul(cur, pose[i].rot, next);
				for (int k = 0; k < 4; ++k) cur[k] = next[k];
			}
			for (int k = 0; k < 4; ++k) headW[k] = cur[k];

			float hipsW[4];
			Math::QuatMul(pose[0].rot, pose[1].rot, hipsW);
			Math::QuatMul(hipsW, pose[9].rot, lThighW);
		}
	};

	void TestFreefallBankingForwardPitchAndTrailingLegs()
	{
		AerialBodyDynamicsController ctrl;
		const float dt = 1.0f / 60.0f;

		// Carve right (+X) while carrying fast forward momentum (+Y = 10 m/s, +X = 4 m/s).
		AerialDynamicsOutput out{};
		for (int i = 0; i < 30; ++i) {
			AerialDynamicsInput in{};
			in.mode = AerialDynamicsMode::kFreefall;
			in.dt = dt;
			in.headingRad = 0.0f;  // facing +Y
			in.velX = 4.0f;        // moving right (+X)
			in.velY = 10.0f;       // carrying fast forward (+Y)
			in.velZ = -1.5f;
			out = ctrl.Update(in);
		}

		EXPECT(out.blendAlpha > 0.95f);
		EXPECT(out.bankRollRad > 0.05f);
		EXPECT(out.bodyPitchRad > 0.08f);
		EXPECT(out.legTrailPitchRad > 0.05f);
		EXPECT(out.legTrailRollRad > 0.02f);

		// Verify exact physical 3D bone directions on actor-space +Z (torso up) and -Z (hanging leg).
		TestRig rig;
		AerialBodyDynamicsController::ApplyToPose(rig.pose, rig.chain, out);

		float chestW[4], headW[4], lThighW[4];
		rig.ComputeWorldRots(chestW, headW, lThighW);

		float upVec[3]{ 0.0f, 0.0f, 1.0f };
		float chestUp[3], headUp[3];
		Math::QuatRotVec(chestW, upVec, chestUp);
		Math::QuatRotVec(headW, upVec, headUp);

		// Chest leans RIGHT (+X) into the right air carve AND leans FORWARD (+Y) into fast carry.
		EXPECT(chestUp[0] > 0.05f);
		EXPECT(chestUp[1] > 0.08f);
		// Head horizon-levels: significantly less roll and pitch than chest!
		EXPECT(headUp[0] > 0.0f && headUp[0] < chestUp[0] * 0.55f);
		EXPECT(headUp[1] > 0.0f && headUp[1] < chestUp[1] * 0.55f);

		// Hanging leg vector (0, 0, -1) trails BACKWARD (-Y) and LEFT (-X) behind the carve!
		float downVec[3]{ 0.0f, 0.0f, -1.0f };
		float legDir[3];
		Math::QuatRotVec(lThighW, downVec, legDir);
		EXPECT(legDir[1] < -0.10f);  // trails backward (-Y)
		EXPECT(legDir[0] < -0.05f);  // trails left (-X)
	}

	// The body faces one way and flies diagonally. Which way the capsule faces must not change the pose in the world.
	void TestLeanFollowsBodyWhenCapsuleFacesElsewhere()
	{
		constexpr float kBodyHeading = 0.6f;
		const auto pose = [&](float offsetCw) {
			AerialDynamicsInput in{ .mode = AerialDynamicsMode::kFreefall, .headingRad = kBodyHeading, .offsetRootYawCw = offsetCw,
				.velX = 7.0f, .velY = 6.0f, .velZ = -1.5f };
			AerialBodyDynamicsController ctrl;
			AerialDynamicsOutput out{};
			for (int i = 0; i < 40; ++i) out = ctrl.Update(in);
			TestRig rig;
			Math::QuatPitchX(-0.1f, rig.pose[2].rot);
			Math::QuatYawZ(-offsetCw, rig.pose[0].rot);
			AerialBodyDynamicsController::ApplyToPose(rig.pose, rig.chain, out);
			// Turn the actor-local pose into the world by the capsule's heading.
			float capsule[4], com[4];
			Math::QuatYawZ(-(kBodyHeading - offsetCw), capsule);
			Math::QuatMul(capsule, rig.pose[0].rot, com);
			for (int k = 0; k < 4; ++k) rig.pose[0].rot[k] = com[k];
			std::array<std::array<float, 4>, 3> bones{};
			rig.ComputeWorldRots(bones[0].data(), bones[1].data(), bones[2].data());
			return bones;
		};
		const auto aligned = pose(0.0f);
		// Flying to the world's right and forward, the chest tilts that way.
		const float up[3]{ 0.0f, 0.0f, 1.0f };
		float chestUp[3];
		Math::QuatRotVec(aligned[0].data(), up, chestUp);
		EXPECT(chestUp[0] > 0.05f && chestUp[1] > 0.05f);
		for (float offset : { -1.2f, -0.4f, 0.4f, 1.2f }) {
			const auto turned = pose(offset);
			for (std::size_t bone = 0; bone < aligned.size(); ++bone) {
				float dot = 0.0f;
				for (int k = 0; k < 4; ++k) dot += aligned[bone][k] * turned[bone][k];
				EXPECT(std::abs(dot) > 0.99999f);
			}
		}
	}

	void TestBoostIgnitionKickAndHeadNeckLease()
	{
		AerialBodyDynamicsController ctrl;
		const float dt = 1.0f / 60.0f;

		// 1. Boost ignition produces crisp transient kick that decays smoothly.
		AerialDynamicsInput in{};
		in.mode = AerialDynamicsMode::kBoost;
		in.dt = dt;
		in.velX = -5.0f;  // banking left
		in.velY = 9.0f;   // high forward boost
		in.velZ = 6.0f;
		const auto kick0 = ctrl.Update(in);
		EXPECT(std::abs(kick0.thrustKickRad) > 0.01f);

		AerialDynamicsOutput settledBoost{};
		for (int i = 0; i < 45; ++i) {
			settledBoost = ctrl.Update(in);
		}
		EXPECT(settledBoost.bankRollRad < -0.06f);
		EXPECT(settledBoost.bodyPitchRad > 0.08f);
		EXPECT(std::abs(settledBoost.thrustKickRad) < 0.015f);

		// 2. YieldHeadNeck leaves C_Neck / C_Neck1 / C_Head local rotations 100% untouched!
		TestRig rig;
		AerialBodyDynamicsController::ApplyToPose(
			rig.pose, rig.chain, settledBoost,
			/*combatLowerOnly=*/false,
			/*yieldHeadNeck=*/true,
			/*applyLegTrail=*/false,
			/*applyAdditiveGaze=*/true);
		for (int h : rig.chain.head) {
			EXPECT(std::abs(rig.pose[h].rot[0]) < 1e-6f);
			EXPECT(std::abs(rig.pose[h].rot[1]) < 1e-6f);
			EXPECT(std::abs(rig.pose[h].rot[2]) < 1e-6f);
			EXPECT(std::abs(rig.pose[h].rot[3] - 1.0f) < 1e-6f);
		}

		// 3. Transition to kOff decays smoothly back to exact 0 without snaps.
		AerialDynamicsOutput offOut{};
		for (int i = 0; i < 60; ++i) {
			AerialDynamicsInput off{};
			off.mode = AerialDynamicsMode::kOff;
			off.dt = dt;
			offOut = ctrl.Update(off);
		}
		EXPECT(!offOut.IsNonZero());
		EXPECT(offOut.blendAlpha < 0.01f);
	}

	// Capsule speed over a steady jump, recorded in game at 120 fps. Physics steps drift against
	// frame time, so it wobbles by about 1%. The lean must not pass that on as a shaking body.
	void TestSteadyFlightHoldsStill()
	{
		constexpr std::array kSpeed{ 4.98172f, 4.93899f, 4.95852f, 4.97683f, 4.94048f, 4.97926f, 4.96885f, 4.97745f, 4.97766f, 4.97502f,
			4.96226f, 4.97610f, 4.93407f, 4.95068f, 4.94007f, 4.93858f, 4.95148f, 4.92068f, 4.94891f };
		constexpr float kBoostScale = 2.0f;  // Boosting flies faster than that jump, and the wobble grows with speed.
		constexpr float kDegrees = 57.29578f;
		for (const auto mode : { AerialDynamicsMode::kFreefall, AerialDynamicsMode::kBoost }) {
			AerialBodyDynamicsController ctrl;
			AerialDynamicsInput in{ .mode = mode, .dt = 1.0f / 120.0f, .velZ = -1.0f };
			std::vector<AerialDynamicsOutput> frames;
			for (int i = 0; i < 240; ++i) {
				// Flying diagonally puts the wobble into both the bank and the pitch.
				in.velX = in.velY = kSpeed[i % kSpeed.size()] * kBoostScale * 0.70711f;
				frames.push_back(ctrl.Update(in));
			}
			float kink = 0.0f;
			for (std::size_t i = 121; i + 1 < frames.size(); ++i) {
				const auto change = [&](float AerialDynamicsOutput::* angle) {
					return std::abs(frames[i + 1].*angle - 2.0f * frames[i].*angle + frames[i - 1].*angle) * kDegrees;
				};
				kink = std::max({ kink, change(&AerialDynamicsOutput::bankRollRad), change(&AerialDynamicsOutput::bodyPitchRad) });
			}
			EXPECT(kink < 0.12f);

			// Smoothing must not cost the answer to a real push.
			const float steadyPitch = frames.back().bodyPitchRad;
			AerialDynamicsOutput out{};
			for (int i = 0; i < 12; ++i) {
				in.velX += 20.0f * in.dt;
				in.velY += 20.0f * in.dt;
				out = ctrl.Update(in);
			}
			EXPECT((out.bodyPitchRad - steadyPitch) * kDegrees > 1.0f);
		}
	}

	void TestAdditiveFlightEligibilityGate()
	{
		constexpr std::uint32_t kBlockingLeases =
			kOSFLease_YieldFullBodyPose | kOSFLease_YieldAirbornePose | kOSFLease_YieldUpperBody;

		AdditiveFlightEligibilityInput base{};
		base.masterEnabled = true;
		base.motionMatchingEnabled = true;
		base.isThirdPerson = true;
		base.blockingLeaseMask = kBlockingLeases;
		EXPECT(IsAdditiveFlightEligible(base));

		// Turning Motion Matching OFF in Settings/INI must disable additive aerial rig writes.
		{
			auto in = base;
			in.motionMatchingEnabled = false;
			EXPECT(!IsAdditiveFlightEligible(in));
		}
		// Airborne, upper-body, and full-body external leases must all block live-rig aerial writes.
		for (std::uint32_t lease : { kOSFLease_YieldFullBodyPose, kOSFLease_YieldAirbornePose, kOSFLease_YieldUpperBody }) {
			auto in = base;
			in.externalLeaseMask = lease;
			EXPECT(!IsAdditiveFlightEligible(in));
		}
		// Head/neck or movement-only leases do not block torso banking (ApplyToPose respects yieldHeadNeck).
		{
			auto in = base;
			in.externalLeaseMask = kOSFLease_YieldHeadNeck | kOSFLease_YieldMovement;
			EXPECT(IsAdditiveFlightEligible(in));
		}
		// Non-locomotion gameplay states must not have additive flight overlay stamped over them.
		{
			auto in = base;
			in.animObjHeld = true;
			EXPECT(!IsAdditiveFlightEligible(in));
		}
		{
			auto in = base;
			in.powerCastHeld = true;
			EXPECT(!IsAdditiveFlightEligible(in));
		}
		{
			auto in = base;
			in.isPairedAnim = true;
			EXPECT(!IsAdditiveFlightEligible(in));
		}
	}
}

int main()
{
	TestFreefallBankingForwardPitchAndTrailingLegs();
	TestLeanFollowsBodyWhenCapsuleFacesElsewhere();
	TestBoostIgnitionKickAndHeadNeckLease();
	TestSteadyFlightHoldsStill();
	TestAdditiveFlightEligibilityGate();

	if (g_failures > 0) {
		std::fprintf(stderr, "AerialBodyDynamicsTest FAILED (%d failure(s))\n", g_failures);
		return EXIT_FAILURE;
	}
	std::printf("AerialBodyDynamicsTest PASSED (3D banking, pitch, trailing legs, boost kick, Zero-G, head lease, eligibility gate)\n");
	return EXIT_SUCCESS;
}
