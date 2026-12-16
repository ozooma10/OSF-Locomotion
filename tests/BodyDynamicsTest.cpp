// Engine-free unit tests for GroundedBodyDynamicsController (slope upper-body posture):
//   1. Grounded longitudinal & cross-slope upper-body modulation (ramps, stairs, GASP slope non-doubling, OffsetRoot alignment)
//   2. Flat-ground exact zero-cost no-op (within slope deadzone)
//   3. Head/neck lease preservation, COM/hips invariance, airborne envelope fade, & INI [Tuning] parsing

#include "Animation/BodyDynamics.h"
#include "Config/LocomotionConfig.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace
{
	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg, int a_line)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL [line %d]: %s\n", a_line, a_msg);
			++g_failures;
		}
	}

#define EXPECT(cond) Check((cond), #cond, __LINE__)

	using namespace OSF::Locomotion;
	using namespace OSF::Locomotion::Animation;

	struct TestRig
	{
		// Indices: 0=COM, 1=C_Hips, 2..5=C_Spine..C_Chest, 6..8=C_Neck..C_Head
		std::vector<Matching::InertialPoseJoint> pose;
		GroundedBodyChainIndices                 chain;

		TestRig()
		{
			pose.resize(9);
			for (auto& j : pose) {
				j.pos[0] = 0.0f; j.pos[1] = 0.0f; j.pos[2] = 0.0f;
				j.rot[0] = 0.0f; j.rot[1] = 0.0f; j.rot[2] = 0.0f; j.rot[3] = 1.0f;
			}
			chain.com = 0;
			chain.spine = { 2, 3, 4, 5 };
			chain.head = { 6, 7, 8 };
		}

		void ComputeWorldRots(float a_chestW[4], float a_headW[4]) const noexcept
		{
			float cur[4]{ pose[0].rot[0], pose[0].rot[1], pose[0].rot[2], pose[0].rot[3] };
			for (int i = 2; i <= 5; ++i) {
				float next[4];
				Math::QuatMul(cur, pose[i].rot, next);
				for (int k = 0; k < 4; ++k) cur[k] = next[k];
			}
			for (int k = 0; k < 4; ++k) a_chestW[k] = cur[k];

			for (int i = 6; i <= 8; ++i) {
				float next[4];
				Math::QuatMul(cur, pose[i].rot, next);
				for (int k = 0; k < 4; ++k) cur[k] = next[k];
			}
			for (int k = 0; k < 4; ++k) a_headW[k] = cur[k];
		}
	};

	void TestFlatGroundNoOp()
	{
		const float dt = 1.0f / 60.0f;
		GroundedBodyDynamicsController ctrl;
		GroundedBodyDynamicsOutput out{};
		for (int i = 0; i < 120; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 6.2f;
			in.velY = 6.2f;
			in.isSprinting = true;
			in.hasGroundNormal = true;
			in.groundNormalWorld[0] = 0.0f;
			in.groundNormalWorld[1] = 0.0f;
			in.groundNormalWorld[2] = 1.0f;
			out = ctrl.Update(in);
		}
		EXPECT(!out.IsNonZero());
		EXPECT(std::abs(out.postureFwdPitchRad) < 1e-5f);
		EXPECT(std::abs(out.crossSlopeRollRad) < 1e-5f);
	}

	void TestSlopeLongitudinalCrossSlopeAndOffsetRoot()
	{
		const float dt = 1.0f / 60.0f;
		const GroundedBodyDynamicsController::Config cfg{};

		// 1. Facing North (+Y) on a 22-deg uphill ramp (normal tilts South: ny < 0).
		const float rampRad = 22.0f * Math::kDegToRad;
		const float uphillNormal[3]{ 0.0f, -std::sin(rampRad), std::cos(rampRad) };
		const auto upAng = ComputeBodySlopeAngles(uphillNormal, true, 0.0f, 0.0f, 0.0f, 4.0f);
		EXPECT(upAng.forwardSlopeRad > 0.35f);
		EXPECT(std::abs(upAng.lateralSlopeRad) < 1e-4f);

		// Facing South (pi rad) on that SAME ramp -> facing downhill!
		const auto dnAng = ComputeBodySlopeAngles(uphillNormal, true, Math::kPi, 0.0f, 0.0f, -4.0f);
		EXPECT(dnAng.forwardSlopeRad < -0.35f);

		// Flat-tread staircase (normal = +Z, travelSlopeRad = +0.42 rad climbing forward)
		const float flatN[3]{ 0.0f, 0.0f, 1.0f };
		const auto stairAng = ComputeBodySlopeAngles(flatN, true, 0.0f, 0.42f, 0.0f, 3.0f);
		EXPECT(stairAng.forwardSlopeRad > 0.38f);

		// 2. Uphill sprint vs dedicated GASP slope loop non-doubling check.
		auto runSlopeCase = [&](bool a_isSlopeClip, bool a_downhill) {
			GroundedBodyDynamicsController ctrl;
			GroundedBodyDynamicsOutput out{};
			for (int i = 0; i < 90; ++i) {
				GroundedBodyDynamicsInput in{};
				in.dt = dt;
				in.groundedActive = true;
				in.speedXY = 5.0f;
				in.velY = a_downhill ? -5.0f : 5.0f;
				in.visualWorldHeadingRad = a_downhill ? Math::kPi : 0.0f;
				in.isSprinting = !a_isSlopeClip && !a_downhill;
				in.isSlopeClip = a_isSlopeClip;
				in.hasGroundNormal = true;
				in.groundNormalWorld[0] = uphillNormal[0];
				in.groundNormalWorld[1] = uphillNormal[1];
				in.groundNormalWorld[2] = uphillNormal[2];
				out = ctrl.Update(in, cfg);
			}
			return out;
		};
		const auto uphillFlatClip = runSlopeCase(false, false);
		const auto uphillSlopeClip = runSlopeCase(true, false);
		const auto downhillFlatClip = runSlopeCase(false, true);
		EXPECT(uphillFlatClip.postureFwdPitchRad > 0.060f);   // strong climb lean on Sprint/flat clip
		EXPECT(uphillSlopeClip.postureFwdPitchRad > 0.0f &&
		       uphillSlopeClip.postureFwdPitchRad < uphillFlatClip.postureFwdPitchRad * 0.25f);  // no doubling!
		EXPECT(downhillFlatClip.postureFwdPitchRad < -0.045f);  // braking lean-back descending

		// 2b. Uphill Slope_up clip on a 22-deg staircase eases excess 30-deg hill-scramble hunch upright.
		{
			GroundedBodyDynamicsController ctrl;
			GroundedBodyDynamicsOutput out{};
			for (int i = 0; i < 90; ++i) {
				GroundedBodyDynamicsInput in{};
				in.dt = dt;
				in.groundedActive = true;
				in.speedXY = 3.83f;
				in.velY = 3.83f;
				in.isSlopeClip = true;
				in.uphillSlopeClipWeight = 1.0f;
				in.hasGroundNormal = true;
				in.groundNormalWorld[0] = uphillNormal[0];
				in.groundNormalWorld[1] = uphillNormal[1];
				in.groundNormalWorld[2] = uphillNormal[2];
				out = ctrl.Update(in, cfg);
			}
			EXPECT(out.postureFwdPitchRad < -0.055f && out.postureFwdPitchRad > -0.14f);
		}

		// 3. Cross-slope: ground slopes UP to character's RIGHT (+X), so normal tilts LEFT (-X).
		//    Torso should counter-roll RIGHT (+X) toward uphill equilibrium!
		const float sideRad = 24.0f * Math::kDegToRad;
		const float sideNormal[3]{ -std::sin(sideRad), 0.0f, std::cos(sideRad) };
		GroundedBodyDynamicsController sideCtrl;
		GroundedBodyDynamicsOutput sideOut{};
		for (int i = 0; i < 90; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 2.0f;
			in.velY = 2.0f;
			in.hasGroundNormal = true;
			in.groundNormalWorld[0] = sideNormal[0];
			in.groundNormalWorld[1] = sideNormal[1];
			in.groundNormalWorld[2] = sideNormal[2];
			sideOut = sideCtrl.Update(in, cfg);
		}
		EXPECT(sideOut.crossSlopeRollRad > 0.025f);

		TestRig sideRig;
		GroundedBodyDynamicsController::ApplyToPose(sideRig.pose, sideRig.chain, sideOut, false, cfg);
		float chestW[4], headW[4];
		sideRig.ComputeWorldRots(chestW, headW);
		const float upVec[3]{ 0.0f, 0.0f, 1.0f };
		float chestUp[3], headUp[3];
		Math::QuatRotVec(chestW, upVec, chestUp);
		Math::QuatRotVec(headW, upVec, headUp);
		EXPECT(chestUp[0] > 0.025f);                                  // torso rolls RIGHT (+X) toward uphill
		EXPECT(headUp[0] > 0.0f && headUp[0] < chestUp[0] * 0.50f);  // head horizon-leveled!

		// 4. Visual-body sagittal alignment under +90 deg OffsetRootBone yaw (facing +X):
		//    Forward posture pitch MUST tilt torso along +X (not capsule +Y)!
		GroundedBodyDynamicsOutput turnPitch{};
		turnPitch.blendAlpha = 1.0f;
		turnPitch.postureFwdPitchRad = 0.10f;
		turnPitch.offsetRootYawCw = Math::kPi * 0.5f;  // visual body facing +X
		TestRig turnRig;
		Math::QuatYawZ(-turnPitch.offsetRootYawCw, turnRig.pose[0].rot);  // COM rotated +90 CW
		GroundedBodyDynamicsController::ApplyToPose(turnRig.pose, turnRig.chain, turnPitch, false, cfg);
		turnRig.ComputeWorldRots(chestW, headW);
		Math::QuatRotVec(chestW, upVec, chestUp);
		EXPECT(chestUp[0] > 0.08f);             // leans along visual forward (+X)!
		EXPECT(std::abs(chestUp[1]) < 0.01f);   // zero unintended sideways roll along capsule +Y!
	}

	void TestLeasesInvariantsAirborneFadeAndIni()
	{
		const float dt = 1.0f / 60.0f;

		// 1. yieldHeadNeck leaves C_Neck..C_Head verbatim AND COM/C_Hips are never touched.
		GroundedBodyDynamicsOutput fullOut{};
		fullOut.blendAlpha = 1.0f;
		fullOut.postureFwdPitchRad = 0.08f;
		fullOut.crossSlopeRollRad = 0.03f;
		TestRig rig;
		GroundedBodyDynamicsController::ApplyToPose(rig.pose, rig.chain, fullOut, /*a_yieldHeadNeck=*/true);
		// COM (0) and C_Hips (1) untouched
		for (int j : { 0, 1 }) {
			EXPECT(std::abs(rig.pose[j].rot[0]) < 1e-6f);
			EXPECT(std::abs(rig.pose[j].rot[1]) < 1e-6f);
			EXPECT(std::abs(rig.pose[j].rot[2]) < 1e-6f);
			EXPECT(std::abs(rig.pose[j].rot[3] - 1.0f) < 1e-6f);
		}
		// Head/neck untouched under lease
		for (int h : rig.chain.head) {
			EXPECT(std::abs(rig.pose[h].rot[0]) < 1e-6f);
			EXPECT(std::abs(rig.pose[h].rot[1]) < 1e-6f);
			EXPECT(std::abs(rig.pose[h].rot[2]) < 1e-6f);
			EXPECT(std::abs(rig.pose[h].rot[3] - 1.0f) < 1e-6f);
		}

		// 2. Airborne fades blendAlpha cleanly to 0 from an active climb.
		const float rampRad = 22.0f * Math::kDegToRad;
		GroundedBodyDynamicsController ctrl;
		GroundedBodyDynamicsOutput climbOut{};
		for (int i = 0; i < 60; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 5.0f;
			in.velY = 5.0f;
			in.isSprinting = true;
			in.hasGroundNormal = true;
			in.groundNormalWorld[0] = 0.0f;
			in.groundNormalWorld[1] = -std::sin(rampRad);
			in.groundNormalWorld[2] = std::cos(rampRad);
			climbOut = ctrl.Update(in);
		}
		EXPECT(climbOut.IsNonZero());

		GroundedBodyDynamicsOutput airOut{};
		for (int i = 0; i < 45; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = false;
			in.airbornePose = true;
			in.speedXY = 5.0f;
			airOut = ctrl.Update(in);
		}
		EXPECT(airOut.blendAlpha < 0.01f);
		EXPECT(!airOut.IsNonZero());

		// 3. INI [Tuning] parsing for SlopePostureScale / PelvisDynamicsScale (and graceful ignore of removed legacy keys).
		Config::FeelProfile prof{};
		const std::string iniText = R"(
[General]
Preset = Responsive
CorridorShoulderTuck = false
[Tuning]
ExertionBreathingScale = 0.0
GravityPostureScale = 1.5
ShoulderTuckScale = 1.6
SlopePostureScale = 0.75
PelvisDynamicsScale = 1.4
)";
		EXPECT(Config::ParseIniText(iniText, prof));
		EXPECT(std::abs(prof.bodyDynamics.slopePostureScale - 0.75f) < 1e-5f);
		EXPECT(std::abs(prof.pelvisDynamicsScale - 1.4f) < 1e-5f);

		Config::FeelProfile profClamp{};
		EXPECT(Config::ParseIniText("[Tuning]\nPelvisDynamicsScale = -1.0\nSlopePostureScale = 9.0\n", profClamp));
		EXPECT(std::abs(profClamp.pelvisDynamicsScale - 0.0f) < 1e-5f);
		EXPECT(std::abs(profClamp.bodyDynamics.slopePostureScale - 2.0f) < 1e-5f);

		// Zeroing slopePostureScale produces exact zero output (no-op).
		GroundedBodyDynamicsController zeroCtrl;
		GroundedBodyDynamicsController::Config zeroCfg{};
		zeroCfg.slopePostureScale = 0.0f;
		GroundedBodyDynamicsOutput zeroOut{};
		for (int i = 0; i < 60; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 5.0f;
			in.velY = 5.0f;
			in.isSprinting = true;
			in.travelSlopeRad = 0.4f;
			zeroOut = zeroCtrl.Update(in, zeroCfg);
		}
		EXPECT(!zeroOut.IsNonZero());
	}
}

int main()
{
	TestFlatGroundNoOp();
	TestSlopeLongitudinalCrossSlopeAndOffsetRoot();
	TestLeasesInvariantsAirborneFadeAndIni();

	if (g_failures > 0) {
		std::fprintf(stderr, "BodyDynamicsTest FAILED (%d failure(s))\n", g_failures);
		return 1;
	}
	std::printf("BodyDynamicsTest PASSED\n");
	return 0;
}
