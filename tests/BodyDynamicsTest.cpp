// Engine-free unit tests for GroundedBodyDynamicsController:
//   1. Starfield O2/CO2 vital exertion normalization
//   2. Organic exertion breathing lifecycle, asymmetric waveform, clavicle rise & head stabilization
//   3. Planetary gravity grounded carriage (Earth deadzone, High-G weight + foot-strike pulse, Low-G poise)
//   4. Grounded longitudinal & cross-slope upper-body modulation (ramps, stairs, GASP slope non-doubling, OffsetRoot alignment)
//   5. Head/neck lease preservation, COM/hips invariance, airborne envelope fade, & INI [Tuning] parsing

#include "Animation/BodyDynamics.h"
#include "Config/LocomotionConfig.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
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
		// Indices: 0=COM, 1=C_Hips, 2..5=C_Spine..C_Chest, 6..8=C_Neck..C_Head, 9=L_Clavicle, 10=R_Clavicle
		std::vector<Matching::InertialPoseJoint> pose;
		GroundedBodyChainIndices                 chain;

		TestRig()
		{
			pose.resize(11);
			for (auto& j : pose) {
				j.pos[0] = 0.0f; j.pos[1] = 0.0f; j.pos[2] = 0.0f;
				j.rot[0] = 0.0f; j.rot[1] = 0.0f; j.rot[2] = 0.0f; j.rot[3] = 1.0f;
			}
			chain.com = 0;
			chain.spine = { 2, 3, 4, 5 };
			chain.head = { 6, 7, 8 };
			chain.lClavicle = 9;
			chain.rClavicle = 10;
			chain.chestBindW[0] = 0.0f;
			chain.chestBindW[1] = 0.0f;
			chain.chestBindW[2] = 0.0f;
			chain.chestBindW[3] = 1.0f;
		}

		void ComputeWorldRots(
			float a_chestW[4],
			float a_headW[4],
			float a_lClavW[4],
			float a_rClavW[4]) const noexcept
		{
			float cur[4]{ pose[0].rot[0], pose[0].rot[1], pose[0].rot[2], pose[0].rot[3] };
			for (int i = 2; i <= 5; ++i) {
				float next[4];
				Math::QuatMul(cur, pose[i].rot, next);
				for (int k = 0; k < 4; ++k) cur[k] = next[k];
			}
			for (int k = 0; k < 4; ++k) a_chestW[k] = cur[k];
			Math::QuatMul(a_chestW, pose[9].rot, a_lClavW);
			Math::QuatMul(a_chestW, pose[10].rot, a_rClavW);

			for (int i = 6; i <= 8; ++i) {
				float next[4];
				Math::QuatMul(cur, pose[i].rot, next);
				for (int k = 0; k < 4; ++k) cur[k] = next[k];
			}
			for (int k = 0; k < 4; ++k) a_headW[k] = cur[k];
		}
	};

	void TestVitalExertionNormalization()
	{
		// Full O2, zero CO2 -> calm
		EXPECT(std::abs(ComputeVitalExertion(100.0f, 0.0f, 100.0f)) < 1e-5f);
		// Half O2 -> moderate exertion (~0.31)
		const float halfO2 = ComputeVitalExertion(50.0f, 0.0f, 100.0f);
		EXPECT(halfO2 > 0.25f && halfO2 < 0.38f);
		// Empty O2 -> winded (~0.62)
		const float emptyO2 = ComputeVitalExertion(0.0f, 0.0f, 100.0f);
		EXPECT(emptyO2 > 0.55f && emptyO2 < 0.70f);
		// Empty O2 + heavy CO2 (over-encumbered or long sprint) -> near max
		const float highCo2 = ComputeVitalExertion(0.0f, 65.0f, 100.0f);
		EXPECT(highCo2 > 0.95f && highCo2 <= 1.0f);
		// Invalid / NaN / tiny maxPool -> safe 0.0
		EXPECT(ComputeVitalExertion(50.0f, 10.0f, 0.0f) == 0.0f);
		EXPECT(ComputeVitalExertion(50.0f, 10.0f, std::numeric_limits<float>::quiet_NaN()) == 0.0f);
	}

	void TestExertionBreathingLifecycleAndPose()
	{
		// Asymmetric respiration waveform sanity: 0 at troughs, 1 at inhale apex (0.40), longer exhale tail.
		EXPECT(std::abs(GroundedBodyDynamicsController::EvaluateBreathWave01(0.0f)) < 1e-5f);
		EXPECT(std::abs(GroundedBodyDynamicsController::EvaluateBreathWave01(0.40f) - 1.0f) < 1e-5f);
		EXPECT(GroundedBodyDynamicsController::EvaluateBreathWave01(0.20f) > 0.45f);
		EXPECT(GroundedBodyDynamicsController::EvaluateBreathWave01(0.85f) < 0.15f);

		GroundedBodyDynamicsController ctrl;
		const float dt = 1.0f / 60.0f;

		// 1. Calm resting idle has subtle living chest breath (> 0 peak excursion, < 1 deg).
		float calmMin = 10.0f, calmMax = -10.0f;
		for (int i = 0; i < 360; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 0.0f;
			const auto out = ctrl.Update(in);
			if (i > 40) {
				calmMin = std::min(calmMin, out.breathChestPitchRad);
				calmMax = std::max(calmMax, out.breathChestPitchRad);
			}
		}
		EXPECT(ctrl.Exertion() < 0.01f);
		EXPECT((calmMax - calmMin) > 0.006f && (calmMax - calmMin) < 0.018f);

		// 2. 6 seconds of sprinting builds strong kinematic exertion.
		for (int i = 0; i < 360; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 6.3f;
			in.isSprinting = true;
			(void)ctrl.Update(in);
		}
		EXPECT(ctrl.Exertion() > 0.65f);

		// 3. Stopping into post-sprint idle exhibits pronounced chest breathing + clavicle lift + fatigue slouch.
		float exertMaxBreath = -10.0f, exertMinBreath = 10.0f;
		float peakClavLift = -10.0f;
		float postSprintSlouch = 0.0f;
		GroundedBodyDynamicsOutput peakInhaleOut{};
		for (int i = 0; i < 120; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 0.0f;
			const auto out = ctrl.Update(in);
			if (out.breathChestPitchRad > exertMaxBreath) {
				exertMaxBreath = out.breathChestPitchRad;
				peakInhaleOut = out;
			}
			exertMinBreath = std::min(exertMinBreath, out.breathChestPitchRad);
			peakClavLift = std::max(peakClavLift, out.clavicleLiftRad);
			if (i == 15) {
				postSprintSlouch = out.postureFwdPitchRad;
			}
		}
		EXPECT((exertMaxBreath - exertMinBreath) > (calmMax - calmMin) * 2.5f);
		EXPECT(peakClavLift > 0.012f);
		EXPECT(postSprintSlouch > 0.008f);  // tired forward upper-spine slouch while catching breath

		// 4. Verify exact 3D inhale pose geometry (chest expands up/back, head stays stabilized, both clavicles rise +Z).
		GroundedBodyDynamicsOutput pureInhale{};
		pureInhale.blendAlpha = 1.0f;
		pureInhale.breathChestPitchRad = 0.050f;
		pureInhale.clavicleLiftRad = 0.040f;
		TestRig rig;
		GroundedBodyDynamicsController::ApplyToPose(rig.pose, rig.chain, pureInhale);

		float chestW[4], headW[4], lClavW[4], rClavW[4];
		rig.ComputeWorldRots(chestW, headW, lClavW, rClavW);
		const float upVec[3]{ 0.0f, 0.0f, 1.0f };
		float chestUp[3], headUp[3];
		Math::QuatRotVec(chestW, upVec, chestUp);
		Math::QuatRotVec(headW, upVec, headUp);
		EXPECT(chestUp[1] < -0.040f);                            // chest opens upward/back (-Y)
		EXPECT(std::abs(headUp[1]) < std::abs(chestUp[1]) * 0.35f);  // head counter-stabilized!

		const float leftArmAxis[3]{ -1.0f, 0.0f, 0.0f };
		const float rightArmAxis[3]{ +1.0f, 0.0f, 0.0f };
		float lClavDir[3], rClavDir[3];
		Math::QuatRotVec(lClavW, leftArmAxis, lClavDir);
		Math::QuatRotVec(rClavW, rightArmAxis, rClavDir);
		EXPECT(lClavDir[2] > 0.030f);  // left shoulder rises UP (+Z)
		EXPECT(rClavDir[2] > 0.030f);  // right shoulder rises UP (+Z)

		// 5. After 15 seconds of calm standing idle, exertion decays cleanly back near 0.
		for (int i = 0; i < 900; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 0.0f;
			(void)ctrl.Update(in);
		}
		EXPECT(ctrl.Exertion() < 0.08f);

		// 6. Live Starfield O2/CO2 vital exertion lifts exertion even at slow over-encumbered walk!
		for (int i = 0; i < 120; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 1.4f;
			in.hasVitalExertion = true;
			in.vitalExertion = 0.85f;
			(void)ctrl.Update(in);
		}
		EXPECT(ctrl.Exertion() > 0.72f);

		// 7. Heavy landing touchdown triggers an acute exertion spike.
		ctrl.Reset();
		GroundedBodyDynamicsInput landIn{};
		landIn.dt = dt;
		landIn.groundedActive = true;
		landIn.justTouchedDown = true;
		landIn.isHeavyLanding = true;
		landIn.landingImpactSpeedMps = 11.0f;
		(void)ctrl.Update(landIn);
		for (int i = 0; i < 40; ++i) {
			landIn.justTouchedDown = false;
			(void)ctrl.Update(landIn);
		}
		EXPECT(ctrl.Exertion() > 0.14f);
	}

	void TestPlanetaryGravityModulation()
	{
		const float dt = 1.0f / 60.0f;
		GroundedBodyDynamicsController::Config cfg{};
		cfg.exertionBreathingScale = 0.0f;  // isolate gravity carriage cleanly
		cfg.slopePostureScale = 0.0f;

		// 1. Earth / Jemison deadzone (0.91G..1.10G) -> zero gravity posture offset.
		{
			GroundedBodyDynamicsController ctrl;
			GroundedBodyDynamicsOutput out{};
			for (int i = 0; i < 90; ++i) {
				GroundedBodyDynamicsInput in{};
				in.dt = dt;
				in.groundedActive = true;
				in.effectiveGravityG = 0.91f;
				in.speedXY = 0.0f;
				out = ctrl.Update(in, cfg);
			}
			EXPECT(std::abs(out.postureFwdPitchRad) < 1e-4f);
			EXPECT(std::abs(out.clavicleLiftRad) < 1e-4f);
		}

		// 2. High-G (2.0G) running: forward weighted pitch, clavicle sag, AND foot-strike pulse!
		float highGSteadyPitch = 0.0f;
		float highGStrikePitch = 0.0f;
		float highGClav = 0.0f;
		{
			GroundedBodyDynamicsController ctrl;
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.effectiveGravityG = 2.0f;
			in.speedXY = 4.0f;
			in.contactL = 0.0f;
			in.contactR = 0.0f;
			for (int i = 0; i < 90; ++i) {
				const auto out = ctrl.Update(in, cfg);
				highGSteadyPitch = out.postureFwdPitchRad;
				highGClav = out.clavicleLiftRad;
			}
			// Trigger left foot-strike rising edge!
			in.contactL = 1.0f;
			highGStrikePitch = ctrl.Update(in, cfg).postureFwdPitchRad;
		}
		EXPECT(highGSteadyPitch > 0.032f);           // noticeable weighted forward effort lean
		EXPECT(highGClav < -0.015f);                 // downward shoulder weight
		EXPECT(highGStrikePitch > highGSteadyPitch + 0.012f);  // foot-strike micro-compression pulse

		// 3. Low-G (0.16G Luna) running: lighter taller upright posture & buoyant clavicles.
		float lowGPitch = 0.0f;
		float lowGClav = 0.0f;
		float lowGStrikeDelta = 0.0f;
		{
			GroundedBodyDynamicsController ctrl;
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.effectiveGravityG = 0.16f;
			in.speedXY = 4.0f;
			in.contactL = 0.0f;
			in.contactR = 0.0f;
			for (int i = 0; i < 90; ++i) {
				const auto out = ctrl.Update(in, cfg);
				lowGPitch = out.postureFwdPitchRad;
				lowGClav = out.clavicleLiftRad;
			}
			in.contactL = 1.0f;
			lowGStrikeDelta = ctrl.Update(in, cfg).postureFwdPitchRad - lowGPitch;
		}
		EXPECT(lowGPitch < -0.018f);  // upright relief (negative forward pitch)
		EXPECT(lowGClav > 0.008f);    // lighter buoyant shoulders
		EXPECT(lowGStrikeDelta < (highGStrikePitch - highGSteadyPitch) * 0.25f);
	}

	void TestSlopeLongitudinalCrossSlopeAndOffsetRoot()
	{
		const float dt = 1.0f / 60.0f;
		GroundedBodyDynamicsController::Config cfg{};
		cfg.exertionBreathingScale = 0.0f;  // isolate slope posture cleanly
		cfg.gravityPostureScale = 0.0f;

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
		float chestW[4], headW[4], lClavW[4], rClavW[4];
		sideRig.ComputeWorldRots(chestW, headW, lClavW, rClavW);
		const float upVec[3]{ 0.0f, 0.0f, 1.0f };
		float chestUp[3], headUp[3];
		Math::QuatRotVec(chestW, upVec, chestUp);
		Math::QuatRotVec(headW, upVec, headUp);
		EXPECT(chestUp[0] > 0.025f);                       // torso rolls RIGHT (+X) toward uphill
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
		turnRig.ComputeWorldRots(chestW, headW, lClavW, rClavW);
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
		fullOut.breathChestPitchRad = 0.04f;
		fullOut.postureFwdPitchRad = 0.08f;
		fullOut.crossSlopeRollRad = 0.03f;
		fullOut.clavicleLiftRad = 0.03f;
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

		// 2. Airborne fades blendAlpha cleanly to 0 while preserving built exertion.
		GroundedBodyDynamicsController ctrl;
		for (int i = 0; i < 180; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.speedXY = 6.2f;
			in.isSprinting = true;
			(void)ctrl.Update(in);
		}
		const float preJumpExertion = ctrl.Exertion();
		EXPECT(preJumpExertion > 0.30f);
		GroundedBodyDynamicsOutput airOut{};
		for (int i = 0; i < 45; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = false;
			in.airbornePose = true;
			in.speedXY = 6.2f;
			airOut = ctrl.Update(in);
		}
		EXPECT(airOut.blendAlpha < 0.01f);
		EXPECT(!airOut.IsNonZero());
		EXPECT(ctrl.Exertion() > preJumpExertion * 0.70f);  // exertion preserved across jump!

		// 3. INI [Tuning] parsing for ExertionBreathingScale / GravityPostureScale / SlopePostureScale.
		Config::FeelProfile prof{};
		const std::string iniText = R"(
[General]
Preset = Responsive
[Tuning]
ExertionBreathingScale = 0.0
GravityPostureScale = 1.5
SlopePostureScale = 0.75
)";
		EXPECT(Config::ParseIniText(iniText, prof));
		EXPECT(std::abs(prof.bodyDynamics.exertionBreathingScale - 0.0f) < 1e-5f);
		EXPECT(std::abs(prof.bodyDynamics.gravityPostureScale - 1.5f) < 1e-5f);
		EXPECT(std::abs(prof.bodyDynamics.slopePostureScale - 0.75f) < 1e-5f);

		// Zeroing all three scales produces exact zero output (no-op).
		GroundedBodyDynamicsController zeroCtrl;
		GroundedBodyDynamicsController::Config zeroCfg{};
		zeroCfg.exertionBreathingScale = 0.0f;
		zeroCfg.gravityPostureScale = 0.0f;
		zeroCfg.slopePostureScale = 0.0f;
		GroundedBodyDynamicsOutput zeroOut{};
		for (int i = 0; i < 60; ++i) {
			GroundedBodyDynamicsInput in{};
			in.dt = dt;
			in.groundedActive = true;
			in.effectiveGravityG = 2.2f;
			in.speedXY = 5.0f;
			in.isSprinting = true;
			in.hasVitalExertion = true;
			in.vitalExertion = 0.9f;
			in.travelSlopeRad = 0.4f;
			zeroOut = zeroCtrl.Update(in, zeroCfg);
		}
		EXPECT(!zeroOut.IsNonZero());
	}
}

int main()
{
	TestVitalExertionNormalization();
	TestExertionBreathingLifecycleAndPose();
	TestPlanetaryGravityModulation();
	TestSlopeLongitudinalCrossSlopeAndOffsetRoot();
	TestLeasesInvariantsAirborneFadeAndIni();

	if (g_failures > 0) {
		std::fprintf(stderr, "BodyDynamicsTest FAILED (%d failure(s))\n", g_failures);
		return 1;
	}
	std::printf("BodyDynamicsTest PASSED\n");
	return 0;
}
