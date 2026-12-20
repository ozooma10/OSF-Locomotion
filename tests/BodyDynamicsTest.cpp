// Engine-free unit tests for GroundedBodyDynamicsController (slope upper-body posture):
//   1. Grounded longitudinal & cross-slope upper-body modulation (ramps, stairs, GASP slope non-doubling, OffsetRoot alignment)
//   2. Flat-ground exact zero-cost no-op (within slope deadzone)
//   3. Head/neck lease preservation, COM/hips invariance, airborne envelope fade, & INI [Tuning] parsing

#include "Animation/BodyDynamics.h"
#include "Animation/WallResponse.h"
#include "Config/LocomotionConfig.h"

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

	void TestWallContact()
	{
		for (int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			WallResponse wall, quiet;
			int waistCasts = 0, handCasts = 0;
			auto front = [&](float ux, float uy, float reach, float height) {
				if (height == 0.90f) ++waistCasts;
				else if (height == 1.36f) ++handCasts;
				else EXPECT(false);
				EXPECT(std::abs(ux) < 1e-5f && uy > 0.99f && reach <= 1.60f);
				return WallHit{ 0.38f, 0, -1 };
			};
			for (int i = 0; i < hz; ++i) {
				float x = 0, y = 1, vx = 0, vy = 5;
				wall.Update(true, i * double(dt), dt, 0, 0, 0, 0, x, y, vx, vy, front);
				float sx = 0, sy = 1, svx = 0, svy = 5;
				quiet.Update(true, i * double(dt), dt, 0, 0, 0, 0, sx, sy, svx, svy,
					[](float, float, float, float) { return WallHit{ 0.38f, 0, -1 }; }, i < hz / 5);
				EXPECT(quiet.Blocked() == wall.Blocked() && quiet.Planted() == wall.Planted() &&
					sx == x && sy == y && svx == vx && svy == vy);
				if (i == hz / 5) EXPECT(quiet.Brace() > 0 && quiet.Brace() < wall.Brace());
				if (i * dt < 0.049f) EXPECT(!wall.Blocked() && y == 1 && vy == 5);
				if (i * dt > 0.08f) EXPECT(wall.Planted() && y == 0 && vy == 0);
			}
			EXPECT(waistCasts <= 25 && waistCasts >= 15);
			EXPECT(handCasts == waistCasts && wall.CanReach());
			// Open ground and glancing passes must not pay for the second ray.
			for (bool glance : { false, true }) {
				WallResponse clear;
				int probes = 0;
				float mx = 0, my = 1, dx = 0, dy = 5;
				clear.Update(true, 0, dt, 0, 0, 0, 0, mx, my, dx, dy,
					[&](float, float, float, float) {
						++probes;
						return glance ? WallHit{ .50f, .6f, -.8f } : WallHit{};
					});
				EXPECT(probes == 1 && !clear.CanReach());
			}
			EXPECT(quiet.Brace() == 0 && quiet.Planted());
			EXPECT(wall.Brace() > 0.7f && wall.Brace() <= 1.0f);
			float pitch = 0, roll = 0;
			wall.ApplyPosture(0, pitch, roll);
			EXPECT(pitch < -0.08f && roll == 0);
			// Back away without waiting for the probe cooldown or brace envelope.
			float x = 0, y = -1, vx = 0, vy = -3;
			wall.Update(true, 1, dt, 0, 0, 0, 0, x, y, vx, vy,
				[](float, float, float, float) { return WallHit{}; });
			EXPECT(!wall.Blocked() && !wall.Planted() && y == -1 && vy == -3);
			EXPECT(wall.Brace() > 0.0f);
			for (int i = 1; i <= hz; ++i) {
				y = 0;
				wall.Update(true, 1 + i * double(dt), dt, 0, 0, 0, 0, x, y, vx, vy, front);
			}
			EXPECT(wall.Brace() == 0.0f);
		}
	}

	void TestObstacleApproachAndSlide()
	{
		WallResponse wall;
		float x = 0, y = 1, vx = 0, vy = 8;
		auto tick = [&](double now, WallHit hit, float pos = 0, float yaw = 0, bool allowed = true) {
			wall.Update(allowed, now, 0.016f, 0, pos, 0, yaw, x, y, vx, vy,
				[&](float, float, float, float) { EXPECT(allowed); return hit; });
		};
		tick(0, { 1.0f, 0, -1 });
		EXPECT(wall.Brace() > 0 && !wall.Blocked() && vy == 8 && y == 1);
		float incomingPitch = 0, incomingRoll = 0;
		wall.ApplyPosture(0, incomingPitch, incomingRoll);
		EXPECT(incomingPitch < -15 * Math::kDegToRad * wall.Brace());
		for (int i = 1; i <= 60; ++i) {
			y = 1; vy = 0.6f;
			tick(i / 60.0, { 0.37f, 0, -1 }, 0.63f);
		}
		float settledPitch = 0;
		wall.ApplyPosture(0, settledPitch, incomingRoll);
		EXPECT(wall.Planted() && std::abs(settledPitch) < 10 * Math::kDegToRad * wall.Brace());
		wall.Reset();
		y = 1; vy = 1;
		tick(0, { 0.80f, 0, -1 });
		EXPECT(wall.Brace() == 0);
		// Moving through a near hit still makes progress. No false stop.
		for (int i = 0; i < 6; ++i) {
			tick(0.016 * i + 0.1, { 0.42f - i * 0.016f, 0, -1 }, i * 0.016f);
			EXPECT(!wall.Blocked());
		}
		wall.Reset();
		// At +90 degrees forward is east and camera right is south.
		x = 0.6f; y = 0.8f; vx = 4; vy = -3;
		tick(1.0, { 0.45f, -1, 0, 0, 0.35f, true }, 0, Math::kPi * 0.5f);
		EXPECT(wall.Blocked() && !wall.Planted());
		EXPECT(std::abs(x - 0.6f) < 1e-5f && std::abs(y) < 1e-5f && vx == 0 && vy == -3);
		float pitch = 0, roll = 0;
		wall.ApplyPosture(0, pitch, roll);
		EXPECT(pitch == 0 && roll < 0);
		tick(1.01, {}, 0, 0, false);
		EXPECT(!wall.Blocked() && wall.Brace() == 0);

		for (WallHit hit : { WallHit{}, WallHit{ 0.38f, 0, -0.8f, 0.6f },
			     WallHit{ 0.38f, 0, 1 }, WallHit{ 0.38f, 1, 0 }, WallHit{ 0.38f, 0, 0 },
			     WallHit{ 0.38f, NAN, 0 }, WallHit{ 4.0f, 0, -1 } }) {
			wall.Reset();
			x = 0; y = 1; vx = 0; vy = 3;
			tick(2, hit);
			EXPECT(!wall.Blocked() && wall.Brace() == 0 && vy == 3);
		}
		tick(3, { 0.37f, 0, -1, 0, 0.35f, true });
		EXPECT(wall.Planted());
		y = 1; vy = 3;
		tick(3.01, {}, 12);
		EXPECT(!wall.Blocked() && wall.Brace() == 0 && y == 1 && vy == 3);
	}

	void TestWallWristClearance()
	{
		WallResponse wall;
		float x = 0, y = 1, vx = 0, vy = 5;
		wall.Update(true, 1, 0.05f, 0, 0, 0, 0, x, y, vx, vy,
			[](float, float, float, float) { return WallHit{ 0.36f, 0, -1 }; });
		ArmClearanceChainIndices chain{ 0, { 1, 2, 3, 4 }, 5, 6, 7, 8, 9, 10, 11, 12 };
		std::vector<Matching::InertialPoseJoint> pose(13);
		pose[7].pos[2] = -0.3f;
		pose[8].pos[1] = 0.34f;
		pose[11].pos[2] = -0.3f;
		pose[12].pos[1] = -0.2f;
		wall.ApplyArms(pose, chain, 0, true);
		const float before[3]{ 0, 0.34f, -0.3f };
		float after[3];
		Math::QuatRotVec(pose[6].rot, before, after);
		EXPECT(after[1] < 0.32f);
		EXPECT(std::abs(Math::FastHypot(after[1], after[2]) - Math::FastHypot(before[1], before[2])) < 1e-5f);
		EXPECT(pose[7].rot[3] == 1 && pose[8].rot[3] == 1 && pose[10].rot[3] == 1);
		chain.lWrist = -1;
		const float prior = pose[6].rot[0];
		wall.ApplyArms(pose, chain, 0, true);
		EXPECT(pose[6].rot[0] == prior);
	}

	void TestPinnedCorner()
	{
		WallResponse wall;
		float x, y, vx, vy;
		const auto tick = [&](int i, float position, float side) {
			x = side;
			y = 0.8f;
			vx = side * 5;
			vy = 4;
			wall.Update(true, i / 60.0, 1.0f / 60, position, 0, 0, 0, x, y, vx, vy,
				[](float, float, float, float) { return WallHit{ 0.45f, 0, -1, 0, 0.35f, true }; });
		};
		for (int i = 0; i < 30; ++i) {
			tick(i, i * 0.05f, 0.6f);
			EXPECT(wall.Blocked() && !wall.Planted() && vx == 3 && vy == 0);
		}
		for (int i = 30; i < 46; ++i) tick(i, 1.5f, 0.6f);
		EXPECT(wall.Planted() && x == 0 && y == 0 && vx == 0 && vy == 0);
		tick(46, 1.5f, -0.6f);
		EXPECT(!wall.Planted() && vx == -3 && vy == 0 && x < 0);
	}

	void TestLowObstacle()
	{
		WallResponse wall;
		int lowCasts = 0;
		auto tick = [&](int i, float z) {
			float x = 0, y = 1, vx = 0, vy = 1;
			wall.Update(true, i / 60.0, 1.0f / 60, 0, 0, z, 0, x, y, vx, vy,
				[&](float, float, float, float height) {
					if (height > 0.6f) return WallHit{};
					++lowCasts;
					return WallHit{ 0.38f, 0, -1 };
				});
		};
		for (int i = 0; i < 30; ++i) tick(i, i * 0.02f);
		EXPECT(lowCasts == 0 && !wall.Blocked());
		for (int i = 30; i < 60; ++i) tick(i, 0.6f);
		EXPECT(lowCasts > 0 && wall.Planted() && wall.Brace() > 0.3f && wall.Brace() <= 0.45f);
		tick(60, 0.62f);
		EXPECT(!wall.Blocked());
	}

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

		void ComputeWorldRots(float chestW[4], float headW[4]) const noexcept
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
		auto runSlopeCase = [&](bool isSlopeClip, bool downhill, float scale = 1.0f) {
			GroundedBodyDynamicsController ctrl;
			auto slopeCfg = cfg;
			slopeCfg.slopePostureScale = scale;
			GroundedBodyDynamicsOutput out{};
			for (int i = 0; i < 90; ++i) {
				GroundedBodyDynamicsInput in{};
				in.dt = dt;
				in.groundedActive = true;
				in.speedXY = 5.0f;
				in.velY = downhill ? -5.0f : 5.0f;
				in.visualWorldHeadingRad = downhill ? Math::kPi : 0.0f;
				in.isSprinting = !isSlopeClip && !downhill;
				in.isSlopeClip = isSlopeClip;
				in.hasGroundNormal = true;
				in.groundNormalWorld[0] = uphillNormal[0];
				in.groundNormalWorld[1] = uphillNormal[1];
				in.groundNormalWorld[2] = uphillNormal[2];
				out = ctrl.Update(in, slopeCfg);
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

		float lastPitch = 0;
		for (int pct = 5; pct <= 125; pct += 5) {
			const auto pitch = -runSlopeCase(false, true, pct / 100.0f).postureFwdPitchRad;
			EXPECT(pitch > lastPitch && pitch <= cfg.maxDownhillPitchRad * 1.25f);
			lastPitch = pitch;
		}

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
		GroundedBodyDynamicsController::ApplyToPose(rig.pose, rig.chain, fullOut, /*yieldHeadNeck=*/true);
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
	TestWallContact();
	TestObstacleApproachAndSlide();
	TestWallWristClearance();
	TestPinnedCorner();
	TestLowObstacle();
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
