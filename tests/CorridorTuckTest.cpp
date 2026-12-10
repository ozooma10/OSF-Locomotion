#include "Animation/CorridorShoulderTuck.h"
#include "Config/LocomotionConfig.h"
#include "Math/LocomotionMath.h"

#include <cmath>
#include <cstdio>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Config;
	using namespace OSF::Locomotion::Matching;
	using namespace OSF::Locomotion::RigMath;
	namespace Math = OSF::Locomotion::Math;

	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
			++g_failures;
		}
	}

	bool Near(float a, float b, float eps = 1e-3f)
	{
		return std::abs(a - b) <= eps;
	}

	// Minimal 14-joint Starfield-topology hierarchy rooted at COM:
	//   0: COM
	//   1: C_Hips   (child of COM, sibling of C_Spine — matches Starfield rig!)
	//   2: C_Spine  (child of COM)
	//   3: C_Spine1 (child of C_Spine)
	//   4: C_Spine2 (child of C_Spine1)
	//   5: C_Chest  (child of C_Spine2)
	//   6: C_Neck   (child of C_Chest)
	//   7: C_Neck1  (child of C_Neck)
	//   8: C_Head   (child of C_Neck1)
	//   9: L_Clav   (child of C_Chest)
	//  10: L_Bi     (child of L_Clav)
	//  11: L_Fa     (child of L_Bi)
	//  12: L_Wr     (child of L_Fa)
	//  13: R_Clav   (child of C_Chest)
	//  14: R_Bi     (child of R_Clav)
	//  15: R_Fa     (child of R_Bi)
	//  16: R_Wr     (child of R_Fa)
	constexpr int kParent[17]{
		-1, 0,
		0, 2, 3, 4,
		5, 6, 7,
		5, 9, 10, 11,
		5, 13, 14, 15,
	};

	CorridorTuckChainIndices MakeTestChain()
	{
		CorridorTuckChainIndices ch{};
		ch.com = 0;
		ch.spine = { 2, 3, 4, 5 };
		ch.head = { 6, 7, 8 };
		ch.lClavicle = 9; ch.lBiceps = 10; ch.lForearm = 11; ch.lWrist = 12;
		ch.rClavicle = 13; ch.rBiceps = 14; ch.rForearm = 15; ch.rWrist = 16;
		ch.chestBindW[3] = 1.0f;
		return ch;
	}

	std::vector<InertialPoseJoint> MakeNeutralPose(float a_armAbductDeg)
	{
		std::vector<InertialPoseJoint> p(17);
		p[0].pos[2] = 1.00f;
		p[1].pos[2] = -0.02f;
		p[2].pos[2] = 0.08f;
		p[3].pos[2] = 0.09f;
		p[4].pos[2] = 0.09f;
		p[5].pos[2] = 0.12f;
		p[6].pos[2] = 0.15f;
		p[7].pos[2] = 0.06f;
		p[8].pos[2] = 0.07f;

		// Left arm hanging down -Z abducted outward (-X) by a_armAbductDeg
		p[9].pos[0] = -0.06f; p[9].pos[2] = 0.12f;
		p[10].pos[0] = -0.10f;
		p[11].pos[2] = -0.28f;
		p[12].pos[2] = -0.26f;

		// Right arm hanging down -Z abducted outward (+X) by a_armAbductDeg
		p[13].pos[0] = 0.06f; p[13].pos[2] = 0.12f;
		p[14].pos[0] = 0.10f;
		p[15].pos[2] = -0.28f;
		p[16].pos[2] = -0.26f;

		// QuatRollY(+theta) rotates (0, 0, -1) -> (-sin, 0, -cos) [left outward]
		// QuatRollY(-theta) rotates (0, 0, -1) -> (+sin, 0, -cos) [right outward]
		Math::QuatRollY(+a_armAbductDeg * Math::kDegToRad, p[10].rot);
		Math::QuatRollY(-a_armAbductDeg * Math::kDegToRad, p[14].rot);
		return p;
	}

	struct FkWorld
	{
		Vec3  pos[17]{};
		float rot[17][4]{};
	};

	FkWorld ComputeFk(const std::vector<InertialPoseJoint>& a_p)
	{
		FkWorld fk{};
		for (int i = 0; i < 17; ++i) {
			if (kParent[i] < 0) {
				fk.pos[i] = { a_p[i].pos[0], a_p[i].pos[1], a_p[i].pos[2] };
				for (int k = 0; k < 4; ++k) fk.rot[i][k] = a_p[i].rot[k];
			} else {
				const int pi = kParent[i];
				float dp[3];
				Math::QuatRotVec(fk.rot[pi], a_p[i].pos, dp);
				fk.pos[i] = { fk.pos[pi].x + dp[0], fk.pos[pi].y + dp[1], fk.pos[pi].z + dp[2] };
				Math::QuatMul(fk.rot[pi], a_p[i].rot, fk.rot[i]);
			}
		}
		return fk;
	}

	float MeasureRightAbductDeg(const std::vector<InertialPoseJoint>& a_p)
	{
		const auto fk = ComputeFk(a_p);
		const Vec3 u = fk.pos[15] - fk.pos[14];
		const float len = Length(u);
		if (len < 1e-5f) return 0.0f;
		return std::atan2(u.x / len, std::max(1e-4f, -u.z / len)) * Math::kRadToDeg;
	}

	void TestProbeThrottlingAndWhiskerGeometry()
	{
		CorridorShoulderTuckController ctrl;
		const CorridorShoulderTuckController::Config cfg{};

		// First frame always probes immediately.
		Check(ctrl.ShouldProbe(10.000, 3.0f, 0.0f, cfg), "First frame triggers whisker probe immediately");

		const auto rays = CorridorShoulderTuckController::BuildWhiskerRays({ 1.0f, 2.0f, 0.5f }, 0.0f, false, cfg);
		Check(Near(rays.left.startWorld.z, 0.5f + cfg.standChestHeightM, 1e-4f),
			"Standing whisker rays sit at chest height (above chairs/railings)");
		Check(rays.right.dirWorld.x > 0.90f && rays.right.dirWorld.y > 0.30f,
			"Right whisker ray sweeps right (+X) and ~22 deg forward (+Y)");
		Check(rays.left.dirWorld.x < -0.90f && rays.left.dirWorld.y > 0.30f,
			"Left whisker ray sweeps left (-X) and ~22 deg forward (+Y)");

		const auto crouchRays = CorridorShoulderTuckController::BuildWhiskerRays({ 0.0f, 0.0f, 0.0f }, 0.0f, true, cfg);
		Check(Near(crouchRays.left.startWorld.z, cfg.crouchChestHeightM, 1e-4f),
			"Crouching whisker rays drop to crouch chest height");

		// Ingest sample at t=10.000 -> next ~40 ms must NOT reprobe when moving straight (20 Hz / 50 ms cap).
		ctrl.IngestProbeSample(10.000, 0.0f, rays, {}, {}, false, cfg);
		Check(!ctrl.ShouldProbe(10.016, 3.0f, 0.0f, cfg), "Throttled: skips probe 16 ms after last sample");
		Check(!ctrl.ShouldProbe(10.042, 3.0f, 0.0f, cfg), "Throttled: skips probe 42 ms after last sample");
		Check(ctrl.ShouldProbe(10.052, 3.0f, 0.0f, cfg), "Fires moving probe after 50 ms (20 Hz)");

		// Stationary cadence is slower (8 Hz / 125 ms).
		Check(!ctrl.ShouldProbe(10.100, 0.05f, 0.0f, cfg), "Stationary throttle skips at 100 ms");
		Check(ctrl.ShouldProbe(10.130, 0.05f, 0.0f, cfg), "Stationary probe fires at 125 ms (8 Hz)");

		// Large heading turn (> 24 deg) refreshes early once 33 ms rate-limit elapses.
		Check(!ctrl.ShouldProbe(10.020, 3.0f, 0.60f, cfg), "Fast heading turn still respects 33 ms min cap");
		Check(ctrl.ShouldProbe(10.040, 3.0f, 0.60f, cfg), "Fast heading turn >= 24 deg refreshes after 33 ms");
	}

	void TestWallFilterAndClutterRejection()
	{
		CorridorShoulderTuckController ctrl;
		const CorridorShoulderTuckController::Config cfg{};
		const auto rays = CorridorShoulderTuckController::BuildWhiskerRays({ 0.0f, 0.0f, 0.0f }, 0.0f, false, cfg);

		// Reject floor (n.z = 1.0), sloped ramp/stair (n.z = 0.55), ceiling (n.z = -1.0), backface, and flat front wall.
		Check(CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.50f, { 0.0f, 0.0f, 1.0f } }, false, cfg) == 0.0f,
			"Floor normal (nZ=1.0) is rejected");
		Check(CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.50f, { -0.83f, 0.0f, 0.55f } }, false, cfg) == 0.0f,
			"Steep ramp/stair normal (nZ=0.55) is rejected");
		Check(CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.50f, { 0.0f, 0.0f, -1.0f } }, false, cfg) == 0.0f,
			"Ceiling normal (nZ=-1.0) is rejected");
		Check(CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.50f, { +1.0f, 0.0f, 0.0f } }, false, cfg) == 0.0f,
			"Backfacing wall normal (+X along +X ray) is rejected");
		Check(CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.55f, { 0.0f, -1.0f, 0.0f } }, false, cfg) == 0.0f,
			"Perpendicular nose-on front wall normal (-Y) is rejected");

		// Accept Starfield chamfered / octagonal ship bulkhead (tilted ~24 deg off vertical, nZ = 0.40).
		const float proxChamfer = CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.56f, { -0.916f, 0.0f, 0.40f } }, true, cfg);
		Check(proxChamfer > 0.85f, "Chamfered octagonal ship bulkhead (nZ=0.40) triggers strong tuck");

		// Accept genuine vertical right bulkhead (normal = -X, lateral clearance ~0.46 m -> near 1.0)
		// and reject wide corridors (> 0.94 m lateral clearance).
		const float proxTight = CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.49f, { -1.0f, 0.0f, 0.0f } }, false, cfg);
		const float proxHatchSuit = CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.78f, { -1.0f, 0.0f, 0.0f } }, true, cfg);
		const float proxFar = CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 1.04f, { -1.0f, 0.0f, 0.0f } }, true, cfg);
		Check(proxTight > 0.95f, "Brushing vertical bulkhead (~0.45 m lateral) reaches full proximity (>0.95)");
		Check(proxHatchSuit > 0.40f, "Passing center of a ~1.45 m ship hatchway triggers readable spacesuit tuck");
		Check(proxFar == 0.0f, "Wide corridor beyond outerClearance produces 0.0 proximity");

		// Spacesuit has wider outer clearance (0.94 m vs 0.86 m) so bulky pauldrons tuck slightly earlier.
		const float midCloth = CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.94f, { -1.0f, 0.0f, 0.0f } }, false, cfg);
		const float midSuit = CorridorShoulderTuckController::EvaluateWallProximity(
			rays.right, { true, 0.94f, { -1.0f, 0.0f, 0.0f } }, true, cfg);
		Check(midCloth == 0.0f && midSuit > 0.05f,
			"Spacesuit triggers gentle earlier clearance tuck than slim clothing");

		// Doorway-friendly consensus streak: 1st hit applies responsive 0.70x onset; 2nd consecutive hit reaches 1.0x!
		const CorridorRaySample wallHit{ true, 0.48f, { -1.0f, 0.0f, 0.0f } };
		ctrl.IngestProbeSample(1.00, 0.0f, rays, {}, wallHit, false, cfg);
		const auto s1 = ctrl.Update(1.0f / 60.0f, 2.5f, false, 1.0f, cfg);
		Check(s1.rawProxRight > 0.65f && s1.rawProxRight <= 0.72f,
			"First doorway/wall hit engages responsive ~0.70x onset immediately");

		ctrl.IngestProbeSample(1.06, 0.0f, rays, {}, wallHit, false, cfg);
		const auto s2 = ctrl.Update(1.0f / 60.0f, 2.5f, false, 1.0f, cfg);
		Check(s2.rawProxRight > 0.95f,
			"Second consecutive wall hit confirms full 1.0x proximity");

		// Miss resets streak cleanly.
		ctrl.IngestProbeSample(1.12, 0.0f, rays, {}, {}, false, cfg);
		const auto s3 = ctrl.Update(1.0f / 60.0f, 2.5f, false, 1.0f, cfg);
		Check(s3.rawProxRight == 0.0f, "Clearing wall resets proximity target to 0");
	}

	void TestAsymmetricSingleWallAndSymmetricHatchway()
	{
		constexpr float dt = 1.0f / 60.0f;
		const CorridorShoulderTuckController::Config cfg{};
		const auto rays = CorridorShoulderTuckController::BuildWhiskerRays({ 0.0f, 0.0f, 0.0f }, 0.0f, false, cfg);
		const CorridorRaySample rightWall{ true, 0.36f, { -1.0f, 0.0f, 0.0f } };
		const CorridorRaySample leftWall{ true, 0.36f, { +1.0f, 0.0f, 0.0f } };

		// 1. Right bulkhead only -> right tuck engages, left stays 0, torso yaws +CW (right shoulder back)
		//    and leans slightly left (-roll away from right wall).
		CorridorShoulderTuckController ctrlR;
		ctrlR.IngestProbeSample(0.00, 0.0f, rays, {}, rightWall, false, cfg);
		ctrlR.IngestProbeSample(0.09, 0.0f, rays, {}, rightWall, false, cfg);
		CorridorTuckState stR{};
		for (int i = 0; i < 45; ++i) {
			stR = ctrlR.Update(dt, 3.0f, false, 1.0f, cfg);
		}
		Check(stR.tuckRight > 0.92f && stR.tuckLeft < 1e-4f,
			"Right wall engages right tuck cleanly while keeping left arm untouched");
		Check(stR.torsoYawCwRad > 0.18f && stR.torsoRollRad < -0.08f,
			"Right wall pulls right shoulder back (+CW yaw ~12.9 deg) and leans torso left (-roll ~6.0 deg)");

		// 2. Left bulkhead only -> exact mirror!
		CorridorShoulderTuckController ctrlL;
		ctrlL.IngestProbeSample(0.00, 0.0f, rays, leftWall, {}, false, cfg);
		ctrlL.IngestProbeSample(0.09, 0.0f, rays, leftWall, {}, false, cfg);
		CorridorTuckState stL{};
		for (int i = 0; i < 45; ++i) {
			stL = ctrlL.Update(dt, 3.0f, false, 1.0f, cfg);
		}
		Check(Near(stL.tuckLeft, stR.tuckRight, 1e-3f) && stL.tuckRight < 1e-4f,
			"Left wall mirrors right wall tuck exactly");
		Check(Near(stL.torsoYawCwRad, -stR.torsoYawCwRad, 1e-3f) &&
		      Near(stL.torsoRollRad, -stR.torsoRollRad, 1e-3f),
			"Left wall mirrors torso yaw and roll signs exactly");

		// 3. Narrow hatchway (walls on BOTH sides) -> BOTH arms tuck symmetrically, torso yaw & roll stay ~0!
		CorridorShoulderTuckController ctrlBoth;
		ctrlBoth.IngestProbeSample(0.00, 0.0f, rays, leftWall, rightWall, false, cfg);
		ctrlBoth.IngestProbeSample(0.09, 0.0f, rays, leftWall, rightWall, false, cfg);
		CorridorTuckState stBoth{};
		for (int i = 0; i < 45; ++i) {
			stBoth = ctrlBoth.Update(dt, 2.5f, false, 1.0f, cfg);
		}
		Check(stBoth.tuckLeft > 0.92f && stBoth.tuckRight > 0.92f,
			"Narrow hatchway tucks BOTH shoulders cleanly");
		Check(std::abs(stBoth.torsoYawCwRad) < 1e-3f && std::abs(stBoth.torsoRollRad) < 1e-3f,
			"Symmetric hatchway cancels torso yaw/roll cleanly with zero oscillation");

		// 4. Stopping next to a wall retains ~65% tuck (no snap back into bulkhead); disabling decays cleanly to 0!
		CorridorTuckState stIdle{};
		for (int i = 0; i < 60; ++i) {
			stIdle = ctrlR.Update(dt, 0.0f, false, 1.0f, cfg);
		}
		Check(stIdle.tuckRight > 0.58f && stIdle.tuckRight < 0.72f,
			"Stopping next to a wall retains readable ~65% tuck without snapping arm into bulkhead");

		ctrlR.ClearTargets();
		CorridorTuckState stOff{};
		for (int i = 0; i < 90; ++i) {
			stOff = ctrlR.Update(dt, 0.0f, false, 0.0f, cfg);
		}
		Check(!stOff.IsNonZero(), "Disabling or leaving wall decays tuck cleanly to exact zero");
	}

	void TestPoseBiomechanicsAntiClipAndHeadYield()
	{
		const auto chain = MakeTestChain();
		const CorridorTuckState rightTuck{
			.tuckLeft = 0.0f,
			.tuckRight = 1.0f,
			.torsoYawCwRad = 0.225f,
			.torsoRollRad = -0.105f,
		};

		// 1. Apply right-wall tuck onto neutral clothing pose (12 deg arm spread):
		auto base = MakeNeutralPose(12.0f);
		auto tucked = base;
		CorridorShoulderTuckController::ApplyToPose(tucked, chain, rightTuck, /*wearingSpacesuit=*/false, /*yieldHeadNeck=*/false);

		// COM & C_Hips must remain 100% untouched (Foot-Lock IK & Terrain IK invariance).
		for (int k = 0; k < 4; ++k) {
			Check(Near(tucked[0].rot[k], base[0].rot[k], 1e-6f), "COM rotation untouched by CorridorShoulderTuck");
			Check(Near(tucked[1].rot[k], base[1].rot[k], 1e-6f), "C_Hips rotation untouched by CorridorShoulderTuck");
		}
		for (int k = 0; k < 3; ++k) {
			Check(Near(tucked[0].pos[k], base[0].pos[k], 1e-6f), "COM position untouched by CorridorShoulderTuck");
		}

		// Right elbow/wrist must pull inward (smaller +X) and slightly forward (+Y), reducing right protrusion!
		const auto fkBase = ComputeFk(base);
		const auto fkTuck = ComputeFk(tucked);
		Check(fkTuck.pos[15].x < fkBase.pos[15].x - 0.03f,
			"Right wall tuck pulls right elbow visibly inward (>3 cm clearance gain)");
		Check(fkTuck.pos[16].x < fkBase.pos[16].x - 0.04f,
			"Right wall tuck pulls right wrist visibly inward (>4 cm clearance gain)");
		Check(fkTuck.pos[16].y > fkBase.pos[16].y + 0.03f,
			"Right wall tuck pulls right hand gently forward in protective guard");

		// Head stays nearly straight forward despite ~6.6 deg chest yaw (counter-rotation works!).
		const float fwdAxis[3]{ 0.0f, 1.0f, 0.0f };
		float chestFwd[3], headFwd[3];
		Math::QuatRotVec(fkTuck.rot[5], fwdAxis, chestFwd);
		Math::QuatRotVec(fkTuck.rot[8], fwdAxis, headFwd);
		const float chestYawCw = std::atan2(chestFwd[0], chestFwd[1]);
		const float headYawCw = std::atan2(headFwd[0], headFwd[1]);
		Check(chestYawCw > 0.18f, "Chest rotates clockwise (~12.9 deg) pulling right shoulder back");
		Check(std::abs(headYawCw) < std::abs(chestYawCw) * 0.25f,
			"Head counter-rotates cleanly to stay locked straight down the corridor");

		// 2. yieldHeadNeck = true leaves C_Neck, C_Neck1, C_Head local rotations bit-for-bit untouched!
		auto tuckedYield = base;
		CorridorShoulderTuckController::ApplyToPose(tuckedYield, chain, rightTuck, false, /*yieldHeadNeck=*/true);
		for (int idx : chain.head) {
			for (int k = 0; k < 4; ++k) {
				Check(Near(tuckedYield[static_cast<std::size_t>(idx)].rot[k],
				           base[static_cast<std::size_t>(idx)].rot[k], 1e-6f),
					"yieldHeadNeck preserves C_Neck/C_Neck1/C_Head local rotations verbatim");
			}
		}

		// 3. Anti-clipping floor: when wearing a spacesuit with arm already at 7.0 deg (< 7.5 deg suit floor),
		//    inward adduction clamps to 0 deg even at 2.0x ShoulderTuckScale so arms never clip into torso!
		auto tightSuit = MakeNeutralPose(7.0f);
		CorridorTuckState armOnlyTuck{ .tuckLeft = 0.0f, .tuckRight = 1.0f, .torsoYawCwRad = 0.0f, .torsoRollRad = 0.0f };
		CorridorShoulderTuckController::Config cfg2x{};
		cfg2x.strengthScale = 2.0f;
		const float preAbd = MeasureRightAbductDeg(tightSuit);
		CorridorShoulderTuckController::ApplyToPose(tightSuit, chain, armOnlyTuck, /*wearingSpacesuit=*/true, false, cfg2x);
		const float postAbd = MeasureRightAbductDeg(tightSuit);
		Check(postAbd >= preAbd - 0.5f,
			"Spacesuit anti-clip floor prevents inward adduction from pushing arms into torso even at 2.0x scale");

		// 4. Strength scaling: 0.0 cleanly disables; 2.0 scales torso yaw/roll & forward tuck visibly stronger.
		{
			constexpr float dt = 1.0f / 60.0f;
			const auto rays = CorridorShoulderTuckController::BuildWhiskerRays({ 0.0f, 0.0f, 0.0f }, 0.0f, false);
			const CorridorRaySample rightWall{ true, 0.36f, { -1.0f, 0.0f, 0.0f } };

			CorridorShoulderTuckController::Config cfg0{};
			cfg0.strengthScale = 0.0f;
			CorridorShoulderTuckController ctrl0;
			ctrl0.IngestProbeSample(0.00, 0.0f, rays, {}, rightWall, false, cfg0);
			ctrl0.IngestProbeSample(0.09, 0.0f, rays, {}, rightWall, false, cfg0);
			CorridorTuckState st0{};
			for (int i = 0; i < 45; ++i) st0 = ctrl0.Update(dt, 3.0f, false, 1.0f, cfg0);
			Check(!st0.IsNonZero(), "ShoulderTuckScale = 0.0 disables corridor tuck cleanly");

			CorridorShoulderTuckController ctrl1, ctrl2;
			ctrl1.IngestProbeSample(0.00, 0.0f, rays, {}, rightWall, false);
			ctrl1.IngestProbeSample(0.09, 0.0f, rays, {}, rightWall, false);
			ctrl2.IngestProbeSample(0.00, 0.0f, rays, {}, rightWall, false, cfg2x);
			ctrl2.IngestProbeSample(0.09, 0.0f, rays, {}, rightWall, false, cfg2x);
			CorridorTuckState st1{}, st2{};
			for (int i = 0; i < 45; ++i) {
				st1 = ctrl1.Update(dt, 3.0f, false, 1.0f);
				st2 = ctrl2.Update(dt, 3.0f, false, 1.0f, cfg2x);
			}
			Check(st2.torsoYawCwRad > st1.torsoYawCwRad * 1.75f && st2.torsoYawCwRad <= 0.53f,
				"ShoulderTuckScale = 2.0 scales torso yaw strongly within safe anatomical ceiling");
		}

		// All output quaternions remain unit length & finite.
		for (const auto& j : tucked) {
			const float n2 = j.rot[0] * j.rot[0] + j.rot[1] * j.rot[1] + j.rot[2] * j.rot[2] + j.rot[3] * j.rot[3];
			Check(std::isfinite(n2) && Near(n2, 1.0f, 1e-4f), "CorridorShoulderTuck preserves unit quaternions");
		}
	}

	void TestConfigAndPresetPersistence()
	{
		FeelProfile pDefault{};
		Check(pDefault.enableCorridorTuck, "CorridorShoulderTuck defaults to enabled");

		FeelProfile pOff{};
		Check(ParseIniText(
			"[General]\nPreset = Smooth\nCorridorShoulderTuck = false\n"
			"[Tuning]\nShoulderTuckScale = 1.6\nPelvisDynamicsScale = 1.4\n", pOff),
			"ParseIniText parses CorridorShoulderTuck + ShoulderTuckScale + PelvisDynamicsScale");
		Check(pOff.preset == FeelPreset::kSmooth && !pOff.enableCorridorTuck,
			"CorridorShoulderTuck = false applies cleanly alongside Smooth preset");
		Check(Near(pOff.corridorTuck.strengthScale, 1.6f, 1e-3f) &&
		      Near(pOff.pelvisDynamicsScale, 1.4f, 1e-3f),
			"ParseIniText parses [Tuning] ShoulderTuckScale and PelvisDynamicsScale accurately");

		FeelProfile pClamp{};
		Check(ParseIniText("[Tuning]\nShoulderTuckScale = 9.0\nPelvisDynamicsScale = -1.0\n", pClamp),
			"ParseIniText clamps out-of-range ShoulderTuckScale / PelvisDynamicsScale cleanly");
		Check(Near(pClamp.corridorTuck.strengthScale, 2.0f, 1e-4f) &&
		      Near(pClamp.pelvisDynamicsScale, 0.0f, 1e-4f),
			"ShoulderTuckScale and PelvisDynamicsScale clamp strictly to [0.0, 2.0]");

		auto& rt = RuntimeConfig::GetSingleton();
		rt.SetCorridorTuckEnabled(false);
		Check(!rt.Snapshot().enableCorridorTuck, "RuntimeConfig::SetCorridorTuckEnabled(false) takes effect");
		(void)rt.TogglePreset();
		Check(!rt.Snapshot().enableCorridorTuck, "TogglePreset preserves user CorridorShoulderTuck choice");
		rt.SetCorridorTuckEnabled(true);
		Check(rt.Snapshot().enableCorridorTuck, "RuntimeConfig::SetCorridorTuckEnabled(true) restores cleanly");
	}
}

int main()
{
	TestProbeThrottlingAndWhiskerGeometry();
	TestWallFilterAndClutterRejection();
	TestAsymmetricSingleWallAndSymmetricHatchway();
	TestPoseBiomechanicsAntiClipAndHeadYield();
	TestConfigAndPresetPersistence();

	if (g_failures > 0) {
		std::fprintf(stderr, "CorridorTuckTest FAILED (%d failures)\n", g_failures);
		return 1;
	}
	std::printf("CorridorTuckTest PASSED (throttling, wall filter, clutter consensus, asymmetric/hatchway tuck, anti-clip, config)\n");
	return 0;
}
