#include "Animation/AirborneController.h"
#include "Animation/LowerBodyMask.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Animation;
using namespace OSF::Locomotion::Matching;

namespace
{
	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
			++g_failures;
		}
	}

	float QuatAngleErrorRad(const float a_q1[4], const float a_q2[4]) noexcept
	{
		// Exact numerically stable geodesic angle: 2 * atan2(||imag(q1 * conj(q2))||, |real(q1 * conj(q2))|).
		// Avoids catastrophic float32 precision loss of acos(1 - 1 ULP) = 6.9e-4 rad!
		const float invQ2[4]{ -a_q2[0], -a_q2[1], -a_q2[2], a_q2[3] };
		float dq[4]{};
		Math::QuatMul(a_q1, invQ2, dq);
		const float vNorm = std::sqrt(dq[0] * dq[0] + dq[1] * dq[1] + dq[2] * dq[2]);
		return 2.0f * std::atan2(vNorm, std::abs(dq[3]));
	}

	bool Contains(const std::string& a_haystack, const char* a_needle) noexcept
	{
		return a_haystack.find(a_needle) != std::string::npos;
	}

	// Simulates steady capsule movement along world direction (wx, wy) at `speed` m/s
	// while facing `headingRad` (camera-facing strafe), returning populated QueryFeatures.
	QueryFeatures SimulateStrafe(
		TrajectoryPredictor& a_pred,
		float                a_headingRad,
		float                a_moveX,
		float                a_moveY,
		float                a_physSpeed,
		bool                 a_sprint,
		bool                 a_walkMode,
		bool                 a_isCrouch,
		bool                 a_hasNativeSpeed,
		float                a_nativeSpeed,
		int                  a_steps = 20,
		float                a_dt = 1.0f / 60.0f)
	{
		a_pred.Reset();
		const float mag = std::hypot(a_moveX, a_moveY);
		const float nx = (mag > 1e-4f) ? (a_moveX / mag) : 0.0f;
		const float ny = (mag > 1e-4f) ? (a_moveY / mag) : 0.0f;
		const float cosC = std::cos(a_headingRad);
		const float sinC = std::sin(a_headingRad);
		const float vx = (nx * cosC + ny * sinC) * a_physSpeed;
		const float vy = (-nx * sinC + ny * cosC) * a_physSpeed;

		QueryFeatures q{};
		float x = 0.0f;
		float y = 0.0f;
		double t = 0.0;
		for (int i = 0; i < a_steps; ++i) {
			a_pred.UpdateAndPredictStrafe(
				t, x, y, a_headingRad, a_headingRad,
				a_moveX, a_moveY, a_sprint, a_walkMode, q,
				{}, a_isCrouch, a_hasNativeSpeed, a_nativeSpeed);
			x += vx * a_dt;
			y += vy * a_dt;
			t += a_dt;
		}
		return q;
	}

	void TestLowerBodyAimPreservation()
	{
		constexpr std::size_t kJoints = 8;
		const WaistBridgeIndices waist{ .com = 1, .spine0 = 2, .spine1 = 3 };

		// Sweep arbitrary vanilla weapon-aim orientations & aggressive lower-body COM yaw/pitch/roll.
		const float testComYaws[] = { -0.60f, -0.35f, 0.0f, 0.28f, 0.58f };
		const float testComPitches[] = { -0.25f, 0.0f, 0.22f };
		const float testComRolls[] = { -0.18f, 0.16f };

		float maxErr2Bone = 0.0f;
		float maxErr1Bone = 0.0f;
		bool sawFeatherSplit = false;

		for (float comYaw : testComYaws) {
			for (float comPitch : testComPitches) {
				for (float comRoll : testComRolls) {
					std::vector<Math::PoseJoint> live(kJoints);
					std::vector<Math::PoseJoint> disp(kJoints);

					// Vanilla combat aim pose: non-trivial COM blading + Spine pitch + Spine1 twist.
					float qvCom[4], qvSp0[4], qvSp1[4], qTmp[4];
					Math::QuatYawZ(0.24f, qvCom);
					Math::QuatPitchX(0.12f, qTmp);
					Math::QuatMul(qvCom, qTmp, live[1].rot);
					Math::QuatNormalize(live[1].rot);

					Math::QuatYawZ(-0.18f, qvSp0);
					Math::QuatPitchX(-0.08f, qTmp);
					Math::QuatMul(qvSp0, qTmp, live[2].rot);
					Math::QuatNormalize(live[2].rot);

					Math::QuatYawZ(0.11f, qvSp1);
					Math::QuatRollY(0.09f, qTmp);
					Math::QuatMul(qvSp1, qTmp, live[3].rot);
					Math::QuatNormalize(live[3].rot);

					// GASP lower-body COM orientation (e.g., side strafe + OrientationWarping + crouch lean).
					float qgY[4], qgP[4], qgR[4], qgYP[4];
					Math::QuatYawZ(comYaw, qgY);
					Math::QuatPitchX(comPitch, qgP);
					Math::QuatRollY(comRoll, qgR);
					Math::QuatMul(qgY, qgP, qgYP);
					Math::QuatMul(qgYP, qgR, disp[1].rot);
					Math::QuatNormalize(disp[1].rot);

					// Expected vanilla actor-space C_Spine1 orientation = live[1] * live[2] * live[3].
					float qSp0Van[4], qSp1Van[4];
					Math::QuatMul(live[1].rot, live[2].rot, qSp0Van);
					Math::QuatMul(qSp0Van, live[3].rot, qSp1Van);

					// 1. Test 2-bone feathered mode (featherWeight = 0.30).
					ApplyUpperBodyPreservation(disp, live, waist, 0.30f);

					float qSp0Out[4], qSp1Out[4];
					Math::QuatMul(disp[1].rot, disp[2].rot, qSp0Out);
					Math::QuatMul(qSp0Out, disp[3].rot, qSp1Out);
					const float err2 = QuatAngleErrorRad(qSp1Out, qSp1Van);
					maxErr2Bone = std::max(maxErr2Bone, err2);

					// When COM differs significantly from vanilla, verify C_Spine carries ~30% organic twist
					// (neither 0% rigid nor 100% uncompensated).
					const float comDelta = QuatAngleErrorRad(disp[1].rot, live[1].rot);
					if (comDelta > 0.30f) {
						const float sp0Delta = QuatAngleErrorRad(qSp0Out, qSp0Van);
						const float ratio = sp0Delta / comDelta;
						if (ratio > 0.20f && ratio < 0.40f) {
							sawFeatherSplit = true;
						}
					}

					// 2. Test 1-bone fallback mode (spine1 = -1).
					const WaistBridgeIndices waist1{ .com = 1, .spine0 = 2, .spine1 = -1 };
					std::vector<Math::PoseJoint> disp1 = disp;
					ApplyUpperBodyPreservation(disp1, live, waist1, 0.30f);
					float qSp0Out1[4];
					Math::QuatMul(disp1[1].rot, disp1[2].rot, qSp0Out1);
					const float err1 = QuatAngleErrorRad(qSp0Out1, qSp0Van);
					maxErr1Bone = std::max(maxErr1Bone, err1);
				}
			}
		}

		Check(maxErr2Bone < 1e-4f, "2-bone ApplyUpperBodyPreservation preserves exact C_Spine1 aim (< 1e-4 rad)");
		Check(maxErr1Bone < 1e-4f, "1-bone fallback ApplyUpperBodyPreservation preserves exact C_Spine aim (< 1e-4 rad)");
		Check(sawFeatherSplit, "2-bone waist distributes ~30% organic feather twist across C_Spine/C_Spine1");

		// 3. Test UpperBodyReleaseBlender smooth Full-Body -> Combat handoff.
		std::vector<Math::PoseJoint> outgoing(kJoints);
		std::vector<Math::PoseJoint> live(kJoints);
		std::vector<Math::PoseJoint> disp(kJoints);
		Math::QuatYawZ(0.80f, outgoing[2].rot);  // C_Spine
		Math::QuatYawZ(-0.40f, outgoing[3].rot); // C_Spine1
		Math::QuatPitchX(0.90f, outgoing[5].rot);// Upper-body arm/chest bone
		Math::QuatYawZ(0.10f, disp[2].rot);      // Preserved C_Spine target
		Math::QuatYawZ(0.05f, disp[3].rot);      // Preserved C_Spine1 target
		Math::QuatPitchX(-0.20f, live[5].rot);   // Live Starfield weapon-draw pose

		UpperBodyReleaseBlender blender;
		blender.Start(outgoing, 0.12f);
		const std::vector<std::uint16_t> upperIdx{ 4, 5, 6, 7 };

		float qSp0Target[4]{};
		Math::QuatYawZ(0.10f, qSp0Target);
		// Tiny step near t=0 -> should stay close to outgoing full-body pose on both upper body and waist.
		Check(blender.UpdateAndBlend(live, upperIdx, waist, 0.002f, disp), "UpperBodyReleaseBlender active right after start");
		Check(QuatAngleErrorRad(disp[5].rot, outgoing[5].rot) < 0.02f, "UpperBodyReleaseBlender continuous at t~0 (upper)");
		Check(QuatAngleErrorRad(disp[2].rot, outgoing[2].rot) < 0.02f, "UpperBodyReleaseBlender continuous at t~0 (C_Spine)");

		// Finish full 120ms -> hands upper body cleanly to live vanilla and deactivates.
		bool stillActive = true;
		for (int i = 0; i < 10; ++i) {
			Math::QuatYawZ(0.10f, disp[2].rot);
			Math::QuatYawZ(0.05f, disp[3].rot);
			stillActive = blender.UpdateAndBlend(live, upperIdx, waist, 0.016f, disp);
		}
		Check(!stillActive && !blender.IsActive(), "UpperBodyReleaseBlender finishes after 120ms");
		Check(QuatAngleErrorRad(disp[5].rot, live[5].rot) < 1e-4f, "UpperBodyReleaseBlender lands on live vanilla pose");
		Check(QuatAngleErrorRad(disp[2].rot, qSp0Target) < 1e-4f, "Waist bridge preserved after release completes");

		std::printf("  [OK] LowerBodyMask aim preservation (maxErr2Bone=%.2e rad, maxErr1Bone=%.2e rad)\n",
			maxErr2Bone, maxErr1Bone);
	}

	void TestCombatDatabaseAndMatcher()
	{
		const std::filesystem::path mmdbPath = std::filesystem::path("assets") / "gasp_combat" / "combat.mmdb";
		MotionDatabase db;
		std::string err;
		const bool loaded = db.LoadFromFile(mmdbPath, err);
		Check(loaded, "Load assets/gasp_combat/combat.mmdb");
		if (!loaded) {
			std::fprintf(stderr, "  error: %s\n", err.c_str());
			return;
		}

		std::size_t nIdle = 0, nStandTurn = 0, nStandTurnL = 0, nStandTurnR = 0, nCrouchTurn = 0;
		std::size_t nWalkLoop = 0, nRunLoop = 0, nSprintLoop = 0, nCrouchLoop = 0;
		std::size_t nPivot = 0, nStop = 0, nStart = 0, nJump = 0, nStance = 0;
		for (const auto& c : db.clips) {
			if (c.gait == ClipGait::kIdle) ++nIdle;
			if (c.isStandTurn) {
				++nStandTurn;
				if (c.turnDir == -1) ++nStandTurnL;
				if (c.turnDir == 1) ++nStandTurnR;
				if (c.isCrouch) ++nCrouchTurn;
			}
			if (c.isLoop && c.gait == ClipGait::kWalk) ++nWalkLoop;
			if (c.isLoop && c.gait == ClipGait::kRunLoop) ++nRunLoop;
			if (c.isLoop && c.gait == ClipGait::kSprint) ++nSprintLoop;
			if (c.isLoop && c.gait == ClipGait::kCrouch) ++nCrouchLoop;
			if (c.isPivot) ++nPivot;
			if (c.isStop) ++nStop;
			if (c.isStart) ++nStart;
			if (c.isJump) ++nJump;
			if (c.isStanceTransition) ++nStance;
		}

		Check(db.clips.size() >= 200, "combat.mmdb has full 8-way combat clip set (>= 200 clips)");
		Check(nIdle == 2, "combat.mmdb has Stand + Crouch Idle loops");
		Check(nStandTurn == 12 && nStandTurnL == 6 && nStandTurnR == 6 && nCrouchTurn == 4,
			"combat.mmdb parses Stand_Turn + Crouch_Idle_Turn with exact L/R turnDir");
		Check(nWalkLoop == 10 && nRunLoop == 10 && nCrouchLoop == 10 && nSprintLoop == 3,
			"combat.mmdb has 10-way Walk/Run/Crouch loops + 3-way Sprint loops");
		Check(nPivot >= 40 && nStop >= 54 && nStart >= 54, "combat.mmdb has full 8-way Pivots, Stops, and Starts");
		Check(nJump == 29 && nStance == 2, "combat.mmdb has 29 Jump/Fall/Land clips and 2 Stance transitions");

		// Verify AirborneController configures cleanly on combat.mmdb.
		AirborneController air;
		air.Configure(db);
		Check(air.JumpClipCount() == 29, "AirborneController binds all 29 M_Neutral jump clips");

		// 1. Test ALL 8 Hipfire Run Strafe directions (including rotated camera heading invariance!).
		struct DirCase {
			const char* label;
			float       mx;
			float       my;
			float       speed;
			const char* expectedA;
			const char* expectedB;
		};
		const DirCase runDirs[] = {
			{ "F",   0.0f,  1.0f, 4.6f, "_Loop_F",  nullptr },
			{ "FL", -0.71f, 0.71f, 4.6f, "_Loop_FL", nullptr },
			{ "FR",  0.71f, 0.71f, 4.6f, "_Loop_FR", nullptr },
			{ "L",  -1.0f,  0.0f, 3.4f, "_Loop_LL", "_Loop_LR" },
			{ "R",   1.0f,  0.0f, 3.4f, "_Loop_RL", "_Loop_RR" },
			{ "B",   0.0f, -1.0f, 2.9f, "_Loop_B",  nullptr },
			{ "BL", -0.71f,-0.71f, 2.9f, "_Loop_BL", nullptr },
			{ "BR",  0.71f,-0.71f, 2.9f, "_Loop_BR", nullptr },
		};

		TrajectoryPredictor pred;
		for (float heading : { 0.0f, 1.35f }) {
			for (const auto& dc : runDirs) {
				const auto q = SimulateStrafe(pred, heading, dc.mx, dc.my, dc.speed,
					/*sprint=*/false, /*walk=*/false, /*crouch=*/false,
					/*hasNativeSpd=*/true, dc.speed);
				const auto res = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
				const auto& name = db.clips[res.clipIndex].name;
				const bool okRun = Contains(name, "Run_") &&
					(Contains(name, dc.expectedA) || (dc.expectedB && Contains(name, dc.expectedB)));
				if (!okRun) {
					std::fprintf(stderr, "  Run %s (H=%.2f) picked unexpected clip '%s'\n", dc.label, heading, name.c_str());
				}
				Check(okRun, "8-way Hipfire Run strafe selects matching directional Run_Loop");
			}
		}

		// 2. Test 8-way Walk / ADS Strafe (triggered via Starfield live nativeSpeed <= 2.45 m/s!).
		const DirCase adsDirs[] = {
			{ "F",   0.0f,  1.0f, 1.85f, "_Loop_F",  nullptr },
			{ "FL", -0.71f, 0.71f, 1.85f, "_Loop_FL", nullptr },
			{ "FR",  0.71f, 0.71f, 1.85f, "_Loop_FR", nullptr },
			{ "L",  -1.0f,  0.0f, 1.70f, "_Loop_LL", "_Loop_LR" },
			{ "R",   1.0f,  0.0f, 1.70f, "_Loop_RL", "_Loop_RR" },
			{ "B",   0.0f, -1.0f, 1.50f, "_Loop_B",  nullptr },
			{ "BL", -0.71f,-0.71f, 1.50f, "_Loop_BL", nullptr },
			{ "BR",  0.71f,-0.71f, 1.50f, "_Loop_BR", nullptr },
		};
		for (const auto& dc : adsDirs) {
			const auto q = SimulateStrafe(pred, 0.0f, dc.mx, dc.my, dc.speed,
				/*sprint=*/false, /*walk=*/false, /*crouch=*/false,
				/*hasNativeSpd=*/true, dc.speed);
			const auto res = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			const bool okWalk = Contains(name, "Walk_") &&
				(Contains(name, dc.expectedA) || (dc.expectedB && Contains(name, dc.expectedB)));
			if (!okWalk) {
				std::fprintf(stderr, "  ADS/Walk %s picked unexpected clip '%s'\n", dc.label, name.c_str());
			}
			Check(okWalk, "8-way ADS/Walk strafe selects matching directional Walk_Loop via nativeSpeed");
		}

		// 3. Test 8-way Crouch / Sneak Strafe.
		for (const auto& dc : adsDirs) {
			const auto q = SimulateStrafe(pred, 0.0f, dc.mx, dc.my, dc.speed + 0.15f,
				/*sprint=*/false, /*walk=*/false, /*crouch=*/true,
				/*hasNativeSpd=*/true, dc.speed + 0.15f);
			const auto res = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			const auto& name = db.clips[res.clipIndex].name;
			const bool okCrouch = Contains(name, "Crouch_") &&
				(Contains(name, dc.expectedA) || (dc.expectedB && Contains(name, dc.expectedB)));
			if (!okCrouch) {
				std::fprintf(stderr, "  Crouch %s picked unexpected clip '%s'\n", dc.label, name.c_str());
			}
			Check(okCrouch, "8-way Crouch strafe selects matching directional Crouch_Loop");
		}

		// 4. Test Weapon-Drawn Sprint (forward/diag) + sideways Shift fallback to Run.
		{
			const auto qSprF = SimulateStrafe(pred, 0.0f, 0.0f, 1.0f, 6.2f, true, false, false, true, 6.4f);
			const auto rSprF = MotionMatcher::SearchStrafe(db, qSprF, -1, 0, true);
			Check(Contains(db.clips[rSprF.clipIndex].name, "Sprint_Loop_F"), "Combat Sprint F selects Sprint_Loop_F");

			const auto qSprFR = SimulateStrafe(pred, 0.0f, 0.71f, 0.71f, 6.2f, true, false, false, true, 6.4f);
			const auto rSprFR = MotionMatcher::SearchStrafe(db, qSprFR, -1, 0, true);
			Check(Contains(db.clips[rSprFR.clipIndex].name, "Sprint_Loop_FR"), "Combat Sprint FR selects Sprint_Loop_FR");

			const auto qSprL = SimulateStrafe(pred, 0.0f, -1.0f, 0.0f, 3.4f, true, false, false, true, 3.6f);
			const auto rSprL = MotionMatcher::SearchStrafe(db, qSprL, -1, 0, true);
			const auto& nSprL = db.clips[rSprL.clipIndex].name;
			Check(Contains(nSprL, "Run_Loop_LL") || Contains(nSprL, "Run_Loop_LR"),
				"Holding Shift while strafing pure left cleanly falls back to Run_Loop_LL/LR");
		}

		// 5. Test Strafe Pivots (A -> D and W -> S) + mid-pivot cancellation on double flip!
		{
			// Build left velocity (-X at 3.5 m/s), then slam D (+X).
			pred.Reset();
			QueryFeatures q{};
			float x = 0.0f;
			double t = 0.0;
			constexpr float dt = 1.0f / 60.0f;
			for (int i = 0; i < 20; ++i) {
				pred.UpdateAndPredictStrafe(t, x, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, false, false, q, {}, false, true, 3.6f);
				x -= 3.5f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe(t, x, 0.0f, 0.0f, 0.0f, +1.0f, 0.0f, false, false, q, {}, false, true, 3.6f);
			Check(q.strafeReversal, "A -> D strafe flip sets strafeReversal");
			const auto rPivLR = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			const auto& pivName = db.clips[rPivLR.clipIndex].name;
			Check(db.clips[rPivLR.clipIndex].isPivot && Contains(pivName, "Pivot_LL_RL"),
				"A -> D flip selects M_Neutral_Run_Pivot_LL_RL_*");

			// While committed in Pivot_LL_RL holding D, stay in Pivot_LL_RL (no variant thrashing).
			const auto rHold = MotionMatcher::SearchStrafe(db, q, rPivLR.clipIndex, rPivLR.localFrame + 2, false);
			Check(rHold.clipIndex == rPivLR.clipIndex, "Active Pivot_LL_RL holds commitment while holding D");

			// Build forward velocity (+Y at 4.8 m/s), then slam S (-Y).
			pred.Reset();
			float y = 0.0f;
			t = 0.0;
			for (int i = 0; i < 20; ++i) {
				pred.UpdateAndPredictStrafe(t, 0.0f, y, 0.0f, 0.0f, 0.0f, +1.0f, false, false, q, {}, false, true, 4.8f);
				y += 4.8f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe(t, 0.0f, y, 0.0f, 0.0f, 0.0f, -1.0f, false, false, q, {}, false, true, 3.1f);
			Check(q.strafeReversal, "W -> S strafe flip sets strafeReversal");
			const auto rPivFB = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rPivFB.clipIndex].isPivot && Contains(db.clips[rPivFB.clipIndex].name, "Pivot_F_B"),
				"W -> S flip selects M_Neutral_Run_Pivot_F_B_*");
		}

		// 6. Test 8-Way Directional Stops & Standstill Starts.
		{
			// Stop while strafing left (-X at 3.4 m/s) -> Run_Stop_LL!
			pred.Reset();
			QueryFeatures q{};
			float x = 0.0f;
			double t = 0.0;
			constexpr float dt = 1.0f / 60.0f;
			for (int i = 0; i < 18; ++i) {
				pred.UpdateAndPredictStrafe(t, x, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, false, false, q, {}, false, true, 3.5f);
				x -= 3.4f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe(t, x, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false, q, {}, false, true, 0.0f);
			const auto rStopL = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rStopL.clipIndex].isStop && Contains(db.clips[rStopL.clipIndex].name, "Run_Stop_LL"),
				"Releasing A while strafing left selects Run_Stop_LL_*");

			// Stop while backpedaling (-Y at 2.9 m/s) -> Run_Stop_B!
			pred.Reset();
			float y = 0.0f;
			t = 0.0;
			for (int i = 0; i < 18; ++i) {
				pred.UpdateAndPredictStrafe(t, 0.0f, y, 0.0f, 0.0f, 0.0f, -1.0f, false, false, q, {}, false, true, 3.0f);
				y -= 2.9f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe(t, 0.0f, y, 0.0f, 0.0f, 0.0f, 0.0f, false, false, q, {}, false, true, 0.0f);
			const auto rStopB = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rStopB.clipIndex].isStop && Contains(db.clips[rStopB.clipIndex].name, "Run_Stop_B"),
				"Releasing S while backpedaling selects Run_Stop_B_*");

			// Standstill launch into left strafe -> Run_Start_LL!
			pred.Reset();
			t = 0.0;
			for (int i = 0; i < 6; ++i) {
				pred.UpdateAndPredictStrafe(t, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, false, false, q, {}, false, true, 3.5f);
				t += dt;
			}
			const auto rStartL = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rStartL.clipIndex].isStart && Contains(db.clips[rStartL.clipIndex].name, "Run_Start_LL"),
				"Standstill launch pressing A selects Run_Start_LL_*");
		}

		// 7. Test Stationary Turn-In-Place (Stand & Crouch, Left & Right).
		{
			auto runTurnTest = [&](float a_yawRateCw, bool a_crouch, std::int8_t a_expectDir, const char* a_label) {
				pred.Reset();
				QueryFeatures q{};
				float h = 0.0f;
				double t = 0.0;
				constexpr float dt = 1.0f / 60.0f;
				for (int i = 0; i < 15; ++i) {
					pred.UpdateAndPredictStrafe(t, 0.0f, 0.0f, h, h, 0.0f, 0.0f, false, false, q, {}, a_crouch, true, 0.0f);
					h += a_yawRateCw * dt;
					t += dt;
				}
				const auto r = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
				const auto& c = db.clips[r.clipIndex];
				const bool ok = c.isStandTurn && (c.isCrouch == a_crouch) && (c.turnDir == a_expectDir);
				if (!ok) {
					std::fprintf(stderr, "  TurnInPlace %s picked unexpected '%s' (standTurn=%d, dir=%d)\n",
						a_label, c.name.c_str(), c.isStandTurn ? 1 : 0, c.turnDir);
				}
				Check(ok, a_label);
			};
			runTurnTest(+2.4f, false, +1, "Stationary CW camera turn selects Stand_Turn_*_R");
			runTurnTest(-2.4f, false, -1, "Stationary CCW camera turn selects Stand_Turn_*_L");
			runTurnTest(-2.4f, true,  -1, "Stationary Crouch CCW turn selects Crouch_Idle_Turn_*_L");
		}

		std::printf("  [OK] combat.mmdb 8-way strafe matching (%zu clips, %zu frames)\n",
			db.clips.size(), db.frames.size());
	}
}

int main()
{
	std::printf("Running OSF Locomotion Combat Strafe & Lower-Body Mask tests...\n");
	TestLowerBodyAimPreservation();
	TestCombatDatabaseAndMatcher();
	if (g_failures > 0) {
		std::fprintf(stderr, "CombatStrafeTest FAILED (%d failure(s))\n", g_failures);
		return 1;
	}
	std::printf("ALL CombatStrafeTest PASSED!\n");
	return 0;
}
