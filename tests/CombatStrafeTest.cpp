#include "Animation/AirborneController.h"
#include "Animation/LowerBodyMask.h"
#include "Animation/PoseWarping.h"
#include "Animation/ResolvedBank.h"
#include "Animation/WeaponCarry.h"
#include "Config/LocomotionConfig.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Matching/TrajectoryPredictor.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <numeric>
#include <filesystem>
#include <string>
#include <vector>

using namespace OSF::Locomotion;
using namespace OSF::Locomotion::Animation;
using namespace OSF::Locomotion::Matching;

namespace
{
	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	float QuatAngleErrorRad(const float q1[4], const float q2[4]) noexcept
	{
		// Exact numerically stable geodesic angle: 2 * atan2(||imag(q1 * conj(q2))||, |real(q1 * conj(q2))|).
		// Avoids catastrophic float32 precision loss of acos(1 - 1 ULP) = 6.9e-4 rad!
		const float invQ2[4]{ -q2[0], -q2[1], -q2[2], q2[3] };
		float dq[4]{};
		Math::QuatMul(q1, invQ2, dq);
		const float vNorm = std::sqrt(dq[0] * dq[0] + dq[1] * dq[1] + dq[2] * dq[2]);
		return 2.0f * std::atan2(vNorm, std::abs(dq[3]));
	}

	bool Contains(const std::string& haystack, const char* needle) noexcept
	{
		return haystack.find(needle) != std::string::npos;
	}

	// The driver measures clip speeds from the loaded bank before every strafe update.
	TrajectoryPredictor::Config WithCombatSpeeds(TrajectoryPredictor::Config config = {})
	{
		static const auto speeds = [] {
			MotionDatabase db;
			std::string err;
			Check(db.LoadFromFile("assets/gasp_combat/combat.mmdb", err), "Load the combat clip speeds");
			ResolvedBank bank;
			bank.BindBase(BankKind::Combat, std::move(db), {});
			return bank.ClipSpeeds();
		}();
		config.walkClipSpeedMps = speeds.walk;
		config.jogClipSpeedMps = speeds.jog;
		config.sprintClipSpeedMps = speeds.sprint;
		return config;
	}

	// Simulates steady capsule movement along world direction (wx, wy) at `speed` m/s
	// while facing `headingRad` (camera-facing strafe), returning populated QueryFeatures.
	QueryFeatures SimulateStrafe(
		TrajectoryPredictor& pred,
		float                headingRad,
		float                moveX,
		float                moveY,
		float                physSpeed,
		bool                 sprint,
		bool                 walkMode,
		bool                 isCrouch,
		bool                 hasNativeSpeed,
		float                nativeSpeed,
		int                  steps = 20,
		float                dt = 1.0f / 60.0f)
	{
		pred.Reset();
		const float mag = std::hypot(moveX, moveY);
		const float nx = (mag > 1e-4f) ? (moveX / mag) : 0.0f;
		const float ny = (mag > 1e-4f) ? (moveY / mag) : 0.0f;
		const float cosC = std::cos(headingRad);
		const float sinC = std::sin(headingRad);
		const float vx = (nx * cosC + ny * sinC) * physSpeed;
		const float vy = (-nx * sinC + ny * cosC) * physSpeed;

		QueryFeatures q{};
		float x = 0.0f;
		float y = 0.0f;
		double t = 0.0;
		for (int i = 0; i < steps; ++i) {
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .capY = y, .headingRad = headingRad,
				.camYawRad = headingRad, .moveX = moveX, .moveY = moveY, .sprintHeld = sprint, .walkMode = walkMode,
				.isCrouching = isCrouch, .hasNativeSpeed = hasNativeSpeed, .nativeSpeedMps = nativeSpeed }, q, WithCombatSpeeds());
			x += vx * dt;
			y += vy * dt;
			t += dt;
		}
		return q;
	}

	void TestLowerBodyAimPreservation()
	{
		constexpr std::size_t kJoints = 8;
		const WaistBridgeIndices waist{ .com = 1, .hips = 4, .spine0 = 2, .spine1 = 3 };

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

					// Vanilla bladed hips vs diagonal GASP strafe hips (+45 deg yaw delta!).
					Math::QuatYawZ(-0.15f, live[4].rot);
					Math::QuatYawZ(+0.65f, disp[4].rot);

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
					const WaistBridgeIndices waist1{ .com = 1, .hips = 4, .spine0 = 2, .spine1 = -1 };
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

		// 2b. Test 4-bone full anatomical spine bridge (C_Spine -> C_Spine1 -> C_Spine2 -> C_Chest + C_Waist):
		//     Must spread a 48-deg pelvis turn in 4 equal 12-deg quartiles across all 4 vertebrae
		//     (eliminating waist/spacesuit mesh stretching!) while keeping 0.000 deg aim error at C_Chest!
		{
			std::vector<Math::PoseJoint> live4(10), disp4(10);
			const WaistBridgeIndices waist4{
				.com = 1, .hips = 2, .waist = 3, .spine0 = 4, .spine1 = 5, .spine2 = 6, .chest = 7
			};
			// Non-trivial vanilla combat upper-body aim pose across all 4 spine bones.
			Math::QuatYawZ(0.15f, live4[1].rot);
			Math::QuatPitchX(0.08f, live4[4].rot);
			Math::QuatPitchX(0.05f, live4[5].rot);
			Math::QuatYawZ(-0.10f, live4[6].rot);
			Math::QuatRollY(0.07f, live4[7].rot);
			// GASP lower body rotated -48 deg CW (+0.84 rad CCW) from vanilla pelvis!
			Math::QuatYawZ(0.15f + 0.84f, disp4[1].rot);
			float qSp0V[4], qSp1V[4], qSp2V[4], qChV[4];
			Math::QuatMul(live4[1].rot, live4[4].rot, qSp0V);
			Math::QuatMul(qSp0V, live4[5].rot, qSp1V);
			Math::QuatMul(qSp1V, live4[6].rot, qSp2V);
			Math::QuatMul(qSp2V, live4[7].rot, qChV);

			ApplyUpperBodyPreservation(disp4, live4, waist4, 0.30f);

			float qSp0O[4], qSp1O[4], qSp2O[4], qChO[4];
			Math::QuatMul(disp4[1].rot, disp4[4].rot, qSp0O);
			Math::QuatMul(qSp0O, disp4[5].rot, qSp1O);
			Math::QuatMul(qSp1O, disp4[6].rot, qSp2O);
			Math::QuatMul(qSp2O, disp4[7].rot, qChO);
			const float err4 = QuatAngleErrorRad(qChO, qChV);
			const float t0 = SignedTwistZRad(qSp0O, qSp0V);  // ~75% of 0.84 = 0.63 rad
			const float t1 = SignedTwistZRad(qSp1O, qSp1V);  // ~50% of 0.84 = 0.42 rad
			const float t2 = SignedTwistZRad(qSp2O, qSp2V);  // ~25% of 0.84 = 0.21 rad
			const float t3 = SignedTwistZRad(qChO, qChV);    //   0%         = 0.00 rad
			const float maxStep = std::max({ std::abs(0.84f - t0), std::abs(t0 - t1), std::abs(t1 - t2), std::abs(t2 - t3) });
			Check(err4 < 1e-4f, "4-bone ApplyUpperBodyPreservation preserves exact 0.000 deg aim at C_Chest (< 1e-4 rad)");
			Check(maxStep <= 0.24f, "4-bone spine splits 48-deg turn into <= 13.7 deg per vertebra (zero belt shear!)");
		}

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
		blender.StartReacquire(outgoing);
		blender.BindSkeleton(outgoing.size());
		Check(!blender.IsActive(), "Skeleton binding cancels an outstanding return");
		blender.Start({});
		Check(!blender.IsActive(), "Reserved space is not a valid outgoing pose");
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

		// 4. Test UpperBodyReleaseBlender::StartReacquire smooth Vanilla Cast -> GASP Full-Body return
		//    (leaves lower-body joints 0..1 completely untouched while blending upper-body & waist).
		std::vector<Math::PoseJoint> castOutgoing(kJoints);
		std::vector<Math::PoseJoint> gaspTarget(kJoints);
		Math::QuatYawZ(-0.65f, castOutgoing[2].rot);   // Vanilla cast C_Spine
		Math::QuatPitchX(-0.95f, castOutgoing[5].rot); // Raised left casting arm
		Math::QuatYawZ(0.42f, gaspTarget[0].rot);      // Lower-body COM/hips (must stay untouched!)
		Math::QuatYawZ(0.20f, gaspTarget[2].rot);      // GASP C_Spine target
		Math::QuatPitchX(0.35f, gaspTarget[5].rot);    // GASP relaxed arm swing target
		float qLowerOrig[4]{};
		for (int k = 0; k < 4; ++k) qLowerOrig[k] = gaspTarget[0].rot[k];

		blender.StartReacquire(castOutgoing, 0.16f);
		Check(blender.IsActive() && blender.IsReacquiring() && !blender.IsReleasing(),
			"UpperBodyReleaseBlender::StartReacquire enters Reacquire mode");

		auto reacqDisp = gaspTarget;
		Check(blender.UpdateReacquire(upperIdx, waist, 0.002f, reacqDisp),
			"UpperBodyReacquire active right after start");
		Check(QuatAngleErrorRad(reacqDisp[5].rot, castOutgoing[5].rot) < 0.02f,
			"UpperBodyReacquire continuous at t~0 (upper body starts on live cast pose)");
		Check(QuatAngleErrorRad(reacqDisp[2].rot, castOutgoing[2].rot) < 0.02f,
			"UpperBodyReacquire continuous at t~0 (waist starts on live cast pose)");
		Check(QuatAngleErrorRad(reacqDisp[0].rot, qLowerOrig) < 1e-6f,
			"UpperBodyReacquire never modifies lower-body bones");

		bool reacqActive = true;
		for (int i = 0; i < 12; ++i) {
			reacqDisp = gaspTarget;
			reacqActive = blender.UpdateReacquire(upperIdx, waist, 0.016f, reacqDisp);
		}
		Check(!reacqActive && !blender.IsActive() && !blender.IsReacquiring(),
			"UpperBodyReacquire finishes cleanly after 160ms");
		Check(QuatAngleErrorRad(reacqDisp[5].rot, gaspTarget[5].rot) < 1e-4f,
			"UpperBodyReacquire lands exactly on GASP full-body target");
		Check(QuatAngleErrorRad(reacqDisp[0].rot, qLowerOrig) < 1e-6f,
			"Lower-body bones remain 100% untouched after reacquire completes");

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
		std::size_t nWalkLoop = 0, nRunLoop = 0, nSprintLoop = 0, nCrouchLoop = 0, nBackwardSideLoops = 0;
		std::size_t nPivot = 0, nBoxCut = 0, nStop = 0, nStart = 0, nMicroStep = 0, nJump = 0, nStance = 0, nGaitTrans = 0;
		for (const auto& c : db.clips) {
			if (c.gait == ClipGait::kIdle) ++nIdle;
			if (c.isStandTurn) {
				++nStandTurn;
				if (c.turnDir == -1) ++nStandTurnL;
				if (c.turnDir == 1) ++nStandTurnR;
				if (c.isCrouch) ++nCrouchTurn;
				Check(c.standTurnSettleFrame >= 16 && c.standTurnSettleFrame <= 36,
					"StandTurn/CrouchTurn precomputed settle frame covers both foot steps");
				const auto& sf = db.frames[c.startFrameIndex + c.standTurnSettleFrame];
				Check(sf.contactL >= 0.5f && sf.contactR >= 0.5f && std::abs(sf.rootYawRate) < 0.175f,
					"StandTurn/CrouchTurn has both feet replanted and zero yaw rate at standTurnSettleFrame");
			}
			if (c.isLoop && c.gait == ClipGait::kWalk) ++nWalkLoop;
			if (c.isLoop && c.gait == ClipGait::kRunLoop) ++nRunLoop;
			if (c.isLoop && c.gait == ClipGait::kSprint) ++nSprintLoop;
			if (c.isLoop && c.gait == ClipGait::kCrouch) ++nCrouchLoop;
			if (c.isLoop && (Contains(c.name, "_Loop_LR") || Contains(c.name, "_Loop_RR"))) ++nBackwardSideLoops;
			if (c.isPivot) ++nPivot;
			if (c.isBoxCut) ++nBoxCut;
			if (c.isStop) ++nStop;
			if (c.isStart) ++nStart;
			if (c.isMicroStep) {
				++nMicroStep;
				Check(c.microStepSettleFrame >= 16u && c.microStepSettleFrame <= 28u && c.microStepSettleFrame < c.frameCount,
					"Avoidance 0.6m micro-step has valid first-plant precomputed settle frame");
				Check(c.microStepZeroSpeedFrame >= 10u && c.microStepZeroSpeedFrame <= c.microStepSettleFrame,
					"Avoidance 0.6m micro-step has valid precomputed zero-speed frame");
				const auto& msf = db.frames[c.startFrameIndex + c.microStepSettleFrame];
				Check(msf.contactL >= 0.5f && msf.contactR >= 0.5f && msf.rootSpeedXY <= 0.12f,
					"Avoidance 0.6m micro-step has both feet replanted and zero speed at microStepSettleFrame");
			}
			if (c.isJump) ++nJump;
			if (c.isStanceTransition) ++nStance;
			if (c.isTransition && !c.isStanceTransition) ++nGaitTrans;
		}

		Check(db.clips.size() >= 270, "combat.mmdb has full UE 5.8-aligned combat clip set (>= 270 clips)");
		Check(nIdle == 2, "combat.mmdb has Stand + Crouch Idle loops");
		Check(nStandTurn == 16 && nStandTurnL == 8 && nStandTurnR == 8 && nCrouchTurn == 8,
			"combat.mmdb parses all 16 Stand_Turn + Crouch_Idle_Turn (045/090/135/180 L/R)");
		Check(nWalkLoop == 8 && nRunLoop == 8 && nCrouchLoop == 8 && nSprintLoop == 3,
			"combat.mmdb has clean 8-way forward-hip Walk/Run/Crouch loops + 3-way Sprint loops");
		Check(nBackwardSideLoops == 0, "combat.mmdb excludes backward-twisted LR/RR side loops (UE 5.8 Sparse parity)");
		Check(nPivot >= 48 && nBoxCut == 48 && nStop >= 54 && nStart >= 54 && nMicroStep == 8,
			"combat.mmdb has full 8-way Stand/Walk/Crouch 180-deg Pivots (48), 48 90-deg Box cuts, Stops, Starts, and 8 Avoidance 0.6m micro-steps");
		Check(nJump == 31 && nStance == 2 && nGaitTrans == 8,
			"combat.mmdb has 29 Jump clips, 2 slides, 2 Stance transitions, and 8 Walk<->Run<->Sprint transitions");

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

		// A slow authoritative strafe must still feed the history used
		// immediately on acceleration, collision or loss of the velocity source.
		for (const float speed : { 1.49f, 1.50f, 1.51f }) {
			TrajectoryPredictor history;
			QueryFeatures q{};
			const auto config = WithCombatSpeeds();
			for (int i = 0; i <= 24; ++i) {
				history.UpdateHistoryStrafe({ .timeSec = i / 120.0, .moveX = 1.f,
					.hasAuthVel = true, .authVelX = speed }, q, config);
			}
			Check(history.SmoothedVelX() == (speed > 1.5f ? 0.5f * speed : speed),
				"Stationary capsule uses the strict collision speed threshold");
			history.UpdateHistoryStrafe({ .timeSec = 25 / 120.0, .capX = 0.02f }, q, config);
			Check(std::abs(history.SmoothedVelX() - 0.02f / config.velWindowSec) < 1e-5f,
				"Strafe retains displacement history when authoritative velocity vanishes");
		}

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

		// First-person pose: starting, reversing and stopping go straight between loops.
		{
			pred.Reset();
			QueryFeatures q{};
			constexpr float dt = 1.0f / 60.0f;
			const auto idle = std::ranges::find(db.clips, "M_Neutral_Stand_Idle_Loop", &ClipEntry::name);
			Check(idle != db.clips.end(), "Strafe bank has a standing idle");
			auto  current = static_cast<std::int32_t>(idle - db.clips.begin());
			float y = 0.0f;
			float speed = 0.0f;
			bool  ranForward = false, ranBack = false, loops = true;
			std::string settled;
			for (int i = 0; i < 180; ++i) {
				const float move = i < 60 ? 1.0f : (i < 120 ? -1.0f : 0.0f);
				speed += std::clamp(move * 3.8f - speed, -12.0f * dt, 12.0f * dt);
				y += speed * dt;
				pred.UpdateAndPredictStrafe({ .timeSec = i * dt, .capY = y, .moveY = move, .hasNativeSpeed = true,
					.nativeSpeedMps = 3.8f }, q, WithCombatSpeeds());
				q.loopsOnly = true;
				const auto match = MotionMatcher::SearchStrafe(db, q, current, 0, true);
				current = match.clipIndex;
				const auto& clip = db.clips[match.clipIndex];
				loops = loops && clip.isLoop;
				ranForward = ranForward || (i < 15 && clip.name == "M_Neutral_Run_Loop_F");
				ranBack = ranBack || (i >= 60 && i < 90 && clip.name == "M_Neutral_Run_Loop_B");
				if (i == 135) settled = clip.name;
			}
			Check(loops, "First-person pose never leaves the loops");
			Check(ranForward && ranBack, "First-person pose reaches the run loop from rest and through a reversal");
			Check(settled == "M_Neutral_Stand_Idle_Loop", "First-person pose returns to idle without a stop clip");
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
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .moveX = -1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 3.6f }, q, WithCombatSpeeds());
				x -= 3.5f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .moveX = +1.0f, .hasNativeSpeed = true,
				.nativeSpeedMps = 3.6f }, q, WithCombatSpeeds());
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
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .moveY = +1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 4.8f }, q, WithCombatSpeeds());
				y += 4.8f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .moveY = -1.0f, .hasNativeSpeed = true,
				.nativeSpeedMps = 3.1f }, q, WithCombatSpeeds());
			Check(q.strafeReversal, "W -> S strafe flip sets strafeReversal");
			const auto rPivFB = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rPivFB.clipIndex].isPivot && Contains(db.clips[rPivFB.clipIndex].name, "Pivot_F_B"),
				"W -> S flip selects M_Neutral_Run_Pivot_F_B_*");

			// Diagonal Crouch Pivot (FL -> BR, i.e., W+A -> S+D while sneaking)!
			pred.Reset();
			float cx = 0.0f, cy = 0.0f;
			t = 0.0;
			for (int i = 0; i < 20; ++i) {
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = cx, .capY = cy, .moveX = -0.71f, .moveY = +0.71f,
					.isCrouching = true, .hasNativeSpeed = true, .nativeSpeedMps = 2.0f }, q, WithCombatSpeeds());
				cx -= 0.71f * 2.0f * dt;
				cy += 0.71f * 2.0f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = cx, .capY = cy, .moveX = +0.71f, .moveY = -0.71f,
				.isCrouching = true, .hasNativeSpeed = true, .nativeSpeedMps = 1.8f }, q, WithCombatSpeeds());
			Check(q.strafeReversal, "Crouch FL -> BR diagonal flip sets strafeReversal");
			const auto rCrouchDiag = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rCrouchDiag.clipIndex].isPivot && db.clips[rCrouchDiag.clipIndex].isCrouch &&
			          Contains(db.clips[rCrouchDiag.clipIndex].name, "Crouch_Pivot_FL_BR"),
				"Crouch FL -> BR diagonal reversal selects M_Neutral_Crouch_Pivot_FL_BR_*");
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
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .moveX = -1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 3.5f }, q, WithCombatSpeeds());
				x -= 3.4f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .hasNativeSpeed = true }, q, WithCombatSpeeds());
			const auto rStopL = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rStopL.clipIndex].isStop && Contains(db.clips[rStopL.clipIndex].name, "Run_Stop_LL"),
				"Releasing A while strafing left selects Run_Stop_LL_*");

			// Stop while backpedaling (-Y at 2.9 m/s) -> Run_Stop_B!
			pred.Reset();
			float y = 0.0f;
			t = 0.0;
			for (int i = 0; i < 18; ++i) {
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .moveY = -1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 3.0f }, q, WithCombatSpeeds());
				y -= 2.9f * dt;
				t += dt;
			}
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .hasNativeSpeed = true }, q, WithCombatSpeeds());
			const auto rStopB = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rStopB.clipIndex].isStop && Contains(db.clips[rStopB.clipIndex].name, "Run_Stop_B"),
				"Releasing S while backpedaling selects Run_Stop_B_*");

			// Standstill launch into left strafe -> Run_Start_LL!
			pred.Reset();
			t = 0.0;
			for (int i = 0; i < 6; ++i) {
				pred.UpdateAndPredictStrafe({ .timeSec = t, .moveX = -1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 3.5f }, q, WithCombatSpeeds());
				t += dt;
			}
			const auto rStartL = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(db.clips[rStartL.clipIndex].isStart && Contains(db.clips[rStartL.clipIndex].name, "Run_Start_LL"),
				"Standstill launch pressing A selects Run_Start_LL_*");
		}

		// 7. Test 90-Deg Strafe Box Cuts (W->A, A->W, W->D, S->A) matching UE 5.8 PSD_Sparse_*_Pivots.
		{
			auto runBoxCutTest = [&](float oldMx, float oldMy, float spd, float newMx, float newMy, const char* expectSub, const char* label) {
				pred.Reset();
				QueryFeatures q{};
				float x = 0.0f, y = 0.0f;
				double t = 0.0;
				constexpr float dt = 1.0f / 60.0f;
				for (int i = 0; i < 20; ++i) {
					pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .capY = y, .moveX = oldMx, .moveY = oldMy,
						.hasNativeSpeed = true, .nativeSpeedMps = spd }, q, WithCombatSpeeds());
					x += oldMx * spd * dt;
					y += oldMy * spd * dt;
					t += dt;
				}
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = x, .capY = y, .moveX = newMx, .moveY = newMy,
					.hasNativeSpeed = true, .nativeSpeedMps = 3.6f }, q, WithCombatSpeeds());
				Check(q.strafeCut90, "90-deg strafe cut sets strafeCut90");
				const auto r = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
				const auto& c = db.clips[r.clipIndex];
				const bool ok = c.isBoxCut && Contains(c.name, expectSub);
				if (!ok) {
					std::fprintf(stderr, "  BoxCut %s picked unexpected '%s'\n", label, c.name.c_str());
				}
				Check(ok, label);
			};
			runBoxCutTest(0.0f, +1.0f, 4.6f, -1.0f, 0.0f, "Box_F_LL", "W -> A 90-deg cut selects Run_Box_F_LL_*");
			runBoxCutTest(-1.0f, 0.0f, 3.5f, 0.0f, +1.0f, "Box_LL_F", "A -> W 90-deg cut selects Run_Box_LL_F_*");
			runBoxCutTest(0.0f, +1.0f, 4.6f, +1.0f, 0.0f, "Box_F_RL", "W -> D 90-deg cut selects Run_Box_F_RL_*");
			runBoxCutTest(0.0f, -1.0f, 3.0f, -1.0f, 0.0f, "Box_B_LL", "S -> A 90-deg cut selects Run_Box_B_LL_*");
		}

		// 8. Test Moving ADS <-> Hipfire Walk<->Run Transitions + Steady ADS Zero-Thrash Stability.
		{
			// Steady ADS forward strafing (nativeSpeed = 1.85 m/s) for 1.5s -> 0 switches after entry!
			pred.Reset();
			QueryFeatures q{};
			float y = 0.0f;
			double t = 0.0;
			constexpr float dt = 1.0f / 60.0f;
			for (int i = 0; i < 15; ++i) {
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .moveY = 1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 1.85f }, q, WithCombatSpeeds());
				y += 1.85f * dt;
				t += dt;
			}
			const auto initAds = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			Check(Contains(db.clips[initAds.clipIndex].name, "Walk_Loop_F"), "Steady ADS forward starts in Walk_Loop_F");
			std::int32_t curC = initAds.clipIndex;
			float curF = static_cast<float>(initAds.localFrame);
			int adsSwitches = 0;
			for (int i = 0; i < 90; ++i) {
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .moveY = 1.0f, .hasNativeSpeed = true,
					.nativeSpeedMps = 1.85f }, q, WithCombatSpeeds());
				y += 1.85f * dt;
				t += dt;
				curF = std::fmod(curF + dt * db.clips[curC].fps, static_cast<float>(db.clips[curC].frameCount));
				if (i % 5 == 0) {
					const auto stepR = MotionMatcher::SearchStrafe(db, q, curC, static_cast<std::int32_t>(curF), false);
					if (stepR.switched) {
						++adsSwitches;
						curC = stepR.clipIndex;
						curF = static_cast<float>(stepR.localFrame);
					}
				}
			}
			Check(adsSwitches == 0, "1.5s steady ADS forward strafing produces 0 clip switches");

			// Releasing RMB (ADS -> Hipfire Run while moving forward at 1.9 m/s) picks Walk_to_Run transition!
			pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = y, .moveY = 1.0f, .hasNativeSpeed = true,
				.nativeSpeedMps = 4.6f }, q, WithCombatSpeeds());
			const auto rW2R = MotionMatcher::SearchStrafe(db, q, curC, static_cast<std::int32_t>(curF), true);
			Check(db.clips[rW2R.clipIndex].isTransition && Contains(db.clips[rW2R.clipIndex].name, "Walk_to_Run"),
				"Releasing ADS while running forward selects Transition_Walk_to_Run");

			// Combat lower PlayRate floor (0.65f vs holstered 0.72f) for slow ADS backpedal.
			Check(MotionMatcher::ComputePlayRate(1.05f, 1.53f, 0.65f) < 0.70f,
				"Combat PlayRate allows 0.65f lower floor for slow ADS backpedal");
			Check(std::abs(MotionMatcher::ComputePlayRate(1.05f, 1.53f) - 0.72f) < 1e-4f,
				"Default Holstered PlayRate floor remains 0.72f");
		}

		// 9. Test Stationary Turn-In-Place with Starfield -27 deg Wind-Up, Full 2-Foot Settle,
		//    Zero Phantom Post-Turn Step, Waist-Twist Cap, and Reversal (Regressions for 184449 & 192610!).
		{
			constexpr float dt = 1.0f / 60.0f;

			// 9a. Starfield -27 deg capsule counter-windup while camera turns RIGHT:
			//     Must hold visual feet steady at 0 deg (no wrong-way Stand_Turn_*_L!), then enter
			//     Stand_Turn_045_R at exact f=0 when |camErrCw| crosses threshold.
			pred.Reset();
			OffsetRootBoneController orb;
			orb.Reset();
			orb.SyncCapsuleHeading(0.0f);
			QueryFeatures q{};
			double t = 0.0;
			float capH = 0.0f;
			float camY = 0.0f;
			bool sawWrongWay = false;
			MatchResult triggerRes{};
			bool triggered = false;
			for (int i = 0; i < 35; ++i) {
				// Camera pans right smoothly from 0 -> +42 deg; right after cam crosses +25 deg,
				// Starfield's vanilla TurnRight graph yanks capsule heading -27 deg LEFT!
				camY += 1.35f * dt;
				if (camY > 0.44f && capH > -0.47f) {
					capH -= 4.2f * dt;
				}
				const float preOff = orb.AbsorbedYawOffsetCw(capH);
				pred.UpdateAndPredictStrafe({ .timeSec = t, .headingRad = capH, .camYawRad = camY, .hasNativeSpeed = true,
					.offsetRootYawCw = preOff }, q, WithCombatSpeeds());
				const float postOff = orb.UpdateCombatStationary(capH, camY, 0.0f, false, q.camYawRateCw, dt);
				const float visH = orb.VisualWorldHeading(capH);
				Check(std::abs(Math::WrapPi(visH - 0.0f)) < 0.02f,
					"OffsetRootBone::UpdateCombatStationary hides Starfield -27 deg capsule wind-up (< 1 deg visual drift)");
				(void)postOff;
				if (std::abs(q.turnInPlaceDeltaCw) >= 0.45f && !triggered) {
					triggerRes = MotionMatcher::SearchStrafe(db, q, 0, 10, true);
					triggered = true;
					if (db.clips[triggerRes.clipIndex].isStandTurn && db.clips[triggerRes.clipIndex].turnDir < 0) {
						sawWrongWay = true;
					}
					break;
				}
				t += dt;
			}
			Check(!sawWrongWay, "Starfield -27 deg capsule counter-windup NEVER triggers wrong-way Stand_Turn_*_L");
			Check(triggered && db.clips[triggerRes.clipIndex].isStandTurn && db.clips[triggerRes.clipIndex].turnDir == +1 &&
			          triggerRes.localFrame == 0,
				"Camera turning right enters Stand_Turn_*_R at exact frame 0 despite -27 deg capsule wind-up");

			// 9b. Continuous CCW camera spin with OffsetRootBone + proportional yaw-warp + stop settle:
			pred.Reset();
			orb.Reset();
			orb.SyncCapsuleHeading(0.0f);
			t = 0.0;
			capH = 0.0f;
			camY = 0.0f;
			std::int32_t curC = 0;  // Stand_Idle_Loop
			float curF = 0.0f;
			int midStepAborts = 0;
			int completedSteps = 0;
			bool anyNonZeroEntry = false;
			float maxWaistTwistRad = 0.0f;

			for (int i = 0; i < 160; ++i) {
				// Spin camera left for first 1.5s, then STOP completely for last 1.15s!
				const bool spinning = (i < 90);
				if (spinning) {
					camY = Math::Wrap2Pi(camY - 2.6f * dt);
				}
				// Simulate Starfield's laggy capsule heading catching up toward camY.
				const float capErr = Math::WrapPi(camY - capH);
				if (std::abs(capErr) > 0.02f) {
					capH = Math::Wrap2Pi(capH + std::clamp(capErr * 4.5f, -4.0f, 4.0f) * dt);
				}

				const float preOff = orb.AbsorbedYawOffsetCw(capH);
				const float preVisH = Math::Wrap2Pi(capH + preOff);
				pred.UpdateAndPredictStrafe({ .timeSec = t, .headingRad = capH, .camYawRad = camY, .hasNativeSpeed = true,
					.offsetRootYawCw = preOff }, q, WithCombatSpeeds());

				const auto& cEntry = db.clips[curC];
				float rate = 1.0f;
				if (cEntry.isStandTurn) {
					const float urgency = std::max(std::abs(q.camYawRateCw) / 2.20f, std::abs(q.camErrCw) / 1.40f);
					rate = std::clamp(0.95f + std::max(0.0f, urgency - 0.85f) * 0.40f, 0.95f, 1.40f);
					curF += dt * cEntry.fps * rate;
				} else {
					curF = std::fmod(curF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount));
				}

				const bool settled = cEntry.isStandTurn && (static_cast<std::uint32_t>(curF) >= cEntry.standTurnSettleFrame);
				const bool wantTurn = !cEntry.isStandTurn && (std::abs(q.turnInPlaceDeltaCw) >= 0.45f);
				if (settled || wantTurn || (i % 5 == 0)) {
					const auto stepR = MotionMatcher::SearchStrafe(db, q, curC, static_cast<std::int32_t>(curF), settled || wantTurn);
					if (stepR.switched) {
						if (cEntry.isStandTurn && !settled) {
							++midStepAborts;
						} else if (cEntry.isStandTurn && settled) {
							++completedSteps;
						}
						if (db.clips[stepR.clipIndex].isStandTurn && stepR.localFrame != 0) {
							anyNonZeroEntry = true;
						}
						curC = stepR.clipIndex;
						curF = static_cast<float>(stepR.localFrame);
					}
				}

				const auto& postClip = db.clips[curC];
				float effYawCcw = 0.0f;
				if (postClip.isStandTurn) {
					const std::uint32_t fIdx = static_cast<std::uint32_t>(
						std::clamp<int>(static_cast<int>(std::lround(curF)), 0, static_cast<int>(postClip.frameCount) - 1));
					const float remClipCw = -db.frameRemainingYawCcw[postClip.startFrameIndex + fIdx];
					const float remCamCw = Math::WrapPi(camY - preVisH);
					float yawScale = 1.0f;
					if (std::abs(remClipCw) > 0.08f) {
						yawScale = (remCamCw * remClipCw > 0.0f)
							? std::clamp(remCamCw / remClipCw, 0.65f, 1.30f)
							: 0.65f;
					}
					effYawCcw = db.frames[postClip.startFrameIndex + fIdx].rootYawRate * rate * yawScale;
				}
				orb.UpdateCombatStationary(capH, camY, effYawCcw, postClip.isStandTurn, q.camYawRateCw, dt);
				const float twist = std::abs(Math::WrapPi(camY - orb.VisualWorldHeading(capH)));
				maxWaistTwistRad = std::max(maxWaistTwistRad, twist);
				t += dt;
			}
			Check(midStepAborts == 0, "Continuous stationary spin has 0 mid-step Stand_Turn aborts");
			Check(completedSteps >= 2, "Continuous stationary spin completes full 2-foot Stand_Turn steps cleanly");
			Check(!anyNonZeroEntry, "Every Stand_Turn entry & self-chain starts cleanly at frame 0");
			Check(maxWaistTwistRad <= 1.32f, "Combat waist twist |camYaw - visualHeading| stays strictly <= 75 deg");
			Check(db.clips[curC].gait == ClipGait::kIdle,
				"Stopping camera after Stand_Turn settles cleanly into Stand_Idle_Loop with zero phantom follow-up step");

			// 9c. Mid-step camera reversal (>= 38 deg opposite) immediately flips Stand_Turn_*_L -> Stand_Turn_*_R at f=0!
			pred.Reset();
			orb.Reset();
			orb.SyncCapsuleHeading(0.0f);
			t = 0.0;
			const auto initLeftClip = 8;  // M_Neutral_Stand_Turn_090_L
			for (int i = 0; i < 10; ++i) {
				const float revCam = 0.85f;  // +49 deg RIGHT while feet face 0 deg!
				pred.UpdateAndPredictStrafe({ .timeSec = t, .camYawRad = revCam, .hasNativeSpeed = true }, q, WithCombatSpeeds());
				t += dt;
			}
			const auto rRev = MotionMatcher::SearchStrafe(db, q, initLeftClip, 6, false);
			Check(rRev.switched && db.clips[rRev.clipIndex].isStandTurn && db.clips[rRev.clipIndex].turnDir == +1 &&
			          rRev.localFrame == 0,
				"Mid-step camera reversal immediately flips Stand_Turn_L -> Stand_Turn_R at frame 0");

			// 9d. Stationary Crouch CCW turn via camErrCw selects Crouch_Idle_Turn_*_L at frame 0.
			pred.Reset();
			t = 0.0;
			for (int i = 0; i < 10; ++i) {
				pred.UpdateAndPredictStrafe({ .timeSec = t, .camYawRad = -1.40f, .isCrouching = true,
					.hasNativeSpeed = true }, q, WithCombatSpeeds());
				t += dt;
			}
			const auto rCrouchTurn = MotionMatcher::SearchStrafe(db, q, -1, 0, true);
			const auto& cc = db.clips[rCrouchTurn.clipIndex];
			Check(cc.isStandTurn && cc.isCrouch && cc.turnDir == -1 && rCrouchTurn.localFrame == 0,
				"Stationary Crouch CCW turn selects Crouch_Idle_Turn_*_L at frame 0");

			// 9e. Fast 800 deg/s continuous mouse spin with baked -69 deg Stand_Turn_180_R pelvis trail
			//     (Regression for locomotion_20261208_194502.csv 164 deg Exorcist spine twist!):
			//     ClampCombatPelvisTwist MUST keep real world pelvis within <= 55 deg of camYaw, AND
			//     ApplyUpperBodyPreservation MUST split that 55 deg evenly across C_Spine/C_Spine1!
			{
				OffsetRootBoneController fastOrb;
				fastOrb.Reset();
				fastOrb.SyncCapsuleHeading(0.0f);
				float fh = 0.0f;
				float fc = 0.0f;
				float maxRealPelvisTwist = 0.0f;
				// Simulate Stand_Turn_180_R's -69 deg (-1.20 rad) baked C_Hips trail during 800 deg/s spin.
				constexpr float kBakedHipsTrailCw = -1.20f;
				for (int i = 0; i < 90; ++i) {
					fc = Math::Wrap2Pi(fc + 14.0f * dt);  // ~800 deg/s CW spin (matches 194502.csv: head tracks up to 1218 deg/s, |cam-head| <= 85 deg)
					const float capErr = Math::WrapPi(fc - fh);
					fh = Math::Wrap2Pi(fh + std::clamp(capErr * 11.0f, -20.0f, 20.0f) * dt);
					const float hipsTrailCw = kBakedHipsTrailCw * std::min(1.0f, static_cast<float>(i) / 9.0f);  // It builds up over 9 frames in the clip.
					fastOrb.UpdateCombatStationary(fh, fc, 0.0f, true, 14.0f, dt);
					fastOrb.ClampCombatPelvisTwist(fh, fc, hipsTrailCw, 0.84f);
					const float realPelvisH = Math::Wrap2Pi(fh + fastOrb.VisualYawOffsetCw() + hipsTrailCw);
					const float realTwist = std::abs(Math::WrapPi(fc - realPelvisH));
					maxRealPelvisTwist = std::max(maxRealPelvisTwist, realTwist);
				}
				Check(maxRealPelvisTwist <= 0.85f,
					"800 deg/s fast spin with -69 deg Stand_Turn_180_R C_Hips trail stays strictly <= 48 deg pelvis twist");

				// Verify ComputeClipHipsYawDeltaCw sign convention & even C_Spine/C_Spine1 split when
				// COM leads +14 deg while C_Hips trails -69 deg (net -55 deg pelvis twist!).
				float qId[4]{ 0.0f, 0.0f, 0.0f, 1.0f };
				float qHipsTrail[4]{};
				Math::QuatYawZ(+1.20f, qHipsTrail);  // +1.20 CCW == -1.20 CW (-69 deg trail)
				const float measuredCw = ComputeClipHipsYawDeltaCw(qId, qHipsTrail, qId);
				Check(std::abs(measuredCw - (-1.20f)) < 1e-4f, "ComputeClipHipsYawDeltaCw extracts exact CW pelvis trail");

				std::vector<Math::PoseJoint> live(8), disp(8);
				Math::QuatYawZ(-0.24f, disp[1].rot);  // COM = +14 deg CW
				Math::QuatYawZ(+1.20f, disp[4].rot);  // C_Hips = -69 deg CW -> net -55 deg CW (+0.96 CCW)
				const WaistBridgeIndices w{ .com = 1, .hips = 4, .spine0 = 2, .spine1 = 3 };
				ApplyUpperBodyPreservation(disp, live, w, 0.30f);

				float qSp0Out[4]{}, qSp1Out[4]{};
				Math::QuatMul(disp[1].rot, disp[2].rot, qSp0Out);
				Math::QuatMul(qSp0Out, disp[3].rot, qSp1Out);
				const float sp0Twist = SignedTwistZRad(qSp0Out, qId);  // should be ~+0.38 rad (~+22 deg CCW toward pelvis!)
				const float aimErr = QuatAngleErrorRad(qSp1Out, qId);
				Check(sp0Twist > 0.30f && sp0Twist < 0.46f,
					"C_Spine splits -55 deg Stand_Turn_180 pelvis twist cleanly (~40/60) instead of following COM the wrong way");
				Check(aimErr < 1e-4f, "C_Spine1 preserves exact 0.000 deg aim under 55 deg Stand_Turn_180 twist");
			}

			// 9f. Off-camera Unholster & Free-Orbit Safety Envelope (Regression for locomotion_20261208_203247.csv!):
			//     When unholstering while camera is +117..+168 deg away from a stationary capsule heading
			//     (or orbiting in free-orbit/vanity camera), legs MUST NEVER spin backwards > 62 deg from
			//     capsule heading, and free-orbit mode MUST smoothly return OffsetRootBone to 0.0 deg!
			{
				OffsetRootBoneController orbUnholster;
				orbUnholster.Reset();
				orbUnholster.SyncCapsuleHeading(0.0f);
				float maxCapRelPelvis = 0.0f;
				for (int i = 0; i < 60; ++i) {
					const float uCamY = (117.0f + static_cast<float>(i)) * (3.14159265f / 180.0f);  // +117 -> +177 deg!
					orbUnholster.UpdateCombatStationary(0.0f, uCamY, 0.0f, false, 1.0f, dt, 1.31f, /*freeOrbit=*/false);
					orbUnholster.ClampCombatPelvisTwist(0.0f, uCamY, 0.0f, 0.84f);
					maxCapRelPelvis = std::max(maxCapRelPelvis, std::abs(orbUnholster.VisualYawOffsetCw()));
				}
				Check(maxCapRelPelvis <= 0.92f,
					"Off-camera (+117..+177 deg) unholster with stationary heading NEVER spins legs backwards (>52 deg)");

				// Free-orbit / vanity camera immediately decays any residual offset cleanly to 0.0 deg!
				for (int i = 0; i < 45; ++i) {
					orbUnholster.UpdateCombatStationary(0.0f, 2.8f, 0.0f, false, 0.0f, dt, 1.31f, /*freeOrbit=*/true);
				}
				Check(std::abs(orbUnholster.VisualYawOffsetCw()) < 0.02f,
					"Combat free-orbit / vanity camera decays OffsetRootBone cleanly back to 0 deg square with upper body");
			}

			// 9g. Frozen Off-Axis Stationary Aiming (Regression for locomotion_20261209_054300.csv!):
			//     Even if capsule heading (0.1425 rad) stays frozen -158 deg behind camera yaw (3.6667 rad)
			//     with speed == 0 and move == 0, Stand_Turn MUST NEVER infinitely loop against the +-0.91 rad
			//     capsule envelope — it takes at most one step to the envelope, settles into Stand_Idle_Loop,
			//     and stays idle until the capsule actually rotates toward camera yaw.
			{
				pred.Reset();
				OffsetRootBoneController stallOrb;
				stallOrb.Reset();
				float sCapH = 0.1425f;
				const float sCamY = 3.6667f;
				stallOrb.SyncCapsuleHeading(sCapH);
				double st = 0.0;
				std::int32_t sCurC = 0;  // Stand_Idle_Loop
				float sCurF = 0.0f;
				int standTurnEntries = 0;
				bool idleByFrame60 = false;
				int idleAfterFrame60 = 0;

				for (int i = 0; i < 240; ++i) {
					const float preOff = stallOrb.AbsorbedYawOffsetCw(sCapH);
					const float preVisH = Math::Wrap2Pi(sCapH + preOff);
					pred.UpdateAndPredictStrafe({ .timeSec = st, .headingRad = sCapH, .camYawRad = sCamY,
						.hasNativeSpeed = true, .offsetRootYawCw = preOff }, q, WithCombatSpeeds());

					const auto& cEntry = db.clips[sCurC];
					if (cEntry.isStandTurn) {
						sCurF += dt * cEntry.fps;
					} else {
						sCurF = std::fmod(sCurF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount));
					}

					const bool settled = cEntry.isStandTurn && (static_cast<std::uint32_t>(sCurF) >= cEntry.standTurnSettleFrame);
					const bool wantTurn = !cEntry.isStandTurn && (std::abs(q.turnInPlaceDeltaCw) >= 0.45f);
					if (settled || wantTurn || (i % 5 == 0)) {
						const auto stepR = MotionMatcher::SearchStrafe(db, q, sCurC, static_cast<std::int32_t>(sCurF), settled || wantTurn);
						if (stepR.switched) {
							if (db.clips[stepR.clipIndex].isStandTurn) {
								++standTurnEntries;
							}
							sCurC = stepR.clipIndex;
							sCurF = static_cast<float>(stepR.localFrame);
						}
					}

					const auto& postClip = db.clips[sCurC];
					float effYawCcw = 0.0f;
					if (postClip.isStandTurn) {
						const std::uint32_t fIdx = static_cast<std::uint32_t>(
							std::clamp<int>(static_cast<int>(std::lround(sCurF)), 0, static_cast<int>(postClip.frameCount) - 1));
						effYawCcw = db.frames[postClip.startFrameIndex + fIdx].rootYawRate;
					}
					(void)preVisH;
					stallOrb.UpdateCombatStationary(sCapH, sCamY, effYawCcw, postClip.isStandTurn, q.camYawRateCw, dt);
					stallOrb.ClampCombatPelvisTwist(sCapH, sCamY, 0.0f, 0.84f);

					if (i == 60) {
						idleByFrame60 = (db.clips[sCurC].gait == ClipGait::kIdle);
					}
					if (i >= 60 && db.clips[sCurC].gait == ClipGait::kIdle) {
						++idleAfterFrame60;
					}
					st += dt;
				}
				Check(standTurnEntries <= 1,
					"Frozen off-axis ADS heading (-158 deg) triggers at most 1 Stand_Turn and NEVER loops infinitely");
				Check(idleByFrame60 && idleAfterFrame60 == 180,
					"Frozen off-axis ADS heading settles into Stand_Idle_Loop by 1.0 s and remains idle for full 3 s");

				// Once capsule heading catches up to camera yaw (via ComputeCombatStationaryAimAngVel),
				// feet smoothly align to camera yaw and finish squared in Stand_Idle_Loop.
				for (int i = 0; i < 120; ++i) {
					const float w = Movement::ComputeCombatStationaryAimAngVel(
						sCamY, sCapH, 0.0f, dt, true, false, 0.0f, 0.0f);
					sCapH = Math::Wrap2Pi(sCapH + w * dt);
					const float preOff = stallOrb.AbsorbedYawOffsetCw(sCapH);
					pred.UpdateAndPredictStrafe({ .timeSec = st, .headingRad = sCapH, .camYawRad = sCamY,
						.hasNativeSpeed = true, .offsetRootYawCw = preOff }, q, WithCombatSpeeds());

					const auto& cEntry = db.clips[sCurC];
					if (cEntry.isStandTurn) {
						sCurF += dt * cEntry.fps;
					} else {
						sCurF = std::fmod(sCurF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount));
					}
					const bool settled = cEntry.isStandTurn && (static_cast<std::uint32_t>(sCurF) >= cEntry.standTurnSettleFrame);
					const bool wantTurn = !cEntry.isStandTurn && (std::abs(q.turnInPlaceDeltaCw) >= 0.45f);
					if (settled || wantTurn || (i % 5 == 0)) {
						const auto stepR = MotionMatcher::SearchStrafe(db, q, sCurC, static_cast<std::int32_t>(sCurF), settled || wantTurn);
						if (stepR.switched) {
							sCurC = stepR.clipIndex;
							sCurF = static_cast<float>(stepR.localFrame);
						}
					}
					const auto& postClip = db.clips[sCurC];
					float effYawCcw = 0.0f;
					if (postClip.isStandTurn) {
						const std::uint32_t fIdx = static_cast<std::uint32_t>(
							std::clamp<int>(static_cast<int>(std::lround(sCurF)), 0, static_cast<int>(postClip.frameCount) - 1));
						effYawCcw = db.frames[postClip.startFrameIndex + fIdx].rootYawRate;
					}
					stallOrb.UpdateCombatStationary(sCapH, sCamY, effYawCcw, postClip.isStandTurn, q.camYawRateCw, dt);
					st += dt;
				}
				Check(db.clips[sCurC].gait == ClipGait::kIdle &&
				      std::abs(Math::WrapPi(sCamY - stallOrb.VisualWorldHeading(sCapH))) < 0.08f,
					"After stationary ADS heading catch-up, visual feet align cleanly to camera yaw in Stand_Idle_Loop");

				// PredictFutureStrafe honors caller-zeroed turnInPlaceDeltaCw on the exact settle frame
				// (belt-and-suspenders stalled-turn guard in LocomotionDriver).
				pred.Reset();
				QueryFeatures qStall{};
				pred.UpdateHistoryStrafe({ .camYawRad = 1.40f, .hasNativeSpeed = true }, qStall, WithCombatSpeeds());
				Check(std::abs(qStall.turnInPlaceDeltaCw) >= 0.45f,
					"Unclamped off-axis standing query requests Stand_Turn before stall suppression");
				qStall.turnInPlaceDeltaCw = 0.0f;
				pred.PredictFutureStrafe(qStall);
				const auto rSuppress = MotionMatcher::SearchStrafe(db, qStall, 8, 24, true);
				Check(db.clips[rSuppress.clipIndex].gait == ClipGait::kIdle,
					"Zeroing q.turnInPlaceDeltaCw before PredictFutureStrafe settles Stand_Turn cleanly into Idle");
			}

			// 9h. Unholstered Weapon in Lowered / "Down" Posture (Relaxed or GunDown) Looking Backwards:
			//     In Starfield's Relaxed (iSyncRelaxedReadyAlert == 0) or GunDown (iIsGunDown > 0) states,
			//     vanilla keeps the upper body square with capsule heading without twisting toward cameraYaw.
			//     Verify IsWeaponLoweredPosture classifies every state accurately AND looking 180 deg
			//     backwards produces 0.0 deg lower-body twist and 0 Stand_Turn entries.
			{
				Check(!IsWeaponLoweredPosture({ .weaponState = 0u, .isSighted = false, .isGunDown = true, .hasRelaxedReadyAlert = true, .relaxedReadyAlert = 0 }),
					"Holstered weaponState==0 is never classified as lowered combat weapon (preserves holstered strafe)");
				Check(IsWeaponLoweredPosture({ .weaponState = 3u, .isSighted = false, .isGunDown = false, .hasRelaxedReadyAlert = true, .relaxedReadyAlert = 0 }),
					"Unholstered Relaxed (iSyncRelaxedReadyAlert==0, not ADS) is classified as lowered");
				Check(IsWeaponLoweredPosture({ .weaponState = 3u, .isSighted = false, .isGunDown = true, .hasRelaxedReadyAlert = true, .relaxedReadyAlert = 1 }),
					"Unholstered GunDown (iIsGunDown>0, not ADS) is classified as lowered");
				Check(!IsWeaponLoweredPosture({ .weaponState = 3u, .isSighted = false, .isGunDown = false, .hasRelaxedReadyAlert = true, .relaxedReadyAlert = 1 }),
					"Unholstered Ready (iSyncRelaxedReadyAlert==1, not GunDown) is NOT lowered");
				Check(!IsWeaponLoweredPosture({ .weaponState = 3u, .isSighted = false, .isGunDown = false, .hasRelaxedReadyAlert = true, .relaxedReadyAlert = 2 }),
					"Unholstered Alert (iSyncRelaxedReadyAlert==2, not GunDown) is NOT lowered");
				Check(!IsWeaponLoweredPosture({ .weaponState = 3u, .isSighted = true, .isGunDown = true, .hasRelaxedReadyAlert = true, .relaxedReadyAlert = 0 }),
					"Active ADS (iIsSighted!=0) overrides lowered posture immediately");
				Check(!IsWeaponLoweredPosture({ .weaponState = 3u, .isSighted = false, .isGunDown = false, .hasRelaxedReadyAlert = false, .relaxedReadyAlert = 0 }),
					"Missing iSyncRelaxedReadyAlert without GunDown defaults safely to NOT lowered");

				// Sweep camera a full 360 deg around a stationary character with lowered weapon while
				// capsule heading stays motionless: CombatStationaryTurnGate must keep suppress==true,
				// OffsetRootBone must stay at 0.0 deg (zero waist twist), and Stand_Turn must never fire.
				pred.Reset();
				OffsetRootBoneController loweredOrb;
				loweredOrb.Reset();
				loweredOrb.SyncCapsuleHeading(0.0f);
				CombatStationaryTurnGate loweredGate;
				loweredGate.SyncHeading(0.0f);
				double lt = 0.0;
				std::int32_t lCurC = 0;
				float lCurF = 0.0f;
				int loweredTurnEntries = 0;
				int unexpectedGateOpens = 0;
				float maxLoweredOffset = 0.0f;
				for (int i = 0; i < 120; ++i) {
					const float lookBackCam = Math::Wrap2Pi(static_cast<float>(i) * (3.14159265f / 60.0f));  // 0 -> 360 deg
					const bool lowered = IsWeaponLoweredPosture({
						.weaponState = 3u, .isSighted = false, .isGunDown = false,
						.hasRelaxedReadyAlert = true, .relaxedReadyAlert = 0 });
					const bool noBodyTwist = loweredGate.UpdateSuppressTwist(
						0.0f, dt, /*isFreeOrbiting=*/false, lowered,
						/*isStationaryGrounded=*/true, db.clips[lCurC].isStandTurn);
					if (!noBodyTwist) {
						++unexpectedGateOpens;
					}
					const float preOff = loweredOrb.AbsorbedYawOffsetCw(0.0f);
					pred.UpdateHistoryStrafe({ .timeSec = lt, .camYawRad = lookBackCam, .hasNativeSpeed = true,
						.offsetRootYawCw = preOff }, q, WithCombatSpeeds());
					if (noBodyTwist) {
						q.turnInPlaceDeltaCw = 0.0f;
					}
					pred.PredictFutureStrafe(q);
					lCurF = std::fmod(lCurF + dt * db.clips[lCurC].fps, static_cast<float>(db.clips[lCurC].frameCount));
					if (i % 5 == 0) {
						const auto r = MotionMatcher::SearchStrafe(db, q, lCurC, static_cast<std::int32_t>(lCurF), false);
						if (r.switched) {
							if (db.clips[r.clipIndex].isStandTurn) {
								++loweredTurnEntries;
							}
							lCurC = r.clipIndex;
							lCurF = static_cast<float>(r.localFrame);
						}
					}
					loweredOrb.UpdateCombatStationary(
						0.0f, lookBackCam, 0.0f, false, 3.14f, dt, 1.31f,
						/*freeOrbit=*/noBodyTwist, /*useHeadingTwistRef=*/lowered);
					maxLoweredOffset = std::max(maxLoweredOffset, std::abs(loweredOrb.VisualYawOffsetCw()));
					lt += dt;
				}
				Check(unexpectedGateOpens == 0,
					"CombatStationaryTurnGate stays suppressed for lowered weapon while capsule heading is motionless");
				Check(loweredTurnEntries == 0 && db.clips[lCurC].gait == ClipGait::kIdle,
					"Looking 360 deg around a stationary lowered-weapon actor triggers 0 Stand_Turn steps and stays in Idle");
				Check(maxLoweredOffset < 0.001f,
					"Looking 360 deg around a stationary lowered-weapon actor keeps OffsetRootBone at exact 0.0 deg (zero body twist)");

				// Heading-referenced waist twist clamp: when lowered and camera is 160 deg off-axis,
				// useHeadingTwistRef=true clamps against capsule heading (0 deg) instead of pulling feet toward camYaw.
				OffsetRootBoneController refOrb;
				refOrb.Reset();
				refOrb.SyncCapsuleHeading(0.0f);
				const float loweredRefOff = refOrb.UpdateCombatStationary(
					0.0f, 2.79f, 0.0f, false, 0.0f, dt, 1.31f, /*freeOrbit=*/false, /*useHeadingTwistRef=*/true);
				Check(std::abs(loweredRefOff) < 1e-4f,
					"UpdateCombatStationary(useHeadingTwistRef=true) does not pull lowered feet toward off-axis cameraYaw");

				// Transitioning Ready (with residual +35 deg hip offset) -> Lowered while looking backwards
				// decays hip offset cleanly back to 0.0 deg with zero pop.
				OffsetRootBoneController relaxOrb;
				relaxOrb.Reset();
				relaxOrb.SyncCapsuleHeading(0.0f);
				// Build +0.60 rad offset in Ready state while looking right at +1.45 rad.
				for (int i = 0; i < 24; ++i) {
					relaxOrb.UpdateCombatStationary(0.0f, 1.45f, -1.5f, true, 0.0f, dt, 1.31f, /*freeOrbit=*/false, /*useHeadingTwistRef=*/false);
				}
				Check(std::abs(relaxOrb.VisualYawOffsetCw()) > 0.30f,
					"Ready state accumulates expected hip offset before lowering weapon");
				for (int i = 0; i < 45; ++i) {
					relaxOrb.UpdateCombatStationary(0.0f, 3.14f, 0.0f, false, 0.0f, dt, 1.31f, /*freeOrbit=*/true, /*useHeadingTwistRef=*/true);
				}
				Check(std::abs(relaxOrb.VisualYawOffsetCw()) < 0.01f,
					"Lowering weapon smoothly unwinds any residual Ready hip offset back to 0.0 deg while looking backwards");
			}

			// 9i. Lowered-Weapon Turning Regression (locomotion_20261209_102533.csv):
			//     In normal 3P camera with unholstered Relaxed/GunDown weapon, Starfield's native Turn-In-Place
			//     rotates the capsule once |cam - heading| crosses ~25 deg (with a ~15-21 deg counter-windup,
			//     then turning to face camYaw). CombatStationaryTurnGate must open with 0-frame latency when the
			//     capsule rotates so OffsetRootBone absorbs the wind-up and Stand_Turn steps the feet cleanly
			//     instead of gliding in Stand_Idle_Loop, while free-orbit still interrupts immediately.
			{
				// (a) Full 360 deg left spin in Relaxed posture with multi-cycle Starfield native Turn-In-Place:
				pred.Reset();
				OffsetRootBoneController spinOrb;
				spinOrb.Reset();
				spinOrb.SyncCapsuleHeading(0.0f);
				CombatStationaryTurnGate spinGate;
				spinGate.SyncHeading(0.0f);

				float spinCapH = 0.0f;
				float spinCamY = 0.0f;
				std::int32_t sCurC = 0;
				float sCurF = 0.0f;
				double st = 0.0;

				enum class NativeTipPhase { kIdle, kWindup, kTurn, kCooldown };
				NativeTipPhase tipPhase = NativeTipPhase::kIdle;
				int tipTimer = 0;
				float tipDir = 0.0f;

				bool gateOpenedOnFirstCapMove = false;
				bool sawCapMove = false;
				int turnEntries = 0;
				bool allTurnEntriesAtFrame0 = true;
				float maxAbsOffset = 0.0f;
				float maxWindupVisualDrift = 0.0f;
				bool enteredFirstTurn = false;

				for (int i = 0; i < 320; ++i) {
					// Spin camera left 360 deg over first 210 frames (~103 deg/s), then hold still to settle.
					if (i < 210) {
						spinCamY = Math::Wrap2Pi(spinCamY - (2.0f * 3.14159265f / 210.0f));
					}
					const float prevCapH = spinCapH;
					const float camToCap = Math::WrapPi(spinCamY - spinCapH);
					if (tipPhase == NativeTipPhase::kIdle) {
						if (std::abs(camToCap) >= 0.445f) {  // Starfield's ~25.5 deg native threshold
							tipDir = (camToCap >= 0.0f) ? 1.0f : -1.0f;
							tipPhase = NativeTipPhase::kWindup;
							tipTimer = 12;  // 0.20s wrong-way wind-up (~+18 deg)
						}
					} else if (tipPhase == NativeTipPhase::kWindup) {
						spinCapH = Math::Wrap2Pi(spinCapH - tipDir * 1.57f * dt);
						if (--tipTimer <= 0) {
							tipPhase = NativeTipPhase::kTurn;
						}
					} else if (tipPhase == NativeTipPhase::kTurn) {
						const float rem = Math::WrapPi(spinCamY - spinCapH);
						const float step = 3.49f * dt;  // ~200 deg/s native turn catch-up
						if (std::abs(rem) <= step) {
							spinCapH = spinCamY;
							tipPhase = NativeTipPhase::kCooldown;
							tipTimer = 12;  // 0.20s pause between Starfield native turn cycles
						} else {
							spinCapH = Math::Wrap2Pi(spinCapH + std::copysign(step, rem));
						}
					} else if (tipPhase == NativeTipPhase::kCooldown) {
						if (--tipTimer <= 0) {
							tipPhase = NativeTipPhase::kIdle;
						}
					}

					const bool capMovedNow = std::abs(Math::WrapPi(spinCapH - prevCapH)) > 1e-4f;
					const auto& cEntry = db.clips[sCurC];
					const bool combatNoBodyTwist = spinGate.UpdateSuppressTwist(
						spinCapH, dt, /*isFreeOrbiting=*/false, /*isWeaponLowered=*/true,
						/*isStationaryGrounded=*/true, cEntry.isStandTurn);
					if (capMovedNow && !sawCapMove) {
						sawCapMove = true;
						gateOpenedOnFirstCapMove = !combatNoBodyTwist;
					}

					const float preOff = spinOrb.AbsorbedYawOffsetCw(spinCapH);
					pred.UpdateHistoryStrafe({ .timeSec = st, .headingRad = spinCapH, .camYawRad = spinCamY,
						.hasNativeSpeed = true, .offsetRootYawCw = preOff }, q, WithCombatSpeeds());
					if (combatNoBodyTwist) {
						q.turnInPlaceDeltaCw = 0.0f;
					}
					pred.PredictFutureStrafe(q);

					if (cEntry.isStandTurn) {
						sCurF = std::min(sCurF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount - 1));
					} else {
						sCurF = std::fmod(sCurF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount));
					}
					const bool settled = cEntry.isStandTurn && (static_cast<std::uint32_t>(sCurF) >= cEntry.standTurnSettleFrame);
					const bool wantTurn = !cEntry.isStandTurn && !combatNoBodyTwist && (std::abs(q.turnInPlaceDeltaCw) >= 0.45f);
					if (settled || wantTurn || (i % 5 == 0)) {
						const auto r = MotionMatcher::SearchStrafe(db, q, sCurC, static_cast<std::int32_t>(sCurF), settled || wantTurn);
						if (r.switched) {
							if (db.clips[r.clipIndex].isStandTurn) {
								++turnEntries;
								enteredFirstTurn = true;
								if (r.localFrame != 0) {
									allTurnEntriesAtFrame0 = false;
								}
							}
							sCurC = r.clipIndex;
							sCurF = static_cast<float>(r.localFrame);
						}
					}

					const auto& postClip = db.clips[sCurC];
					float effYawCcw = 0.0f;
					if (postClip.isStandTurn) {
						const std::uint32_t fIdx = static_cast<std::uint32_t>(
							std::clamp<int>(static_cast<int>(std::lround(sCurF)), 0, static_cast<int>(postClip.frameCount) - 1));
						effYawCcw = db.frames[postClip.startFrameIndex + fIdx].rootYawRate;
					}
					spinOrb.UpdateCombatStationary(
						spinCapH, spinCamY, effYawCcw, postClip.isStandTurn, q.camYawRateCw, dt, 1.31f,
						/*freeOrbit=*/combatNoBodyTwist, /*useHeadingTwistRef=*/true);
					maxAbsOffset = std::max(maxAbsOffset, std::abs(spinOrb.VisualYawOffsetCw()));
					if (sawCapMove && !enteredFirstTurn) {
						maxWindupVisualDrift = std::max(maxWindupVisualDrift, std::abs(Math::WrapPi(spinOrb.VisualWorldHeading(spinCapH))));
					}
					st += dt;
				}
				Check(gateOpenedOnFirstCapMove,
					"CombatStationaryTurnGate opens with 0-frame latency on frame 1 of lowered-weapon capsule rotation");
				Check(turnEntries >= 3 && allTurnEntriesAtFrame0,
					"Lowered-weapon 360 deg turn chains >= 3 Stand_Turn steps from frame 0 instead of gliding in Stand_Idle_Loop");
				Check(maxWindupVisualDrift < 0.05f,
					"OffsetRootBone absorbs Starfield's lowered-weapon counter-windup before Stand_Turn fires");
				Check(maxAbsOffset <= OffsetRootBoneController::kMaxCombatComFromCapRad + 1e-4f,
					"Lowered-weapon OffsetRootBone twist stays strictly inside +-52 deg capsule envelope");
				const bool settledGateSuppressed = spinGate.UpdateSuppressTwist(
					spinCapH, dt, /*isFreeOrbiting=*/false, /*isWeaponLowered=*/true,
					/*isStationaryGrounded=*/true, db.clips[sCurC].isStandTurn);
				Check(db.clips[sCurC].gait == ClipGait::kIdle && settledGateSuppressed &&
				      std::abs(spinOrb.VisualYawOffsetCw()) < 0.02f,
					"After lowered-weapon 360 deg spin finishes, Stand_Turn settles into Idle and OffsetRootBone decays to 0 deg");

				// (b) Slow 29 deg lowered-weapon turn past Starfield's ~25 deg native threshold:
				//     capsuleRotatedPastFeet must fire Stand_Turn_045_L instead of leaving feet gliding/twisted.
				pred.Reset();
				OffsetRootBoneController slowOrb;
				slowOrb.Reset();
				slowOrb.SyncCapsuleHeading(0.0f);
				CombatStationaryTurnGate slowGate;
				slowGate.SyncHeading(0.0f);

				float slowCapH = 0.0f;
				float slowCamY = 0.0f;
				std::int32_t slCurC = 0;
				float slCurF = 0.0f;
				double slt = 0.0;
				int slowTurnEntries = 0;
				bool slowTipStarted = false;
				int slowWindupFrames = 0;
				bool slowTurnDone = false;

				for (int i = 0; i < 200; ++i) {
					// Slowly pan left to -29 deg (-0.506 rad) over 45 frames (~39 deg/s), then hold.
					if (i < 45) {
						slowCamY = Math::Wrap2Pi(-0.506f * (static_cast<float>(i + 1) / 45.0f));
					}
					if (!slowTipStarted && std::abs(Math::WrapPi(slowCamY - slowCapH)) >= 0.445f) {
						slowTipStarted = true;
						slowWindupFrames = 10;
					}
					if (slowTipStarted && !slowTurnDone) {
						if (slowWindupFrames > 0) {
							slowCapH = Math::Wrap2Pi(slowCapH + 1.50f * dt);
							--slowWindupFrames;
						} else {
							const float rem = Math::WrapPi(slowCamY - slowCapH);
							const float step = 3.20f * dt;
							if (std::abs(rem) <= step) {
								slowCapH = slowCamY;
								slowTurnDone = true;
							} else {
								slowCapH = Math::Wrap2Pi(slowCapH + std::copysign(step, rem));
							}
						}
					}

					const auto& cEntry = db.clips[slCurC];
					const bool noTwist = slowGate.UpdateSuppressTwist(
						slowCapH, dt, /*isFreeOrbiting=*/false, /*isWeaponLowered=*/true,
						/*isStationaryGrounded=*/true, cEntry.isStandTurn);
					const float preOff = slowOrb.AbsorbedYawOffsetCw(slowCapH);
					pred.UpdateHistoryStrafe({ .timeSec = slt, .headingRad = slowCapH, .camYawRad = slowCamY,
						.hasNativeSpeed = true, .offsetRootYawCw = preOff }, q, WithCombatSpeeds());
					if (noTwist) {
						q.turnInPlaceDeltaCw = 0.0f;
					}
					pred.PredictFutureStrafe(q);
					if (cEntry.isStandTurn) {
						slCurF = std::min(slCurF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount - 1));
					} else {
						slCurF = std::fmod(slCurF + dt * cEntry.fps, static_cast<float>(cEntry.frameCount));
					}
					const bool settled = cEntry.isStandTurn && (static_cast<std::uint32_t>(slCurF) >= cEntry.standTurnSettleFrame);
					const bool wantTurn = !cEntry.isStandTurn && !noTwist && (std::abs(q.turnInPlaceDeltaCw) >= 0.45f);
					if (settled || wantTurn || (i % 5 == 0)) {
						const auto r = MotionMatcher::SearchStrafe(db, q, slCurC, static_cast<std::int32_t>(slCurF), settled || wantTurn);
						if (r.switched) {
							if (db.clips[r.clipIndex].isStandTurn) {
								++slowTurnEntries;
							}
							slCurC = r.clipIndex;
							slCurF = static_cast<float>(r.localFrame);
						}
					}
					const auto& postClip = db.clips[slCurC];
					float effYawCcw = 0.0f;
					if (postClip.isStandTurn) {
						const std::uint32_t fIdx = static_cast<std::uint32_t>(
							std::clamp<int>(static_cast<int>(std::lround(slCurF)), 0, static_cast<int>(postClip.frameCount) - 1));
						effYawCcw = db.frames[postClip.startFrameIndex + fIdx].rootYawRate;
					}
					slowOrb.UpdateCombatStationary(
						slowCapH, slowCamY, effYawCcw, postClip.isStandTurn, q.camYawRateCw, dt, 1.31f,
						/*freeOrbit=*/noTwist, /*useHeadingTwistRef=*/true);
					slt += dt;
				}
				Check(slowTurnEntries >= 1,
					"Slow 29 deg lowered-weapon turn triggers Stand_Turn_045 via capsuleRotatedPastFeet");
				Check(db.clips[slCurC].gait == ClipGait::kIdle &&
				      std::abs(Math::WrapPi(slowCamY - slowOrb.VisualWorldHeading(slowCapH))) < 0.03f,
					"Slow 29 deg lowered-weapon turn settles cleanly into Idle aligned with target heading");

				// (c) Entering free-orbit mid-Stand_Turn overrides capsule turn sustain immediately.
				CombatStationaryTurnGate foGate;
				foGate.SyncHeading(0.0f);
				const bool openWhileTurning = !foGate.UpdateSuppressTwist(
					0.08f, dt, /*isFreeOrbiting=*/false, /*isWeaponLowered=*/true,
					/*isStationaryGrounded=*/true, /*isActiveStandTurn=*/true);
				const bool suppressedOnFreeOrbit = foGate.UpdateSuppressTwist(
					0.16f, dt, /*isFreeOrbiting=*/true, /*isWeaponLowered=*/true,
					/*isStationaryGrounded=*/true, /*isActiveStandTurn=*/true);
				Check(openWhileTurning && suppressedOnFreeOrbit && !foGate.IsTurnSustained(),
					"Entering free-orbit mid-Stand_Turn immediately suppresses twist and clears turn sustain");
			}
		}

		// 10. Avoidance 0.6m Micro-Steps (combat):
		//     - Short 133ms WASD taps with tiny remaining coast (< 0.20 m) must NOT trigger a 0.6m
		//       micro-step in place — fall back cleanly to 8-way Walk_Stop or Stand_Idle_Loop!
		//     - Genuine longer coasting releases (>= 0.20 m remaining) select exact directional
		//       avoid_idle_move_0_6m_<DIR>, abort early if stopped before microStepZeroSpeedFrame,
		//       break out immediately on WASD, and settle cleanly back into Idle!
		{
			constexpr float dt = 1.0f / 60.0f;
			struct TapCase {
				const char* label;
				float       mx;
				float       my;
				const char* expectedSubstr;
			};
			const TapCase taps[] = {
				{ "F",   0.0f,  1.0f, "0_6m_F_" },
				{ "FL", -0.71f, 0.71f, "0_6m_FL_" },
				{ "FR",  0.71f, 0.71f, "0_6m_FR_" },
				{ "R",   1.0f,  0.0f, "0_6m_RR_" },
				{ "L",  -1.0f,  0.0f, "0_6m_LL_" },
				{ "B",   0.0f, -1.0f, "0_6m_B_" },
				{ "BL", -0.71f,-0.71f, "0_6m_BL_" },
				{ "BR",  0.71f,-0.71f, "0_6m_BR_" },
			};
			// 10a. Brief 133ms combat tap (< 10 cm remaining coast) falls back to Walk_Stop / Idle (no 0.6m step in place).
			{
				pred.Reset();
				Movement::SmoothMover sm;
				sm.Reset();
				QueryFeatures q{};
				double t = 0.0;
				float px = 0.0f, py = 0.0f;
				for (int i = 0; i < 18; ++i) {
					pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = px, .capY = py, .hasNativeSpeed = true }, q, WithCombatSpeeds());
					t += dt;
				}
				for (int i = 0; i < 8; ++i) {
					const auto so = sm.StepStrafe(0.0f, 1.0f, 3.60f, 0.0f, dt);
					px += so.velX * dt; py += so.velY * dt;
					pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = px, .capY = py, .moveY = 1.0f,
						.hasNativeSpeed = true, .nativeSpeedMps = 3.60f }, q, WithCombatSpeeds());
					t += dt;
				}
				const auto startMatch = MotionMatcher::SearchStrafe(db, q, 0, 0, true);
				const auto soRel = sm.StepStrafe(0.0f, 0.0f, 0.0f, 0.0f, dt);
				px += soRel.velX * dt; py += soRel.velY * dt;
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capX = px, .capY = py, .hasNativeSpeed = true }, q, WithCombatSpeeds());
				const auto shortRel = MotionMatcher::SearchStrafe(db, q, startMatch.clipIndex, startMatch.localFrame, true);
				const auto& sc = db.clips[shortRel.clipIndex];
				Check(!sc.isMicroStep && (sc.isStop || sc.gait == ClipGait::kIdle),
					"Brief 133ms combat tap (< 20cm remaining coast) falls back to Walk_Stop / Idle instead of 0.6m micro-step");
			}
			// 10b. Genuine >= 20cm coasting micro-step release selects exact 8-way clip, aborts if stopped
			//      early, breaks out on WASD, and settles cleanly at first double-foot plant.
			for (const auto& tc : taps) {
				QueryFeatures q{};
				q.strafeMode = true;
				q.isMoving = false;
				q.desiredSpeedXY = 0.0f;
				q.actualSpeedXY = 1.40f;
				q.smoothedSpeedXY = 1.40f;
				q.lFootLocal[0] = -0.18f; q.lFootLocal[1] =  0.10f; q.lFootLocal[2] = 0.115f;
				q.rFootLocal[0] =  0.15f; q.rFootLocal[1] = -0.15f; q.rFootLocal[2] = 0.115f;
				q.trajPosXY[0][0] = -tc.mx * 0.18f; q.trajPosXY[0][1] = -tc.my * 0.18f;
				q.trajPosXY[1][0] =  tc.mx * 0.20f; q.trajPosXY[1][1] =  tc.my * 0.20f;
				q.trajPosXY[2][0] =  tc.mx * 0.32f; q.trajPosXY[2][1] =  tc.my * 0.32f;
				q.trajPosXY[3][0] =  tc.mx * 0.38f; q.trajPosXY[3][1] =  tc.my * 0.38f;
				q.trajPosXY[4][0] =  tc.mx * 0.40f; q.trajPosXY[4][1] =  tc.my * 0.40f;
				for (int k = 0; k < 5; ++k) { q.trajDirXY[k][1] = 1.0f; }

				const auto relMatch = MotionMatcher::SearchStrafe(db, q, 0, 0, true);
				const auto& mc = db.clips[relMatch.clipIndex];
				if (!mc.isMicroStep || !Contains(mc.name, tc.expectedSubstr)) {
					std::fprintf(stderr, "  Micro-step tap %s picked '%s' (f=%u, spd=%.2f)\n",
						tc.label, mc.name.c_str(), relMatch.localFrame, q.actualSpeedXY);
				}
				Check(mc.isMicroStep && Contains(mc.name, tc.expectedSubstr) && relMatch.localFrame < 12u,
					"Coasting combat tap (>= 20cm remaining) selects exact directional Avoidance 0.6m micro-step");

				// Early stationary abort during travel phase (f < microStepZeroSpeedFrame) -> Stand_Idle_Loop!
				QueryFeatures qStopped{};
				qStopped.strafeMode = true;
				qStopped.isMoving = false;
				qStopped.actualSpeedXY = 0.04f;
				qStopped.smoothedSpeedXY = 0.04f;
				for (int k = 0; k < 5; ++k) { qStopped.trajDirXY[k][1] = 1.0f; }
				const auto abortMatch = MotionMatcher::SearchStrafe(db, qStopped, relMatch.clipIndex, 4, false);
				Check(abortMatch.switched && db.clips[abortMatch.clipIndex].gait == ClipGait::kIdle,
					"Stationary capsule aborts combat micro-step travel phase to Idle (no stepping in place)");

				// Re-pressing WASD mid-micro-step yields immediately into active movement!
				QueryFeatures qResume = q;
				qResume.isMoving = true;
				qResume.desiredSpeedXY = 3.60f;
				qResume.moveLocalX = tc.mx;
				qResume.moveLocalY = tc.my;
				qResume.trajPosXY[2][0] = tc.mx * 1.1f; qResume.trajPosXY[2][1] = tc.my * 1.1f;
				qResume.trajPosXY[3][0] = tc.mx * 1.8f; qResume.trajPosXY[3][1] = tc.my * 1.8f;
				qResume.trajPosXY[4][0] = tc.mx * 3.0f; qResume.trajPosXY[4][1] = tc.my * 3.0f;
				const auto resumeMatch = MotionMatcher::SearchStrafe(db, qResume, relMatch.clipIndex, 10, false);
				Check(resumeMatch.switched && !db.clips[resumeMatch.clipIndex].isMicroStep,
					"Re-pressing WASD mid-micro-step immediately yields to active strafe movement");

				// Once settled past microStepSettleFrame at 0 m/s, hands cleanly back to Stand_Idle_Loop!
				const auto settledMatch = MotionMatcher::SearchStrafe(
					db, qStopped, relMatch.clipIndex, static_cast<std::int32_t>(mc.microStepSettleFrame) + 1, false);
				Check(settledMatch.switched && db.clips[settledMatch.clipIndex].gait == ClipGait::kIdle,
					"Settled Avoidance 0.6m micro-step hands cleanly back to Stand_Idle_Loop");
			}

			// Sustained Walk_Loop_F release must keep selecting Walk_Stop_F (never hijacked by micro-step!).
			std::int32_t walkLoopF = -1;
			for (std::size_t i = 0; i < db.clips.size(); ++i) {
				if (db.clips[i].name == "M_Neutral_Walk_Loop_F") {
					walkLoopF = static_cast<std::int32_t>(i);
					break;
				}
			}
			Check(walkLoopF >= 0, "Found M_Neutral_Walk_Loop_F in combat.mmdb");
			if (walkLoopF >= 0) {
				pred.Reset();
				QueryFeatures q{};
				double t = 0.0;
				float py = 0.0f;
				for (int i = 0; i < 30; ++i) {
					py += 1.80f * dt;
					pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = py, .moveY = 1.0f, .walkMode = true,
						.hasNativeSpeed = true, .nativeSpeedMps = 1.80f }, q, WithCombatSpeeds());
					t += dt;
				}
				pred.UpdateAndPredictStrafe({ .timeSec = t, .capY = py + 1.60f * dt, .walkMode = true,
					.hasNativeSpeed = true }, q, WithCombatSpeeds());
				const auto stopRes = MotionMatcher::SearchStrafe(db, q, walkLoopF, 12, true);
				Check(db.clips[stopRes.clipIndex].isStop && !db.clips[stopRes.clipIndex].isMicroStep,
					"Releasing sustained Walk_Loop_F still selects Walk_Stop (never hijacked by micro-step)");
			}
		}

		std::printf("  [OK] combat.mmdb 8-way strafe matching (%zu clips, %zu frames)\n",
			db.clips.size(), db.frames.size());
	}

	// Starfield walks at 1.09 m/s with a raised weapon and runs back at 4.4 m/s, faster than the clip.
	void TestArmedStarfieldSpeeds()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_combat/combat.mmdb", err)) return Check(false, "Load the combat clips for Starfield's speeds");
		const auto startsAt = [&](float speed) {
			QueryFeatures q{};
			q.isMoving = q.walkMode = q.strafeMode = true;
			q.actualSpeedXY = speed;
			q.desiredSpeedXY = 1.09f;
			q.moveLocalY = 1.0f;
			return std::ranges::count_if(db.clips, [&](const ClipEntry& c) {
				return c.isStart && MotionMatcher::IsClipAllowedForStrafe(c, q, false, 0u, &db);
			});
		};
		Check(startsAt(0.2f) > 0, "A standing armed body steps off with a start clip");
		Check(startsAt(1.09f) == 0, "Changing direction at Starfield's armed walk never steps off from a stand");

		int backward = 0;
		for (const auto& c : db.clips) {
			if (!c.isLoop || c.gait != ClipGait::kRunLoop || !Contains(c.name, "_Loop_B")) continue;
			++backward;
			const auto limits = MotionMatcher::GetGroundedLimits(c, {}, true);
			const float root = db.frames[c.startFrameIndex].rootSpeedXY;
			Check(root * limits.maxRate * limits.maxStrideScale >= 4.4f, "Armed legs keep up with Starfield's backward run");
		}
		Check(backward > 0, "Find a backward run");
	}

	void TestCombatStrafeSmoothMover()
	{
		using Movement::RootMotionDrive;
		using Movement::RootMotionMode;
		using Movement::SmoothMover;

		constexpr float dt = 1.0f / 60.0f;
		SmoothMover mover;
		mover.Reset();

		// 1. 0 ms C1 start from standstill strafing RIGHT (+X) with camYaw = 0:
		//    Must accelerate immediately on frame 1, keep 0 Y drift, reach targetSpeed, and NEVER output yawVelRadS.
		auto out1 = mover.StepStrafe(1.0f, 0.0f, 3.60f, 0.0f, dt);
		Check(out1.velX > 0.12f && std::abs(out1.velY) < 1e-5f,
			"StepStrafe: immediate C1 frame-1 acceleration along +X strafe with zero lateral drift");
		Check(out1.yawVelRadS == 0.0f, "StepStrafe: yawVelRadS is strictly 0.0 on start");
		for (int i = 0; i < 60; ++i) {
			out1 = mover.StepStrafe(1.0f, 0.0f, 3.60f, 0.0f, dt);
			Check(out1.yawVelRadS == 0.0f, "StepStrafe: yawVelRadS stays 0.0 during strafe cruise");
		}
		Check(std::abs(out1.velX - 3.60f) < 0.06f && std::abs(out1.velY) < 1e-4f,
			"StepStrafe: converges cleanly to Starfield native strafe speed (3.60 m/s)");

		// 2. 180-deg A<->D Combat Pivot (strafing RIGHT +3.60 m/s -> tap LEFT -X):
		//    Must brake straight through 0 m/s with 0.000 m/s Y-axis U-turn drift, flag inReversalBrake,
		//    and then accelerate smoothly to -3.60 m/s.
		bool sawRevBrake = false;
		bool crossedZeroCleanly = false;
		float prevVx = out1.velX;
		float maxYDrift = 0.0f;
		for (int i = 0; i < 60; ++i) {
			const auto o = mover.StepStrafe(-1.0f, 0.0f, 3.60f, 0.0f, dt);
			if (o.inReversalBrake) sawRevBrake = true;
			if (prevVx > 0.0f && o.velX <= 0.0f) crossedZeroCleanly = true;
			prevVx = o.velX;
			maxYDrift = std::max(maxYDrift, std::abs(o.velY));
			Check(o.yawVelRadS == 0.0f, "StepStrafe: yawVelRadS stays 0.0 during 180-deg pivot");
		}
		Check(sawRevBrake && crossedZeroCleanly, "StepStrafe: 180-deg A<->D pivot brakes straight through 0 m/s");
		Check(maxYDrift < 1e-4f, "StepStrafe: 180-deg A<->D pivot has 0.000 m/s perpendicular drift (no U-turn arc)");
		Check(mover.VelX() < -3.30f, "StepStrafe: accelerates cleanly into opposite direction after 180-deg pivot");

		// 3. 90-deg W->D Combat Box Cut (running forward +4.6 m/s -> snap RIGHT +X at 3.6 m/s):
		//    Lateral (+Y) momentum decays briskly with athletic ground traction while +X builds smoothly.
		mover.Reset();
		mover.SeedVelocity(0.0f, 4.60f);
		for (int i = 0; i < 18; ++i) {  // 300 ms
			const auto o = mover.StepStrafe(1.0f, 0.0f, 3.60f, 0.0f, dt);
			Check(o.yawVelRadS == 0.0f, "StepStrafe: yawVelRadS stays 0.0 during 90-deg box cut");
		}
		Check(mover.VelY() < 0.65f && mover.VelX() > 2.40f,
			"StepStrafe: 90-deg W->D box cut sheds forward inertia briskly and builds crisp +X strafe speed");

		mover.SeedVelocity(0, 9);
		for (int i = 1; i <= 240; ++i) {
			const auto v = mover.StepStrafe(0, 1, 9, i * dt * 2.5f, dt);
			Check(mover.Speed() <= 9.001f && std::abs(v.speed - mover.Speed()) < .001f,
				"StepStrafe: lateral momentum cannot stack on top of native sprint speed");
		}

		// 4. Mid-run ADS coast-down (running forward 4.6 m/s -> RMB ADS native speed drops to 1.85 m/s):
		//    Smooth deceleration with no instantaneous velocity cliff.
		mover.Reset();
		mover.SeedVelocity(0.0f, 4.60f);
		const auto adsF1 = mover.StepStrafe(0.0f, 1.0f, 1.85f, 0.0f, dt);
		Check(adsF1.velY < 4.60f && adsF1.velY > 4.20f,
			"StepStrafe: entering ADS mid-run coasts down smoothly (no velocity snap)");
		for (int i = 0; i < 30; ++i) {
			(void)mover.StepStrafe(0.0f, 1.0f, 1.85f, 0.0f, dt);
		}
		Check(std::abs(mover.VelY() - 1.85f) < 0.05f,
			"StepStrafe: ADS coast-down settles cleanly to exact native ADS speed (1.85 m/s)");

		// 5. RootMotionMode::kStop and kLandHold 1:1 tracking to exact 0.0 m/s.
		mover.Reset();
		mover.SeedVelocity(0.0f, 3.80f);
		for (int i = 0; i < 25; ++i) {
			const float rmSpd = std::max(0.0f, 3.80f * (1.0f - static_cast<float>(i) / 18.0f));
			RootMotionDrive rm{ .mode = RootMotionMode::kStop, .speedMps = rmSpd };
			(void)mover.StepStrafe(0.0f, 0.0f, 0.0f, 0.0f, dt, {}, false, rm);
		}
		Check(mover.Speed() < 0.01f, "StepStrafe: kStop root-motion coupling settles cleanly to 0.0 m/s");

		mover.Reset();
		mover.SeedVelocity(2.50f, 0.0f);
		for (int i = 0; i < 12; ++i) {
			RootMotionDrive rm{ .mode = RootMotionMode::kLandHold, .speedMps = 0.0f };
			(void)mover.StepStrafe(1.0f, 0.0f, 3.60f, 0.0f, dt, {}, false, rm);
		}
		Check(mover.Speed() < 0.05f, "StepStrafe: kLandHold pins planted Land_Stand feet even while WASD is held");

		// 6. A hard lock with held input takes precedence over root motion on the very first tick.
		mover.Reset();
		mover.SeedVelocity(0.0f, 4.25f);
		const auto locked = mover.StepStrafe(0.0f, 1.0f, 0.0f, 0.0f, dt, {}, false, { RootMotionMode::kStop, 3.0f, false });
		Check(locked.velX == 0 && locked.velY == 0 && mover.Speed() == 0, "StepStrafe: lock zeroes command and internal velocity immediately");

		// 7. Combat Strafe Distance-Matched Stop prediction vs SmoothMover::StepStrafe 2-piece braking
		//    (verifies < 2 cm accuracy across 2.35 m/s crisp threshold + Combat Stop PlayRate never slow-mos).
		{
			auto checkStrafePred = [&](const SmoothMover::Config& cfg, float initSpeed, bool crouch) {
				SmoothMover sm;
				sm.SeedVelocity(0.0f, initSpeed);
				const float pred = StopDistanceMatcher::PredictRemainingStopDistM({
					.speedMps = initSpeed,
					.speedScale = 1.0f,
					.stopDragRate = cfg.stopDragRate,
					.stopLinearDecelMps2 = cfg.stopLinearDecelMps2,
					.combatStrafeMode = true,
					.isCrouching = crouch,
					.discreteDtSec = dt,
				});
				float simDist = 0.0f;
				for (int i = 0; i < 120; ++i) {
					const auto so = sm.StepStrafe(0.0f, 0.0f, 0.0f, 0.0f, dt, cfg, crouch);
					simDist += so.speed * dt;
					if (so.speed <= 1e-4f) break;
				}
				Check(std::abs(pred - simDist) < 0.02f,
					"Combat Strafe closed-form 2-piece stop distance matches StepStrafe within 2 cm");
				return simDist;
			};
			const SmoothMover::Config defaultCfg{};
			const auto respCfg = OSF::Locomotion::Config::FeelProfile::MakePreset(
				OSF::Locomotion::Config::FeelPreset::kNatural).mover;
			const auto snapCfg = OSF::Locomotion::Config::FeelProfile::MakePreset(
				OSF::Locomotion::Config::FeelPreset::kSnappy).mover;
			(void)checkStrafePred(defaultCfg, 4.25f, false);
			(void)checkStrafePred(defaultCfg, 1.85f, false);
			(void)checkStrafePred(defaultCfg, 2.00f, true);
			const float respRunStop = checkStrafePred(respCfg, 4.25f, false);
			const float snapRunStop = checkStrafePred(snapCfg, 4.25f, false);
			const float respAdsStop = checkStrafePred(respCfg, 1.85f, false);
			const float snapAdsStop = checkStrafePred(snapCfg, 1.85f, false);
			const float respCrStop  = checkStrafePred(respCfg, 2.00f, true);
			const float snapCrStop  = checkStrafePred(snapCfg, 2.00f, true);
			Check(snapRunStop < respRunStop * 0.70f && snapAdsStop < respAdsStop * 0.70f && snapCrStop < respCrStop * 0.70f,
				"Snappy Combat Strafe stops are markedly shorter than Natural across Run, Walk/ADS, and Crouch");

			// Verify Combat Strafe ComputeGroundedPlayRate fallback on Stop never drops into 0.65x slow-mo!
			const float combatBrakeRate = MotionMatcher::ComputeGroundedPlayRate(
				/*actualSpeed=*/0.40f, /*clipRootSpeed=*/2.00f, 1.0f,
				/*combatMode=*/true, false, false, false, 1.0f,
				/*fadingOut=*/false, /*isStop=*/true, /*crispStops=*/true);
			Check(combatBrakeRate >= 1.15f,
				"Combat Strafe Stop fallback playRate accelerates to catch up instead of dropping to 0.65x slow-mo");

			// End-to-end 60 Hz closed-loop Combat Strafe Distance-Matched Stop simulation across
			// Forward Run, Left Strafe, Backpedal, Walk/ADS, Sprint, and Crouch stops in combat.mmdb!
			MotionDatabase cdb;
			std::string cErr;
			if (cdb.LoadFromFile("assets/gasp_combat/combat.mmdb", cErr)) {
				auto runStrafeStop = [&](const char* label, OSF::Locomotion::Config::FeelPreset preset,
				                         float moveX, float moveY, float targetSpd, bool sprint, bool walk, bool crouch) {
					const auto prof = OSF::Locomotion::Config::FeelProfile::MakePreset(preset);
					SmoothMover sm;
					TrajectoryPredictor tp;
					QueryFeatures q{};
					q.lFootLocal[0] = -0.14f; q.lFootLocal[1] =  0.18f; q.lFootLocal[2] = 0.12f;
					q.rFootLocal[0] =  0.14f; q.rFootLocal[1] = -0.18f; q.rFootLocal[2] = 0.13f;
					float px = 0.0f, py = 0.0f;
					double t = 0.0;
					for (int i = 0; i < 40; ++i) {
						const auto so = sm.StepStrafe(moveX, moveY, targetSpd, 0.0f, dt, prof.mover, crouch);
						px += so.velX * dt; py += so.velY * dt;
						tp.UpdateHistoryStrafe({ .timeSec = t, .capX = px, .capY = py, .moveX = moveX, .moveY = moveY,
							.sprintHeld = sprint, .walkMode = walk, .isCrouching = crouch, .hasNativeSpeed = true,
							.nativeSpeedMps = targetSpd, .hasAuthVel = true, .authVelX = so.velX,
							.authVelY = so.velY }, q, WithCombatSpeeds(prof.trajectory));
						tp.PredictFutureStrafe(q);
						t += dt;
					}
					for (int i = 0; i < 2; ++i) {
						const auto so = sm.StepStrafe(0.0f, 0.0f, 0.0f, 0.0f, dt, prof.mover, crouch);
						px += so.velX * dt; py += so.velY * dt;
						tp.UpdateHistoryStrafe({ .timeSec = t, .capX = px, .capY = py, .isCrouching = crouch,
							.hasNativeSpeed = true, .hasAuthVel = true, .authVelX = so.velX,
							.authVelY = so.velY }, q, WithCombatSpeeds(prof.trajectory));
						tp.PredictFutureStrafe(q);
						t += dt;
					}
					const auto entry = MotionMatcher::SearchStrafe(cdb, q, -1, 0, true);
					const auto& sc = cdb.clips[entry.clipIndex];
					Check(sc.isStop && !sc.isMicroStep, "Combat Strafe stop sim enters a valid Stop clip");
					if (!sc.isStop || sc.isMicroStep) return;

					float curTime = static_cast<float>(entry.localFrame) / sc.fps;
					float rate = StopDistanceMatcher::ComputeCursorPlayRate(
						cdb, sc, curTime, dt, q.actualSpeedXY, q.predictedStopDistM,
						1.0f, q.crispStops, true, q.predictedStopTimeSec).playRate;
					float frameAtZero = -1.0f;
					bool monotonic = true;
					for (int i = 0; i < 80; ++i) {
						const auto so = sm.StepStrafe(0.0f, 0.0f, 0.0f, 0.0f, dt, prof.mover, crouch);
						px += so.velX * dt; py += so.velY * dt;
						tp.UpdateHistoryStrafe({ .timeSec = t, .capX = px, .capY = py, .isCrouching = crouch,
							.hasNativeSpeed = true, .hasAuthVel = true, .authVelX = so.velX,
							.authVelY = so.velY }, q, WithCombatSpeeds(prof.trajectory));
						tp.PredictFutureStrafe(q);
						t += dt;

						const auto stepOut = StopDistanceMatcher::ComputeCursorPlayRate(
							cdb, sc, curTime, dt, q.actualSpeedXY, q.predictedStopDistM,
							1.0f, q.crispStops, true, q.predictedStopTimeSec);
						rate += (stepOut.playRate - rate) * OSF::Locomotion::Math::ExpAlpha(dt, 0.045f);
						const float nextT = std::min(sc.DurationSec(), curTime + dt * rate);
						if (nextT < curTime - 1e-6f) monotonic = false;
						curTime = nextT;
						if (frameAtZero < 0.0f && so.speed <= 0.04f) {
							frameAtZero = curTime * sc.fps;
							break;
						}
					}
					const float errF = std::abs(frameAtZero - static_cast<float>(sc.stopZeroSpeedFrame));
					std::printf("    StrafeStop %-16s: clip=%-32s entryF=%2u zeroF=%2u at0=%.1f (err=%.1ff)\n",
						label, sc.name.c_str(), entry.localFrame, sc.stopZeroSpeedFrame, frameAtZero, errF);
					Check(monotonic && frameAtZero >= 0.0f && errF <= 3.5f,
						"Combat Strafe Distance-Matched Stop lands within <= 3.5f of stopZeroSpeedFrame at 0 m/s");
				};
				using OSF::Locomotion::Config::FeelPreset;
				runStrafeStop("Resp Run F",    FeelPreset::kNatural, 0.0f,  1.0f, 4.25f, false, false, false);
				runStrafeStop("Resp Strafe L", FeelPreset::kNatural, -1.0f, 0.0f, 3.60f, false, false, false);
				runStrafeStop("Resp Back B",   FeelPreset::kNatural, 0.0f, -1.0f, 3.10f, false, false, false);
				runStrafeStop("Resp Walk/ADS", FeelPreset::kNatural, 0.0f,  1.0f, 1.85f, false, true,  false);
				runStrafeStop("Resp Sprint F", FeelPreset::kNatural, 0.0f,  1.0f, 6.00f, true,  false, false);
				runStrafeStop("Resp Crouch F", FeelPreset::kNatural, 0.0f,  1.0f, 2.00f, false, false, true);
				runStrafeStop("Snap Run F",    FeelPreset::kSnappy,     0.0f,  1.0f, 4.25f, false, false, false);
				runStrafeStop("Snap Strafe L", FeelPreset::kSnappy,     -1.0f, 0.0f, 3.60f, false, false, false);
				runStrafeStop("Snap Walk/ADS", FeelPreset::kSnappy,     0.0f,  1.0f, 1.85f, false, true,  false);
				runStrafeStop("Snap Sprint F", FeelPreset::kSnappy,     0.0f,  1.0f, 6.00f, true,  false, false);
				runStrafeStop("Snap Crouch F", FeelPreset::kSnappy,     0.0f,  1.0f, 2.00f, false, false, true);

				// 8. Combat sideways-to-sprint & backward-to-sprint transition eligibility across [1.0, 3.5] m/s:
				//    Must NEVER hit a zero-eligible-clip gap in [1.45, 1.99] m/s or fall back to standing idle,
				//    and SIMD vs scalar SearchStrafe must agree 100% identically.
				{
					MotionDatabase cdbScalar = cdb;
					cdbScalar.hasSearchIndex = false;
					cdbScalar.soaTrajBlocks.clear();
					const float testSpeeds[] = { 1.00f, 1.44f, 1.45f, 1.60f, 1.75f, 1.99f, 2.00f, 2.50f, 3.50f };
					for (float latSpd : testSpeeds) {
						// Sideways strafe -> forward sprint (strafeCut90 when latSpd >= 1.45)
						TrajectoryPredictor tpSpr;
						QueryFeatures qSpr{};
						double tS = 0.0;
						float pxS = 0.0f;
						for (int i = 0; i < 12; ++i) {
							pxS += latSpd * dt;
							tpSpr.UpdateAndPredictStrafe({ .timeSec = tS, .capX = pxS, .moveX = 1.0f,
								.hasNativeSpeed = true, .nativeSpeedMps = latSpd, .hasAuthVel = true,
								.authVelX = latSpd }, qSpr, WithCombatSpeeds());
							tS += dt;
						}
						// Request forward Sprint while carrying lateral speed `latSpd`
						pxS += latSpd * dt;
						tpSpr.UpdateAndPredictStrafe({ .timeSec = tS, .capX = pxS, .moveY = 1.0f, .sprintHeld = true,
							.hasNativeSpeed = true, .nativeSpeedMps = 6.35f, .hasAuthVel = true,
							.authVelX = latSpd }, qSpr, WithCombatSpeeds());

						std::size_t eligibleCount = 0u;
						for (const auto& c : cdb.clips) {
							if (MotionMatcher::IsClipAllowedForStrafe(c, qSpr, false, 0u, &cdb)) {
								++eligibleCount;
							}
						}
						const auto resSimd = MotionMatcher::SearchStrafe(cdb, qSpr, -1, 0, true);
						const auto resScalar = MotionMatcher::SearchStrafe(cdbScalar, qSpr, -1, 0, true);
						const auto& picked = cdb.clips[resSimd.clipIndex];
						Check(eligibleCount > 0u,
							"Sideways-to-sprint combat transition always has eligible Sprint clips across 1.45..1.99 m/s");
						Check(picked.gait == ClipGait::kSprint && picked.gait != ClipGait::kIdle,
							"Sideways-to-sprint selects a valid Sprint clip (never standing idle)");
						Check(resSimd.clipIndex == resScalar.clipIndex && resSimd.localFrame == resScalar.localFrame,
							"Sideways-to-sprint SIMD and scalar SearchStrafe agree identically");

						// Backpedal -> forward sprint (strafeReversal when latSpd >= 1.45)
						QueryFeatures qRev = qSpr;
						qRev.strafeCut90 = false;
						qRev.strafeReversal = (latSpd >= 1.45f);
						const auto revSimd = MotionMatcher::SearchStrafe(cdb, qRev, -1, 0, true);
						const auto revScalar = MotionMatcher::SearchStrafe(cdbScalar, qRev, -1, 0, true);
						Check(cdb.clips[revSimd.clipIndex].gait == ClipGait::kSprint,
							"Backward-to-sprint transition at 1.45..1.99 m/s selects a valid Sprint clip");
						Check(revSimd.clipIndex == revScalar.clipIndex && revSimd.localFrame == revScalar.localFrame,
							"Backward-to-sprint SIMD and scalar SearchStrafe agree identically");
					}
				}
			}
		}

		std::printf("  [OK] Combat Strafe SmoothMover::StepStrafe physics (start, 180 pivot, 90 cut, ADS, stop, landHold, dist-stop)\n");
	}

	// Starfield's run swings a lowered pistol at 1.7 strides a second, whatever our legs do. Both arms carry a heavy weapon.
	void TestWeaponCarry()
	{
		constexpr float kSwingRad = 0.35f;
		constexpr std::size_t kRight = 0, kLeft = WeaponCarry::kArmBones, kOther = WeaponCarry::kBones;
		WeaponCarry::Joints arms{};
		std::iota(arms.begin(), arms.end(), std::size_t{ 0 });
		const auto turned = [](float rad) { return std::array<float, 4>{ std::sin(0.5f * rad), 0.0f, 0.0f, std::cos(0.5f * rad) }; };
		const auto arm = [&](float rad) {
			WeaponCarry::Rotations out;
			out.fill(turned(rad));
			return out;
		};
		for (const bool both : { false, true }) for (const float dt : { 1.0f / 30.0f, 1.0f / 60.0f, 1.0f / 144.0f }) {
			WeaponCarry carry;
			std::vector<Math::PoseJoint> pose(WeaponCarry::kBones + 1);
			const std::size_t held = both ? kLeft : kRight;
			float low = 10.0f, high = -10.0f, untouched = 0.0f;
			bool startsThere = false;
			for (int frame = 0; static_cast<float>(frame) * dt < 6.0f; ++frame) {
				const float time = static_cast<float>(frame) * dt;
				const float native = 0.5f + kSwingRad * std::cos(2.0f * std::numbers::pi_v<float> * 1.7f * time);
				for (auto& joint : pose) std::ranges::copy(turned(-1.0f), joint.rot);
				carry.Apply(pose, arms, arm(native), both, dt);
				if (frame == 0) startsThere = QuatAngleErrorRad(pose[held].rot, turned(native).data()) < 1e-3f;
				if (time > 3.0f) {
					const float shown = 2.0f * std::atan2(pose[held].rot[0], pose[held].rot[3]);
					low = std::min(low, shown);
					high = std::max(high, shown);
				}
				for (const auto joint : { both ? kOther : kLeft, kOther }) {
					untouched = std::max(untouched, QuatAngleErrorRad(pose[joint].rot, turned(-1.0f).data()));
				}
			}
			Check(startsThere, "A held weapon starts from Starfield's arms");
			Check(high - low < 0.13f * 2.0f * kSwingRad, "A held weapon drops Starfield's swing");
			Check(std::abs(0.5f * (low + high) - 0.5f) < 0.03f, "A held weapon keeps Starfield's pose");
			Check(untouched < 1e-3f, "A held weapon leaves other joints alone");

			carry.Apply(pose, arms, arm(1.5f), both, 0.0f);
			Check(QuatAngleErrorRad(pose[held].rot, turned(1.5f).data()) > 0.8f, "A paused hold stays put");
			carry.Reset();
			carry.Apply(pose, arms, arm(1.5f), both, dt);
			Check(QuatAngleErrorRad(pose[held].rot, turned(1.5f).data()) < 1e-3f, "A new hold forgets the last one");
		}
	}

	// Only a standing body has its waist limited. Stopping, drawing or a flick of the camera can leave the hips far outside.
	void TestReachingTwistLimit()
	{
		constexpr float kCapsuleRadS = 8.0f, kGainRadS = 4.0f;
		constexpr float kWaistRad = 0.84f;
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			for (const float spin : { 0.0f, 4.0f, -10.0f, 14.0f }) {  // rad/s
				for (const float behind : { 1.8f, -2.4f, 3.0f }) {
					for (const bool draws : { false, true }) {
						OffsetRootBoneController body;
						body.SyncCapsuleHeading(0.0f);
						float camera = behind, capsule = 0.0f, fastest = 0.0f, farthest = 0.0f;
						for (int i = 0; i < 2 * hz; ++i) {
							const float sec = i * dt;
							const float cameraRate = sec < 0.4f ? spin : 0.0f;
							camera += cameraRate * dt;
							const float before = body.VisualWorldHeading(capsule);
							capsule += std::clamp(8.5f * Math::WrapPi(camera - capsule), -kCapsuleRadS, kCapsuleRadS) * dt;
							if (!draws && sec < 0.15f) {
								body.Update(capsule, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, {}, true);
							} else {
								body.UpdateCombatStationary(capsule, camera, 0.0f, false, cameraRate, dt);
								body.ClampCombatPelvisTwist(capsule, camera, 0.0f, kWaistRad);
							}
							const float turned = std::abs(Math::WrapPi(body.VisualWorldHeading(capsule) - before));
							fastest = std::max(fastest, turned - std::max(kCapsuleRadS, std::abs(cameraRate) + kGainRadS) * dt);
							farthest = std::max(farthest, std::abs(body.VisualYawOffsetCw()));
						}
						if (fastest >= 0.01f) std::printf("  %d fps, camera %.1f rad behind and spinning at %.0f rad/s, %s: %.1f deg too fast\n", hz, behind, spin, draws ? "draws" : "stops", fastest * Math::kRadToDeg);
						Check(fastest < 0.01f, "A body outside of the waist limit turns little faster than the capsule or the camera");
						Check(farthest <= OffsetRootBoneController::kMaxCombatComFromCapRad + 1e-4f, "The hips stay within reach of the capsule meanwhile");
						Check(std::abs(Math::WrapPi(camera - body.VisualWorldHeading(capsule))) <= kWaistRad + 0.01f, "The hips end up within the waist limit");
					}
				}
			}
		}
	}

	// A turn clip can have the body far ahead of the capsule. Running off in the middle of it must not cut the hips back.
	void TestRunningOffDuringTurn()
	{
		constexpr float kFastestRadS = 12.0f;
		for (const int hz : { 30, 60, 120, 144 }) {
			const float dt = 1.0f / hz;
			for (const float side : { -1.0f, 1.0f }) {
				OffsetRootBoneController body;
				body.SyncCapsuleHeading(0.0f);
				const float camera = side * 2.4f;
				for (int i = 0; i < hz / 2; ++i) {
					body.UpdateCombatStationary(0.0f, camera, -side * 4.0f, true, 0.0f, dt);
					body.ClampCombatPelvisTwist(0.0f, camera, -side * 1.0f, 0.84f);
				}
				float before = body.VisualYawOffsetCw(), fastest = 0.0f;
				Check(std::abs(before) > 1.6f, "The turn has the body far ahead of the capsule");
				for (int i = 0; i < hz; ++i) {
					body.Update(0.0f, 0.0f, 1.0f, OffsetRootMode::kInterpolate, false, dt, {}, true);
					fastest = std::max(fastest, std::abs(body.VisualYawOffsetCw() - before) / dt);
					before = body.VisualYawOffsetCw();
				}
				if (fastest > kFastestRadS) std::printf("  %d fps: runs off at %.0f rad/s\n", hz, fastest);
				Check(fastest < kFastestRadS, "Running off during a turn does not cut the hips back to the capsule");
				Check(std::abs(before) < 0.02f, "The body faces the way of the capsule again");
			}
		}
	}
}

int main()
{
	std::printf("Running OSF Locomotion Combat Strafe & Lower-Body Mask tests...\n");
	TestLowerBodyAimPreservation();
	TestWeaponCarry();
	TestCombatDatabaseAndMatcher();
	TestArmedStarfieldSpeeds();
	TestCombatStrafeSmoothMover();
	TestReachingTwistLimit();
	TestRunningOffDuringTurn();
	if (g_failures > 0) {
		std::fprintf(stderr, "CombatStrafeTest FAILED (%d failure(s))\n", g_failures);
		return 1;
	}
	std::printf("ALL CombatStrafeTest PASSED!\n");
	return 0;
}
