#include "Animation/AirborneController.h"
#include "Animation/BlendStack.h"
#include "Animation/FootLockIK.h"
#include "Animation/SlideController.h"
#include "Audio/FootstepController.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"
#include "Movement/SmoothMover.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Audio;
	using namespace OSF::Locomotion::Matching;

	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
			++g_failures;
		}
	}

	bool Contains(const std::string& a_s, const char* a_sub)
	{
		return a_s.find(a_sub) != std::string::npos;
	}

	void TestDatabaseJumpClassificationAndGroundedExclusion(const MotionDatabase& a_db)
	{
		std::uint32_t startCnt = 0;
		std::uint32_t offCnt = 0;
		std::uint32_t fallCnt = 0;
		std::uint32_t landLightCnt = 0;
		std::uint32_t landHeavyCnt = 0;
		std::uint32_t landRollCnt = 0;
		std::uint32_t landStumbleCnt = 0;
		std::uint32_t slideCnt = 0;

		for (const auto& c : a_db.clips) {
			if (c.isSlide) {
				++slideCnt;
				Check(c.gait == ClipGait::kSlide, "Slide clip classifies as ClipGait::kSlide");
				Check(!c.isJump && !c.isStart && !c.isStop && !c.isTurn && !c.isTransition && !c.isCrouch,
					"Slide clip does not set jump or grounded Start/Stop/Turn/Transition/Crouch flags");
				continue;
			}
			if (!c.isJump) continue;
			Check(c.gait == ClipGait::kJump, "Jump clip classifies as ClipGait::kJump");
			Check(!c.isStart && !c.isStop && !c.isTurn && !c.isTransition && !c.isCrouch && !c.isSlide,
				"Jump clip does not set grounded Start/Stop/Turn/Transition/Crouch/Slide flags");

			switch (c.jumpKind) {
			case JumpClipKind::kStart:       ++startCnt; break;
			case JumpClipKind::kStepOff:     ++offCnt; break;
			case JumpClipKind::kFallLoop:    ++fallCnt; break;
			case JumpClipKind::kLandLight:   ++landLightCnt; break;
			case JumpClipKind::kLandHeavy:   ++landHeavyCnt; break;
			case JumpClipKind::kLandRoll:    ++landRollCnt; break;
			case JumpClipKind::kLandStumble: ++landStumbleCnt; break;
			default: break;
			}
		}

		Check(startCnt == 8u, "Database has 8 M_Relaxed Jump_F_Start clips (4 gaits x L/R)");
		Check(offCnt == 4u, "Database has 4 M_Relaxed Jump_F_Off ledge step-off clips");
		Check(fallCnt == 1u, "Database has 1 M_Relaxed Jump_Loop_Fall clip");
		Check(landLightCnt == 8u, "Database has 8 M_Relaxed Jump_F_Land Light clips");
		Check(landHeavyCnt == 8u, "Database has 8 M_Relaxed Jump_F_Land Heavy clips");
		Check(landRollCnt == 2u, "Database has 2 Parkour Jump_F_Land_Roll clips (L/R)");
		Check(landStumbleCnt == 2u, "Database has 2 Heavy Jump_F_Land_Stumble clips (L/R)");
		Check(slideCnt == 11u, "Database has 11 M_Relaxed Slide_FootOut clips (Into/Loop/Out)");

		// Verify grounded MotionMatcher NEVER selects any jump or slide clip across all gaits/stances.
		for (int mode = 0; mode < 5; ++mode) {
			QueryFeatures q{};
			q.isCrouching = (mode == 4);
			q.walkMode = (mode == 1);
			q.sprintHeld = (mode == 3);
			q.actualSpeedXY = (mode == 0) ? 0.0f : (mode == 1 ? 1.6f : (mode == 2 ? 4.2f : (mode == 3 ? 6.2f : 1.5f)));
			q.smoothedSpeedXY = q.actualSpeedXY;
			q.desiredSpeedXY = q.actualSpeedXY;
			q.isMoving = (mode != 0);
			for (int k = 1; k < 5; ++k) {
				q.trajDirXY[k][1] = 1.0f;
				q.trajPosXY[k][1] = q.desiredSpeedXY * (k * 0.2f);
			}
			const auto res = MotionMatcher::Search(a_db, q, -1, 0, true);
			Check(res.clipIndex < a_db.clips.size() && !a_db.clips[res.clipIndex].isJump && !a_db.clips[res.clipIndex].isSlide,
				"Grounded MotionMatcher::Search never picks a jump or slide clip");
		}
	}

	void TestStandard1GStandJumpAndLightLanding(const MotionDatabase& a_db)
	{
		AirborneController ctrl;
		ctrl.Configure(a_db);
		Check(ctrl.IsConfigured(), "AirborneController configures cleanly from holstered.mmdb");
		Check(ctrl.JumpClipCount() == 33u, "AirborneController indexes all 33 jump/fall/land/roll/stumble clips");

		constexpr float dt = 1.0f / 60.0f;
		double t = 0.0;
		float z = 0.0f;
		float vz = 0.0f;
		std::int32_t curClip = -1;
		float curTime = 0.0f;

		// 1. Grounded frame
		{
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			const auto st = ctrl.Update(a_db, in, curClip, curTime);
			Check(!st.ownsPose && !st.shouldYieldToVanilla && st.phase == AirbornePhase::kGrounded,
				"Grounded frame stays in kGrounded");
		}

		// 2. Jump takeoff from Stand (Lfoot ahead -> picks Stand_Lfoot)
		t += dt;
		vz = 4.6f;
		z += vz * dt;
		{
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.jumpPressed = true;
			in.inJumpState = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 1;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = false;
			in.isInAir = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			in.liveLFootY = 0.12f;
			in.liveRFootY = -0.05f;
			const auto st = ctrl.Update(a_db, in, curClip, curTime);
			Check(st.ownsPose && st.isAirbornePose && st.switchedClip && st.phase == AirbornePhase::kJumpStart,
				"iSyncJumpState==1 enters kJumpStart immediately");
			Check(st.clipIndex >= 0 && Contains(a_db.clips[st.clipIndex].name, "Start_Stand_"),
				"Standing jump picks an M_Relaxed_Jump_F_Start_Stand_* clip");
			Check(st.entryTimeSec > 0.50f && st.entryTimeSec < 0.80f,
				"Stand jump enters at baked UE 5.8 launch entry window (~f=19..20)");
			Check(std::abs(st.playRate - 1.0f) < 0.03f, "1.0G takeoff playRate is ~1.0x");
			curClip = st.clipIndex;
			curTime = st.entryTimeSec;
		}

		// 3. Simulate 1G parabola until touchdown (peak ~1.08m, impact ~-4.6 m/s -> Light land!)
		bool landed = false;
		for (int i = 0; i < 90; ++i) {
			t += dt;
			vz -= 9.81f * dt;
			z += vz * dt;
			curTime += dt;
			const bool touched = (z <= 0.0f);
			if (touched) {
				z = 0.0f;
				vz = 0.0f;
			}
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.inJumpState = !touched;
			in.hasSyncJumpState = true;
			in.syncJumpState = touched ? 0 : (vz < 0.0f ? 2 : 1);
			in.hasIsTouchingGround = true;
			in.isTouchingGround = touched;
			in.isInAir = !touched;
			in.isLandingGraph = touched;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			in.hasGroundDistance = true;
			in.groundDistanceM = z;
			in.liveLFootY = -0.04f;
			in.liveRFootY = 0.11f;

			const auto st = ctrl.Update(a_db, in, curClip, curTime);
			if (st.switchedClip) {
				curClip = st.clipIndex;
				curTime = st.entryTimeSec;
			}
			if (st.justTouchedDown) {
				landed = true;
				Check(st.phase == AirbornePhase::kLanding && st.isLandingPose && !st.isAirbornePose,
					"Touchdown transitions cleanly to kLanding (isLandingPose=true, isAirbornePose=false)");
				Check(!st.isHeavyLanding, "Normal 1G jump (~1.08m) triggers Light landing (not Heavy)");
				Check(curClip >= 0 && Contains(a_db.clips[curClip].name, "Land_Stand_Light"),
					"Stationary 1G touchdown picks M_Relaxed_Jump_F_Land_Stand_Light_*");
				break;
			}
		}
		Check(landed, "1G stand jump reaches touchdown and enters kLanding");

		// 4. Advance landing recovery until clean handoff back to kGrounded
		bool recovered = false;
		for (int i = 0; i < 45; ++i) {
			t += dt;
			curTime += dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = 0.0f;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			const auto st = ctrl.Update(a_db, in, curClip, curTime);
			if (st.justFinishedLanding) {
				recovered = true;
				Check(st.phase == AirbornePhase::kGrounded && !st.ownsPose,
					"Landing recovery hands back cleanly to grounded motion matching");
				break;
			}
		}
		Check(recovered, "Standing light landing completes smooth upright recovery within 0.75s");
	}

	void TestLedgeStepOffFallLoopHeavyRunLandAndBunnyHop(const MotionDatabase& a_db)
	{
		AirborneController ctrl;
		ctrl.Configure(a_db);

		constexpr float dt = 1.0f / 60.0f;
		double t = 0.0;
		float z = 4.2f;
		float vz = 0.0f;
		std::int32_t curClip = -1;
		float curTime = 0.0f;

		// Seed grounded running on a 4.2m ledge
		{
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.actualSpeedXY = 4.2f;
			in.hasMoveIntent = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			(void)ctrl.Update(a_db, in, curClip, curTime);
		}

		// Step off ledge while running (iSyncJumpState == 2 without JumpStart!)
		t += dt;
		vz = -0.3f;
		z += vz * dt;
		{
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.actualSpeedXY = 4.2f;
			in.hasMoveIntent = true;
			in.inJumpState = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 2;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = false;
			in.isInAir = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			in.liveLFootY = -0.1f;
			in.liveRFootY = 0.2f;
			const auto st = ctrl.Update(a_db, in, curClip, curTime);
			Check(st.phase == AirbornePhase::kStepOff && st.switchedClip,
				"Running off a ledge enters kStepOff");
			Check(st.clipIndex >= 0 && Contains(a_db.clips[st.clipIndex].name, "Off_Run_Lfoot"),
				"Running step-off with Rfoot forward pose-matches M_Relaxed_Jump_F_Off_Run_Lfoot (where RF is forward)");
			curClip = st.clipIndex;
			curTime = st.entryTimeSec;
		}

		// Fall 4.2m -> should transition StepOff -> FallLoop -> Heavy Run Land (with no premature mid-air squat)!
		bool sawFallLoop = false;
		bool sawPreLand = false;
		bool sawHeavyRunLand = false;
		for (int i = 0; i < 100; ++i) {
			t += dt;
			vz -= 9.81f * dt;
			z += vz * dt;
			curTime += dt;
			const bool touched = (z <= 0.0f);
			if (touched) {
				z = 0.0f;
				vz = 0.0f;
			}
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.actualSpeedXY = 4.1f;
			in.hasMoveIntent = true;
			in.inJumpState = !touched;
			in.hasSyncJumpState = true;
			in.syncJumpState = touched ? 0 : 2;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = touched;
			in.isInAir = !touched;
			in.isLandingGraph = touched;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			in.hasGroundDistance = true;
			in.groundDistanceM = z;
			in.liveLFootY = 0.15f;
			in.liveRFootY = -0.10f;

			const auto st = ctrl.Update(a_db, in, curClip, curTime);
			if (st.switchedClip) {
				curClip = st.clipIndex;
				curTime = st.entryTimeSec;
			}
			if (st.phase == AirbornePhase::kFallLoop) sawFallLoop = true;
			if (st.phase == AirbornePhase::kPreLand) sawPreLand = true;
			if (st.justTouchedDown) {
				sawHeavyRunLand = st.isHeavyLanding && curClip >= 0 &&
				                  Contains(a_db.clips[curClip].name, "Land_Run_Heavy");
				break;
			}
		}
		Check(sawFallLoop, "Sustained 4.2m ledge drop blends into M_Relaxed_Jump_Loop_Fall");
		Check(!sawPreLand, "Default config waits for actual impact (zero premature mid-air squat)");
		Check(sawHeavyRunLand, "4.2m running fall triggers Heavy Run landing");

		// Immediate bunny-hop re-jump out of landing after 80ms!
		for (int i = 0; i < 5; ++i) {
			t += dt;
			curTime += dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = 0.0f;
			in.actualSpeedXY = 4.0f;
			in.hasMoveIntent = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.hasIsTouchingGround = true;
			in.isTouchingGround = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			(void)ctrl.Update(a_db, in, curClip, curTime);
		}
		t += dt;
		AirborneInput rejump{};
		rejump.nowSec = t;
		rejump.dt = dt;
		rejump.capsuleZ = 0.10f;
		rejump.actualSpeedXY = 4.0f;
		rejump.hasMoveIntent = true;
		rejump.jumpPressed = true;
		rejump.inJumpState = true;
		rejump.hasSyncJumpState = true;
		rejump.syncJumpState = 1;
		rejump.hasIsTouchingGround = true;
		rejump.isTouchingGround = false;
		rejump.isInAir = true;
		rejump.hasGravityScale = true;
		rejump.nativeGravityScale = 1.0f;
		const auto reSt = ctrl.Update(a_db, rejump, curClip, curTime);
		Check(reSt.phase == AirbornePhase::kJumpStart && reSt.switchedClip,
			"Immediate bunny-hop re-jump interrupts kLanding cleanly");
	}

	void TestLowGAndHighGGravityScaling(const MotionDatabase& a_db)
	{
		// Verify play-rate & heavy-threshold curves across Luna (0.16G), Earth (1.0G), High-G (2.0G).
		const float rateLow = AirborneController::ComputeAirPlayRate(0.16f);
		const float rate1G = AirborneController::ComputeAirPlayRate(1.0f);
		const float rateHigh = AirborneController::ComputeAirPlayRate(2.0f);
		Check(rateLow >= 0.57f && rateLow <= 0.65f, "0.16G Luna air play-rate is buoyant (~0.58x)");
		Check(std::abs(rate1G - 1.0f) < 1e-4f, "1.0G air play-rate is exact 1.0x");
		Check(rateHigh >= 1.18f && rateHigh <= 1.28f, "2.0G high-G air play-rate is brisk (~1.23x)");

		const float heavyLow = AirborneController::ComputeHeavyImpactSpeedThresh(0.16f);
		const float heavy1G = AirborneController::ComputeHeavyImpactSpeedThresh(1.0f);
		const float heavyHigh = AirborneController::ComputeHeavyImpactSpeedThresh(2.0f);
		Check(heavyLow > heavy1G && heavy1G > heavyHigh,
			"Heavy landing speed threshold scales inversely with gravity (Low-G > 1G > High-G)");

		// Simulate a 3.0m Luna (0.16G) moon jump: peak Z=3.0m, impact speed ~3.1 m/s -> stays Light land!
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			constexpr float dt = 1.0f / 60.0f;
			const float gLuna = 0.16f * 9.81f;
			double t = 0.0;
			float z = 0.0f;
			float vz = std::sqrt(2.0f * gLuna * 3.0f);  // ~3.07 m/s launch -> 3.0m apex!
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = 0.0f;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasGravityScale = true; seed.nativeGravityScale = 0.16f;
			(void)ctrl.Update(a_db, seed, curClip, curTime);

			bool sawSlowFallLoop = false;
			bool landedLight = false;
			for (int i = 0; i < 300; ++i) {
				t += dt;
				vz -= gLuna * dt;
				z += vz * dt;
				const bool touched = (z <= 0.0f);
				if (touched) { z = 0.0f; vz = 0.0f; }

				AirborneInput in{};
				in.nowSec = t; in.dt = dt; in.capsuleZ = z;
				in.inJumpState = !touched;
				in.hasSyncJumpState = true;
				in.syncJumpState = touched ? 0 : (vz < 0.0f ? 2 : 1);
				in.hasIsTouchingGround = true; in.isTouchingGround = touched;
				in.isInAir = !touched; in.isLandingGraph = touched;
				in.hasGravityScale = true; in.nativeGravityScale = 0.16f;
				in.hasGroundDistance = true; in.groundDistanceM = z;

				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				curTime += dt * st.playRate;
				if (st.phase == AirbornePhase::kFallLoop && st.playRate < 0.65f) {
					sawSlowFallLoop = true;
				}
				if (st.justTouchedDown) {
					landedLight = !st.isHeavyLanding;
					break;
				}
			}
			Check(sawSlowFallLoop, "0.16G Luna jump enters buoyant low-rate FallLoop");
			Check(landedLight, "3.0m Luna moon jump (~3.1 m/s impact) lands softly (Light)");
		}

		// Simulate physics-derived gravity fallback (hasGravityScale == false) under 0.25G freefall.
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			constexpr float dt = 1.0f / 60.0f;
			double t = 0.0;
			float z = 8.0f;
			float vz = 0.0f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;
			for (int i = 0; i < 60; ++i) {
				t += dt;
				vz -= (0.25f * 9.81f) * dt;
				z += vz * dt;
				AirborneInput in{};
				in.nowSec = t; in.dt = dt; in.capsuleZ = z;
				in.inJumpState = true; in.hasSyncJumpState = true; in.syncJumpState = 2;
				in.hasIsTouchingGround = true; in.isTouchingGround = false; in.isInAir = true;
				in.hasGravityScale = false;
				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				curTime += dt * st.playRate;
			}
			Check(ctrl.EffectiveGravityG() < 0.45f,
				"Physics freefall dvz/dt estimator adapts to 0.25G when native fGravityScale is absent");
		}
	}

	void TestYieldGuardsBoostMantleZeroGSlideAndReentry(const MotionDatabase& a_db)
	{
		AirborneController ctrl;
		ctrl.Configure(a_db);
		constexpr float dt = 1.0f / 60.0f;
		double t = 0.0;

		// 1. Native Boostpack (iSyncJumpState == 3) yields cleanly, respects 180ms cooldown,
		//    and smoothly re-enters kFallLoop when freefalling afterwards!
		AirborneInput jump{};
		jump.nowSec = t; jump.dt = dt; jump.capsuleZ = 0.2f;
		jump.inJumpState = true; jump.hasSyncJumpState = true; jump.syncJumpState = 1;
		jump.hasGravityScale = true; jump.nativeGravityScale = 1.0f;
		auto st = ctrl.Update(a_db, jump, -1, 0.0f);
		Check(st.phase == AirbornePhase::kJumpStart && !st.shouldYieldToVanilla, "Normal jump starts owned");

		t += dt;
		AirborneInput boost = jump;
		boost.nowSec = t; boost.capsuleZ = 0.5f; boost.syncJumpState = 3;
		st = ctrl.Update(a_db, boost, st.clipIndex, st.entryTimeSec);
		Check(st.shouldYieldToVanilla && st.yieldReason == AirborneYieldReason::kBoostPack,
			"iSyncJumpState == 3 immediately yields to vanilla as kBoostPack");

		// 50ms later (inside 180ms cooldown) still yields
		t += 0.05;
		AirborneInput postBoost = jump;
		postBoost.nowSec = t; postBoost.capsuleZ = 1.2f; postBoost.syncJumpState = 2;
		postBoost.enteringFromYield = true;
		st = ctrl.Update(a_db, postBoost, -1, 0.0f);
		Check(st.shouldYieldToVanilla && st.yieldReason == AirborneYieldReason::kBoostPack,
			"Boost cooldown holds yield for 180ms to avoid boost chatter");

		// 220ms after boost ends -> clean re-entry straight into kFallLoop!
		t += 0.20;
		postBoost.nowSec = t; postBoost.capsuleZ = 1.0f; postBoost.syncJumpState = 2;
		postBoost.enteringFromYield = true;
		st = ctrl.Update(a_db, postBoost, -1, 0.0f);
		Check(!st.shouldYieldToVanilla && st.phase == AirbornePhase::kFallLoop && st.switchedClip,
			"After boostpack cooldown ends in freefall, re-enters cleanly into kFallLoop");

		// 2. Modded jetpack upward surge while already descending yields as kModdedJetpack!
		AirborneController modCtrl;
		modCtrl.Configure(a_db);
		double mt = 0.0;
		float mz = 2.0f;
		std::int32_t mClip = -1;
		float mTime = 0.0f;
		for (int i = 0; i < 16; ++i) {
			mt += dt;
			mz -= 0.06f;  // falling at -3.6 m/s
			AirborneInput fIn{};
			fIn.nowSec = mt; fIn.dt = dt; fIn.capsuleZ = mz;
			fIn.inJumpState = true; fIn.hasSyncJumpState = true; fIn.syncJumpState = 2;
			fIn.hasGravityScale = true; fIn.nativeGravityScale = 1.0f;
			const auto fst = modCtrl.Update(a_db, fIn, mClip, mTime);
			if (fst.switchedClip) { mClip = fst.clipIndex; mTime = fst.entryTimeSec; }
		}
		// Sudden upward thrust (Mojo jetpack without native JumpBoost state)
		mt += dt;
		mz += 0.14f;  // +8.4 m/s spike
		AirborneInput thrustIn{};
		thrustIn.nowSec = mt; thrustIn.dt = dt; thrustIn.capsuleZ = mz;
		thrustIn.inJumpState = true; thrustIn.hasSyncJumpState = true; thrustIn.syncJumpState = 2;
		thrustIn.hasGravityScale = true; thrustIn.nativeGravityScale = 1.0f;
		const auto thrustSt = modCtrl.Update(a_db, thrustIn, mClip, mTime);
		Check(thrustSt.shouldYieldToVanilla && thrustSt.yieldReason == AirborneYieldReason::kModdedJetpack,
			"Mid-air upward velocity surge triggers kModdedJetpack yield");

		// 3. All other special-state yield guards
		auto checkSimpleYield = [&](const char* label, auto mutator, AirborneYieldReason expected) {
			AirborneController c2;
			c2.Configure(a_db);
			AirborneInput in{};
			in.nowSec = 1.0; in.dt = dt; in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			mutator(in);
			const auto res = c2.Update(a_db, in, -1, 0.0f);
			Check(res.shouldYieldToVanilla && res.yieldReason == expected, label);
		};
		checkSimpleYield("bIsMantling yields as kMantling", [](AirborneInput& i) { i.isMantling = true; }, AirborneYieldReason::kMantling);
		checkSimpleYield("isZeroG yields as kZeroG", [](AirborneInput& i) { i.isZeroG = true; }, AirborneYieldReason::kZeroG);
		checkSimpleYield("fGravityScale <= 0 yields as kZeroG", [](AirborneInput& i) { i.nativeGravityScale = 0.0f; }, AirborneYieldReason::kZeroG);
		checkSimpleYield("isSwimming yields as kSwimming", [](AirborneInput& i) { i.isSwimming = true; }, AirborneYieldReason::kSwimming);
		checkSimpleYield("isClimbingLadder yields as kLadder", [](AirborneInput& i) { i.isClimbingLadder = true; }, AirborneYieldReason::kLadder);
		checkSimpleYield("isInCover yields as kCover", [](AirborneInput& i) { i.isInCover = true; }, AirborneYieldReason::kCover);
		checkSimpleYield("isSliding yields as kSlide", [](AirborneInput& i) { i.isSliding = true; }, AirborneYieldReason::kSlide);
	}

	void TestLiveStarfieldSyncJumpStateAndDownhillRampRegression(const MotionDatabase& a_db)
	{
		// 1. Reproduce exact live Jemison 0.91G jump from locomotion_20261208_154859.csv:
		//    iSyncJumpState cleanly transitions 0 -> 1 (0.55s rise to +1.92m) -> 2 (0.60s fall to -7.8 m/s) -> 0,
		//    while stale/unset booleans (bInJumpState=0, bIsInAir=0, bIsTouchingGround=1, bIsLanding=1)
		//    falsely read grounded/landing during the entire jump. Must produce ZERO mid-air landing thrash!
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			constexpr float dt = 1.0f / 60.0f;
			const float gJemison = 0.91f * 9.81f;
			double t = 0.0;
			float z = 2.419f;
			float vz = 0.0f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			// Seed grounded
			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = z;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasIsTouchingGround = true; seed.isTouchingGround = true;
			seed.hasGravityScale = true; seed.nativeGravityScale = 0.91f;
			(void)ctrl.Update(a_db, seed, curClip, curTime);

			int jumpStartCount = 0;
			int midAirLandCount = 0;
			int touchdownCount = 0;
			bool landedHeavy = false;
			vz = 5.90f;  // ~1.95m apex at 0.91G, ~-7.8 m/s impact? Wait: symmetric parabola gives -5.9 m/s; test up to 7.6 m/s!
			// Use Starfield's observed slightly stronger downward gravity (~13 m/s^2 descent -> 1.92m apex, -7.8 m/s impact)
			for (int i = 0; i < 120; ++i) {
				t += dt;
				const float grav = (vz > 0.0f) ? gJemison : (gJemison * 1.45f);
				vz -= grav * dt;
				z += vz * dt;
				const bool touched = (z <= 2.419f);
				if (touched) {
					z = 2.419f;
					vz = 0.0f;
				}
				AirborneInput in{};
				in.nowSec = t; in.dt = dt; in.capsuleZ = z;
				in.hasSyncJumpState = true;
				in.syncJumpState = touched ? 0 : (vz > 0.8f ? 1 : 2);
				// Deliberately set ALL fallback booleans to contradictory grounded/landing values!
				in.inJumpState = false;
				in.isInAir = false;
				in.hasIsTouchingGround = true;
				in.isTouchingGround = true;
				in.isLandingGraph = true;
				in.hasGravityScale = true;
				in.nativeGravityScale = 0.91f;
				in.hasGroundDistance = true;
				in.groundDistanceM = z - 2.419f;

				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.switchedClip) {
					curClip = st.clipIndex;
					curTime = st.entryTimeSec;
					if (st.phase == AirbornePhase::kJumpStart) ++jumpStartCount;
				}
				curTime += dt * st.playRate;
				if (st.justTouchedDown) {
					if (!touched) {
						++midAirLandCount;
					} else {
						++touchdownCount;
						landedHeavy = st.isHeavyLanding;
						break;
					}
				}
			}
			Check(jumpStartCount == 1, "Live 0.91G jump enters kJumpStart exactly once (no strobe restart)");
			Check(midAirLandCount == 0, "Zero mid-air landings even when bInJumpState=0 / bIsTouchingGround=1 / bIsLanding=1");
			Check(touchdownCount == 1, "Touchdown triggers exactly once when iSyncJumpState transitions 2 -> 0");
			Check(!landedHeavy, "Normal 1.9m Jemison flat jump lands Light (not Heavy)");
		}

		// 2. Reproduce downhill sprint on a 30-deg ramp (capZ drops -3.6 m/s, groundDist ~0.02m, js=0):
		//    must NEVER falsely trigger kStepOff!
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			constexpr float dt = 1.0f / 60.0f;
			double t = 0.0;
			float z = 10.0f;
			int falseAirborneFrames = 0;
			for (int i = 0; i < 60; ++i) {
				t += dt;
				z -= 3.6f * dt;  // -0.50m per 140ms (steep downhill sprint!)
				AirborneInput in{};
				in.nowSec = t; in.dt = dt; in.capsuleZ = z;
				in.actualSpeedXY = 6.35f; in.hasMoveIntent = true; in.sprintHeld = true;
				in.hasSyncJumpState = true; in.syncJumpState = 0;
				in.hasIsTouchingGround = true; in.isTouchingGround = true;
				in.hasGravityScale = true; in.nativeGravityScale = 0.91f;
				in.hasGroundDistance = true; in.groundDistanceM = 0.02f;
				const auto st = ctrl.Update(a_db, in, -1, 0.0f);
				if (st.ownsPose || st.isAirbornePose) ++falseAirborneFrames;
			}
			Check(falseAirborneFrames == 0, "Sprinting down steep 30-deg ramp never triggers false STEP_OFF");
		}
	}

	void TestPoseMatchedFootSelectionMomentumLandAndSmoothRelease(const MotionDatabase& a_db)
	{
		// 1. Verify 3D pose-matched foot selection picks the TRUE closest leg pose (preventing 94cm scissor-leg swap
		//    on running landings where Land_Run_Light_Lfoot has RF forward +0.45m and LF back -0.05m!).
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			constexpr float dt = 1.0f / 60.0f;
			double t = 0.0;
			float z = 0.0f;
			float vz = 4.8f;

			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = 0.0f;
			seed.actualSpeedXY = 4.5f; seed.hasMoveIntent = true;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasGravityScale = true; seed.nativeGravityScale = 1.0f;
			(void)ctrl.Update(a_db, seed, -1, 0.0f);

			// Takeoff running with LF ahead (+0.20) & RF behind (-0.35) -> should match Start_Run_Lfoot
			t += dt; z += vz * dt;
			AirborneInput tk = seed;
			tk.nowSec = t; tk.capsuleZ = z; tk.syncJumpState = 1; tk.inJumpState = true;
			tk.hasLiveFeet3D = true;
			tk.liveLFootLocal[0] = -0.10f; tk.liveLFootLocal[1] = +0.20f; tk.liveLFootLocal[2] = 0.14f;
			tk.liveRFootLocal[0] = +0.10f; tk.liveRFootLocal[1] = -0.35f; tk.liveRFootLocal[2] = 0.35f;
			tk.liveLFootY = tk.liveLFootLocal[1]; tk.liveRFootY = tk.liveRFootLocal[1];
			auto st = ctrl.Update(a_db, tk, -1, 0.0f);
			Check(st.clipIndex >= 0 && Contains(a_db.clips[st.clipIndex].name, "Start_Run_Lfoot"),
				"Running takeoff with LF forward pose-matches Start_Run_Lfoot");
			std::int32_t curClip = st.clipIndex;
			float curTime = st.entryTimeSec;

			// Fly and touch down with LF ahead (+0.36) & RF behind (-0.08) AND WASD released mid-air (speed=3.8 m/s):
			// Must pick Land_Run_Light_Rfoot (LF=+0.23, RF=-0.23) NOT Land_Run_Light_Lfoot (LF=-0.05, RF=+0.45),
			// AND preserve Run gait instead of ice-skating on Land_Stand!
			bool landedCorrectly = false;
			for (int i = 0; i < 80; ++i) {
				t += dt; vz -= 9.81f * dt; z += vz * dt; curTime += dt;
				const bool touched = (z <= 0.0f);
				if (touched) { z = 0.0f; vz = 0.0f; }
				AirborneInput in{};
				in.nowSec = t; in.dt = dt; in.capsuleZ = z;
				in.actualSpeedXY = 3.8f;
				in.hasMoveIntent = false;  // released WASD mid-air!
				in.hasSyncJumpState = true; in.syncJumpState = touched ? 0 : (vz < 0.0f ? 2 : 1);
				in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
				in.hasLiveFeet3D = true;
				in.liveLFootLocal[0] = -0.17f; in.liveLFootLocal[1] = +0.36f; in.liveLFootLocal[2] = 0.26f;
				in.liveRFootLocal[0] = +0.14f; in.liveRFootLocal[1] = -0.08f; in.liveRFootLocal[2] = 0.19f;
				in.liveLFootY = in.liveLFootLocal[1]; in.liveRFootY = in.liveRFootLocal[1];
				const auto step = ctrl.Update(a_db, in, curClip, curTime);
				if (step.switchedClip) { curClip = step.clipIndex; curTime = step.entryTimeSec; }
				if (step.justTouchedDown) {
					landedCorrectly = (curClip >= 0) && Contains(a_db.clips[curClip].name, "Land_Run_Light_Rfoot");
					break;
				}
			}
			Check(landedCorrectly,
				"Running touchdown with LF forward & WASD released pose-matches Land_Run_Light_Rfoot (no scissor swap or ice-skate)");
		}

		// 2. Verify BlendStack::kResponsive starts with immediate non-zero weight on frame 0 and stays C1 smooth.
		{
			BlendStack bs;
			bs.PushClip(0, 0.0f, true, 2.0f, 1.0f, 0.20f);
			bs.PushClip(114, 0.66f, false, 2.8f, 1.0f, 0.12f, 0.0f, BlendCurve::kResponsive, 1.0f / 60.0f);
			const auto* primary = bs.PrimarySlot();
			Check(primary && primary->clipIndex == 114 && primary->weight > 0.04f && primary->weight < 0.15f,
				"BlendCurve::kResponsive with initialElapsed=dt gives immediate frame-0 response without pop");
		}

		// 3. Verify FootLockController::ApplyAirborneRelease decays pelvisDrop smoothly on takeoff (zero single-frame
		//    pop) and prevents cold-snapping terrainZ onto a transient +8cm Havok impact penetration frame.
		{
			// Build minimal 5-joint leg pose (COM, Hips, L/R Thigh/Calf/Foot)
			std::vector<OSF::Locomotion::Matching::InertialPoseJoint> pose(8);
			for (auto& j : pose) { j.rot[3] = 1.0f; }
			pose[0].pos[2] = 1.02f;   // COM
			pose[1].pos[2] = 0.00f;   // Hips
			pose[2].pos[0] = -0.11f; pose[2].pos[2] = -0.10f; // L_Thigh
			pose[3].pos[2] = -0.42f;  // L_Calf
			pose[4].pos[2] = -0.39f;  // L_Foot (ankle at z=0.11m)
			pose[5].pos[0] = +0.11f; pose[5].pos[2] = -0.10f; // R_Thigh
			pose[6].pos[2] = -0.42f;  // R_Calf
			pose[7].pos[2] = -0.39f;  // R_Foot

			LegChainIndices leftC{ 0, 1, 2, 3, 4 };
			LegChainIndices rightC{ 0, 1, 5, 6, 7 };
			OSF::Locomotion::RigMath::Transform root{};
			root.row0 = { 1.0f, 0.0f, 0.0f };
			root.row1 = { 0.0f, 1.0f, 0.0f };
			root.row2 = { 0.0f, 0.0f, 1.0f };

			FootLockController fl;
			TerrainInput stairTerrain{};
			stairTerrain.left.valid = true; stairTerrain.left.groundLocalZ = -0.12f;
			stairTerrain.right.valid = true; stairTerrain.right.groundLocalZ = 0.0f;

			// Grounded on stair -> builds significant _pelvisDrop
			auto pGrounded = pose;
			for (int i = 0; i < 15; ++i) {
				pGrounded = pose;
				(void)fl.Apply(pGrounded, leftC, rightC, root, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f / 60.0f, {}, { 0, 1, 0 }, stairTerrain);
			}
			// Takeoff frame 0 via ApplyAirborneRelease: COM.z must release smoothly (< 3.5cm/frame, zero 1-frame snap to 1.02m!)
			auto p0 = pose;
			fl.ApplyAirborneRelease(p0, leftC, rightC, root, 1.0f / 60.0f);
			const float takeoffDeltaZ = p0[0].pos[2] - pGrounded[0].pos[2];
			Check(takeoffDeltaZ >= 0.0f && takeoffDeltaZ < 0.035f && p0[0].pos[2] < 0.99f,
				"ApplyAirborneRelease decays stair pelvisDrop smoothly on takeoff frame 0 (no 1-frame snap)");

			// After 20 airborne frames (~330ms), fully decayed to 0.0 -> COM.z untouched at 1.02m
			auto pMid = pose;
			for (int i = 0; i < 20; ++i) {
				pMid = pose;
				fl.ApplyAirborneRelease(pMid, leftC, rightC, root, 1.0f / 60.0f);
			}
			Check(std::abs(pMid[0].pos[2] - 1.02f) < 1e-4f,
				"ApplyAirborneRelease becomes a clean zero-offset no-op in mid-flight");

			// Touchdown on a transient +8.3cm Havok floor-penetration spike: terrainZ must filter smoothly
			// (NOT cold-snap the full +8.3cm on frame 0!).
			TerrainInput penTerrain{};
			penTerrain.left.valid = true; penTerrain.left.groundLocalZ = +0.083f;
			penTerrain.right.valid = true; penTerrain.right.groundLocalZ = +0.083f;
			FootLockController::Config landCfg{};
			landCfg.lockStrength = 0.0f;
			auto pLand = pose;
			const auto dbg = fl.Apply(pLand, leftC, rightC, root, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f / 60.0f, landCfg, { 0, 1, 0 }, penTerrain);
			Check(dbg.terrainOffL < 0.040f && dbg.terrainOffR < 0.040f,
				"Post-airborne touchdown smoothly filters transient Havok +8.3cm floor-penetration spike instead of cold-snapping");
		}

		// 4. Verify zero-lag impact detection catches Havok's 1-frame floor-penetration dip (-11.5cm
		//    while iSyncJumpState STILL reads 2!) AND moving landing holds until upright recovery (~0.40s).
		{
				AirborneController ctrl;
				ctrl.Configure(a_db);
				constexpr float dt = 1.0f / 60.0f;
				double t = 0.0;
				float z = 7.447f;

				AirborneInput seed{};
				seed.nowSec = t; seed.dt = dt; seed.capsuleZ = z;
				seed.actualSpeedXY = 7.5f; seed.hasMoveIntent = true; seed.sprintHeld = true;
				seed.hasSyncJumpState = true; seed.syncJumpState = 0;
				seed.hasGravityScale = true; seed.nativeGravityScale = 0.91f;
				(void)ctrl.Update(a_db, seed, -1, 0.0f);

				// Launch and fly down to floor penetration frame (capZ = 7.332, pen = 0.115m, js STILL 2!)
				float vz = 5.9f;
				std::int32_t curClip = -1;
				float curTime = 0.0f;
				bool caughtPenetrationFrame = false;
				for (int i = 0; i < 90; ++i) {
					t += dt;
					const float grav = (vz > 0.0f) ? (0.91f * 9.81f) : (0.91f * 9.81f * 1.45f);
					vz -= grav * dt;
					z += vz * dt;
					curTime += dt;
					const bool penFrame = (z < 7.447f);
					AirborneInput in = seed;
					in.nowSec = t; in.capsuleZ = z;
					// Deliberately keep syncJumpState == 2 even on the floor-penetration frame!
					in.syncJumpState = (vz > 0.5f) ? 1 : 2;
					in.hasGroundDistance = true;
					in.groundDistanceM = std::max(0.0f, z - 7.447f);
					in.groundPenetrationM = std::clamp(7.447f - z, 0.0f, 0.18f);
					const auto step = ctrl.Update(a_db, in, curClip, curTime);
					if (step.switchedClip) { curClip = step.clipIndex; curTime = step.entryTimeSec; }
					if (penFrame && step.justTouchedDown) {
						caughtPenetrationFrame = (step.phase == AirbornePhase::kLanding) &&
						                         (step.blendDurationSec >= 0.15f);
						break;
					}
				}
				Check(caughtPenetrationFrame,
					"Zero-lag floorContactImpact catches Havok penetration frame even while iSyncJumpState==2");

				// Verify moving landing holds past the bottom crouch (~0.26s) until upright (~0.40s).
				float landDur = 0.0f;
				for (int i = 0; i < 40; ++i) {
					t += dt; curTime += dt; landDur += dt;
					AirborneInput in = seed;
					in.nowSec = t; in.capsuleZ = 7.447f; in.syncJumpState = 0;
					const auto step = ctrl.Update(a_db, in, curClip, curTime);
					if (step.justFinishedLanding) {
						break;
					}
				}
				Check(landDur >= 0.36f && landDur <= 0.46f,
					"Moving light landing holds ~0.40s for full upright recovery before Run/Sprint exit");
		}
	}

	void TestMidAirNeutralizeContactFootAndAnkleFloor(const MotionDatabase& a_db)
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Contact-foot Z matching on Sprint landing (165000.csv r=290 / r=365 repro):
		//    Start_Sprint_Lfoot f=42 has LF LOW (0.033m) and RF HIGH (0.464m); landing selection
		//    must pick Land_Sprint_Light_Lfoot (LF low/planted) instead of swapping high/low feet!
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			double t = 0.0;
			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = 7.447f;
			in.actualSpeedXY = 5.0f; in.hasMoveIntent = true; in.sprintHeld = true;
			in.hasSyncJumpState = true; in.syncJumpState = 0;
			in.hasGravityScale = true; in.nativeGravityScale = 0.91f;
			(void)ctrl.Update(a_db, in, -1, 0.0f);

			std::int32_t curClip = -1;
			float curTime = 0.0f;
			float z = 7.447f;
			float vz = 5.9f;
			std::string landedName;
			for (int i = 0; i < 90; ++i) {
				t += dt;
				const float grav = (vz > 0.0f) ? (0.91f * 9.81f) : (0.91f * 9.81f * 1.45f);
				vz -= grav * dt;
				z += vz * dt;
				curTime += dt;
				in.nowSec = t; in.capsuleZ = std::max(7.37f, z);
				in.syncJumpState = (z <= 7.447f && vz < 0.0f) ? 0 : (vz > 0.5f ? 1 : 2);
				in.hasGroundDistance = true;
				in.groundDistanceM = std::max(0.0f, z - 7.447f);
				in.groundPenetrationM = std::clamp(7.447f - z, 0.0f, 0.18f);
				// Supply exact Start_Sprint_Lfoot f=42 foot heights at touchdown!
				in.hasLiveFeet3D = true;
				in.liveLFootLocal[0] = -0.12f; in.liveLFootLocal[1] = -0.16f; in.liveLFootLocal[2] = 0.033f;
				in.liveRFootLocal[0] =  0.09f; in.liveRFootLocal[1] = -0.22f; in.liveRFootLocal[2] = 0.464f;
				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.justTouchedDown && st.clipIndex >= 0) {
					landedName = a_db.clips[static_cast<std::size_t>(st.clipIndex)].name;
					break;
				}
			}
			Check(landedName == "M_Relaxed_Jump_F_Land_Sprint_Light_Lfoot",
				"Sprint landing with low LF (0.033m) and high RF (0.464m) selects Land_Sprint_Light_Lfoot");

			// Reversal during moving landing must hold past the 0.17s touchdown blend (~0.24s) instead of aborting at 0.15s.
			float revExitSec = 0.0f;
			for (int i = 0; i < 30; ++i) {
				t += dt; curTime += dt; revExitSec += dt;
				in.nowSec = t; in.capsuleZ = 7.447f; in.syncJumpState = 0;
				in.inReversal = true;
				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.justFinishedLanding) break;
			}
			Check(revExitSec >= 0.22f && revExitSec <= 0.28f,
				"Moving landing reversal early exit completes 0.17s blend (~0.24s) instead of mid-crouch 0.15s abort");
		}

		// 2. Mid-air reversal neutralization (speed braked down to 1.1 m/s with opposing input still held):
		//    must land into Land_Stand (gait 0) for planted kLandHold absorption instead of forward-striding Land_Walk!
		{
			AirborneController ctrl;
			ctrl.Configure(a_db);
			double t = 0.0;
			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = 7.447f;
			in.actualSpeedXY = 4.5f; in.hasMoveIntent = true;
			in.hasSyncJumpState = true; in.syncJumpState = 0;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			(void)ctrl.Update(a_db, in, -1, 0.0f);

			std::int32_t curClip = -1;
			float curTime = 0.0f;
			float z = 7.447f;
			float vz = 5.5f;
			std::uint8_t landedGait = 255u;
			for (int i = 0; i < 90; ++i) {
				t += dt;
				vz -= 9.81f * dt;
				z += vz * dt;
				curTime += dt;
				in.nowSec = t; in.capsuleZ = std::max(7.447f, z);
				in.syncJumpState = (z <= 7.447f && vz < 0.0f) ? 0 : (vz > 0.5f ? 1 : 2);
				// Near landing, player neutralized momentum down to 1.1 m/s by holding opposite key.
				if (vz < 0.0f) {
					in.actualSpeedXY = 1.10f;
					in.inReversal = true;
				}
				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.justTouchedDown && st.clipIndex >= 0) {
					landedGait = a_db.clips[static_cast<std::size_t>(st.clipIndex)].jumpTargetGait;
					break;
				}
			}
			Check(landedGait == 0u,
				"Mid-air reversal neutralization to 1.1 m/s lands into Stand (gait 0) for clean kLandHold absorption");
		}

		// 3. FootLockIK grounded ankle floor-clearance guard during landing blends:
		//    a low 0.025m ankle dipped underground during Jump->Land crossfade must be clamped >= 0.105m!
		{
			std::vector<InertialPoseJoint> pose(8);
			for (auto& j : pose) { j.rot[3] = 1.0f; }
			pose[0].pos[2] = 0.90f;   // COM
			pose[1].pos[2] = 0.0f;    // Hips
			pose[2].pos[0] = -0.10f;  // L_Thigh
			pose[3].pos[2] = -0.44f;  // L_Calf
			pose[4].pos[2] = -0.435f; // L_Foot -> z = 0.025m (9 cm underground!)
			pose[5].pos[0] =  0.10f;  // R_Thigh
			pose[6].pos[2] = -0.40f;  // R_Calf
			pose[7].pos[2] = -0.25f;  // R_Foot -> z = 0.25m (airborne/high, untouched!)

			const LegChainIndices leftC{ 0, 1, 2, 3, 4 };
			const LegChainIndices rightC{ 0, 1, 5, 6, 7 };
			OSF::Locomotion::RigMath::Transform root{};
			root.row0 = { 1, 0, 0 }; root.row1 = { 0, 1, 0 }; root.row2 = { 0, 0, 1 };

			FootLockController fl;
			FootLockController::Config cfg{};
			cfg.lockStrength = 0.0f;
			cfg.clampAnkleFloor = true;
			(void)fl.Apply(pose, leftC, rightC, root, 0.0f, 0.0f, 4.5f, 4.5f, dt, cfg);

			const auto postL = ComputeLegFk(pose, leftC);
			const auto postR = ComputeLegFk(pose, rightC);
			Check(postL.footPos.z >= 0.105f,
				"Landing clampAnkleFloor lifts underground 0.025m ankle cleanly onto >= 0.105m floor plane");
			Check(std::abs(postR.footPos.z - 0.25f) < 0.005f,
				"Landing clampAnkleFloor leaves elevated swing foot (0.25m) untouched");
		}
	}

	void TestLandingFootstepGraceWindow()
	{
		FootstepController fc;
		fc.ResetWithGrace(0.15f);
		// Seed lifted, then immediately strike on frame 1 (within 150ms grace) -> suppressed!
		Check(fc.Update(0.0f, 0.0f, 3.5f, 0.016f, false, false, true, false) == FootstepKind::kNone,
			"Seed frame after ResetWithGrace emits nothing");
		Check(fc.Update(1.0f, 0.0f, 3.5f, 0.050f, false, false, true, false) == FootstepKind::kNone,
			"Touchdown contact inside 150ms grace window is suppressed (no JumpLand double-thud)");

		// After grace expires (> 0.15s), next foot swing & strike emits cleanly!
		(void)fc.Update(1.0f, 0.0f, 3.5f, 0.120f, false, false, true, false);
		const auto step = fc.Update(0.0f, 1.0f, 3.5f, 0.050f, false, false, true, false);
		Check(step == FootstepKind::kRight,
			"Post-grace recovery foot strike emits FootRight cleanly");
	}

	void TestPostBoostAndGravDashTouchdownHandoff(const MotionDatabase& a_db)
	{
		AirborneController ctrl;
		ctrl.Configure(a_db);
		const float dt = 1.0f / 60.0f;
		double t = 0.0;

		// 1. Boost straight into ground touchdown (3 -> 0 inside 180ms cooldown window):
		//    Should immediately cancel boost cooldown and trigger cushioned GASP Landing!
		float z = 0.0f;
		for (int i = 0; i < 20; ++i) {
			t += dt;
			z += 4.5f * dt;  // climbing during boost to ~1.5m
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.actualSpeedXY = 5.5f;
			in.hasMoveIntent = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 3;  // JumpBoost
			in.isInAir = true;
			const auto r = ctrl.Update(a_db, in, -1, 0.0f);
			Check(r.shouldYieldToVanilla && r.yieldReason == AirborneYieldReason::kBoostPack,
				"Active boost yields with kBoostPack");
		}
		// Descend briefly while still in boost state, then touch down directly (3 -> 0)
		for (int i = 0; i < 18; ++i) {
			t += dt;
			z = std::max(0.0f, z - 4.8f * dt);
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.actualSpeedXY = 6.0f;
			in.hasMoveIntent = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 3;
			in.isInAir = true;
			(void)ctrl.Update(a_db, in, -1, 0.0f);
		}
		{
			t += dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = 0.0f;
			in.actualSpeedXY = 6.5f;
			in.hasMoveIntent = true;
			in.sprintHeld = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;  // Touchdown right after boost (inside 180ms cooldown!)
			in.isInAir = false;
			in.isTouchingGround = true;
			in.hasIsTouchingGround = true;
			const auto r = ctrl.Update(a_db, in, -1, 0.0f);
			Check(!r.shouldYieldToVanilla && r.phase == AirbornePhase::kLanding && r.justTouchedDown,
				"Post-boost 3->0 touchdown cancels cooldown immediately and enters cushioned GASP Landing");
			Check(!r.isHeavyLanding,
				"Moderate 1.5m post-boost touchdown lands Light (not Heavy)");
		}

		// 2. Boost-cushioned 8m cliff drop: boost arrests descent near 0.9m -> Light landing!
		ctrl.Reset();
		t = 10.0;
		z = 8.0f;
		for (int i = 0; i < 35; ++i) {
			t += dt;
			z -= 10.0f * dt;  // falling fast from 8m down toward ~2.1m
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.hasSyncJumpState = true;
			in.syncJumpState = 2;  // JumpFall
			in.isInAir = true;
			(void)ctrl.Update(a_db, in, -1, 0.0f);
		}
		// Fire boostpack to arrest fall around z=1.0m (vz rises positive)
		for (int i = 0; i < 15; ++i) {
			t += dt;
			z += 1.5f * dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.hasSyncJumpState = true;
			in.syncJumpState = 3;  // JumpBoost arrests fall
			in.isInAir = true;
			(void)ctrl.Update(a_db, in, -1, 0.0f);
		}
		// Drop gently onto floor at 3.0 m/s from ~2.5m (still Light < 3.6m / 9.8 m/s!).
		while (z > 0.05f) {
			t += dt;
			z = std::max(0.0f, z - 3.0f * dt);
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = z;
			in.hasSyncJumpState = true;
			in.syncJumpState = 2;
			in.isInAir = true;
			(void)ctrl.Update(a_db, in, -1, 0.0f);
		}
		{
			t += dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = 0.0f;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.isTouchingGround = true;
			in.hasIsTouchingGround = true;
			const auto r = ctrl.Update(a_db, in, -1, 0.0f);
			Check(!r.shouldYieldToVanilla && r.phase == AirbornePhase::kLanding && !r.isHeavyLanding,
				"Boost-cushioned 8m cliff drop resets peak and lands Light instead of Heavy");
		}

		// 3. Grounded Grav Dash stays on floor -> no fake landing on exit!
		ctrl.Reset();
		t = 20.0;
		for (int i = 0; i < 15; ++i) {
			t += dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = 0.0f;
			in.actualSpeedXY = 12.0f;
			in.hasMoveIntent = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.isGravDashing = true;
			const auto r = ctrl.Update(a_db, in, -1, 0.0f);
			Check(r.shouldYieldToVanilla && r.yieldReason == AirborneYieldReason::kGravDash,
				"Grounded Grav Dash yields cleanly with kGravDash");
		}
		{
			t += dt;
			AirborneInput in{};
			in.nowSec = t;
			in.dt = dt;
			in.capsuleZ = 0.0f;
			in.actualSpeedXY = 11.0f;
			in.hasMoveIntent = true;
			in.hasSyncJumpState = true;
			in.syncJumpState = 0;
			in.isGravDashing = false;
			const auto r = ctrl.Update(a_db, in, -1, 0.0f);
			Check(!r.shouldYieldToVanilla && r.phase == AirbornePhase::kGrounded,
				"Flat grounded Grav Dash resumes directly in kGrounded without fake landing");
		}
	}

	void TestParkourLandingRollStumbleAndPowerSlide(const MotionDatabase& a_db)
	{
		constexpr float dt = 1.0f / 60.0f;

		// Helper to simulate a fall from dropHeightM at given horizontal speed / flags and return touchdown result.
		auto simulateDrop = [&](float a_dropM, float a_speedXY, bool a_sprint, bool a_sneak) -> AirborneStepResult {
			AirborneController ctrl;
			ctrl.Configure(a_db);
			double t = 0.0;
			float z = a_dropM;
			float vz = 0.0f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = z;
			seed.actualSpeedXY = a_speedXY; seed.hasMoveIntent = (a_speedXY > 0.5f);
			seed.sprintHeld = a_sprint; seed.isSneaking = a_sneak;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasIsTouchingGround = true; seed.isTouchingGround = true;
			seed.hasGravityScale = true; seed.nativeGravityScale = 1.0f;
			(void)ctrl.Update(a_db, seed, curClip, curTime);

			for (int i = 0; i < 160; ++i) {
				t += dt;
				vz -= 9.81f * dt;
				z += vz * dt;
				const bool touched = (z <= 0.0f);
				if (touched) { z = 0.0f; vz = 0.0f; }

				AirborneInput in = seed;
				in.nowSec = t; in.capsuleZ = z;
				in.inJumpState = !touched;
				in.syncJumpState = touched ? 0 : 2;
				in.isTouchingGround = touched;
				in.isInAir = !touched;
				in.isLandingGraph = touched;
				in.hasGroundDistance = true;
				in.groundDistanceM = z;

				const auto st = ctrl.Update(a_db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				curTime += dt * st.playRate;
				if (st.justTouchedDown) {
					return st;
				}
			}
			return {};
		};

		// 1. Heavy 4.2m drop while sprinting -> Parkour Forward Landing Roll at exact f=29 impact (~0.97s)!
		{
			const auto st = simulateDrop(4.2f, 6.0f, /*a_sprint=*/true, /*a_sneak=*/false);
			Check(st.justTouchedDown && st.isLandingRoll && st.isHeavyLanding && !st.isLandingStumble,
				"4.2m heavy sprint drop triggers Parkour Forward Landing Roll");
			Check(st.clipIndex >= 0 && Contains(a_db.clips[static_cast<std::size_t>(st.clipIndex)].name, "Land_Roll_"),
				"Parkour Landing Roll selects M_Neutral_Jump_F_Land_Roll_{Lfoot,Rfoot}");
			Check(st.entryTimeSec >= 0.90f && st.entryTimeSec <= 1.02f,
				"Parkour Landing Roll enters at f=29 ground impact (~0.97s), skipping airborne lead-in");
		}

		// 2. High-speed Grav Dash / Boost carry dive (2.5m drop at 9.2 m/s) -> Parkour Forward Landing Roll!
		{
			const auto st = simulateDrop(2.5f, 9.2f, /*a_sprint=*/false, /*a_sneak=*/false);
			Check(st.justTouchedDown && st.isLandingRoll,
				"High-speed 9.2 m/s Grav Dash/Boost carry dive (>= 2.2m) triggers Parkour Landing Roll");
		}

		// 3. Holding Crouch on a high-speed carry dive -> skips Roll AND launches Power Slide straight on touchdown!
		{
			const auto landSt = simulateDrop(2.5f, 9.5f, /*a_sprint=*/false, /*a_sneak=*/true);
			Check(landSt.justTouchedDown && !landSt.isLandingRoll,
				"Holding Crouch on high-speed landing suppresses Roll so player can launch Power Slide");

			SlideController slide;
			slide.Configure(a_db);
			Check(slide.IsConfigured() && slide.SlideClipCount() == 11u,
				"SlideController configures all 11 M_Relaxed_Slide_FootOut clips");

			SlideInput sIn{};
			sIn.nowSec = 1.0;
			sIn.dt = dt;
			sIn.actualSpeedXY = 9.5f;
			sIn.hasMoveIntent = true;
			sIn.isSneaking = true;
			sIn.justTouchedDown = true;
			sIn.justLandedRecently = true;
			const auto sOut = slide.Update(a_db, sIn);
			Check(sOut.justStarted && sOut.phase == SlidePhase::kInto && sOut.driveSlidePhysics && sOut.isSlidingLow,
				"Hold-crouch touchdown at 9.5 m/s launches GASP Momentum Power Slide immediately");
			Check(sOut.slideSpeedMps >= 9.4f,
				"High-speed landing Power Slide preserves full 9.5 m/s carry velocity");
			Check(sOut.clipIndex >= 0 && Contains(a_db.clips[static_cast<std::size_t>(sOut.clipIndex)].name, "Slide_FootOut_Into_Sprint_"),
				"High-speed slide selects M_Relaxed_Slide_FootOut_Into_Sprint_*");

			// Verify SmoothMover::Step with RootMotionMode::kSlide keeps gliding even with WASD released, and carves with A/D.
			OSF::Locomotion::Movement::SmoothMover mover;
			mover.SeedVelocity(0.0f, 9.5f);
			OSF::Locomotion::Movement::RootMotionDrive rm{};
			rm.mode = OSF::Locomotion::Movement::RootMotionMode::kSlide;
			rm.speedMps = sOut.slideSpeedMps;
			const auto glideOut = mover.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, dt, {}, true, rm);
			Check(glideOut.speed >= 9.4f && std::abs(glideOut.yawVelRadS) < 1e-4f,
				"SmoothMover::kSlide glides straight at full carry speed even when W is released mid-slide");
			const auto carveOut = mover.Step(1.0f, 0.5f, false, false, 0.0f, 0.0f, dt, {}, true, rm);
			Check(carveOut.speed >= 9.4f && carveOut.yawVelRadS > 0.5f && carveOut.yawVelRadS <= 1.66f,
				"SmoothMover::kSlide carves smoothly along held lateral input within athletic yaw ceiling");
		}

		// 4. Extreme 6.0m cliff drop while jogging (non-sprint) -> Heavy Stumble Recovery!
		{
			const auto st = simulateDrop(6.0f, 3.2f, /*a_sprint=*/false, /*a_sneak=*/false);
			Check(st.justTouchedDown && st.isLandingStumble && !st.isLandingRoll && st.isHeavyLanding,
				"Extreme 6.0m moving non-sprint drop triggers Heavy Stumble Recovery");
			Check(st.clipIndex >= 0 && Contains(a_db.clips[static_cast<std::size_t>(st.clipIndex)].name, "Land_Stumble_"),
				"Heavy Stumble selects M_Neutral_Jump_F_Land_Stumble_{Lfoot,Rfoot}");
		}

		// 5. SlideController full lifecycle: downhill vs uphill carry, Into->Loop->Out_Moving_Sprint, and jump-cancel!
		{
			auto runSlopeSlide = [&](std::int8_t a_slope) -> float {
				SlideController sc;
				sc.Configure(a_db);
				double t = 1.0;
				float lowDur = 0.0f;
				for (int i = 0; i < 180; ++i) {
					t += dt;
					SlideInput in{};
					in.nowSec = t; in.dt = dt;
					in.actualSpeedXY = 6.2f;
					in.hasMoveIntent = true;
					in.isSneaking = true;
					in.crouchPressedEdge = (i == 0);
					in.slopeState = a_slope;
					const auto res = sc.Update(a_db, in);
					if (res.isSlidingLow) lowDur += dt;
					if (res.phase == SlidePhase::kExiting) break;
				}
				return lowDur;
			};
			const float durDown = runSlopeSlide(-1);
			const float durFlat = runSlopeSlide(0);
			const float durUp = runSlopeSlide(+1);
			Check(durDown > durFlat + 0.15f && durFlat > durUp + 0.10f,
				"Power Slide deck physics carry noticeably longer downhill than flat, and shorter uphill");

			// Sprint pop-out -> Out_Moving_Sprint, and jump-cancel -> immediate kInactive!
			SlideController sc;
			sc.Configure(a_db);
			double t = 2.0;
			bool sawLoop = false;
			bool exitedToSprint = false;
			for (int i = 0; i < 60; ++i) {
				t += dt;
				SlideInput in{};
				in.nowSec = t; in.dt = dt;
				in.actualSpeedXY = 6.3f;
				in.hasMoveIntent = true;
				in.isSneaking = (i < 40);
				in.crouchPressedEdge = (i == 0);
				in.sprintHeld = (i >= 40);
				const auto res = sc.Update(a_db, in);
				if (res.phase == SlidePhase::kLoop) sawLoop = true;
				if (res.phase == SlidePhase::kExiting && res.switchedClip && res.clipIndex >= 0) {
					exitedToSprint = Contains(a_db.clips[static_cast<std::size_t>(res.clipIndex)].name, "Out_Moving_Sprint");
					break;
				}
			}
			Check(sawLoop, "Sustained sprint slide transitions smoothly from kInto into kLoop");
			Check(exitedToSprint, "Pressing Sprint mid-slide pops cleanly into M_Relaxed_Slide_FootOut_Out_Moving_Sprint");

			// Instant Slide-Jump cancellation!
			SlideController jumpSc;
			jumpSc.Configure(a_db);
			SlideInput startIn{};
			startIn.nowSec = 5.0; startIn.dt = dt; startIn.actualSpeedXY = 6.2f;
			startIn.hasMoveIntent = true; startIn.isSneaking = true; startIn.crouchPressedEdge = true;
			const auto s0 = jumpSc.Update(a_db, startIn);
			Check(s0.phase == SlidePhase::kInto, "Sprint crouch-edge launches slide before jump-cancel test");
			SlideInput jmpIn = startIn;
			jmpIn.nowSec = 5.0 + dt; jmpIn.crouchPressedEdge = false; jmpIn.jumpInterrupt = true;
			const auto s1 = jumpSc.Update(a_db, jmpIn);
			Check(s1.phase == SlidePhase::kInactive && s1.justFinished && !s1.ownsPose,
				"Jump input immediately cancels active Power Slide for Apex-style Slide-Jump");
		}
	}
}

int main()
{
	const std::filesystem::path mmdbPath = "assets/gasp_holstered/holstered.mmdb";
	MotionDatabase db;
	std::string err;
	if (!db.LoadFromFile(mmdbPath, err)) {
		std::fprintf(stderr, "FAIL: Could not load %s: %s\n", mmdbPath.string().c_str(), err.c_str());
		return 1;
	}
	Check(db.clips.size() == 170u, "holstered.mmdb contains all 170 clips (114 grounded + 33 jump/roll/stumble + 11 slide + 12 curved arcs)");

	TestDatabaseJumpClassificationAndGroundedExclusion(db);
	TestStandard1GStandJumpAndLightLanding(db);
	TestLedgeStepOffFallLoopHeavyRunLandAndBunnyHop(db);
	TestLowGAndHighGGravityScaling(db);
	TestYieldGuardsBoostMantleZeroGSlideAndReentry(db);
	TestLiveStarfieldSyncJumpStateAndDownhillRampRegression(db);
	TestPoseMatchedFootSelectionMomentumLandAndSmoothRelease(db);
	TestMidAirNeutralizeContactFootAndAnkleFloor(db);
	TestLandingFootstepGraceWindow();
	TestPostBoostAndGravDashTouchdownHandoff(db);
	TestParkourLandingRollStumbleAndPowerSlide(db);

	if (g_failures > 0) {
		std::fprintf(stderr, "AirborneTest FAILED (%d failures)\n", g_failures);
		return 1;
	}
	std::printf("AirborneTest PASSED (170 clips, 33 jump/roll/stumble, 11 power slides, 12 curved arcs verified)\n");
	return 0;
}
