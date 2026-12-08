#include "Animation/AirborneController.h"
#include "Audio/FootstepController.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"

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

		for (const auto& c : a_db.clips) {
			if (!c.isJump) continue;
			Check(c.gait == ClipGait::kJump, "Jump clip classifies as ClipGait::kJump");
			Check(!c.isStart && !c.isStop && !c.isTurn && !c.isTransition && !c.isCrouch,
				"Jump clip does not set grounded Start/Stop/Turn/Transition/Crouch flags");

			switch (c.jumpKind) {
			case JumpClipKind::kStart:     ++startCnt; break;
			case JumpClipKind::kStepOff:   ++offCnt; break;
			case JumpClipKind::kFallLoop:  ++fallCnt; break;
			case JumpClipKind::kLandLight: ++landLightCnt; break;
			case JumpClipKind::kLandHeavy: ++landHeavyCnt; break;
			default: break;
			}
		}

		Check(startCnt == 8u, "Database has 8 M_Relaxed Jump_F_Start clips (4 gaits x L/R)");
		Check(offCnt == 4u, "Database has 4 M_Relaxed Jump_F_Off ledge step-off clips");
		Check(fallCnt == 1u, "Database has 1 M_Relaxed Jump_Loop_Fall clip");
		Check(landLightCnt == 8u, "Database has 8 M_Relaxed Jump_F_Land Light clips");
		Check(landHeavyCnt == 8u, "Database has 8 M_Relaxed Jump_F_Land Heavy clips");

		// Verify grounded MotionMatcher NEVER selects any jump clip across all gaits/stances.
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
			Check(res.clipIndex < a_db.clips.size() && !a_db.clips[res.clipIndex].isJump,
				"Grounded MotionMatcher::Search never picks a jump clip");
		}
	}

	void TestStandard1GStandJumpAndLightLanding(const MotionDatabase& a_db)
	{
		AirborneController ctrl;
		ctrl.Configure(a_db);
		Check(ctrl.IsConfigured(), "AirborneController configures cleanly from holstered.mmdb");
		Check(ctrl.JumpClipCount() == 29u, "AirborneController indexes all 29 jump/fall/land clips");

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
			Check(st.clipIndex >= 0 && Contains(a_db.clips[st.clipIndex].name, "Start_Stand_Lfoot"),
				"Standing jump with Lfoot forward picks M_Relaxed_Jump_F_Start_Stand_Lfoot");
			Check(st.entryTimeSec > 0.50f && st.entryTimeSec < 0.80f,
				"Stand jump enters at baked UE 5.8 launch entry window (~f=20)");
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
			Check(st.clipIndex >= 0 && Contains(a_db.clips[st.clipIndex].name, "Off_Run_Rfoot"),
				"Running step-off with Rfoot forward picks M_Relaxed_Jump_F_Off_Run_Rfoot");
			curClip = st.clipIndex;
			curTime = st.entryTimeSec;
		}

		// Fall 4.2m -> should transition StepOff -> FallLoop -> PreLand -> Heavy Run Land!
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
		Check(sawPreLand, "Descending near ground with CastFootIKRay triggers predictive kPreLand");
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
	Check(db.clips.size() == 143u, "holstered.mmdb contains all 143 clips (114 grounded + 29 jump/fall/land)");

	TestDatabaseJumpClassificationAndGroundedExclusion(db);
	TestStandard1GStandJumpAndLightLanding(db);
	TestLedgeStepOffFallLoopHeavyRunLandAndBunnyHop(db);
	TestLowGAndHighGGravityScaling(db);
	TestYieldGuardsBoostMantleZeroGSlideAndReentry(db);
	TestLiveStarfieldSyncJumpStateAndDownhillRampRegression(db);
	TestLandingFootstepGraceWindow();

	if (g_failures > 0) {
		std::fprintf(stderr, "AirborneTest FAILED (%d failures)\n", g_failures);
		return 1;
	}
	std::printf("AirborneTest PASSED (143 clips, 29 jump/fall/land, gravity scaling & yield gates verified)\n");
	return 0;
}
