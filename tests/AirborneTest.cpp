#include "Animation/AirborneController.h"
#include "Animation/BlendStack.h"
#include "Animation/FootLockIK.h"
#include "Animation/PoseStamp.h"
#include "Config/LocomotionConfig.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Animation;
	using namespace OSF::Locomotion::Matching;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	bool Contains(const std::string& s, const char* sub)
	{
		return s.find(sub) != std::string::npos;
	}

	void TestDatabaseJumpClassificationAndGroundedExclusion(const MotionDatabase& db)
	{
		std::uint32_t startCnt = 0;
		std::uint32_t offCnt = 0;
		std::uint32_t fallCnt = 0;
		std::uint32_t landLightCnt = 0;
		std::uint32_t landHeavyCnt = 0;

		for (const auto& c : db.clips) {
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

		Check(startCnt == 14u, "Eight forward starts plus six directional starts");
		Check(offCnt == 4u, "Database has 4 M_Relaxed Jump_F_Off ledge step-off clips");
		Check(fallCnt == 1u, "Database has 1 M_Relaxed Jump_Loop_Fall clip");
		Check(landLightCnt == 20u, "Eight forward light lands plus twelve directional lands");
		Check(landHeavyCnt == 20u, "Eight forward heavy lands plus twelve directional lands");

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
			const auto res = MotionMatcher::Search(db, q, -1, 0, true);
			Check(res.clipIndex < db.clips.size() && !db.clips[res.clipIndex].isJump,
				"Grounded MotionMatcher::Search never picks a jump clip");
		}
	}

	void TestStandard1GStandJumpAndLightLanding(const MotionDatabase& db)
	{
		AirborneController ctrl;
		ctrl.Configure(db);
		Check(ctrl.IsConfigured(), "AirborneController configures cleanly from holstered.mmdb");
		Check(ctrl.JumpClipCount() == 59u, "AirborneController indexes all 59 jump/fall/land clips");

		constexpr float dt = 1.0f / 60.0f;
		double t = 0.0;
		float z = 0.0f;
		float vz = 0.0f;
		std::int32_t curClip = -1;
		float curTime = 0.0f;

		{
			JumpHandoff choice;
			AirborneController native;
			native.Configure(db);
			AirborneInput in{};
			in.hasSyncJumpState = true;
			in.dt = dt;
			auto frame = [&](int state, bool enabled, bool landing = false) {
				in.nowSec += dt;
				in.syncJumpState = state;
				in.jumpAnimations = enabled;
				in.isLandingGraph = landing;
				const auto step = native.Update(db, in, -1, 0, {}, &choice);
				if (step.shouldYieldToVanilla) native.OnYielded();
				return step;
			};
			frame(0, false);
			Check(frame(1, false).shouldYieldToVanilla && frame(2, true).shouldYieldToVanilla,
				"Native jump retains ownership after a midair edit");
			const auto touchdown = frame(0, true, true);
			Check(touchdown.shouldYieldToVanilla && touchdown.justTouchedDown && !touchdown.ownsPose &&
				!frame(0, true, true).justTouchedDown, "Native landing signals one touchdown without pose ownership");
			Check(frame(1, true).ownsPose && frame(2, false).ownsPose, "A second jump samples the new choice once");
			in.isMantling = true;
			Check(frame(2, false).yieldReason == AirborneYieldReason::kMantling, "Mantle still cancels the jump");
			in.isMantling = false;
			Check(frame(2, false).shouldYieldToVanilla && frame(0, false).justTouchedDown &&
				!frame(0, false).shouldYieldToVanilla, "Ledge departure yields through touchdown and returns on ground");
		}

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
			const auto st = ctrl.Update(db, in, curClip, curTime);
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
			const auto st = ctrl.Update(db, in, curClip, curTime);
			Check(st.ownsPose && st.isAirbornePose && st.switchedClip && st.phase == AirbornePhase::kJumpStart,
				"iSyncJumpState==1 enters kJumpStart immediately");
			Check(st.clipIndex >= 0 && Contains(db.clips[st.clipIndex].name, "Start_Stand_"),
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

			const auto st = ctrl.Update(db, in, curClip, curTime);
			if (st.switchedClip) {
				curClip = st.clipIndex;
				curTime = st.entryTimeSec;
			}
			if (st.justTouchedDown) {
				landed = true;
				Check(st.phase == AirbornePhase::kLanding && st.isLandingPose && !st.isAirbornePose,
					"Touchdown transitions cleanly to kLanding (isLandingPose=true, isAirbornePose=false)");
				Check(!st.isHeavyLanding, "Normal 1G jump (~1.08m) triggers Light landing (not Heavy)");
				Check(curClip >= 0 && Contains(db.clips[curClip].name, "Land_Stand_Light"),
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
			const auto st = ctrl.Update(db, in, curClip, curTime);
			if (st.justFinishedLanding) {
				recovered = true;
				Check(st.phase == AirbornePhase::kGrounded && !st.ownsPose,
					"Landing recovery hands back cleanly to grounded motion matching");
				break;
			}
		}
		Check(recovered, "Standing light landing completes smooth upright recovery within 0.75s");
	}

	void TestLedgeStepOffFallLoopHeavyRunLandAndBunnyHop(const MotionDatabase& db)
	{
		AirborneController ctrl;
		ctrl.Configure(db);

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
			(void)ctrl.Update(db, in, curClip, curTime);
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
			const auto st = ctrl.Update(db, in, curClip, curTime);
			Check(st.phase == AirbornePhase::kStepOff && st.switchedClip,
				"Running off a ledge enters kStepOff");
			Check(st.clipIndex >= 0 && Contains(db.clips[st.clipIndex].name, "Off_Run_Lfoot"),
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

			const auto st = ctrl.Update(db, in, curClip, curTime);
			if (st.switchedClip) {
				curClip = st.clipIndex;
				curTime = st.entryTimeSec;
			}
			if (st.phase == AirbornePhase::kFallLoop) sawFallLoop = true;
			if (st.phase == AirbornePhase::kPreLand) sawPreLand = true;
			if (st.justTouchedDown) {
				sawHeavyRunLand = st.isHeavyLanding && curClip >= 0 &&
				                  Contains(db.clips[curClip].name, "Land_Run_Heavy");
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
			(void)ctrl.Update(db, in, curClip, curTime);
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
		const auto reSt = ctrl.Update(db, rejump, curClip, curTime);
		Check(reSt.phase == AirbornePhase::kJumpStart && reSt.switchedClip && !reSt.isHeavyLanding,
			"Immediate bunny-hop re-jump interrupts Heavy kLanding cleanly without leaking isHeavyLanding=true");
	}

	void TestLowGAndHighGGravityScaling(const MotionDatabase& db)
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
			ctrl.Configure(db);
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
			(void)ctrl.Update(db, seed, curClip, curTime);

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

				const auto st = ctrl.Update(db, in, curClip, curTime);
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
			ctrl.Configure(db);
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
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				curTime += dt * st.playRate;
			}
			Check(ctrl.EffectiveGravityG() < 0.45f,
				"Physics freefall dvz/dt estimator adapts to 0.25G when native fGravityScale is absent");
		}
	}

	void TestYieldGuardsBoostMantleZeroGSlideAndReentry(const MotionDatabase& db)
	{
		AirborneController ctrl;
		ctrl.Configure(db);
		constexpr float dt = 1.0f / 60.0f;
		double t = 0.0;

		// 1. Native Boostpack (iSyncJumpState == 3) keeps Starfield's pose through every pulse
		//    and the fall between them, on whichever bank is active, until touchdown.
		JumpHandoff flight;
		AirborneInput jump{};
		jump.nowSec = t; jump.dt = dt; jump.capsuleZ = 0.2f;
		jump.inJumpState = true; jump.hasSyncJumpState = true; jump.syncJumpState = 1;
		jump.hasGravityScale = true; jump.nativeGravityScale = 1.0f;
		auto st = ctrl.Update(db, jump, -1, 0.0f, {}, &flight);
		Check(st.phase == AirbornePhase::kJumpStart && !st.shouldYieldToVanilla, "Normal jump starts owned");

		t += dt;
		AirborneInput boost = jump;
		boost.nowSec = t; boost.capsuleZ = 0.5f; boost.syncJumpState = 3;
		st = ctrl.Update(db, boost, st.clipIndex, st.entryTimeSec, {}, &flight);
		Check(st.shouldYieldToVanilla && st.boosted && st.yieldReason == AirborneYieldReason::kBoostPack,
			"iSyncJumpState == 3 immediately yields to vanilla as kBoostPack");

		// The driver still stamps the outgoing pose during release, but no longer samples a clip.
		using namespace OSF::Locomotion::Config;
		MovementSettings settings;
		const auto before = std::make_shared<const SettingsRevision>();
		const auto after = std::make_shared<const SettingsRevision>();
		settings.Select(before, false, false);
		ClipRole pivot{};
		pivot.isPivot = true;
		settings.EndCompose(before, HoldsMovementSettings(&pivot, false));
		Check(!settings.Select(after, false, false), "A sampled pivot defers a pending settings edit");
		Check(!st.ownsPose && st.clipIndex == -1, "Boost release has no sampled clip");
		settings.EndCompose(before, HoldsMovementSettings(nullptr, st.isLandingPose));
		Check(settings.Select(after, false, false), "Boost release clears the hold without a clip lookup");
		Check(!HoldsMovementSettings(nullptr, true), "A landing flag without a sample cannot defer settings");

		AirborneController otherBank;
		otherBank.Configure(db);
		float z = 0.5f;
		const auto fly = [&](AirborneController& bank, std::int32_t state, float vz, auto mutate) {
			t += dt;
			z = std::max(0.0f, z + vz * dt);
			AirborneInput in = jump;
			in.nowSec = t;
			in.capsuleZ = z;
			in.syncJumpState = state;
			in.inJumpState = state != 0;
			in.enteringFromYield = true;
			mutate(in);
			return bank.Update(db, in, st.clipIndex, st.entryTimeSec, {}, &flight);
		};
		const auto plain = [](AirborneInput&) {};
		bool native = true;
		for (int pulse = 0; pulse < 4; ++pulse) {
			for (int i = 0; i < 12; ++i) native &= fly(ctrl, 3, 5.0f, plain).yieldReason == AirborneYieldReason::kBoostPack;
			for (int i = 0; i < 30; ++i) native &= fly(ctrl, 2, -1.5f, plain).yieldReason == AirborneYieldReason::kBoostPack;
		}
		Check(native, "Half-second falls between boost pulses never take the pose back");
		native = true;
		for (int i = 0; i < 20; ++i) native &= fly(otherBank, 2, -1.5f, plain).yieldReason == AirborneYieldReason::kBoostPack;
		Check(native, "Drawing a weapon in flight keeps the boosted fall native");

		// Contact ends the flight even while iSyncJumpState still reads falling.
		while (z > 0.2f) (void)fly(ctrl, 2, -4.0f, plain);
		st = fly(ctrl, 2, -4.0f, [](AirborneInput& in) { in.hasGroundDistance = true; in.groundDistanceM = 0.08f; });
		Check(!st.shouldYieldToVanilla && st.phase == AirbornePhase::kLanding && st.justTouchedDown && !flight.boosted,
			"Floor contact after a boost lands without a fall loop first");
		Check(fly(ctrl, 0, 0.0f, plain).phase == AirbornePhase::kLanding, "The landing continues once the graph agrees");
		for (int i = 0; i < 60; ++i) (void)fly(ctrl, 0, 0.0f, plain);
		Check(fly(ctrl, 1, 4.0f, plain).phase == AirbornePhase::kJumpStart, "The next jump is owned again");

		// Another native state ends the flight, so a later fall is owned.
		(void)fly(ctrl, 3, 5.0f, plain);
		Check(fly(ctrl, 2, 1.0f, [](AirborneInput& in) { in.isMantling = true; }).yieldReason == AirborneYieldReason::kMantling &&
			!flight.boosted, "A mantle ends the boosted flight");
		ctrl.OnYielded();
		st = fly(ctrl, 2, -3.0f, plain);
		Check(!st.shouldYieldToVanilla && st.phase == AirbornePhase::kFallLoop && st.switchedClip,
			"A fall after the mantle re-enters cleanly into kFallLoop");
		Check(static_cast<std::size_t>(st.clipIndex) < db.clips.size() &&
			!HoldsMovementSettings(&db.clips[st.clipIndex], st.isLandingPose),
			"Sampling the resumed fall loop allows settings changes");

		// 2. Modded jetpack upward surge while already descending yields as kModdedJetpack!
		AirborneController modCtrl;
		modCtrl.Configure(db);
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
			const auto fst = modCtrl.Update(db, fIn, mClip, mTime);
			if (fst.switchedClip) { mClip = fst.clipIndex; mTime = fst.entryTimeSec; }
		}
		// Sudden upward thrust (Mojo jetpack without native JumpBoost state)
		mt += dt;
		mz += 0.14f;  // +8.4 m/s spike
		AirborneInput thrustIn{};
		thrustIn.nowSec = mt; thrustIn.dt = dt; thrustIn.capsuleZ = mz;
		thrustIn.inJumpState = true; thrustIn.hasSyncJumpState = true; thrustIn.syncJumpState = 2;
		thrustIn.hasGravityScale = true; thrustIn.nativeGravityScale = 1.0f;
		const auto thrustSt = modCtrl.Update(db, thrustIn, mClip, mTime);
		Check(thrustSt.shouldYieldToVanilla && thrustSt.yieldReason == AirborneYieldReason::kModdedJetpack,
			"Mid-air upward velocity surge triggers kModdedJetpack yield");
		// It has no boost state to watch, so only the flight itself keeps the pose native. Climbing out of
		// an 8 m fall restarts the drop, and the soft descent lands Light.
		bool moddedNative = true;
		AirborneStepResult modLanding{};
		const auto modFly = [&](std::int32_t state, float vz) {
			mt += dt;
			mz = std::max(0.0f, mz + vz * dt);
			AirborneInput fIn = thrustIn;
			fIn.nowSec = mt; fIn.capsuleZ = mz; fIn.syncJumpState = state; fIn.inJumpState = state != 0;
			modLanding = modCtrl.Update(db, fIn, -1, 0.0f);
			return modLanding.shouldYieldToVanilla;
		};
		for (int i = 0; i < 40; ++i) moddedNative &= modFly(2, 9.0f);
		for (int i = 0; i < 30; ++i) moddedNative &= modFly(2, -9.0f);
		for (int i = 0; i < 20; ++i) moddedNative &= modFly(2, 2.0f);
		for (int i = 0; i < 60; ++i) moddedNative &= modFly(2, -2.0f);
		Check(moddedNative, "A modded jetpack keeps the pose native between surges");
		(void)modFly(0, -2.0f);
		Check(modLanding.phase == AirbornePhase::kLanding && !modLanding.isHeavyLanding,
			"A modded jetpack's cushioned descent lands Light");

		// 3. All other special-state yield guards
		AirborneController earthbound;
		earthbound.Configure(db);
		AirborneInput gravity{};
		gravity.dt = dt;
		gravity.hasGravityScale = true;
		for (const float scale : { 0.0f, 1.0f, 0.0f, 0.25f }) {
			gravity.nowSec += dt;
			gravity.nativeGravityScale = scale;
			const auto step = earthbound.Update(db, gravity, -1, 0.0f);
			Check(step.effectiveGravityG == scale && step.shouldYieldToVanilla == (scale == 0.0f),
				"Earthbound and expiry change reported gravity and ownership together");
		}
		gravity.isZeroG = true;
		gravity.nowSec += dt;
		Check(earthbound.Update(db, gravity, -1, 0.0f).effectiveGravityG == 0.0f,
			"Zero-G graph state overrides a stale nonzero scale");
		auto checkSimpleYield = [&](const char* label, auto mutator, AirborneYieldReason expected) {
			AirborneController c2;
			c2.Configure(db);
			AirborneInput in{};
			in.nowSec = 1.0; in.dt = dt; in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			mutator(in);
			const auto res = c2.Update(db, in, -1, 0.0f);
			Check(res.shouldYieldToVanilla && res.yieldReason == expected, label);
		};
		checkSimpleYield("bIsMantling yields as kMantling", [](AirborneInput& i) { i.isMantling = true; }, AirborneYieldReason::kMantling);
		checkSimpleYield("isZeroG yields as kZeroG", [](AirborneInput& i) { i.isZeroG = true; }, AirborneYieldReason::kZeroG);
		checkSimpleYield("fGravityScale <= 0 yields as kZeroG", [](AirborneInput& i) { i.nativeGravityScale = 0.0f; }, AirborneYieldReason::kZeroG);
		checkSimpleYield("isSwimming yields as kSwimming", [](AirborneInput& i) { i.isSwimming = true; }, AirborneYieldReason::kSwimming);
		checkSimpleYield("isClimbingLadder yields as kLadder", [](AirborneInput& i) { i.isClimbingLadder = true; }, AirborneYieldReason::kLadder);
		checkSimpleYield("isInCover yields as kCover", [](AirborneInput& i) { i.isInCover = true; }, AirborneYieldReason::kCover);
		checkSimpleYield("isSliding yields as kSlide", [](AirborneInput& i) { i.isSliding = true; }, AirborneYieldReason::kSlide);
		checkSimpleYield("isEvading yields as kEvade", [](AirborneInput& i) { i.isEvading = true; }, AirborneYieldReason::kEvade);
		checkSimpleYield("Cover wins over the roll into it", [](AirborneInput& i) { i.isEvading = i.isInCover = true; }, AirborneYieldReason::kCover);
	}

	void TestLiveStarfieldSyncJumpStateAndDownhillRampRegression(const MotionDatabase& db)
	{
		// 1. Reproduce exact live Jemison 0.91G jump from locomotion_20261208_154859.csv:
		//    iSyncJumpState cleanly transitions 0 -> 1 (0.55s rise to +1.92m) -> 2 (0.60s fall to -7.8 m/s) -> 0,
		//    while stale/unset booleans (bInJumpState=0, bIsInAir=0, bIsTouchingGround=1, bIsLanding=1)
		//    falsely read grounded/landing during the entire jump. Must produce ZERO mid-air landing thrash!
		{
			AirborneController ctrl;
			ctrl.Configure(db);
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
			(void)ctrl.Update(db, seed, curClip, curTime);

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

				const auto st = ctrl.Update(db, in, curClip, curTime);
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
			ctrl.Configure(db);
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
				const auto st = ctrl.Update(db, in, -1, 0.0f);
				if (st.ownsPose || st.isAirbornePose) ++falseAirborneFrames;
			}
			Check(falseAirborneFrames == 0, "Sprinting down steep 30-deg ramp never triggers false STEP_OFF");
		}
	}

	void TestPoseMatchedFootSelectionMomentumLandAndSmoothRelease(const MotionDatabase& db)
	{
		// 1. Verify 3D pose-matched foot selection picks the TRUE closest leg pose (preventing 94cm scissor-leg swap
		//    on running landings where Land_Run_Light_Lfoot has RF forward +0.45m and LF back -0.05m!).
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			constexpr float dt = 1.0f / 60.0f;
			double t = 0.0;
			float z = 0.0f;
			float vz = 4.8f;

			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = 0.0f;
			seed.actualSpeedXY = 4.5f; seed.hasMoveIntent = true;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasGravityScale = true; seed.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, seed, -1, 0.0f);

			// Takeoff running with LF ahead (+0.20) & RF behind (-0.35) -> should match Start_Run_Lfoot
			t += dt; z += vz * dt;
			AirborneInput tk = seed;
			tk.nowSec = t; tk.capsuleZ = z; tk.syncJumpState = 1; tk.inJumpState = true;
			tk.hasLiveFeet3D = true;
			tk.liveLFootLocal[0] = -0.10f; tk.liveLFootLocal[1] = +0.20f; tk.liveLFootLocal[2] = 0.14f;
			tk.liveRFootLocal[0] = +0.10f; tk.liveRFootLocal[1] = -0.35f; tk.liveRFootLocal[2] = 0.35f;
			tk.liveLFootY = tk.liveLFootLocal[1]; tk.liveRFootY = tk.liveRFootLocal[1];
			auto st = ctrl.Update(db, tk, -1, 0.0f);
			Check(st.clipIndex >= 0 && Contains(db.clips[st.clipIndex].name, "Start_Run_Lfoot"),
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
				const auto step = ctrl.Update(db, in, curClip, curTime);
				if (step.switchedClip) { curClip = step.clipIndex; curTime = step.entryTimeSec; }
				if (step.justTouchedDown) {
					landedCorrectly = (curClip >= 0) && Contains(db.clips[curClip].name, "Land_Run_Light_Rfoot");
					break;
				}
			}
			Check(landedCorrectly,
				"Running touchdown with LF forward & WASD released pose-matches Land_Run_Light_Rfoot (no scissor swap or ice-skate)");
		}

		// 2. Verify BlendStack::kNatural starts with immediate non-zero weight on frame 0 and stays C1 smooth.
		{
			BlendStack bs;
			bs.PushClip(0, 0.0f, true, 2.0f, 1.0f, 0.20f);
			bs.PushClip(114, 0.66f, false, 2.8f, 1.0f, 0.12f, 0.0f, BlendCurve::kNatural, 1.0f / 60.0f);
			const auto* primary = bs.PrimarySlot();
			Check(primary && primary->clipIndex == 114 && primary->weight > 0.04f && primary->weight < 0.15f,
				"BlendCurve::kNatural with initialElapsed=dt gives immediate frame-0 response without pop");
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

			// Grounded on stair -> builds significant m_pelvisDrop
			auto pGrounded = pose;
			for (int i = 0; i < 15; ++i) {
				pGrounded = pose;
				(void)fl.Apply(pGrounded, leftC, rightC, root, { .contactL = 1.0f, .contactR = 1.0f,
					.deltaTime = 1.0f / 60.0f, .terrain = &stairTerrain });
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
			const auto dbg = fl.Apply(pLand, leftC, rightC, root, { .contactL = 1.0f, .contactR = 1.0f,
				.deltaTime = 1.0f / 60.0f, .cfg = &landCfg, .terrain = &penTerrain });
			Check(dbg.terrainOffL < 0.040f && dbg.terrainOffR < 0.040f,
				"Post-airborne touchdown smoothly filters transient Havok +8.3cm floor-penetration spike instead of cold-snapping");
		}

		// 4. Verify zero-lag impact detection catches Havok's 1-frame floor-penetration dip (-11.5cm
		//    while iSyncJumpState STILL reads 2!) AND moving landing holds until upright recovery (~0.40s).
		{
				AirborneController ctrl;
				ctrl.Configure(db);
				constexpr float dt = 1.0f / 60.0f;
				double t = 0.0;
				float z = 7.447f;

				AirborneInput seed{};
				seed.nowSec = t; seed.dt = dt; seed.capsuleZ = z;
				seed.actualSpeedXY = 7.5f; seed.hasMoveIntent = true; seed.sprintHeld = true;
				seed.hasSyncJumpState = true; seed.syncJumpState = 0;
				seed.hasGravityScale = true; seed.nativeGravityScale = 0.91f;
				(void)ctrl.Update(db, seed, -1, 0.0f);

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
					const auto step = ctrl.Update(db, in, curClip, curTime);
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
					const auto step = ctrl.Update(db, in, curClip, curTime);
					if (step.justFinishedLanding) {
						break;
					}
				}
				Check(landDur >= 0.36f && landDur <= 0.46f,
					"Moving light landing holds ~0.40s for full upright recovery before Run/Sprint exit");
		}
	}

	void TestMidAirNeutralizeContactFootAndAnkleFloor(const MotionDatabase& db)
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Contact-foot Z matching on Sprint landing (165000.csv r=290 / r=365 repro):
		//    Start_Sprint_Lfoot f=42 has LF LOW (0.033m) and RF HIGH (0.464m); landing selection
		//    must pick Land_Sprint_Light_Lfoot (LF low/planted) instead of swapping high/low feet!
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = 7.447f;
			in.actualSpeedXY = 5.0f; in.hasMoveIntent = true; in.sprintHeld = true;
			in.hasSyncJumpState = true; in.syncJumpState = 0;
			in.hasGravityScale = true; in.nativeGravityScale = 0.91f;
			(void)ctrl.Update(db, in, -1, 0.0f);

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
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.justTouchedDown && st.clipIndex >= 0) {
					landedName = db.clips[static_cast<std::size_t>(st.clipIndex)].name;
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
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.justFinishedLanding) break;
			}
			Check(revExitSec >= 0.22f && revExitSec <= 0.28f,
				"Moving landing reversal early exit completes 0.17s blend (~0.24s) instead of mid-crouch 0.15s abort");
		}

		// 2. Mid-air reversal neutralization (speed braked down to 1.1 m/s with opposing input still held):
		//    must land into Land_Stand (gait 0) for planted kLandHold absorption instead of forward-striding Land_Walk!
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = 7.447f;
			in.actualSpeedXY = 4.5f; in.hasMoveIntent = true;
			in.hasSyncJumpState = true; in.syncJumpState = 0;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, in, -1, 0.0f);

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
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.justTouchedDown && st.clipIndex >= 0) {
					landedGait = db.clips[static_cast<std::size_t>(st.clipIndex)].jumpTargetGait;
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
			(void)fl.Apply(pose, leftC, rightC, root, { .actualSpeedMps = 4.5f, .effectiveClipSpeedMps = 4.5f,
				.deltaTime = dt, .cfg = &cfg });

			const auto postL = ComputeLegFk(pose, leftC);
			const auto postR = ComputeLegFk(pose, rightC);
			Check(postL.footPos.z >= 0.105f,
				"Landing clampAnkleFloor lifts underground 0.025m ankle cleanly onto >= 0.105m floor plane");
			Check(std::abs(postR.footPos.z - 0.25f) < 0.005f,
				"Landing clampAnkleFloor leaves elevated swing foot (0.25m) untouched");
		}
	}

	// Starfield does not animate the body in first person, so no part of a boosted flight may be handed back.
	void TestFirstPersonOwnsBoostedFlight(const MotionDatabase& db)
	{
		constexpr float dt = 1.0f / 60.0f;
		struct Flight
		{
			const MotionDatabase& db;
			AirborneController    ctrl{};
			JumpHandoff           handoff{};
			AirborneInput         in{};
			AirborneStepResult    step{};
			std::int32_t          clip = -1;
			int                   switches = 0;
			bool                  yielded = false;

			Flight(const MotionDatabase& database, float z) : db(database)
			{
				ctrl.Configure(db);
				in.firstPersonPose = true;
				in.dt = dt;
				in.capsuleZ = z;
				in.hasSyncJumpState = true;
				in.hasGravityScale = true;
			}

			const AirborneStepResult& Fly(std::int32_t state, float vz, int frames = 1)
			{
				for (int i = 0; i < frames; ++i) {
					in.nowSec += dt;
					in.capsuleZ = std::max(0.0f, in.capsuleZ + vz * dt);
					in.syncJumpState = state;
					in.inJumpState = state != 0;
					in.hasGroundDistance = true;
					in.groundDistanceM = in.capsuleZ;
					step = ctrl.Update(db, in, clip, 0.2f, {}, &handoff);
					if (step.switchedClip) {
						clip = step.clipIndex;
						++switches;
					}
					yielded |= step.shouldYieldToVanilla;
				}
				return step;
			}
		};

		for (const bool jumpAnimations : { true, false }) {
			Flight flight{ db, 0.0f };
			flight.in.jumpAnimations = jumpAnimations;
			Check(flight.Fly(1, 5.0f, 12).phase == AirbornePhase::kJumpStart, "The jump before a boost is ours in first person");
			for (int pulse = 0; pulse < 3; ++pulse) {
				Check(flight.Fly(3, 4.0f, 12).phase == AirbornePhase::kFallLoop, "A boost pulse hangs the legs");
				Check(flight.Fly(2, -1.5f, 20).phase == AirbornePhase::kFallLoop, "The fall between pulses keeps them there");
				Check(flight.step.boosted, "Other plugins still see one boosted flight between pulses");
			}
			Check(flight.switches == 2, "Pulses do not restart the clip");
			while (flight.in.capsuleZ > 0.0f) (void)flight.Fly(2, -3.0f);
			(void)flight.Fly(0, 0.0f);
			Check(flight.step.phase == AirbornePhase::kLanding && !flight.step.isHeavyLanding, "A boosted flight lands Light");
			Check(flight.Fly(0, 0.0f, 90).phase == AirbornePhase::kGrounded && !flight.handoff.boosted, "The landing ends the flight");
			Check(!flight.yielded, "Starfield never gets the pose of a boosted first-person flight");
		}

		// Boosting right before the floor stops the fall as abruptly as landing does.
		Flight cushioned{ db, 8.0f };
		(void)cushioned.Fly(2, -9.0f, 51);
		for (int i = 0; i < 6; ++i) Check(cushioned.Fly(3, 0.2f).phase == AirbornePhase::kFallLoop, "A boost just above the floor is not a touchdown");
		(void)cushioned.Fly(3, 2.0f, 30);
		while (cushioned.in.capsuleZ > 0.0f) (void)cushioned.Fly(2, -3.0f);
		Check(cushioned.Fly(0, 0.0f).phase == AirbornePhase::kLanding && !cushioned.step.isHeavyLanding && !cushioned.yielded,
			"An 8 m drop caught by the boost pack lands Light");

		// A landing gives way to the next boost.
		Check(cushioned.Fly(3, 4.0f).phase == AirbornePhase::kFallLoop && !cushioned.yielded, "Boosting out of a landing leaves it");

		// Changing the view in flight changes the owner at once, both ways.
		Flight switched{ db, 3.0f };
		(void)switched.Fly(3, 4.0f, 10);
		switched.in.firstPersonPose = false;
		Check(switched.Fly(2, -1.0f).yieldReason == AirborneYieldReason::kBoostPack, "Third person hands a boosted flight to Starfield");
		switched.in.firstPersonPose = true;
		switched.yielded = false;
		Check(switched.Fly(3, 2.0f).phase == AirbornePhase::kFallLoop && !switched.yielded, "First person takes it back during a pulse");

		// States without clips still stop.
		switched.in.isMantling = true;
		Check(switched.Fly(2, 1.0f).yieldReason == AirborneYieldReason::kMantling, "Mantling still yields in first person");
	}

	void TestPostBoostAndGravDashTouchdownHandoff(const MotionDatabase& db)
	{
		AirborneController ctrl;
		ctrl.Configure(db);
		const float dt = 1.0f / 60.0f;
		double t = 0.0;

		// 1. Boost straight into ground touchdown (3 -> 0):
		//    Should end the boosted flight and trigger cushioned GASP Landing!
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
			const auto r = ctrl.Update(db, in, -1, 0.0f);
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
			(void)ctrl.Update(db, in, -1, 0.0f);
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
			in.syncJumpState = 0;  // Touchdown right after boost
			in.isInAir = false;
			in.isTouchingGround = true;
			in.hasIsTouchingGround = true;
			const auto r = ctrl.Update(db, in, -1, 0.0f);
			Check(!r.shouldYieldToVanilla && r.phase == AirbornePhase::kLanding && r.justTouchedDown,
				"Post-boost 3->0 touchdown ends the flight immediately and enters cushioned GASP Landing");
			Check(static_cast<std::size_t>(r.clipIndex) < db.clips.size() &&
				HoldsMovementSettings(&db.clips[r.clipIndex], r.isLandingPose),
				"A sampled landing after boost still defers settings");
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
			(void)ctrl.Update(db, in, -1, 0.0f);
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
			(void)ctrl.Update(db, in, -1, 0.0f);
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
			(void)ctrl.Update(db, in, -1, 0.0f);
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
			const auto r = ctrl.Update(db, in, -1, 0.0f);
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
			const auto r = ctrl.Update(db, in, -1, 0.0f);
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
			const auto r = ctrl.Update(db, in, -1, 0.0f);
			Check(!r.shouldYieldToVanilla && r.phase == AirbornePhase::kGrounded,
				"Flat grounded Grav Dash resumes directly in kGrounded without fake landing");
		}
	}

	void TestLowDropCurbStepOffAndSmoothTouchdown(const MotionDatabase& db)
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Moving low-drop curb step-off (0.30 m drop, ~2.3 m/s impact):
		//    Must flow straight back to kGrounded with justTouchedDown + justFinishedLanding
		//    instead of forcing a 0.40s full landing squat!
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 1.00f;
			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = z;
			seed.actualSpeedXY = 3.2f; seed.hasMoveIntent = true;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasGravityScale = true; seed.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, seed, -1, 0.0f);

			// Step off 0.30 m curb for ~0.24 s (vz reaches ~-2.35 m/s)
			std::int32_t curClip = -1;
			float curTime = 0.0f;
			float vz = 0.0f;
			bool enteredStepOff = false;
			bool flowedStraightToGrounded = false;
			bool enteredLandingSquat = false;
			int groundedFrames = 0;
			for (int i = 0; i < 30; ++i) {
				t += dt;
				vz -= 9.81f * dt;
				z += vz * dt;
				curTime += dt;
				const bool touched = (z <= 0.70f);
				if (touched) { z = 0.70f; vz = 0.0f; }
				AirborneInput in = seed;
				in.nowSec = t; in.capsuleZ = z;
				in.syncJumpState = touched ? 0 : 2;
				in.isInAir = !touched;
				in.hasIsTouchingGround = true;
				in.isTouchingGround = touched;
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.phase == AirbornePhase::kStepOff) enteredStepOff = true;
				if (st.phase == AirbornePhase::kLanding) enteredLandingSquat = true;
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (touched) {
					++groundedFrames;
					if (st.phase == AirbornePhase::kGrounded && st.justTouchedDown && st.justFinishedLanding) {
						flowedStraightToGrounded =
							!enteredLandingSquat &&
							!st.isLandingPose &&
							(groundedFrames <= 4) &&
							(st.fallDropM < 0.45f) &&
							(st.peakImpactSpeedMps > 1.5f && st.peakImpactSpeedMps < 2.8f);
						break;
					}
				}
			}
			Check(enteredStepOff, "Walking/running off 30cm curb enters kStepOff");
			Check(flowedStraightToGrounded,
				"Moving 30cm curb step-off flows directly to kGrounded with justTouchedDown (no 0.40s landing squat)");
		}

		// 2. Stationary low-drop curb step-off (player releases WASD mid-step, 0.30 m drop, ~2.3 m/s impact):
		//    Enters a soft 0.22s blend Land_Stand settle that exits in ~0.22s instead of 0.52s.
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 1.00f;
			AirborneInput seed{};
			seed.nowSec = t; seed.dt = dt; seed.capsuleZ = z;
			seed.actualSpeedXY = 1.4f; seed.hasMoveIntent = true;
			seed.hasSyncJumpState = true; seed.syncJumpState = 0;
			seed.hasGravityScale = true; seed.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, seed, -1, 0.0f);

			std::int32_t curClip = -1;
			float curTime = 0.0f;
			float vz = 0.0f;
			bool softTouchdown = false;
			for (int i = 0; i < 25; ++i) {
				t += dt;
				vz -= 9.81f * dt;
				z += vz * dt;
				curTime += dt;
				const bool touched = (z <= 0.70f);
				if (touched) { z = 0.70f; }
				AirborneInput in = seed;
				in.nowSec = t; in.capsuleZ = z;
				in.actualSpeedXY = touched ? 0.0f : 1.0f;
				in.hasMoveIntent = false;
				in.syncJumpState = touched ? 0 : 2;
				in.isInAir = !touched;
				in.hasIsTouchingGround = true;
				in.isTouchingGround = touched;
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (touched) {
					softTouchdown =
						(st.phase == AirbornePhase::kLanding) &&
						st.justTouchedDown &&
						!st.isHeavyLanding &&
						(st.blendDurationSec >= 0.21f);
					break;
				}
			}
			Check(softTouchdown,
				"Stationary 30cm curb step-off enters soft Land_Stand settle with gentle 0.22s blend");

			float holdDur = 0.0f;
			bool finished = false;
			for (int i = 0; i < 30; ++i) {
				t += dt; curTime += dt; holdDur += dt;
				AirborneInput in = seed;
				in.nowSec = t; in.capsuleZ = 0.70f;
				in.actualSpeedXY = 0.0f; in.hasMoveIntent = false;
				in.syncJumpState = 0;
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.justFinishedLanding) {
					finished = true;
					break;
				}
			}
			Check(finished && holdDur >= 0.20f && holdDur <= 0.26f,
				"Stationary 30cm curb step-off exits soft settle in ~0.22s instead of full 0.52s stand hold");
		}
	}

	void TestPostParkourFallLoopNoMidAirStepOffBounce(const MotionDatabase& db)
	{
		constexpr float dt = 1.0f / 60.0f;

		// 1. Post-Parkour release (enteringFromYield=true, js=2) with a transient kinematic arrest
		//    while iSyncJumpState==2 STILL active (repro of 19:32:42.357..493):
		//    Must stay smoothly in kFallLoop (NEVER bounce FALL_LOOP -> kGrounded -> STEP_OFF), then land cleanly.
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 2.00f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			// Frame 0: Parkour lease just released mid-air
			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = z;
			in.actualSpeedXY = 3.6f; in.hasMoveIntent = true;
			in.enteringFromYield = true;
			in.hasSyncJumpState = true; in.syncJumpState = 2;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			in.hasGroundDistance = true; in.groundDistanceM = 0.18f;
			auto st = ctrl.Update(db, in, curClip, curTime);
			Check(st.phase == AirbornePhase::kFallLoop && st.switchedClip,
				"Post-Parkour aerial release enters kFallLoop");
			curClip = st.clipIndex; curTime = st.entryTimeSec;

			bool sawStepOff = false;
			bool sawPrematureGrounded = false;
			bool landedCleanly = false;
			// Frames 1..11 (~183 ms): dip briefly to -1.9 m/s then arrest to -0.1 m/s near vault rail while js stays 2
			for (int i = 1; i <= 11; ++i) {
				t += dt;
				const float vzStep = (i <= 9) ? -1.95f : -0.10f;
				z += vzStep * dt;
				curTime += dt;
				in.nowSec = t; in.capsuleZ = z;
				in.enteringFromYield = false;
				in.syncJumpState = 2;
				in.groundDistanceM = 0.12f;
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.phase == AirbornePhase::kStepOff) sawStepOff = true;
				if (st.phase == AirbornePhase::kGrounded) sawPrematureGrounded = true;
			}
			// Continue falling 1.15m to ground impact -> must transition directly FALL_LOOP -> LANDING!
			float vz = -0.35f;
			for (int i = 0; i < 40; ++i) {
				t += dt;
				vz -= 14.0f * dt;
				z += vz * dt;
				curTime += dt;
				const bool touched = (z <= 0.55f);
				if (touched) { z = 0.55f; }
				in.nowSec = t; in.capsuleZ = z;
				in.syncJumpState = touched ? 0 : 2;
				in.groundDistanceM = std::max(0.0f, z - 0.55f);
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.phase == AirbornePhase::kStepOff) sawStepOff = true;
				if (touched && st.phase == AirbornePhase::kLanding && st.justTouchedDown) {
					landedCleanly = true;
					break;
				}
			}
			Check(!sawPrematureGrounded && !sawStepOff,
				"Post-Parkour FALL_LOOP with transient kinematic arrest while js==2 never bounces to kGrounded/kStepOff");
			Check(landedCleanly,
				"Post-Parkour FALL_LOOP proceeds cleanly to kLanding at actual floor touchdown");
		}

		// 2. Post-Parkour FALL_LOOP with a 1-frame vault-lip js:2->0->2 flicker at 120ms:
		//    Must hold kFallLoop across the 1-frame flicker (zero STEP_OFF bounce) and land cleanly.
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 2.00f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = z;
			in.actualSpeedXY = 3.8f; in.hasMoveIntent = true;
			in.enteringFromYield = true;
			in.hasSyncJumpState = true; in.syncJumpState = 2;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			auto st = ctrl.Update(db, in, curClip, curTime);
			curClip = st.clipIndex; curTime = st.entryTimeSec;

			bool sawStepOff = false;
			for (int i = 1; i <= 14; ++i) {
				t += dt;
				z -= 0.55f * dt;
				curTime += dt;
				in.nowSec = t; in.capsuleZ = z;
				in.enteringFromYield = false;
				// 1-frame rail-lip skim at i == 8 (~133 ms)
				in.syncJumpState = (i == 8) ? 0 : 2;
				in.isLandingGraph = (i >= 8);
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.phase == AirbornePhase::kStepOff) sawStepOff = true;
			}
			Check(!sawStepOff && st.phase == AirbornePhase::kFallLoop,
				"Post-Parkour FALL_LOOP ignores 1-frame js:2->0->2 vault-lip flicker without bouncing to STEP_OFF");
		}

		// 3. Post-Parkour FALL_LOOP landing solidly ON a roof (js:2->0 and stays 0, drop < 0.45m, moving):
		//    Must confirm grounded within ~4 frames and flow to kGrounded without a 0.40s landing squat.
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 2.00f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = z;
			in.actualSpeedXY = 3.4f; in.hasMoveIntent = true;
			in.enteringFromYield = true;
			in.hasSyncJumpState = true; in.syncJumpState = 2;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			auto st = ctrl.Update(db, in, curClip, curTime);
			curClip = st.clipIndex; curTime = st.entryTimeSec;

			for (int i = 1; i <= 7; ++i) {
				t += dt; z -= 0.4f * dt; curTime += dt;
				in.nowSec = t; in.capsuleZ = z; in.enteringFromYield = false; in.syncJumpState = 2;
				st = ctrl.Update(db, in, curClip, curTime);
			}
			bool exitedToGrounded = false;
			bool enteredLandingSquat = false;
			for (int i = 0; i < 6; ++i) {
				t += dt; curTime += dt;
				in.nowSec = t; in.capsuleZ = z; in.syncJumpState = 0;
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.phase == AirbornePhase::kLanding) enteredLandingSquat = true;
				if (st.phase == AirbornePhase::kGrounded && st.justFinishedLanding) {
					exitedToGrounded = true;
					break;
				}
			}
			Check(exitedToGrounded && !enteredLandingSquat,
				"Post-Parkour FALL_LOOP landing solidly on a roof flows cleanly to kGrounded without landing squat");
		}

		// 4. Stale iSyncJumpState==2 past 120ms while standing/running on flat ground during kLanding
		//    must NOT bounce LANDING -> STEP_OFF, while genuinely falling off a second ledge DOES.
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 2.0f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = z;
			in.actualSpeedXY = 4.0f; in.hasMoveIntent = true;
			in.hasSyncJumpState = true; in.syncJumpState = 2;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			in.hasGroundDistance = true; in.groundDistanceM = 2.0f;
			auto st = ctrl.Update(db, in, curClip, curTime);
			curClip = st.clipIndex; curTime = st.entryTimeSec;

			float vz = -5.5f;
			for (int i = 0; i < 40; ++i) {
				t += dt; z = std::max(0.0f, z + vz * dt); curTime += dt;
				in.nowSec = t; in.capsuleZ = z;
				in.syncJumpState = 2;  // deliberately stale!
				in.groundDistanceM = z;
				in.groundPenetrationM = (z <= 0.0f) ? 0.02f : 0.0f;
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.phase == AirbornePhase::kLanding) break;
			}
			Check(st.phase == AirbornePhase::kLanding, "Entered kLanding via floorContactImpact while js==2");

			bool bouncedOnFlatGround = false;
			for (int i = 0; i < 12; ++i) {
				t += dt; curTime += dt;
				in.nowSec = t; in.capsuleZ = 0.0f;
				in.syncJumpState = 2;  // STILL stale for 200 ms on flat ground!
				in.groundDistanceM = 0.02f;
				in.groundPenetrationM = 0.0f;
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.phase == AirbornePhase::kStepOff || st.phase == AirbornePhase::kFallLoop) {
					bouncedOnFlatGround = true;
				}
			}
			Check(!bouncedOnFlatGround && st.phase == AirbornePhase::kLanding,
				"Stale js==2 on flat ground past 120ms during kLanding never bounces into STEP_OFF");

			// Now genuinely run off a second ledge (groundDistanceM=1.2m, vz=-2.5 m/s) -> must enter kStepOff!
			bool enteredSecondLedge = false;
			for (int i = 0; i < 5; ++i) {
				t += dt; z -= 2.5f * dt; curTime += dt;
				in.nowSec = t; in.capsuleZ = z;
				in.syncJumpState = 2;
				in.groundDistanceM = 1.2f;
				st = ctrl.Update(db, in, curClip, curTime);
				if (st.phase == AirbornePhase::kStepOff) {
					enteredSecondLedge = true;
					break;
				}
			}
			Check(enteredSecondLedge,
				"Genuine second-ledge drop mid-landing (groundDist=1.2m, vz=-2.5) still transitions to kStepOff");
		}

		// 5. Post-yield / time-gap vertical velocity reset (repro of 20:03:56.449 vz=+11.54 and 20:04:07.401 vz=-8.28):
		//    After a 1.6 s mantle / Parkour climb (+1.8 m) or drop (-1.5 m), resuming Update() must reset
		//    m_smoothedVz cleanly to 0 instead of dividing the whole 1.6 s displacement by a single 16 ms frame!
		{
			AirborneController ctrl;
			ctrl.Configure(db);

			AirborneInput before{};
			before.nowSec = 10.0; before.dt = dt; before.capsuleZ = 0.27f;
			before.actualSpeedXY = 4.0f; before.hasMoveIntent = true;
			before.hasSyncJumpState = true; before.syncJumpState = 0;
			before.hasGravityScale = true; before.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, before, -1, 0.0f);

			// Yield during a 1.6s mantle climb (+1.8m) without calling Update()
			ctrl.OnYielded(/*preserveYieldedKinematics=*/false);
			AirborneInput afterClimb = before;
			afterClimb.nowSec = 11.6;
			afterClimb.capsuleZ = 2.07f;
			afterClimb.syncJumpState = 2;
			const auto stClimb = ctrl.Update(db, afterClimb, -1, 0.0f);
			Check(std::abs(stClimb.verticalVelMps) < 0.01f && stClimb.peakImpactSpeedMps < 0.01f,
				"Resuming after 1.6s +1.8m mantle/Parkour yield does not spike vz to +11.5 m/s");

			// Even WITHOUT an explicit OnYielded() call, a 1.2s time gap with -1.5m drop must NOT inject -8.3 m/s impact!
			AirborneInput afterDrop = afterClimb;
			afterDrop.nowSec = 12.8;
			afterDrop.capsuleZ = 0.57f;
			afterDrop.syncJumpState = 2;
			const auto stDrop = ctrl.Update(db, afterDrop, -1, 0.0f);
			Check(std::abs(stDrop.verticalVelMps) < 0.01f && stDrop.peakImpactSpeedMps < 0.01f,
				"1.2s update time gap with -1.5m Z shift resets vertical velocity instead of latching false -8.3 m/s impact");
		}

		// 6. kStepOff 1-frame ledge-lip js:2->0->2 skim (repro of 20:04:16.315 -> .453 double STEP_OFF):
		//    Must hold kStepOff continuously with zero mid-air restart!
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 3.00f;
			std::int32_t curClip = -1;
			float curTime = 0.0f;

			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = z;
			in.actualSpeedXY = 3.8f; in.hasMoveIntent = true;
			in.hasSyncJumpState = true; in.syncJumpState = 0;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, in, curClip, curTime);

			int stepOffSwitches = 0;
			bool sawGroundedBounce = false;
			for (int i = 1; i <= 14; ++i) {
				t += dt;
				z -= 0.70f * dt;
				curTime += dt;
				in.nowSec = t; in.capsuleZ = z;
				// 1-frame ledge-lip skim at i == 8 (~133 ms)
				in.syncJumpState = (i == 8) ? 0 : 2;
				in.isLandingGraph = (i >= 8);
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) {
					curClip = st.clipIndex;
					curTime = st.entryTimeSec;
					if (st.phase == AirbornePhase::kStepOff) ++stepOffSwitches;
				}
				if (st.phase == AirbornePhase::kGrounded) sawGroundedBounce = true;
			}
			Check(stepOffSwitches == 1 && !sawGroundedBounce,
				"kStepOff ignores 1-frame ledge-lip js:2->0->2 skim without restarting STEP_OFF mid-air");
		}

		// 7. Grounded 1-frame Havok step-up (+0.35m) / down-snap (-0.25m) must NOT spike m_smoothedVz
		//    into +13 m/s STEP_OFF or latch pre-takeoff m_minVz into JUMP_START; and a 30cm curb at
		//    Starfield's ~14.2 m/s^2 descent (~3.0 m/s impact) must flow cleanly back to kGrounded!
		{
			AirborneController ctrl;
			ctrl.Configure(db);
			double t = 0.0;
			float z = 1.00f;

			AirborneInput in{};
			in.nowSec = t; in.dt = dt; in.capsuleZ = z;
			in.actualSpeedXY = 4.0f; in.hasMoveIntent = true;
			in.hasSyncJumpState = true; in.syncJumpState = 0;
			in.hasGravityScale = true; in.nativeGravityScale = 1.0f;
			(void)ctrl.Update(db, in, -1, 0.0f);

			// 1-frame Havok +0.35m step-up right as js becomes 2 -> vz must NOT explode to +13 m/s!
			t += dt; z += 0.35f;
			in.nowSec = t; in.capsuleZ = z; in.syncJumpState = 2;
			const auto stStep = ctrl.Update(db, in, -1, 0.0f);
			Check(stStep.phase == AirbornePhase::kStepOff && std::abs(stStep.verticalVelMps) < 0.5f,
				"Grounded 1-frame Havok +35cm step-up does not spike STEP_OFF vz to +13 m/s");

			// Continue falling 0.30m at Starfield's 14.2 m/s^2 descent (~2.95 m/s impact) -> flows to kGrounded!
			float vz = 0.0f;
			std::int32_t curClip = stStep.clipIndex;
			float curTime = stStep.entryTimeSec;
			bool enteredLanding = false;
			bool exitedGrounded = false;
			for (int i = 0; i < 24; ++i) {
				t += dt;
				vz -= 14.2f * dt;
				z += vz * dt;
				curTime += dt;
				const bool touched = (z <= 1.05f);  // 0.30m drop from 1.35m
				if (touched) { z = 1.05f; vz = 0.0f; }
				in.nowSec = t; in.capsuleZ = z;
				in.syncJumpState = touched ? 0 : 2;
				const auto st = ctrl.Update(db, in, curClip, curTime);
				if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
				if (st.phase == AirbornePhase::kLanding) enteredLanding = true;
				if (touched && st.phase == AirbornePhase::kGrounded && st.justFinishedLanding) {
					exitedGrounded = true;
					break;
				}
			}
			Check(exitedGrounded && !enteredLanding,
				"30cm curb drop at Starfield 14.2 m/s^2 descent (~3.0 m/s) flows cleanly to kGrounded without squat");

			// Downhill run (-3.5 m/s) + Havok down-snap (-0.25m) right before JUMP_START -> peakImpactSpeedMps must be 0!
			for (int i = 0; i < 4; ++i) {
				t += dt; z -= 3.5f * dt;
				in.nowSec = t; in.capsuleZ = z; in.syncJumpState = 0;
				(void)ctrl.Update(db, in, -1, 0.0f);
			}
			t += dt; z -= 0.25f;
			in.nowSec = t; in.capsuleZ = z; in.syncJumpState = 1;
			const auto stJump = ctrl.Update(db, in, -1, 0.0f);
			Check(stJump.phase == AirbornePhase::kJumpStart && stJump.peakImpactSpeedMps < 2.5f && stJump.verticalVelMps > -4.0f,
				"Pre-jump downhill + Havok -25cm down-snap does not latch phantom -6 m/s impact onto JUMP_START");
		}
	}

	void TestCombatJumpStartAndLandingEntryFrames()
	{
		MotionDatabase combatDb;
		std::string err;
		if (!combatDb.LoadFromFile("assets/gasp_combat/combat.mmdb", err)) {
			Check(false, "combat.mmdb loads cleanly for airborne entry-frame regression check");
			return;
		}

		AirborneController ctrl;
		ctrl.Configure(combatDb);
		Check(ctrl.IsConfigured() && ctrl.JumpClipCount() == 29u,
			"AirborneController configures all 29 combat jump/fall/land clips from combat.mmdb");

		for (const auto& c : combatDb.clips) {
			if (!c.isJump) continue;
			if (c.jumpKind == JumpClipKind::kLandLight) {
				Check(c.hasBakedEntryWindow && c.entryStartFrame >= 14u && c.entryStartFrame <= 16u,
					"Combat Light Land clip entryStartFrame sits at touchdown (~f=14..16, never f=0)");
			} else if (c.jumpKind == JumpClipKind::kLandHeavy) {
				Check(c.hasBakedEntryWindow && c.entryStartFrame >= 29u && c.entryStartFrame <= 31u,
					"Combat Heavy Land clip entryStartFrame sits at touchdown (~f=29..31, never f=0)");
			} else if (c.jumpKind == JumpClipKind::kStart) {
				Check(c.hasBakedEntryWindow && c.entryStartFrame >= 2u,
					"Combat Jump Start clip entryStartFrame sits at launch boundary (never f=0)");
			}
		}

		// Simulate a standing weapon-drawn 1G jump -> Light landing and verify BOTH takeoff and
		// touchdown enter at non-zero launch/contact frames (feet immediately reach floor on touchdown).
		constexpr float dt = 1.0f / 60.0f;
		double t = 0.0;
		float z = 0.0f;
		float vz = 4.6f;
		std::int32_t curClip = -1;
		float curTime = 0.0f;

		AirborneInput seed{};
		seed.nowSec = t; seed.dt = dt; seed.capsuleZ = 0.0f;
		seed.hasSyncJumpState = true; seed.syncJumpState = 0;
		seed.hasGravityScale = true; seed.nativeGravityScale = 1.0f;
		(void)ctrl.Update(combatDb, seed, -1, 0.0f);

		t += dt; z += vz * dt;
		AirborneInput tk = seed;
		tk.nowSec = t; tk.capsuleZ = z; tk.syncJumpState = 1; tk.inJumpState = true;
		tk.liveLFootY = 0.10f; tk.liveRFootY = -0.05f;
		const auto tkSt = ctrl.Update(combatDb, tk, curClip, curTime);
		Check(tkSt.phase == AirbornePhase::kJumpStart && tkSt.switchedClip && tkSt.entryTimeSec >= 0.05f,
			"Combat standing jump enters Jump_Start at launch frame (not frame 0)");
		curClip = tkSt.clipIndex;
		curTime = tkSt.entryTimeSec;

		bool combatLanded = false;
		for (int i = 0; i < 90; ++i) {
			t += dt; vz -= 9.81f * dt; z += vz * dt; curTime += dt;
			const bool touched = (z <= 0.0f);
			if (touched) { z = 0.0f; vz = 0.0f; }
			AirborneInput in = seed;
			in.nowSec = t; in.capsuleZ = z;
			in.syncJumpState = touched ? 0 : (vz < 0.0f ? 2 : 1);
			in.inJumpState = !touched; in.isInAir = !touched; in.isLandingGraph = touched;
			in.hasGroundDistance = true; in.groundDistanceM = z;
			const auto st = ctrl.Update(combatDb, in, curClip, curTime);
			if (st.switchedClip) { curClip = st.clipIndex; curTime = st.entryTimeSec; }
			if (st.justTouchedDown) {
				combatLanded = true;
				Check(st.entryTimeSec >= 0.45f && st.entryTimeSec <= 0.56f,
					"Combat Light landing enters directly at ~0.50s contact frame (not 0.00s mid-air)");
				const auto& lc = combatDb.clips[static_cast<std::size_t>(st.clipIndex)];
				const std::uint32_t ef = static_cast<std::uint32_t>(std::lround(st.entryTimeSec * lc.fps));
				const auto& mfNext = combatDb.frames[lc.startFrameIndex + std::min(ef + 1u, lc.frameCount - 1u)];
				Check(std::min(mfNext.lFootLocal[2], mfNext.rFootLocal[2]) <= 0.22f,
					"Combat landing feet reach floor immediately on touchdown (no 0.5s mid-air hover)");
				break;
			}
		}
		Check(combatLanded, "Combat standing jump completes touchdown cleanly");
	}

	// Starfield does not animate the body in a first-person slide either.
	void TestFirstPersonSlide()
	{
		MotionDatabase db;
		std::string err;
		if (!db.LoadFromFile("assets/gasp_combat/combat.mmdb", err)) {
			Check(false, "combat.mmdb loads for the slide test");
			return;
		}
		int slides = 0;
		for (const auto& c : db.clips) {
			if (c.jumpKind != JumpClipKind::kSlide) continue;
			++slides;
			Check(c.isJump && c.gait == ClipGait::kJump && c.hasBakedEntryWindow, "The ground search never sees a slide");
		}
		Check(slides == 2, "The combat bank has a slide for each foot");

		constexpr float dt = 1.0f / 60.0f;
		struct Slide
		{
			const MotionDatabase& db;
			AirborneController    ctrl{};
			JumpHandoff           handoff{};
			AirborneInput         in{};
			AirborneStepResult    step{};
			std::int32_t          clip = -1;
			float                 clipSec = 0.0f;
			int                   switches = 0;

			explicit Slide(const MotionDatabase& database) : db(database)
			{
				ctrl.Configure(db);
				in.firstPersonPose = true;
				in.dt = dt;
				in.hasSyncJumpState = true;
				in.hasGravityScale = true;
				in.hasGroundDistance = true;
				in.actualSpeedXY = 5.0f;
				in.hasMoveIntent = true;
			}

			const AirborneStepResult& Run(bool sliding, int frames = 1)
			{
				for (int i = 0; i < frames; ++i) {
					in.nowSec += dt;
					in.isSliding = sliding;
					step = ctrl.Update(db, in, clip, clipSec, {}, &handoff);
					if (step.switchedClip) {
						clip = step.clipIndex;
						clipSec = step.entryTimeSec;
						++switches;
					} else {
						clipSec += dt * step.playRate;
					}
				}
				return step;
			}

			[[nodiscard]] float BottomSec() const
			{
				const auto& c = db.clips[static_cast<std::size_t>(clip)];
				return static_cast<float>(c.entryEndFrame) / c.fps;
			}
		};

		Slide run{ db };
		Check(!run.Run(false, 10).ownsPose, "Running belongs to the ground search");
		Check(run.Run(true).phase == AirbornePhase::kSlide && run.step.ownsPose && run.step.isAirbornePose && !run.step.shouldYieldToVanilla,
			"First person plays its own slide");
		Check(run.clipSec < run.BottomSec(), "A slide starts upright");
		(void)run.Run(true, 18);
		Check(run.clipSec >= run.BottomSec(), "The body is down 0.31 s later, with the camera");
		Check(run.Run(true, 120).phase == AirbornePhase::kSlide && run.switches == 1, "It stays down for as long as Starfield slides");
		Check(run.Run(false).phase == AirbornePhase::kGrounded && run.step.justFinishedLanding && !run.step.ownsPose, "Then the ground search takes over");
		Check(!run.Run(false).justFinishedLanding, "Once");

		// A jump out of the slide starts on the same frame.
		Slide jump{ db };
		(void)jump.Run(true, 30);
		jump.in.syncJumpState = 1;
		jump.in.inJumpState = true;
		jump.in.capsuleZ = 0.08f;
		Check(jump.Run(false).phase == AirbornePhase::kJumpStart, "A jump ends the slide");

		// Turning to first person during a slide.
		Slide entered{ db };
		entered.in.enteringFromYield = true;
		Check(entered.Run(true).phase == AirbornePhase::kSlide && entered.clipSec >= entered.BottomSec(), "The body is down already if the view changes in a slide");

		// Third person keeps Starfield's slide, also when the view changes on the way.
		entered.in.enteringFromYield = false;
		entered.in.firstPersonPose = false;
		Check(entered.Run(true).yieldReason == AirborneYieldReason::kSlide && !entered.step.ownsPose, "Third person leaves the slide to Starfield");

		// An add-on pack without slides.
		auto bare = db;
		std::erase_if(bare.clips, [](const auto& c) { return c.jumpKind == JumpClipKind::kSlide; });
		Slide without{ bare };
		Check(without.Run(true).yieldReason == AirborneYieldReason::kSlide, "Without a clip there is nothing to play");
	}

	void TestDirectionalJumps(const MotionDatabase& database)
	{
		AirborneController ctrl;
		ctrl.Configure(database);
		Check(ctrl.JumpClipCount() == 59u, "Directional clips augment all 29 forward jumps");
		constexpr float quarter = 1.57079633f;
		std::vector<bool> reached(database.clips.size());
		auto replay = [&](const MotionDatabase& db, JumpTravel takeoff, JumpTravel landing, float speed,
			bool heavy, const std::string& expectedStart, const std::string& expectedLand,
			const std::string& matchStart = "", const std::string& matchLand = "", int fps = 60) {
			ctrl.Reset();
			AirborneInput in{};
			in.dt = 1.0f / static_cast<float>(fps);
			in.hasSyncJumpState = true;
			in.hasGravityScale = true;
			in.nativeGravityScale = 1.0f;
			in.capsuleZ = heavy ? 4.5f : 0.75f;
			(void)ctrl.Update(db, in, -1, 0.0f);
			const auto matchPose = [&](const std::string& tag) {
				in.hasLiveFeet3D = false;
				if (tag.empty()) return;
				for (const auto& c : db.clips) {
					if (c.name != "M_Relaxed_Jump_" + tag) continue;
					const auto& f = db.frames[c.startFrameIndex + c.entryStartFrame];
					std::copy_n(f.lFootLocal, 3, in.liveLFootLocal);
					std::copy_n(f.rFootLocal, 3, in.liveRFootLocal);
					in.hasLiveFeet3D = true;
					return;
				}
				Check(false, "Requested directional foot fixture exists");
			};
			in.travel = takeoff;
			in.actualSpeedXY = std::hypot(takeoff.velX, takeoff.velY);
			in.hasMoveIntent = in.actualSpeedXY > 0.0f;
			in.syncJumpState = 1;
			in.nowSec = in.dt;
			matchPose(matchStart);
			const auto start = ctrl.Update(db, in, -1, 0.0f);
			auto check = [&](const AirborneStepResult& step, const std::string& tag) {
				if (step.clipIndex < 0 || static_cast<std::size_t>(step.clipIndex) >= db.clips.size()) {
					Check(false, "Valid jump index");
					return;
				}
				const auto& clip = db.clips[step.clipIndex];
				if (&db == &database) reached[step.clipIndex] = true;
				if (!Contains(clip.name, ("_Jump_" + tag).c_str())) {
					std::fprintf(stderr, "Expected %s, got %s\n", tag.c_str(), clip.name.c_str());
					Check(false, "Correct body-relative jump clip");
				}
				Check(clip.hasBakedEntryWindow &&
					std::abs(step.entryTimeSec * clip.fps - clip.entryStartFrame) < 0.01f,
					"Directional selection uses baked entry timing");
			};
			check(start, expectedStart);
			Check(start.phase == AirbornePhase::kJumpStart && start.blendDurationSec == 0.15f,
				"Directional launch retains immediate start and blend");
			matchPose(matchLand);
			const int frames = static_cast<int>(std::round(0.4f * fps));
			for (int frame = 1; frame <= frames; ++frame) {
				in.nowSec += in.dt;
				in.travel = landing;
				in.capsuleZ = (heavy ? 4.5f : 0.75f) * (1.0f - static_cast<float>(frame) / frames);
				in.syncJumpState = frame == frames ? 0 : 2;
				in.actualSpeedXY = speed;
				in.hasMoveIntent = speed > 0;
				in.sprintHeld = speed > 5.0f;
				const auto step = ctrl.Update(db, in, start.clipIndex, start.entryTimeSec + frame * in.dt);
				if (frame < frames) {
					Check(!step.switchedClip && !step.justTouchedDown, "No midair directional replay or premature landing");
				} else {
					Check(step.justTouchedDown && step.isHeavyLanding == heavy && step.blendDurationSec == 0.17f,
						"Directional touchdown preserves timing and impact severity");
					check(step, expectedLand);
				}
			}
		};
		const JumpTravel left{ true, 0, -3, 0 }, right{ true, 0, 3, 0 }, back{ true, 0, 0, -3 };
		const JumpTravel stopped{ true }, turned{ true, quarter, 3, 0 };
		for (const auto& travel : { left, right, back }) {
			const std::string dir = travel.velX < 0 ? "LL" : travel.velX > 0 ? "RL" : "B";
			const std::string stand = dir == "LL" ? "LR" : dir;
			for (bool heavy : { false, true }) {
				const std::string suffix = heavy ? "Heavy" : "Light";
				for (const std::string foot : { "Lfoot", "Rfoot" }) {
					const auto start = dir + "_Start_" + foot;
					const auto land = stand + "_Land_Stand_" + suffix + "_" + foot;
					replay(database, travel, stopped, 0, heavy, start, land, start, land);
				}
				replay(database, travel, travel, 1.5f, heavy, dir + "_Start_", dir + "_Land_Walk_" + suffix);
				replay(database, travel, travel, 3.5f, heavy, dir + "_Start_", dir + "_Land_Run_" + suffix);
			}
		}
		replay(database, turned, turned, 3.0f, false, "F_Start_Run_", "F_Land_Run_Light");
		replay(database, right, { true, quarter }, 0, false, "RL_Start_", "F_Land_Stand_Light");
		replay(database, left, right, 6, false, "LL_Start_", "RL_Land_Run_Light");
		replay(database, { true, quarter, 0, 0, 0, 0, 1 }, stopped, 0, false, "LL_Start_", "F_Land_Stand_Light");
		replay(database, { true, 0, 0, 0, 0, 0.05f, 0 }, stopped, 0, false, "F_Start_Stand_", "F_Land_Stand_Light");
		replay(database, {}, {}, 0, false, "F_Start_Stand_", "F_Land_Stand_Light");

		for (int fps : { 30, 60, 120, 144 }) {
			// Late live turns had forward capsule velocity even 50 ms after a
			// new direction was held. The pose should anticipate that exit.
			const JumpTravel turnLeft{ true, 0, 0, 5, 0, -1, 0 };
			const JumpTravel reverse{ true, 0, 0, 5, 0, 0, -1 };
			replay(database, turnLeft, reverse, 4, false, "LL_Start_", "B_Land_Run_Light", "", "", fps);
			replay(database, reverse, turnLeft, 4, false, "B_Start_", "LL_Land_Run_Light", "", "", fps);
			replay(database, turnLeft, {true, 0, 0, 4, 0, 0.21f, 0}, 4, false, "LL_Start_", "F_Land_Run_Light", "", "", fps);
			// A held stick turns a walk into its new direction before the feet settle.
			replay(database, { true, 0, 0, 1.5f }, { true, 0, 0, 1.5f, 0, -1, 0 }, 1.5f, false, "F_Start_", "F_Land_Walk_Light", "", "", fps);
			replay(database, { true, 0, 0, 1.5f }, { true, quarter, 0, 1.5f, 0, 0.3f, 0 }, 1.5f, false, "F_Start_", "F_Land_Walk_Light", "", "", fps);
			replay(database, left, back, 3, false, "LL_Start_", "B_Land_Run_Light", "", "", fps);
			replay(database, back, {}, 3, false, "B_Start_", "F_Land_Run_Light", "", "", fps);
			replay(database, { true, quarter, 0, 0, quarter, 0, 1 }, turned, 3, true,
				"F_Start_Stand_", "F_Land_Run_Heavy", "", "", fps);
		}
		constexpr std::size_t firstDirection = 198;  // Immediately after directional stops.
		for (std::size_t i = firstDirection; i < reached.size(); ++i) {
			const auto& clip = database.clips[i];
			if (i < firstDirection + 30) {
				Check(clip.isJump && reached[i], "Every extra directional clip is reachable through the airborne state machine");
			} else {
				Check(!clip.isJump && !reached[i] && clip.RequiresGroundSelector(), "Ground clips never own a jump");
				QueryFeatures query{};
				query.isMoving = true;
				query.sprintHeld = clip.gait == ClipGait::kSprint;
				query.walkMode = clip.gait == ClipGait::kWalk;
				query.actualSpeedXY = query.smoothedSpeedXY = query.desiredSpeedXY =
					query.sprintHeld ? 5.98f : (query.walkMode ? 1.69f : 3.83f);
				Check(!MotionMatcher::IsClipAllowedForQuery(clip, query), "No unguarded ground entry");
				query.strafeMode = true;
				Check(!MotionMatcher::IsClipAllowedForStrafe(clip, query), "No unguarded strafe entry");
			}
		}

		// A missing directional landing must not be filled by a different side, impact, or gait.
		auto partial = database;
		for (auto& c : partial.clips) {
			if (Contains(c.name, "_Jump_LL_Land_Walk_Heavy")) c.isJump = false;
		}
		ctrl.Configure(partial);
		replay(partial, left, left, 1.5f, true, "LL_Start_", "F_Land_Walk_Heavy");
		partial.clips.resize(firstDirection);
		ctrl.Configure(partial);
		replay(partial, left, right, 3.0f, false, "F_Start_Run_", "F_Land_Run_Light");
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
	Check(db.clips.size() == 252u, "Holstered bank includes 30 directional jumps and 24 ground variants");

	TestDatabaseJumpClassificationAndGroundedExclusion(db);
	TestStandard1GStandJumpAndLightLanding(db);
	TestLedgeStepOffFallLoopHeavyRunLandAndBunnyHop(db);
	TestLowGAndHighGGravityScaling(db);
	TestYieldGuardsBoostMantleZeroGSlideAndReentry(db);
	TestLiveStarfieldSyncJumpStateAndDownhillRampRegression(db);
	TestPoseMatchedFootSelectionMomentumLandAndSmoothRelease(db);
	TestMidAirNeutralizeContactFootAndAnkleFloor(db);
	TestFirstPersonOwnsBoostedFlight(db);
	TestFirstPersonSlide();
	TestPostBoostAndGravDashTouchdownHandoff(db);
	TestLowDropCurbStepOffAndSmoothTouchdown(db);
	TestPostParkourFallLoopNoMidAirStepOffBounce(db);
	TestCombatJumpStartAndLandingEntryFrames();
	TestDirectionalJumps(db);

	if (g_failures > 0) {
		std::fprintf(stderr, "AirborneTest FAILED (%d failures)\n", g_failures);
		return 1;
	}
	std::printf("AirborneTest PASSED (252 clips, 59 jump/fall/land, 12 curved arcs, 8 micro-steps verified)\n");
	return 0;
}
