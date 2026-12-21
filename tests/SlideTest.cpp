#include "Animation/SlideController.h"
#include "Matching/MotionDatabase.h"
#include "Matching/MotionMatcher.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace
{
	using namespace OSF::Locomotion;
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

	void TestDatabaseSlideClassificationAndGroundedExclusion(
		const MotionDatabase& hDb,
		const MotionDatabase& cDb)
	{
		Check(hDb.clips.size() == 263u && hDb.clips[198].isSlide && hDb.clips[208].isSlide,
			"Holstered slides still occupy slots 198 to 208");
		Check(cDb.clips.size() == 322u && cDb.clips[296].isSlide && cDb.clips[303].isSlide,
			"Combat slides still occupy slots 296 to 303");

		SlideController hCtrl;
		SlideController cCtrl;
		hCtrl.Configure(hDb);
		cCtrl.Configure(cDb);
		Check(hCtrl.IsConfigured() && hCtrl.SlideClipCount() == 11u, "Holstered SlideController discovers all 11 FootOut clips");
		Check(cCtrl.IsConfigured() && cCtrl.SlideClipCount() == 8u, "Combat SlideController discovers all 8 KneesOut clips");
		for (const auto& c : hDb.clips) {
			if (c.isSlide) Check(c.name.find("_FootOut_") != std::string::npos, "Holstered slide clips use FootOut");
		}
		for (const auto& c : cDb.clips) {
			if (c.isSlide) Check(c.name.find("_KneesOut_") != std::string::npos, "Combat slide clips use KneesOut");
		}

		auto verifyFlags = [&](const MotionDatabase& db, const char* label) {
			for (const auto& c : db.clips) {
				if (!c.isSlide) continue;
				if (c.gait != ClipGait::kSlide || c.isJump || c.isCrouch || c.isStart || c.isStop ||
				    c.isTurn || c.isTransition || c.isStanceTransition || c.isIdleBreak) {
					std::fprintf(stderr, "FAIL: [%s] slide clip '%s' misclassified\n", label, c.name.c_str());
					++g_failures;
				}
				if (c.slideKind == SlideClipKind::kLoop) {
					Check(c.isLoop, "Slide loop clip preserves isLoop=true");
				} else {
					Check(!c.isLoop && c.hasBakedEntryWindow && c.entryStartFrame < c.entryEndFrame &&
					          c.entryEndFrame <= c.frameCount,
						"Slide Into/Out clip has valid baked kinematic entry window");
				}
			}
		};
		verifyFlags(hDb, "holstered");
		verifyFlags(cDb, "combat");

		// Grounded search buckets & direct queries must NEVER pick any slide clip.
		auto checkNoSlideInBucket = [](const MotionDatabase& db, const std::vector<std::uint16_t>& bucket, const char* name) {
			for (std::uint16_t idx : bucket) {
				if (db.clips[idx].isSlide) {
					std::fprintf(stderr, "FAIL: slide clip leaked into bucket %s\n", name);
					++g_failures;
					return;
				}
			}
		};
		checkNoSlideInBucket(hDb, hDb.holsteredStandClips, "holsteredStandClips");
		checkNoSlideInBucket(hDb, hDb.holsteredStandMovingClips, "holsteredStandMovingClips");
		checkNoSlideInBucket(hDb, hDb.holsteredCrouchClips, "holsteredCrouchClips");
		checkNoSlideInBucket(hDb, hDb.holsteredCrouchMovingClips, "holsteredCrouchMovingClips");
		checkNoSlideInBucket(cDb, cDb.strafeStandIdleStopClips, "strafeStandIdleStopClips");
		checkNoSlideInBucket(cDb, cDb.strafeCrouchIdleStopClips, "strafeCrouchIdleStopClips");
		checkNoSlideInBucket(cDb, cDb.strafeCrouchMovingClips, "strafeCrouchMovingClips");
		for (int g = 1; g <= 3; ++g) {
			checkNoSlideInBucket(cDb, cDb.strafeStandMovingByGait[g], "strafeStandMovingByGait");
		}

		// Exercise live MotionMatcher searches across idle, walk, run, sprint, and crouch.
		for (bool crouch : { false, true }) {
			for (float spd : { 0.0f, 1.7f, 3.8f, 6.0f }) {
				QueryFeatures q{};
				q.isCrouching = crouch;
				q.isMoving = spd > 0.1f;
				q.actualSpeedXY = spd;
				q.desiredSpeedXY = spd;
				q.smoothedSpeedXY = spd;
				q.sprintHeld = !crouch && spd > 5.0f;
				q.walkMode = !crouch && spd > 0.1f && spd < 2.2f;
				for (int s = 0; s < 5; ++s) {
					const float t = (s == 0) ? -0.2f : (s == 1 ? 0.2f : (s == 2 ? 0.4f : (s == 3 ? 0.6f : 1.0f)));
					q.trajPosXY[s][1] = spd * t;
					q.trajDirXY[s][1] = 1.0f;
				}
				const auto mh = MotionMatcher::Search(hDb, q, -1, 0, true);
				Check(mh.clipIndex < hDb.clips.size() && !hDb.clips[mh.clipIndex].isSlide,
					"Holstered MotionMatcher::Search never selects a slide clip");
				q.strafeMode = true;
				const auto mc = MotionMatcher::SearchStrafe(cDb, q, -1, 0, true);
				Check(mc.clipIndex < cDb.clips.size() && !cDb.clips[mc.clipIndex].isSlide,
					"Combat MotionMatcher::SearchStrafe never selects a slide clip");
			}
		}
	}

	void TestEntrySelectionAnd3DFootMatching(const MotionDatabase& hDb)
	{
		SlideController ctrl;
		ctrl.Configure(hDb);

		// Locate exact Into_Sprint_Lfoot and Into_Sprint_Rfoot entry frames for ground truth.
		std::int32_t sprL = -1, sprR = -1, runL = -1;
		for (std::size_t i = 0; i < hDb.clips.size(); ++i) {
			if (hDb.clips[i].slideKind == SlideClipKind::kIntoSprint) {
				if (hDb.clips[i].slideFootSide < 0) sprL = static_cast<std::int32_t>(i);
				else sprR = static_cast<std::int32_t>(i);
			} else if (hDb.clips[i].slideKind == SlideClipKind::kIntoRun && hDb.clips[i].slideFootSide < 0) {
				runL = static_cast<std::int32_t>(i);
			}
		}
		Check(sprL >= 0 && sprR >= 0 && runL >= 0, "Holstered bank has Into_Sprint L/R and Into_Run L clips");
		if (sprL < 0 || sprR < 0 || runL < 0) return;

		auto makePoseIn = [&](std::int32_t refClip, bool sprint, float spd) {
			const auto& c = hDb.clips[static_cast<std::size_t>(refClip)];
			const auto& fr = hDb.frames[c.startFrameIndex + c.entryStartFrame];
			SlideInput in{};
			in.isSliding = true;
			in.sprintHeld = sprint;
			in.actualSpeedXY = spd;
			in.desiredSpeedXY = spd;
			in.hasMoveIntent = true;
			in.hasLiveFeet3D = true;
			for (int k = 0; k < 3; ++k) {
				in.liveLFootLocal[k] = fr.lFootLocal[k];
				in.liveRFootLocal[k] = fr.rFootLocal[k];
			}
			return in;
		};

		const auto rL = ctrl.Update(hDb, makePoseIn(sprL, true, 6.0f), -1, 0.0f);
		Check(rL.ownsPose && rL.isSlidingPose && rL.justStartedSlide && rL.clipIndex == sprL,
			"Sprint slide matches Into_Sprint_Lfoot when live feet match Lfoot entry");

		ctrl.Reset();
		const auto rR = ctrl.Update(hDb, makePoseIn(sprR, true, 6.0f), -1, 0.0f);
		Check(rR.ownsPose && rR.clipIndex == sprR,
			"Sprint slide matches Into_Sprint_Rfoot when live feet match Rfoot entry");

		ctrl.Reset();
		const auto rRun = ctrl.Update(hDb, makePoseIn(runL, false, 3.6f), -1, 0.0f);
		Check(rRun.ownsPose && rRun.clipIndex == runL,
			"Sub-sprint slide matches Into_Run_Lfoot at jog speed");
	}

	void TestAllSixExitTargetsAndCombatFallback(const MotionDatabase& hDb, const MotionDatabase& cDb)
	{
		auto runExit = [](const MotionDatabase& db, bool sneaking, bool moving, bool walk, bool sprint, float desSpd) {
			SlideController ctrl;
			ctrl.Configure(db);
			SlideInput in{};
			in.dt = 1.0f / 60.0f;
			in.isSliding = true;
			in.sprintHeld = true;
			in.actualSpeedXY = 6.0f;
			in.desiredSpeedXY = 6.0f;
			in.hasMoveIntent = true;

			std::int32_t curClip = -1;
			float curTime = 0.0f;
			for (int f = 0; f < 30; ++f) {
				const auto step = ctrl.Update(db, in, curClip, curTime);
				if (step.switchedClip) {
					curClip = step.clipIndex;
					curTime = step.entryTimeSec;
				}
				curTime += in.dt * step.playRate;
			}

			// Release slide into requested target posture/gait.
			in.isSliding = false;
			in.isSneaking = sneaking;
			in.hasMoveIntent = moving;
			in.walkMode = walk;
			in.sprintHeld = sprint;
			in.desiredSpeedXY = desSpd;
			in.actualSpeedXY = desSpd;
			const auto exitStep = ctrl.Update(db, in, curClip, curTime);
			Check(exitStep.ownsPose && exitStep.isExitingPose && exitStep.justExitedSlide && exitStep.switchedClip,
				"Releasing slide after 0.5s transitions cleanly into kExit");
			return (exitStep.clipIndex >= 0 && static_cast<std::size_t>(exitStep.clipIndex) < db.clips.size())
				? db.clips[static_cast<std::size_t>(exitStep.clipIndex)].slideKind
				: SlideClipKind::kNone;
		};

		Check(runExit(hDb, true, true, false, false, 2.2f) == SlideClipKind::kOutCrouch,
			"Holstered slide exit (sneaking + moving) selects Out_Moving_Crouch");
		Check(runExit(hDb, true, false, false, false, 0.0f) == SlideClipKind::kOutCrouchIdle,
			"Holstered slide exit (sneaking + idle) selects Out_Idle_Crouch");
		Check(runExit(hDb, false, false, false, false, 0.0f) == SlideClipKind::kOutStandIdle,
			"Holstered slide exit (standing + idle) selects Out_Idle_Stand");
		Check(runExit(hDb, false, true, true, false, 1.7f) == SlideClipKind::kOutWalk,
			"Holstered slide exit (standing + walk) selects Out_Moving_Walk");
		Check(runExit(hDb, false, true, false, false, 3.8f) == SlideClipKind::kOutRun,
			"Holstered slide exit (standing + run) selects Out_Moving_Run");
		Check(runExit(hDb, false, true, false, true, 6.0f) == SlideClipKind::kOutSprint,
			"Holstered slide exit (standing + sprint) selects Out_Moving_Sprint");

		// Combat bank has no Out_Moving_Sprint; sprint exit must cleanly fall back to Out_Moving_Run.
		Check(runExit(cDb, false, true, false, true, 6.0f) == SlideClipKind::kOutRun,
			"Combat slide exit (standing + sprint) falls back cleanly to Out_Moving_Run");
		Check(runExit(cDb, true, true, false, false, 2.2f) == SlideClipKind::kOutCrouch,
			"Combat slide exit (sneaking + moving) selects Out_Moving_Crouch");
	}

	void TestLongSlideLoopInterruptsAndHardCancel(const MotionDatabase& hDb)
	{
		SlideController ctrl;
		ctrl.Configure(hDb);
		Check(!ctrl.NeedsUpdate(false) && ctrl.NeedsUpdate(true), "Dormant slide wakes on the first native sliding tick");

		SlideInput in{};
		in.dt = 1.0f / 60.0f;
		in.isSliding = true;
		in.sprintHeld = true;
		in.actualSpeedXY = 6.0f;
		in.desiredSpeedXY = 6.0f;
		in.hasMoveIntent = true;

		std::int32_t curClip = -1;
		float curTime = 0.0f;
		bool reachedLoop = false;
		for (int f = 0; f < 500; ++f) {
			const auto step = ctrl.Update(hDb, in, curClip, curTime);
			if (step.switchedClip) {
				curClip = step.clipIndex;
				curTime = step.entryTimeSec;
			}
			if (step.phase == SlidePhase::kLoop) {
				reachedLoop = true;
				Check(hDb.clips[static_cast<std::size_t>(curClip)].slideKind == SlideClipKind::kLoop,
					"Long slide transitions into FootOut_Loop clip");
				break;
			}
			curTime += in.dt * step.playRate;
		}
		Check(reachedLoop, "Sustained long slide transitions cleanly from kInto to kLoop");
		Check(ctrl.NeedsUpdate(false), "A falling native slide edge still advances into the authored exit");

		// Exit from Loop -> Out_Moving_Crouch -> natural completion -> justFinishedSlideExit.
		in.isSliding = false;
		in.isSneaking = true;
		in.hasMoveIntent = true;
		in.desiredSpeedXY = 2.2f;
		bool finishedExit = false;
		for (int f = 0; f < 120; ++f) {
			const auto step = ctrl.Update(hDb, in, curClip, curTime);
			if (step.switchedClip) {
				curClip = step.clipIndex;
				curTime = step.entryTimeSec;
			}
			if (step.justFinishedSlideExit) {
				finishedExit = true;
				Check(!step.ownsPose && step.phase == SlidePhase::kInactive,
					"Finished slide exit releases pose ownership back to MotionMatcher");
				break;
			}
			curTime += in.dt * step.playRate;
		}
		Check(finishedExit, "Slide exit finishes cleanly into grounded MotionMatcher");

		// Instant cancel (< 0.14 s) skips ground-rise Out_* clip.
		ctrl.Reset();
		in = {};
		in.dt = 1.0f / 60.0f;
		in.isSliding = true;
		in.sprintHeld = true;
		in.actualSpeedXY = 6.0f;
		auto s0 = ctrl.Update(hDb, in, -1, 0.0f);
		curClip = s0.clipIndex;
		curTime = s0.entryTimeSec + in.dt;
		in.isSliding = false;
		auto s1 = ctrl.Update(hDb, in, curClip, curTime);
		Check(!s1.ownsPose && s1.justFinishedSlideExit && s1.phase == SlidePhase::kInactive,
			"Instant slide cancel (< 0.14s) skips ground-rise Out clip");

		// Hard cancel (jump / airborne) releases frame-0 immediately.
		ctrl.Reset();
		in.isSliding = true;
		s0 = ctrl.Update(hDb, in, -1, 0.0f);
		Check(s0.ownsPose, "Slide starts before jump hard-cancel");
		in.hardCancel = true;
		const auto sJump = ctrl.Update(hDb, in, s0.clipIndex, s0.entryTimeSec + in.dt);
		Check(!sJump.ownsPose && sJump.phase == SlidePhase::kInactive,
			"Jump/airborne hardCancel releases slide pose immediately on frame 0");
	}

	void TestBankTransferContinuity(const MotionDatabase& hDb, const MotionDatabase& cDb)
	{
		SlideController hCtrl, cCtrl;
		hCtrl.Configure(hDb);
		cCtrl.Configure(cDb);

		SlideHandoff handoff;
		Check(!handoff.Update(false, true, hCtrl) && !handoff.Update(true, true, cCtrl),
			"Enabling slides during a native glide cannot take over on a weapon change");
		Check(!handoff.Update(true, false, cCtrl), "A native slide has no OSF exit");
		Check(handoff.Update(true, true, hCtrl), "The next slide uses the enabled setting");

		SlideInput in{};
		in.dt = 1.0f / 60.0f;
		in.isSliding = true;
		in.sprintHeld = true;
		in.actualSpeedXY = 6.0f;
		in.desiredSpeedXY = 6.0f;
		in.hasMoveIntent = true;

		std::int32_t curClip = -1;
		float curTime = 0.0f;
		// Advance 0.70 s into holstered slide (well past the ~0.40s drop).
		for (int f = 0; f < 42; ++f) {
			const auto step = hCtrl.Update(hDb, in, curClip, curTime);
			if (step.switchedClip) {
				curClip = step.clipIndex;
				curTime = step.entryTimeSec;
			}
			curTime += in.dt * step.playRate;
		}

		// Simulate bank switch mid-slide (e.g. drawing weapon / Lowered360 -> Combat).
		Check(handoff.Update(false, true, hCtrl), "Disabling slides preserves the current drop");
		cCtrl.AdoptFrom(hCtrl);
		const auto transferred = cCtrl.Update(cDb, in, -1, 0.0f);
		Check(transferred.ownsPose && transferred.isSlidingPose && transferred.switchedClip &&
		          !transferred.justStartedSlide && transferred.phase == SlidePhase::kLoop,
			"Bank transfer past drop resumes directly in the combat loop without replaying drop-in");
		Check(handoff.Update(false, true, cCtrl) && handoff.Update(false, false, cCtrl),
			"The OSF glide and its release survive a change of bank with slides disabled");
		in.isSliding = false;
		const auto exit = cCtrl.Update(cDb, in, transferred.clipIndex, transferred.entryTimeSec);
		Check(exit.isExitingPose && handoff.Update(false, false, cCtrl),
			"Disabling slides does not cut off the recovery");
		Check(!handoff.Update(false, true, cCtrl), "A new slide during recovery uses the new setting");
		cCtrl.OnYielded();
		Check(!handoff.Update(true, true, cCtrl), "A yielded slide cannot replay its entry");
	}

	void TestSlopePitchSignAndPoseApplication(const MotionDatabase& hDb)
	{
		// Heading = 0 (+Y forward).
		// Uphill 15 deg ramp: surface normal leans backward toward -Y -> (0, -sin15, cos15).
		const float ang = 15.0f * Math::kDegToRad;
		const float uphillN[3]{ 0.0f, -std::sin(ang), std::cos(ang) };
		const float downhillN[3]{ 0.0f, std::sin(ang), std::cos(ang) };

		const float pUp = SlideController::ComputeLongitudinalSlopePitchRad(uphillN, 0.0f);
		const float pDown = SlideController::ComputeLongitudinalSlopePitchRad(downhillN, 0.0f);
		Check(std::abs(pUp - ang) < 1e-4f, "Uphill normal produces +15 deg slope pitch");
		Check(std::abs(pDown + ang) < 1e-4f, "Downhill normal produces -15 deg slope pitch");

		// Verify right-handed +X pitch rotates actor forward (0, 1, 0) UP (+Z) for uphill and DOWN (-Z) for downhill.
		auto rotateFwd = [](float pitchRad) {
			std::vector<Math::PoseJoint> pose(1);
			SlideController::ApplySlopePitchToPose(pose, 0u, pitchRad);
			const float* q = pose[0].rot;
			// Rotate v = (0, 1, 0) by unit quaternion q = (x, y, z, w).
			const float tx = 2.0f * (-q[2]);
			const float ty = 0.0f;
			const float tz = 2.0f * (q[0]);
			const float outZ = q[3] * tz + (q[0] * ty - q[1] * tx);
			return outZ;
		};
		Check(std::abs(rotateFwd(pUp) - std::sin(ang)) < 1e-4f,
			"ApplySlopePitchToPose tilts actor +Y upward for uphill slide");
		Check(std::abs(rotateFwd(pDown) + std::sin(ang)) < 1e-4f,
			"ApplySlopePitchToPose tilts actor +Y downward for downhill slide");

		// Verify controller ramps slopePitch smoothly during kInto and decays cleanly after exit.
		SlideController ctrl;
		ctrl.Configure(hDb);
		SlideInput in{};
		in.dt = 1.0f / 60.0f;
		in.isSliding = true;
		in.sprintHeld = true;
		in.actualSpeedXY = 6.0f;
		in.hasGroundNormal = true;
		in.groundNormalWorld[0] = downhillN[0];
		in.groundNormalWorld[1] = downhillN[1];
		in.groundNormalWorld[2] = downhillN[2];
		std::int32_t curClip = -1;
		float curTime = 0.0f;
		float peakDownPitch = 0.0f;
		for (int f = 0; f < 40; ++f) {
			const auto step = ctrl.Update(hDb, in, curClip, curTime);
			if (step.switchedClip) {
				curClip = step.clipIndex;
				curTime = step.entryTimeSec;
			}
			peakDownPitch = std::min(peakDownPitch, step.slopePitchRad);
			curTime += in.dt * step.playRate;
		}
		Check(peakDownPitch < -10.0f * Math::kDegToRad,
			"Downhill slide smoothly pitches COM downward to align with ramp");
	}

	void TestLatePostSlideSneakRetarget(const MotionDatabase& hDb)
	{
		SlideController ctrl;
		ctrl.Configure(hDb);
		SlideInput in{};
		in.dt = 1.0f / 60.0f;
		in.isSliding = true;
		in.sprintHeld = true;
		in.actualSpeedXY = 6.0f;
		in.desiredSpeedXY = 6.0f;
		in.hasMoveIntent = true;

		std::int32_t curClip = -1;
		float curTime = 0.0f;
		for (int f = 0; f < 30; ++f) {
			const auto step = ctrl.Update(hDb, in, curClip, curTime);
			if (step.switchedClip) {
				curClip = step.clipIndex;
				curTime = step.entryTimeSec;
			}
			curTime += in.dt * step.playRate;
		}

		// Exit starts while Starfield's Actor::IsSneaking() is still 0 (stale for ~3 frames).
		in.isSliding = false;
		in.isSneaking = false;
		in.sprintHeld = false;
		in.hasMoveIntent = false;
		in.actualSpeedXY = 0.0f;
		in.desiredSpeedXY = 0.0f;
		const auto exit0 = ctrl.Update(hDb, in, curClip, curTime);
		Check(exit0.isExitingPose && exit0.switchedClip &&
		          hDb.clips[static_cast<std::size_t>(exit0.clipIndex)].slideKind == SlideClipKind::kOutStandIdle,
			"Initial slide exit with sneak=0 begins in Out_Idle_Stand");
		curClip = exit0.clipIndex;
		curTime = exit0.entryTimeSec + in.dt * exit0.playRate;

		// 3 frames later (~50 ms), Starfield flips isSneaking=true -> must smoothly retarget to Out_Idle_Crouch.
		bool retargetedToCrouch = false;
		for (int f = 0; f < 5; ++f) {
			in.isSneaking = (f >= 2);
			const auto step = ctrl.Update(hDb, in, curClip, curTime);
			if (step.switchedClip) {
				curClip = step.clipIndex;
				curTime = step.entryTimeSec;
				if (hDb.clips[static_cast<std::size_t>(curClip)].slideKind == SlideClipKind::kOutCrouchIdle) {
					retargetedToCrouch = true;
				}
			}
			Check(step.ownsPose && step.isExitingPose,
				"Late sneak flip retargets exit clip without aborting kExit prematurely");
			curTime += in.dt * step.playRate;
		}
		Check(retargetedToCrouch, "Late post-slide sneak flip retargets Out_Idle_Stand -> Out_Idle_Crouch");
	}

	void TestLegacyUnconfiguredBankFallback()
	{
		MotionDatabase emptyDb;
		SlideController ctrl;
		ctrl.Configure(emptyDb);
		Check(!ctrl.IsConfigured() && ctrl.SlideClipCount() == 0u,
			"Legacy bank without slide clips reports IsConfigured()==false");
		SlideInput in{};
		in.isSliding = true;
		const auto step = ctrl.Update(emptyDb, in, -1, 0.0f);
		Check(!step.ownsPose && step.phase == SlidePhase::kInactive,
			"Unconfigured SlideController never claims pose ownership");
	}
}

int main()
{
	MotionDatabase hDb, cDb;
	std::string err;
	if (!hDb.LoadFromFile("assets/gasp_holstered/holstered.mmdb", err)) {
		std::fprintf(stderr, "FAIL: Could not load holstered.mmdb: %s\n", err.c_str());
		return 1;
	}
	if (!cDb.LoadFromFile("assets/gasp_combat/combat.mmdb", err)) {
		std::fprintf(stderr, "FAIL: Could not load combat.mmdb: %s\n", err.c_str());
		return 1;
	}

	TestDatabaseSlideClassificationAndGroundedExclusion(hDb, cDb);
	TestEntrySelectionAnd3DFootMatching(hDb);
	TestAllSixExitTargetsAndCombatFallback(hDb, cDb);
	TestLongSlideLoopInterruptsAndHardCancel(hDb);
	TestBankTransferContinuity(hDb, cDb);
	TestSlopePitchSignAndPoseApplication(hDb);
	TestLatePostSlideSneakRetarget(hDb);
	TestLegacyUnconfiguredBankFallback();

	if (g_failures > 0) {
		std::fprintf(stderr, "SlideTest FAILED (%d failures)\n", g_failures);
		return 1;
	}
	std::printf("SlideTest PASSED (11 holstered FootOut + 8 combat KneesOut slide clips, 6-way exits, loop, bank transfer & slope pitch verified)\n");
	return 0;
}
