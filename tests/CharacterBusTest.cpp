// Engine-free unit tests for OSF Locomotion Character Bus v1 (Parkour, Aerial, Camera & Rig interop).

#include "API/CharacterBusCore.h"
#include "Animation/AirborneController.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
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

	constexpr std::uint64_t MsToNs(std::uint64_t a_ms) noexcept
	{
		return a_ms * 1'000'000ull;
	}

	void TestLeaseLifecycleAndWorldReset()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(10'000);

		EXPECT(bus.ActiveLeaseMask(now) == 0u);

		// Persistent headtracking lease + transient Glide lease with 200ms TTL.
		const auto headHandle = bus.AcquireLease(
			"OpenRigLogic.HeadTrack",
			kOSFLease_YieldHeadNeck,
			0u,
			kOSFLeaseOpt_PersistAcrossLoads,
			now);
		const auto glideHandle = bus.AcquireLease(
			"FlightFramework.Glide",
			kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose,
			200u,
			kOSFLeaseOpt_Default,
			now);

		EXPECT(headHandle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(glideHandle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.ActiveLeaseMask(now) ==
		       (kOSFLease_YieldHeadNeck | kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose));

		// Refresh Glide at +150ms for another 200ms (expires at +350ms).
		EXPECT(bus.RefreshLease(glideHandle, kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose, 200u, now + MsToNs(150)));
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(250)) ==
		       (kOSFLease_YieldHeadNeck | kOSFLease_YieldMovement | kOSFLease_YieldAirbornePose));

		// After +350ms, Glide auto-expires while persistent HeadTrack remains active.
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(351)) == kOSFLease_YieldHeadNeck);
		EXPECT(!bus.RefreshLease(glideHandle, kOSFLease_YieldMovement, 200u, now + MsToNs(360)));

		// Transient manual lease clears on world reset; persistent lease survives.
		const auto dashHandle = bus.AcquireLease(
			"FlightFramework.Dash",
			kOSFLease_YieldMovement | kOSFLease_YieldFullBodyPose,
			0u,
			kOSFLeaseOpt_Default,
			now + MsToNs(400));
		EXPECT(dashHandle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT((bus.ActiveLeaseMask(now + MsToNs(400)) & kOSFLease_YieldFullBodyPose) != 0u);

		bus.OnWorldReset();
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(450)) == kOSFLease_YieldHeadNeck);
		EXPECT(bus.ReleaseLease(headHandle));
		EXPECT(bus.ActiveLeaseMask(now + MsToNs(500)) == 0u);
	}

	void TestBlinkTeleportCarryAndSmoothMover()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(50'000);

		bus.NotifyTeleportCarry(0.0f, 14.5f, true, 150u, now);
		const auto snap1 = bus.QueryTeleportCarry(now + MsToNs(16), true);
		EXPECT(snap1.active);
		EXPECT(snap1.hasVelocity);
		EXPECT(std::abs(snap1.velY - 14.5f) < 1e-4f);

		// Second consume inside window still preserves displacement without re-seeding velocity.
		const auto snap2 = bus.QueryTeleportCarry(now + MsToNs(50), true);
		EXPECT(snap2.active);
		EXPECT(!snap2.hasVelocity);

		// Expires cleanly after 150ms.
		const auto snap3 = bus.QueryTeleportCarry(now + MsToNs(151), true);
		EXPECT(!snap3.active);

		// Verify SmoothMover high-speed Grav Dash / Boost landing carry (> 10 m/s, not clipped at 10!).
		Movement::SmoothMover mover;
		mover.SyncFromActual(0.0f, 0.0f, 0.0f, 15.0f);
		const auto step0 = mover.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, 1.0f / 60.0f);
		EXPECT(step0.velY > 14.0f);
		EXPECT(step0.velY < 15.0f);

		// Verify Blink 6m single-frame jump preserves velocity when preserveTeleportVelocity=true,
		// while normal fast-travel teleport still zeroes velocity when false.
		mover.SeedVelocity(0.0f, 12.0f);
		mover.ObserveCapsulePosition(0.0f, 6.0f, 1.0f / 60.0f, /*preserveTeleportVelocity=*/true);
		const auto afterBlink = mover.Step(0.0f, 1.0f, true, false, 0.0f, 0.0f, 1.0f / 60.0f);
		EXPECT(afterBlink.velY > 11.0f);

		mover.ObserveCapsulePosition(0.0f, 20.0f, 1.0f / 60.0f, /*preserveTeleportVelocity=*/false);
		const auto afterFastTravel = mover.Step(0.0f, 0.0f, false, false, 0.0f, 0.0f, 1.0f / 60.0f);
		EXPECT(afterFastTravel.speed < 0.01f);
	}

	void TestParkourMovementDrivesAndExitVelocity()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(80'000);

		// Reject null / undersized / zero-flag drives.
		OSFMovementDriveV1 bad{};
		bad.structSize = sizeof(OSFMovementDriveV1);
		bad.flags = kOSFMoveDrive_None;
		EXPECT(bus.SubmitMovementDrive("bad", nullptr, now) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.SubmitMovementDrive("bad", &bad, now) == OSF_LOCOMOTION_INVALID_HANDLE);
		bad.flags = kOSFMoveDrive_OverrideXY;
		bad.structSize = 8u;
		EXPECT(bus.SubmitMovementDrive("bad", &bad, now) == OSF_LOCOMOTION_INVALID_HANDLE);

		// Submit low-priority slide drive (prio 50) and high-priority vault drive (prio 100).
		OSFMovementDriveV1 slide{};
		slide.structSize = sizeof(OSFMovementDriveV1);
		slide.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
		slide.priority = 50;
		slide.ttlMs = 300u;
		slide.velWorld[0] = 0.0f;
		slide.velWorld[1] = 7.5f;
		const auto hSlide = bus.SubmitMovementDrive("OSFParkour.Slide", &slide, now);
		EXPECT(hSlide != OSF_LOCOMOTION_INVALID_HANDLE);

		OSFMovementDriveV1 vault{};
		vault.structSize = sizeof(OSFMovementDriveV1);
		vault.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_OverrideZ |
		              kOSFMoveDrive_TargetHeading | kOSFMoveDrive_SeedExitVelocity;
		vault.priority = 100;
		vault.ttlMs = 150u;
		vault.velWorld[0] = 999.0f;  // must clamp to +35 m/s
		vault.velWorld[1] = 5.0f;
		vault.velWorld[2] = 40.0f;   // must clamp to +25 m/s
		vault.targetHeadingRad = 1.25f;
		vault.maxYawRateRadS = 14.0f;
		const auto hVault = bus.SubmitMovementDrive("OSFParkour.Vault", &vault, now + MsToNs(10));
		EXPECT(hVault != OSF_LOCOMOTION_INVALID_HANDLE);

		// Highest priority wins and values are safely clamped.
		const auto q1 = bus.QueryActiveMovementDrive(now + MsToNs(20));
		EXPECT(q1.active);
		EXPECT(q1.priority == 100);
		EXPECT(std::abs(q1.velWorld[0] - 35.0f) < 1e-4f);
		EXPECT(std::abs(q1.velWorld[1] - 5.0f) < 1e-4f);
		EXPECT(std::abs(q1.velWorld[2] - 25.0f) < 1e-4f);

		// Update vault velocity cleanly before release.
		vault.velWorld[0] = 3.2f;
		vault.velWorld[1] = 6.4f;
		vault.velWorld[2] = 0.0f;
		EXPECT(bus.UpdateMovementDrive(hVault, &vault, now + MsToNs(50)));

		// Release vault -> slide resumes because it is still alive; no exit velocity seeded yet.
		EXPECT(bus.ReleaseMovementDrive(hVault));
		EXPECT(!bus.ConsumePendingExitVelocity().hasVelocity);
		const auto q2 = bus.QueryActiveMovementDrive(now + MsToNs(60));
		EXPECT(q2.active);
		EXPECT(q2.priority == 50);
		EXPECT(std::abs(q2.velWorld[1] - 7.5f) < 1e-4f);

		// Slide expires at +300ms -> seeds its XY exit velocity once for SmoothMover carry!
		const auto q3 = bus.QueryActiveMovementDrive(now + MsToNs(301));
		EXPECT(!q3.active);
		const auto exitVel = bus.ConsumePendingExitVelocity();
		EXPECT(exitVel.hasVelocity);
		EXPECT(std::abs(exitVel.velX) < 1e-4f);
		EXPECT(std::abs(exitVel.velY - 7.5f) < 1e-4f);
		EXPECT(!bus.ConsumePendingExitVelocity().hasVelocity);

		// World reset clears active drives & exit velocity.
		const auto hRoll = bus.SubmitMovementDrive("OSFParkour.Roll", &slide, now + MsToNs(400));
		EXPECT(hRoll != OSF_LOCOMOTION_INVALID_HANDLE);
		bus.OnWorldReset();
		EXPECT(!bus.QueryActiveMovementDrive(now + MsToNs(410)).active);
		EXPECT(!bus.ConsumePendingExitVelocity().hasVelocity);

		// Verify ComputeExternalDriveAngVelZ for YawRate and TargetHeading (wrap-around & no-overshoot).
		float angVelZ = 0.0f;
		EXPECT(Movement::ComputeExternalDriveAngVelZ(
			kOSFMoveDrive_YawRate, 0.0f, 12.0f, -6.5f, 0.0f, 1.0f / 60.0f, angVelZ));
		EXPECT(std::abs(angVelZ - (-6.5f)) < 1e-4f);

		EXPECT(Movement::ComputeExternalDriveAngVelZ(
			kOSFMoveDrive_TargetHeading, 0.5f, 10.0f, 0.0f, 0.0f, 1.0f / 60.0f, angVelZ));
		EXPECT(angVelZ > 0.0f && angVelZ <= 10.0f);

		// Small error must not overshoot within a single frame.
		EXPECT(Movement::ComputeExternalDriveAngVelZ(
			kOSFMoveDrive_TargetHeading, 0.02f, 20.0f, 0.0f, 0.0f, 0.05f, angVelZ));
		EXPECT(angVelZ * 0.05f <= 0.0201f);
	}

	void TestPoseHandoffBlendHints()
	{
		API::CharacterBusCore bus;
		std::uint64_t now = MsToNs(100'000);
		float sec = -1.0f;

		EXPECT(!bus.ConsumeEntryBlendSec(now, sec));
		EXPECT(!bus.ConsumeExitBlendSec(now, sec));

		// Set both entry (0.09s) and exit (0.18s); each is one-shot consumed independently.
		bus.SetPoseHandoffBlend(0.09f, 0.18f, 500u, now);
		EXPECT(bus.ConsumeEntryBlendSec(now + MsToNs(16), sec));
		EXPECT(std::abs(sec - 0.09f) < 1e-5f);
		EXPECT(!bus.ConsumeEntryBlendSec(now + MsToNs(32), sec));

		EXPECT(bus.ConsumeExitBlendSec(now + MsToNs(100), sec));
		EXPECT(std::abs(sec - 0.18f) < 1e-5f);
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(116), sec));

		// Instant 0.0s entry cut works; negative exit keeps previous/default unset.
		bus.SetPoseHandoffBlend(0.0f, -1.0f, 200u, now + MsToNs(200));
		EXPECT(bus.ConsumeEntryBlendSec(now + MsToNs(210), sec));
		EXPECT(std::abs(sec) < 1e-6f);
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(210), sec));

		// Expiry and world reset clear hints cleanly.
		bus.SetPoseHandoffBlend(0.10f, 0.20f, 100u, now + MsToNs(300));
		EXPECT(!bus.ConsumeEntryBlendSec(now + MsToNs(401), sec));
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(401), sec));

		bus.SetPoseHandoffBlend(0.10f, 0.20f, 500u, now + MsToNs(500));
		bus.OnWorldReset();
		EXPECT(!bus.ConsumeEntryBlendSec(now + MsToNs(510), sec));
		EXPECT(!bus.ConsumeExitBlendSec(now + MsToNs(510), sec));
	}

	void TestBlackboardAndThreeStagePoseLayers()
	{
		API::CharacterBusCore bus;
		OSFLocomotionBlackboardV1 readBack{};
		readBack.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
		EXPECT(!bus.CopyBlackboard(&readBack));

		OSFLocomotionBlackboardV1 pub{};
		pub.engineFrameStamp = 4242u;
		pub.horizontalSpeedMps = 6.35f;
		pub.gait = kOSFGait_Sprint;
		pub.locomotionActive = 1u;
		pub.simDtSec = 1.0f / 60.0f;
		pub.landingImpactSpeedMps = 9.4f;
		pub.inputMoveX = -0.25f;
		pub.inputMoveY = 1.0f;
		pub.inputFlags = kOSFInput_SprintHeld | kOSFInput_CrouchHeld;
		pub.speedScale = 1.35f;
		pub.groundNormal[0] = 0.0f;
		pub.groundNormal[1] = -0.20f;
		pub.groundNormal[2] = 0.98f;
		pub.slopeGrade = -1;
		pub.externalMoveDriveActive = 1u;
		pub.extFlags2 = kOSFBBExt2_BoostPackActive | kOSFBBExt2_TeleportCarryActive |
		                kOSFBBExt2_HeavyLanding | kOSFBBExt2_ScannerOpen | kOSFBBExt2_JustTouchedDown |
		                kOSFBBExt2_ClimbingLadder | kOSFBBExt2_ExternalPoseActive;
		bus.PublishBlackboard(pub);

		// Reject undersized structSize.
		OSFLocomotionBlackboardV1 bad{};
		bad.structSize = 16u;
		EXPECT(!bus.CopyBlackboard(&bad));

		EXPECT(bus.CopyBlackboard(&readBack));
		EXPECT(readBack.engineFrameStamp == 4242u);
		EXPECT(readBack.gait == kOSFGait_Sprint);
		EXPECT(std::abs(readBack.horizontalSpeedMps - 6.35f) < 1e-4f);
		EXPECT(std::abs(readBack.simDtSec - (1.0f / 60.0f)) < 1e-5f);
		EXPECT(std::abs(readBack.landingImpactSpeedMps - 9.4f) < 1e-4f);
		EXPECT(std::abs(readBack.inputMoveX - (-0.25f)) < 1e-4f);
		EXPECT(std::abs(readBack.inputMoveY - 1.0f) < 1e-4f);
		EXPECT(readBack.inputFlags == (kOSFInput_SprintHeld | kOSFInput_CrouchHeld));
		EXPECT(std::abs(readBack.speedScale - 1.35f) < 1e-4f);
		EXPECT(std::abs(readBack.groundNormal[2] - 0.98f) < 1e-4f);
		EXPECT(readBack.slopeGrade == -1);
		EXPECT(readBack.externalMoveDriveActive == 1u);
		EXPECT((readBack.extFlags2 & kOSFBBExt2_ExternalPoseActive) != 0u);
		EXPECT((readBack.extFlags2 & kOSFBBExt2_ClimbingLadder) != 0u);

		// 3-Stage pose layer ordering (ActionOverride -> PostLocomotion -> PreComposeFinal) & re-entrancy.
		struct TraceState
		{
			API::CharacterBusCore* bus = nullptr;
			std::vector<int>       order;
			bool                   reentrantReadOk = false;
		};
		TraceState trace{ &bus, {}, false };

		auto cbParkour = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(50);
		};
		auto cbHead = [](const OSFPoseLayerContextV1*, void* ud) {
			auto* st = static_cast<TraceState*>(ud);
			st->order.push_back(120);
			OSFLocomotionBlackboardV1 inner{};
			inner.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			st->reentrantReadOk = st->bus->CopyBlackboard(&inner) && inner.engineFrameStamp == 4242u;
		};
		auto cbBreath = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(110);
		};
		auto cbMetaHuman = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(200);
		};

		// Invalid stage / null callback rejected.
		EXPECT(bus.RegisterPoseLayer("bad", 999u, 0, cbBreath, &trace) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.RegisterPoseLayer("null", kOSFPoseStage_ActionOverride, 0, nullptr, &trace) == OSF_LOCOMOTION_INVALID_HANDLE);

		EXPECT(!bus.HasStageLayers(kOSFPoseStage_ActionOverride));
		const auto hHead = bus.RegisterPoseLayer("OpenRigLogic.HeadTrack", kOSFPoseStage_PostLocomotion, 20, cbHead, &trace);
		const auto hMeta = bus.RegisterPoseLayer("OpenRigLogic.MetaHuman", kOSFPoseStage_PreComposeFinal, 0, cbMetaHuman, &trace);
		const auto hParkour = bus.RegisterPoseLayer("OSFParkour.Pose", kOSFPoseStage_ActionOverride, 0, cbParkour, &trace);
		const auto hBreath = bus.RegisterPoseLayer("OpenRigLogic.Breathing", kOSFPoseStage_PostLocomotion, 10, cbBreath, &trace);
		EXPECT(hHead != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hMeta != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hParkour != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hBreath != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.HasPoseLayers());
		EXPECT(bus.HasStageLayers(kOSFPoseStage_ActionOverride));
		EXPECT(bus.HasStageLayers(kOSFPoseStage_PostLocomotion));
		EXPECT(bus.HasStageLayers(kOSFPoseStage_PreComposeFinal));

		std::array<API::PoseLayerDispatchEntry, API::CharacterBusCore::kMaxPoseLayers> entries{};
		OSFPoseLayerContextV1 dummyCtx{};
		dummyCtx.structSize = static_cast<uint32_t>(sizeof(OSFPoseLayerContextV1));
		dummyCtx.blackboard = &readBack;

		const std::size_t nAction = bus.SnapshotStageLayers(kOSFPoseStage_ActionOverride, entries);
		EXPECT(nAction == 1u);
		for (std::size_t i = 0; i < nAction; ++i) entries[i].callback(&dummyCtx, entries[i].userData);

		const std::size_t nPost = bus.SnapshotStageLayers(kOSFPoseStage_PostLocomotion, entries);
		EXPECT(nPost == 2u);
		for (std::size_t i = 0; i < nPost; ++i) entries[i].callback(&dummyCtx, entries[i].userData);

		const std::size_t nFinal = bus.SnapshotStageLayers(kOSFPoseStage_PreComposeFinal, entries);
		EXPECT(nFinal == 1u);
		for (std::size_t i = 0; i < nFinal; ++i) entries[i].callback(&dummyCtx, entries[i].userData);

		EXPECT(trace.order.size() == 4u);
		EXPECT(trace.order[0] == 50);
		EXPECT(trace.order[1] == 110);
		EXPECT(trace.order[2] == 120);
		EXPECT(trace.order[3] == 200);
		EXPECT(trace.reentrantReadOk);

		EXPECT(bus.UnregisterPoseLayer(hParkour));
		EXPECT(!bus.HasStageLayers(kOSFPoseStage_ActionOverride));
		EXPECT(bus.UnregisterPoseLayer(hHead));
		EXPECT(bus.UnregisterPoseLayer(hBreath));
		EXPECT(bus.UnregisterPoseLayer(hMeta));
		EXPECT(!bus.HasPoseLayers());
	}

	void TestGraphEventListeners()
	{
		API::CharacterBusCore bus;
		EXPECT(bus.GraphEventSourceMask() == 0u);

		std::vector<std::string> seen;
		auto cbNotify = [](const OSFGraphEventV1* e, void* ud) {
			static_cast<std::vector<std::string>*>(ud)->push_back(std::string("N:") + e->tag);
		};
		auto cbAll = [](const OSFGraphEventV1* e, void* ud) {
			static_cast<std::vector<std::string>*>(ud)->push_back(std::string("A:") + e->tag);
		};

		// Reject null callback or zero source mask.
		EXPECT(bus.RegisterGraphEventListener("bad", kOSFGraphEvent_All, nullptr, &seen) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.RegisterGraphEventListener("bad", 0u, cbNotify, &seen) == OSF_LOCOMOTION_INVALID_HANDLE);

		const auto hNotify = bus.RegisterGraphEventListener("OSFParkour.Notify", kOSFGraphEvent_Notify, cbNotify, &seen);
		const auto hAll = bus.RegisterGraphEventListener("OSFParkour.All", kOSFGraphEvent_All, cbAll, &seen);
		EXPECT(hNotify != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hAll != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);

		// Listeners persist across save/load resets.
		bus.OnWorldReset();
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);

		std::array<API::GraphEventDispatchEntry, API::CharacterBusCore::kMaxGraphEventListeners> snap{};
		OSFGraphEventV1 evt{ sizeof(OSFGraphEventV1), kOSFGraphEvent_Sink, "JumpStart", "" };
		const std::size_t nSink = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Sink, snap);
		EXPECT(nSink == 1u);
		snap[0].callback(&evt, snap[0].userData);

		evt.source = kOSFGraphEvent_Notify;
		evt.tag = "GravDashStart_Medium";
		const std::size_t nNotify = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Notify, snap);
		EXPECT(nNotify == 2u);
		for (std::size_t i = 0; i < nNotify; ++i) snap[i].callback(&evt, snap[i].userData);

		EXPECT(seen.size() == 3u);
		EXPECT(seen[0] == "A:JumpStart");
		EXPECT(seen[1] == "N:GravDashStart_Medium");
		EXPECT(seen[2] == "A:GravDashStart_Medium");

		EXPECT(bus.UnregisterGraphEventListener(hNotify));
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);
		EXPECT(bus.UnregisterGraphEventListener(hAll));
		EXPECT(bus.GraphEventSourceMask() == 0u);
	}

	Matching::MotionDatabase BuildMinimalAirborneDb()
	{
		Matching::MotionDatabase db;
		auto addClip = [&](Matching::JumpClipKind a_kind, std::uint8_t a_gait) {
			Matching::ClipEntry c{};
			c.name = "test_jump";
			c.fps = 30.0f;
			c.frameCount = 20u;
			c.startFrameIndex = static_cast<std::uint32_t>(db.frames.size());
			c.isJump = true;
			c.jumpKind = a_kind;
			c.jumpTargetGait = a_gait;
			c.jumpFootSide = 0;
			db.clips.push_back(c);
			for (std::uint32_t i = 0; i < c.frameCount; ++i) {
				Matching::MmdbFrame f{};
				db.frames.push_back(f);
			}
		};
		addClip(Matching::JumpClipKind::kStart, 0u);
		addClip(Matching::JumpClipKind::kFallLoop, 0u);
		addClip(Matching::JumpClipKind::kLandLight, 0u);
		return db;
	}

	void TestAirborneAerialCompatYields()
	{
		const auto db = BuildMinimalAirborneDb();
		Animation::AirborneController ctrl;
		ctrl.Configure(db);
		EXPECT(ctrl.IsConfigured());

		// 1. Grav Dash yields cleanly even on ground.
		Animation::AirborneInput in{};
		in.nowSec = 1.0;
		in.dt = 1.0f / 60.0f;
		in.hasSyncJumpState = true;
		in.syncJumpState = 0;
		in.isGravDashing = true;
		auto res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(res.shouldYieldToVanilla);
		EXPECT(res.yieldReason == Animation::AirborneYieldReason::kGravDash);

		// 2. Passive Glide event yields cleanly.
		in.nowSec = 1.1;
		in.isGravDashing = false;
		in.isExternalGlide = true;
		in.syncJumpState = 2;
		res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(res.shouldYieldToVanilla);
		EXPECT(res.yieldReason == Animation::AirborneYieldReason::kExternalGlide);

		// 3. External airborne-only lease keeps grounded locomotion active, yields on jump/air!
		in.nowSec = 1.2;
		in.isExternalGlide = false;
		in.externalYieldAirborne = true;
		in.syncJumpState = 0;
		res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(!res.shouldYieldToVanilla);
		EXPECT(res.phase == Animation::AirbornePhase::kGrounded);

		in.nowSec = 1.25;
		in.syncJumpState = 1;  // JumpStart
		res = ctrl.Update(db, in, -1, 0.0f);
		EXPECT(res.shouldYieldToVanilla);
		EXPECT(res.yieldReason == Animation::AirborneYieldReason::kExternalLease);
	}

	void TestV11MantleTakeoverAndBlackboardCompat()
	{
		API::CharacterBusCore bus;
		constexpr std::uint64_t t0 = 5'000'000'000ull;

		// 1. Persistent kOSFLease_TakeOverVanillaMantle survives OnWorldReset and clears cleanly on release.
		const auto hMantle = bus.AcquireLease(
			"OSFParkour.MantleTakeover",
			kOSFLease_TakeOverVanillaMantle,
			0u,
			kOSFLeaseOpt_PersistAcrossLoads,
			t0);
		EXPECT(hMantle != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT((bus.ActiveLeaseMask(t0) & kOSFLease_TakeOverVanillaMantle) != 0u);
		bus.OnWorldReset();
		EXPECT((bus.ActiveLeaseMask(t0 + 1'000'000ull) & kOSFLease_TakeOverVanillaMantle) != 0u);
		EXPECT(bus.ReleaseLease(hMantle));
		EXPECT((bus.ActiveLeaseMask(t0 + 2'000'000ull) & kOSFLease_TakeOverVanillaMantle) == 0u);

		// 2. Blackboard v1.1 Havok contact fields + v1.0 prefix backward-compatibility.
		OSFLocomotionBlackboardV1 bb{};
		bb.engineFrameStamp = 777u;
		bb.havokWallContact = 1u;
		bb.havokCapsuleRadiusM = 0.34f;
		bb.havokWallNormal[0] = 0.0f;
		bb.havokWallNormal[1] = -1.0f;
		bb.havokWallNormal[2] = 0.0f;
		bus.PublishBlackboard(bb);

		// v1.1 full copy:
		OSFLocomotionBlackboardV1 fullOut{};
		fullOut.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
		EXPECT(bus.CopyBlackboard(&fullOut));
		EXPECT(fullOut.structSize == sizeof(OSFLocomotionBlackboardV1));
		EXPECT(fullOut.engineFrameStamp == 777u);
		EXPECT(fullOut.havokWallContact == 1u);
		EXPECT(std::abs(fullOut.havokCapsuleRadiusM - 0.34f) < 1e-4f);
		EXPECT(std::abs(fullOut.havokWallNormal[1] - (-1.0f)) < 1e-4f);

		// v1.0 caller prefix copy (smaller structSize):
		OSFLocomotionBlackboardV1 v10Out{};
		constexpr std::uint32_t kV10Size = static_cast<std::uint32_t>(offsetof(OSFLocomotionBlackboardV1, havokWallNormal));
		v10Out.structSize = kV10Size;
		v10Out.havokWallNormal[1] = 42.0f;  // sentinel past v1.0 boundary must NOT be overwritten
		EXPECT(bus.CopyBlackboard(&v10Out));
		EXPECT(v10Out.structSize == kV10Size);
		EXPECT(v10Out.engineFrameStamp == 777u);
		EXPECT(std::abs(v10Out.havokWallNormal[1] - 42.0f) < 1e-4f);

		// Too-small structSize rejected:
		OSFLocomotionBlackboardV1 badOut{};
		badOut.structSize = 16u;
		EXPECT(!bus.CopyBlackboard(&badOut));
	}
}

int main()
{
	TestLeaseLifecycleAndWorldReset();
	TestBlinkTeleportCarryAndSmoothMover();
	TestParkourMovementDrivesAndExitVelocity();
	TestPoseHandoffBlendHints();
	TestBlackboardAndThreeStagePoseLayers();
	TestGraphEventListeners();
	TestAirborneAerialCompatYields();
	TestV11MantleTakeoverAndBlackboardCompat();

	if (g_failures > 0) {
		std::fprintf(stderr, "CharacterBusTest FAILED (%d failure(s))\n", g_failures);
		return EXIT_FAILURE;
	}
	std::printf("CharacterBusTest PASSED (leases, blink carry, movement drives, pose handoff, 3-stage pose layers, graph events, aerial yields, v1.1 mantle takeover & compat)\n");
	return EXIT_SUCCESS;
}
