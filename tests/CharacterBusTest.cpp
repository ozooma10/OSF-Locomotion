// Engine-free unit tests for OSF Locomotion Character Bus v1 & Aerial Movement Framework compat.

#include "API/CharacterBusCore.h"
#include "Animation/AirborneController.h"
#include "Movement/SmoothMover.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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

	void TestBlackboardAndOrderedPoseLayers()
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
		pub.extFlags2 = kOSFBBExt2_BoostPackActive | kOSFBBExt2_TeleportCarryActive |
		                kOSFBBExt2_HeavyLanding | kOSFBBExt2_ScannerOpen | kOSFBBExt2_JustTouchedDown;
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
		EXPECT(readBack.extFlags2 ==
		       (kOSFBBExt2_BoostPackActive | kOSFBBExt2_TeleportCarryActive |
		        kOSFBBExt2_HeavyLanding | kOSFBBExt2_ScannerOpen | kOSFBBExt2_JustTouchedDown));

		// Pose layer ordering & re-entrancy test.
		struct TraceState
		{
			API::CharacterBusCore* bus = nullptr;
			std::vector<int>       order;
			bool                   reentrantReadOk = false;
		};
		TraceState trace{ &bus, {}, false };

		auto cbHead = [](const OSFPoseLayerContextV1*, void* ud) {
			auto* st = static_cast<TraceState*>(ud);
			st->order.push_back(20);
			OSFLocomotionBlackboardV1 inner{};
			inner.structSize = static_cast<uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			st->reentrantReadOk = st->bus->CopyBlackboard(&inner) && inner.engineFrameStamp == 4242u;
		};
		auto cbBreath = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(10);
		};
		auto cbMetaHuman = [](const OSFPoseLayerContextV1*, void* ud) {
			static_cast<TraceState*>(ud)->order.push_back(200);
		};

		// Invalid stage / null callback rejected.
		EXPECT(bus.RegisterPoseLayer("bad", 999u, 0, cbBreath, &trace) == OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.RegisterPoseLayer("null", kOSFPoseStage_PostLocomotion, 0, nullptr, &trace) == OSF_LOCOMOTION_INVALID_HANDLE);

		// Register out of priority order and confirm deterministic ascending dispatch.
		const auto hHead = bus.RegisterPoseLayer("OpenRigLogic.HeadTrack", kOSFPoseStage_PostLocomotion, 20, cbHead, &trace);
		const auto hMeta = bus.RegisterPoseLayer("OpenRigLogic.MetaHuman", kOSFPoseStage_PreComposeFinal, 0, cbMetaHuman, &trace);
		const auto hBreath = bus.RegisterPoseLayer("OpenRigLogic.Breathing", kOSFPoseStage_PostLocomotion, 10, cbBreath, &trace);
		EXPECT(hHead != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hMeta != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(hBreath != OSF_LOCOMOTION_INVALID_HANDLE);
		EXPECT(bus.HasPoseLayers());

		std::array<API::PoseLayerDispatchEntry, API::CharacterBusCore::kMaxPoseLayers> entries{};
		OSFPoseLayerContextV1 dummyCtx{};
		dummyCtx.structSize = static_cast<uint32_t>(sizeof(OSFPoseLayerContextV1));
		dummyCtx.blackboard = &readBack;

		const std::size_t nPost = bus.SnapshotStageLayers(kOSFPoseStage_PostLocomotion, entries);
		EXPECT(nPost == 2u);
		for (std::size_t i = 0; i < nPost; ++i) {
			entries[i].callback(&dummyCtx, entries[i].userData);
		}
		const std::size_t nFinal = bus.SnapshotStageLayers(kOSFPoseStage_PreComposeFinal, entries);
		EXPECT(nFinal == 1u);
		for (std::size_t i = 0; i < nFinal; ++i) {
			entries[i].callback(&dummyCtx, entries[i].userData);
		}

		EXPECT(trace.order.size() == 3u);
		EXPECT(trace.order[0] == 10);
		EXPECT(trace.order[1] == 20);
		EXPECT(trace.order[2] == 200);
		EXPECT(trace.reentrantReadOk);

		EXPECT(bus.UnregisterPoseLayer(hHead));
		EXPECT(bus.UnregisterPoseLayer(hBreath));
		EXPECT(bus.UnregisterPoseLayer(hMeta));
		EXPECT(!bus.HasPoseLayers());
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
}

int main()
{
	TestLeaseLifecycleAndWorldReset();
	TestBlinkTeleportCarryAndSmoothMover();
	TestBlackboardAndOrderedPoseLayers();
	TestAirborneAerialCompatYields();

	if (g_failures > 0) {
		std::fprintf(stderr, "CharacterBusTest FAILED (%d failure(s))\n", g_failures);
		return EXIT_FAILURE;
	}
	std::printf("CharacterBusTest PASSED (leases, blink carry, blackboard, pose layers, aerial yields)\n");
	return EXIT_SUCCESS;
}
