// Engine-free unit tests for OSF Locomotion Character Bus v1 (Parkour, Aerial, Camera & Rig interop).

#include "API/CharacterBusCore.h"
#include "Animation/AirborneController.h"
#include "Animation/PoseStamp.h"
#include "Movement/DirectionalMath.h"
#include "Movement/SmoothMover.h"
#include "Telemetry/GraphVarCache.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <latch>
#include <limits>
#include <string>
#include <thread>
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
		EXPECT(bus.ReleaseMovementDrive(hVault, now + MsToNs(55)));
		EXPECT(!bus.ConsumePendingExitVelocity(now + MsToNs(55)).hasVelocity);
		const auto q2 = bus.QueryActiveMovementDrive(now + MsToNs(60));
		EXPECT(q2.active);
		EXPECT(q2.priority == 50);
		EXPECT(std::abs(q2.velWorld[1] - 7.5f) < 1e-4f);

		// Slide expires at +300ms -> seeds its XY exit velocity once for SmoothMover carry!
		const auto q3 = bus.QueryActiveMovementDrive(now + MsToNs(301));
		EXPECT(!q3.active);
		const auto exitVel = bus.ConsumePendingExitVelocity(now + MsToNs(301));
		EXPECT(exitVel.hasVelocity);
		EXPECT(std::abs(exitVel.velX) < 1e-4f);
		EXPECT(std::abs(exitVel.velY - 7.5f) < 1e-4f);
		EXPECT(!bus.ConsumePendingExitVelocity(now + MsToNs(302)).hasVelocity);

		// World reset clears active drives & exit velocity.
		const auto hRoll = bus.SubmitMovementDrive("OSFParkour.Roll", &slide, now + MsToNs(400));
		EXPECT(hRoll != OSF_LOCOMOTION_INVALID_HANDLE);
		bus.OnWorldReset();
		EXPECT(!bus.QueryActiveMovementDrive(now + MsToNs(410)).active);
		EXPECT(!bus.ConsumePendingExitVelocity(now + MsToNs(410)).hasVelocity);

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
		for (std::size_t i = 0; i < nAction; ++i) bus.InvokePoseLayer(entries[i].handle, &dummyCtx);

		const std::size_t nPost = bus.SnapshotStageLayers(kOSFPoseStage_PostLocomotion, entries);
		EXPECT(nPost == 2u);
		for (std::size_t i = 0; i < nPost; ++i) bus.InvokePoseLayer(entries[i].handle, &dummyCtx);

		const std::size_t nFinal = bus.SnapshotStageLayers(kOSFPoseStage_PreComposeFinal, entries);
		EXPECT(nFinal == 1u);
		for (std::size_t i = 0; i < nFinal; ++i) bus.InvokePoseLayer(entries[i].handle, &dummyCtx);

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
		bus.InvokeGraphEventListener(snap[0].handle, &evt);

		evt.source = kOSFGraphEvent_Notify;
		evt.tag = "GravDashStart_Medium";
		const std::size_t nNotify = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Notify, snap);
		EXPECT(nNotify == 2u);
		for (std::size_t i = 0; i < nNotify; ++i) bus.InvokeGraphEventListener(snap[i].handle, &evt);

		EXPECT(seen.size() == 3u);
		EXPECT(seen[0] == "A:JumpStart");
		EXPECT(seen[1] == "N:GravDashStart_Medium");
		EXPECT(seen[2] == "A:GravDashStart_Medium");

		EXPECT(bus.UnregisterGraphEventListener(hNotify));
		EXPECT(bus.GraphEventSourceMask() == kOSFGraphEvent_All);
		EXPECT(bus.UnregisterGraphEventListener(hAll));
		EXPECT(bus.GraphEventSourceMask() == 0u);
	}

	template <bool Pose>
	void TestDispatchRemoval()
	{
		using namespace std::chrono_literals;
		using Callback = std::function<void()>;
		API::CharacterBusCore bus;
		const auto add = [&](Callback& fn) {
			if constexpr (Pose) {
				return bus.RegisterPoseLayer("test", kOSFPoseStage_ActionOverride, 0,
					[](const OSFPoseLayerContextV1*, void* p) { (*static_cast<Callback*>(p))(); }, &fn);
			} else {
				return bus.RegisterGraphEventListener("test", kOSFGraphEvent_Sink,
					[](const OSFGraphEventV1*, void* p) { (*static_cast<Callback*>(p))(); }, &fn);
			}
		};
		const auto remove = [&](std::uint64_t handle) {
			if constexpr (Pose) return bus.UnregisterPoseLayer(handle);
			else return bus.UnregisterGraphEventListener(handle);
		};
		const auto listening = [&] {
			if constexpr (Pose) return bus.HasPoseLayers();
			else return bus.GraphEventSourceMask() != 0;
		};
		const auto dispatch = [&] {
			if constexpr (Pose) {
				std::array<API::PoseLayerDispatchEntry, API::CharacterBusCore::kMaxPoseLayers> entries{};
				const auto n = bus.SnapshotStageLayers(kOSFPoseStage_ActionOverride, entries);
				OSFPoseLayerContextV1 ctx{};
				for (std::size_t i = 0; i < n; ++i) bus.InvokePoseLayer(entries[i].handle, &ctx);
			} else {
				std::array<API::GraphEventDispatchEntry, API::CharacterBusCore::kMaxGraphEventListeners> entries{};
				const auto n = bus.SnapshotGraphEventListeners(kOSFGraphEvent_Sink, entries);
				OSFGraphEventV1 evt{};
				for (std::size_t i = 0; i < n; ++i) bus.InvokeGraphEventListener(entries[i].handle, &evt);
			}
		};

		std::vector<int> order;
		std::uint64_t a{}, b{}, c{};
		Callback later = [&] { order.push_back(3); };
		Callback first = [&] {
			order.push_back(1);
			EXPECT(remove(b));
			c = add(later);
			EXPECT(remove(a));
		};
		Callback second = [&] { order.push_back(2); };
		a = add(first);
		b = add(second);
		dispatch();
		EXPECT(order == std::vector<int>{ 1 });
		dispatch();
		EXPECT((order == std::vector<int>{ 1, 3 }));
		EXPECT(remove(c));
		EXPECT(!listening());

		// A thrown callback must release its in-flight reference before the ABI guard catches it.
		Callback throwing = [] { throw 42; };
		const auto bad = add(throwing);
		try { dispatch(); EXPECT(false); } catch (int e) { EXPECT(e == 42); }
		EXPECT(remove(bad));

		for (bool selfRemove : { false, true }) {
			std::latch entered{ 1 }, finish{ 1 };
			std::uint64_t handle{};
			Callback active = [&] {
				if (selfRemove) remove(handle);
				entered.count_down();
				finish.wait();
			};
			handle = add(active);
			std::jthread worker{ dispatch };
			entered.wait();
			std::latch started{ 1 };
			auto outside = std::async(std::launch::async, [&] {
				started.count_down();
				return remove(handle);
			});
			started.wait();
			const auto deadline = std::chrono::steady_clock::now() + 2s;
			while (listening() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
			EXPECT(!listening());
			EXPECT(outside.wait_for(10ms) == std::future_status::timeout);
			finish.count_down();
			EXPECT(outside.get() == !selfRemove);
			worker.join();
			EXPECT(!listening());
		}
	}

	void TestLeaseChangesDuringReplay()
	{
		using Animation::PoseStampCount;
		for (const bool paused : { false, true }) {
			for (const auto flag : { kOSFLease_YieldFullBodyPose, kOSFLease_YieldUpperBody,
					kOSFLease_YieldHeadNeck, kOSFLease_YieldAirbornePose }) {
				API::CharacterBusCore bus;
				OSFLocomotionBlackboardV1 replay{}, original{};
				EXPECT(bus.BeginCompose(MsToNs(10), false, true, 55, replay));
				original.engineFrameStamp = 55;
				original.simDtSec = 0.016f;
				original.extFlags2 = kOSFBBExt2_JustTouchedDown;
				original.airbornePhase = kOSFAir_Landing;
				EXPECT(bus.PublishBlackboardForFrame(original, true, false));
				EXPECT(!bus.BeginCompose(MsToNs(20), paused, true, 55, replay));

				struct Claim {
					API::CharacterBusCore& bus;
					OSFLocomotionLeaseFlags flag;
					OSFLocomotionLeaseHandle handle{};
				} claim{ bus, flag };
				auto layer = bus.RegisterPoseLayer("owner", kOSFPoseStage_ActionOverride, 0,
					[](const OSFPoseLayerContextV1* ctx, void* data) {
						auto& c = *static_cast<Claim*>(data);
						c.handle = c.bus.AcquireLease("owner", c.flag, 0, 0, MsToNs(20));
						for (int i = 0; i < 3; ++i) ctx->rigLocalTransforms[i * 16] = 0.75f;
					}, &claim);
				OSFPoseLayerContextV1 ctx{};
				float slots[48]{};
				ctx.rigLocalTransforms = slots;
				ctx.rigBoneCount = 3;
				EXPECT(bus.InvokePoseLayer(layer, &ctx));
				replay.activeLeaseMask = bus.ActiveLeaseMask(MsToNs(20));
				const auto n = PoseStampCount(1, 2, 3, true, true, &replay);
				for (std::size_t i = 0; i < n; ++i) slots[i * 16] = 1.f;
				EXPECT(slots[0] == ((flag == kOSFLease_YieldUpperBody || flag == kOSFLease_YieldHeadNeck) ? 1.f : 0.75f));
				EXPECT(slots[16] == (flag == kOSFLease_YieldHeadNeck ? 1.f : 0.75f));
				EXPECT(slots[32] == 0.75f);
				EXPECT(replay.simDtSec == 0.f && !(replay.extFlags2 & kOSFBBExt2_JustTouchedDown));
				EXPECT(bus.ReleaseLease(claim.handle));
				EXPECT(bus.UnregisterPoseLayer(layer));
				replay.activeLeaseMask = bus.ActiveLeaseMask(MsToNs(21));
				EXPECT(PoseStampCount(1, 2, 3, false, true, &replay) == 1);
				EXPECT(PoseStampCount(1, 2, 3, true, false, &replay) == 2);
				EXPECT(PoseStampCount(1, 2, 3, true, true, &replay) == 3);
				EXPECT(bus.BeginCompose(MsToNs(30), false, true, 56, replay));
			}
		}
		OSFLocomotionBlackboardV1 ground{};
		ground.activeLeaseMask = kOSFLease_YieldAirbornePose;
		EXPECT(PoseStampCount(1, 2, 3, true, true, &ground) == 3);
		ground.flags |= kOSFBB_InAir;
		EXPECT(PoseStampCount(1, 2, 3, true, true, &ground) == 0);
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

	void TestDuplicateComposeAndLosingDriveAndGraphVarRetries()
	{
		// 1. Duplicate same-frame compose pass must NEVER overwrite Character Bus velocity/gravity/landing state.
		{
			API::CharacterBusCore bus;
			OSFLocomotionBlackboardV1 realBb{};
			OSFLocomotionBlackboardV1 replay{};
			EXPECT(bus.BeginCompose(MsToNs(10), false, true, 4200, replay));
			realBb.simDtSec = 1.0f / 60.0f;
			realBb.engineFrameStamp = 4200u;
			realBb.capsuleVel[0] = 2.4f;
			realBb.capsuleVel[1] = 3.9f;
			realBb.capsuleVel[2] = -6.5f;
			realBb.horizontalSpeedMps = 4.58f;
			realBb.gravityScaleG = 0.38f;
			realBb.landingImpactSpeedMps = 7.4f;
			realBb.gait = kOSFGait_Run;
			realBb.extFlags2 = kOSFBBExt2_JustTouchedDown | kOSFBBExt2_HeavyLanding;
			EXPECT(bus.PublishBlackboardForFrame(realBb, /*a_hasFrameStamp=*/true, /*a_isDuplicatePass=*/false));

			EXPECT(!bus.BeginCompose(MsToNs(11), false, false, 0, replay));
			EXPECT(!bus.BeginCompose(MsToNs(14), false, true, 4200, replay));
			EXPECT(replay.simDtSec == 0.0f && (replay.extFlags2 & kOSFBBExt2_JustTouchedDown) == 0u);
			EXPECT(replay.horizontalSpeedMps == realBb.horizontalSpeedMps && replay.gravityScaleG == realBb.gravityScaleG);
			EXPECT(!bus.BeginCompose(MsToNs(15), true, true, 4200, replay));
			EXPECT(bus.BeginCompose(MsToNs(16), false, true, 4200, replay));

			// Same-frame shadow/reflection pass with zeroed defaults must be rejected.
			OSFLocomotionBlackboardV1 dupBb{};
			dupBb.engineFrameStamp = 4200u;
			dupBb.gravityScaleG = 1.0f;
			EXPECT(!bus.PublishBlackboardForFrame(dupBb, /*a_hasFrameStamp=*/true, /*a_isDuplicatePass=*/false));
			// Sub-2ms duplicate pass without engineFrameStamp must also be rejected.
			EXPECT(!bus.PublishBlackboardForFrame(dupBb, /*a_hasFrameStamp=*/false, /*a_isDuplicatePass=*/true));

			OSFLocomotionBlackboardV1 readBack{};
			readBack.structSize = static_cast<std::uint32_t>(sizeof(OSFLocomotionBlackboardV1));
			EXPECT(bus.CopyBlackboard(&readBack));
			EXPECT(std::abs(readBack.capsuleVel[0] - 2.4f) < 1e-4f);
			EXPECT(std::abs(readBack.capsuleVel[1] - 3.9f) < 1e-4f);
			EXPECT(std::abs(readBack.gravityScaleG - 0.38f) < 1e-4f);
			EXPECT(std::abs(readBack.landingImpactSpeedMps - 7.4f) < 1e-4f);
			EXPECT((readBack.extFlags2 & kOSFBBExt2_JustTouchedDown) != 0u);
			EXPECT((readBack.extFlags2 & kOSFBBExt2_HeavyLanding) != 0u);
			EXPECT(readBack.gait == kOSFGait_Run);

			// Next real frame advances cleanly.
			OSFLocomotionBlackboardV1 nextBb{};
			nextBb.engineFrameStamp = 4201u;
			nextBb.horizontalSpeedMps = 1.5f;
			nextBb.gravityScaleG = 0.38f;
			EXPECT(bus.PublishBlackboardForFrame(nextBb, /*a_hasFrameStamp=*/true, /*a_isDuplicatePass=*/false));
			EXPECT(bus.CopyBlackboard(&readBack));
			EXPECT(readBack.engineFrameStamp == 4201u);
			EXPECT(std::abs(readBack.horizontalSpeedMps - 1.5f) < 1e-4f);

			// Paused pass clears frame-stamp dedup so unpausing on the same stamp still publishes fresh.
			OSFLocomotionBlackboardV1 pauseBb = readBack;
			pauseBb.extFlags |= kOSFBBExt_Paused;
			bus.PublishBlackboard(pauseBb);
			OSFLocomotionBlackboardV1 unpauseBb = nextBb;
			unpauseBb.horizontalSpeedMps = 2.8f;
			EXPECT(bus.PublishBlackboardForFrame(unpauseBb, /*a_hasFrameStamp=*/true, /*a_isDuplicatePass=*/false));
			EXPECT(bus.CopyBlackboard(&readBack));
			EXPECT(std::abs(readBack.horizontalSpeedMps - 2.8f) < 1e-4f);
		}

		// 2. External movement drives must NEVER inherit exit velocity from a losing/superseded request.
		{
			API::CharacterBusCore bus;
			const std::uint64_t t0 = MsToNs(200'000);

			// Case A: high-priority non-seeding drive + low-priority seeding drive expire together.
			OSFMovementDriveV1 lowSeed{};
			lowSeed.structSize = sizeof(OSFMovementDriveV1);
			lowSeed.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
			lowSeed.priority = 50;
			lowSeed.ttlMs = 100u;
			lowSeed.velWorld[0] = 0.0f;
			lowSeed.velWorld[1] = 9.5f;

			OSFMovementDriveV1 highNoSeed{};
			highNoSeed.structSize = sizeof(OSFMovementDriveV1);
			highNoSeed.flags = kOSFMoveDrive_OverrideXY;  // intentionally no SeedExitVelocity
			highNoSeed.priority = 100;
			highNoSeed.ttlMs = 100u;
			highNoSeed.velWorld[0] = 0.0f;
			highNoSeed.velWorld[1] = 0.0f;

			const auto hLowA = bus.SubmitMovementDrive("Mod.Low", &lowSeed, t0);
			const auto hHighA = bus.SubmitMovementDrive("Mod.High", &highNoSeed, t0);
			EXPECT(hLowA != OSF_LOCOMOTION_INVALID_HANDLE && hHighA != OSF_LOCOMOTION_INVALID_HANDLE);
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(16)).priority == 100);
			// Both expire together -> winning high-priority drive had NO SeedExitVelocity -> must NOT seed 9.5 m/s!
			EXPECT(!bus.QueryActiveMovementDrive(t0 + MsToNs(150)).active);
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(150)).hasVelocity);

			// Case B: high-priority drive released, then low-priority drive released before driving a single tick.
			const auto hLowB = bus.SubmitMovementDrive("Mod.Low", &lowSeed, t0 + MsToNs(200));
			const auto hHighB = bus.SubmitMovementDrive("Mod.High", &highNoSeed, t0 + MsToNs(200));
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(216)).priority == 100);
			EXPECT(bus.ReleaseMovementDrive(hHighB, t0 + MsToNs(217)));
			EXPECT(bus.ReleaseMovementDrive(hLowB, t0 + MsToNs(218)));
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(218)).hasVelocity);

			// Case C: both have SeedExitVelocity and expire together -> winning high-priority velocity seeds, not loser.
			OSFMovementDriveV1 highSeed = highNoSeed;
			highSeed.flags = kOSFMoveDrive_OverrideXY | kOSFMoveDrive_SeedExitVelocity;
			highSeed.velWorld[0] = 4.2f;
			highSeed.velWorld[1] = 1.1f;
			const auto hLowC = bus.SubmitMovementDrive("Mod.Low", &lowSeed, t0 + MsToNs(400));
			const auto hHighC = bus.SubmitMovementDrive("Mod.High", &highSeed, t0 + MsToNs(400));
			EXPECT(hLowC != OSF_LOCOMOTION_INVALID_HANDLE && hHighC != OSF_LOCOMOTION_INVALID_HANDLE);
			EXPECT(bus.QueryActiveMovementDrive(t0 + MsToNs(416)).priority == 100);
			EXPECT(!bus.QueryActiveMovementDrive(t0 + MsToNs(550)).active);
			const auto exitC = bus.ConsumePendingExitVelocity(t0 + MsToNs(550));
			EXPECT(exitC.hasVelocity);
			EXPECT(std::abs(exitC.velX - 4.2f) < 1e-4f && std::abs(exitC.velY - 1.1f) < 1e-4f);

			const auto hNext = bus.SubmitMovementDrive("Mod.Next", &highSeed, t0 + MsToNs(600));
			EXPECT(bus.ReleaseMovementDrive(hNext, t0 + MsToNs(620)));
			EXPECT(bus.ConsumePendingExitVelocity(t0 + MsToNs(660)).hasVelocity);
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(661)).hasVelocity);
			EXPECT(bus.SubmitMovementDrive("Mod.Stale", &highSeed, t0 + MsToNs(700)) != 0);
			EXPECT(!bus.QueryActiveMovementDrive(t0 + MsToNs(1200)).active);
			EXPECT(!bus.ConsumePendingExitVelocity(t0 + MsToNs(1200)).hasVelocity);

			float hint = 0.0f;
			bus.SetPoseHandoffBlend(0.09f, 0.44f, 50, t0);
			bus.SetPoseHandoffBlend(0.11f, -1.0f, 50, t0 + MsToNs(100));
			EXPECT(!bus.ConsumeExitBlendSec(t0 + MsToNs(110), hint));
			EXPECT(bus.ConsumeEntryBlendSec(t0 + MsToNs(110), hint) && std::abs(hint - 0.11f) < 1e-5f);
			bus.SetPoseHandoffBlend(0.09f, 0.44f, 50, t0 + MsToNs(120));
			bus.SetPoseHandoffBlend(-1.0f, 0.22f, 50, t0 + MsToNs(121));
			EXPECT(!bus.ConsumeEntryBlendSec(t0 + MsToNs(122), hint));
		}

		// 3. GraphVarCache sparse/throttled polling must never phase-lock permanently on kAbsent slots.
		{
			struct FakeGraphHolder
			{
				bool         present = false;
				float        gravity = 0.16f;
				std::int32_t syncGravity = 1;
				std::int32_t syncSwim = 2;

				bool GetGraphVariableImplBool(int, bool&) const noexcept { return false; }
				bool GetGraphVariableImplFloat(int a_id, float& a_out) const noexcept
				{
					if (!present || a_id != 6) return false;
					a_out = gravity;
					return true;
				}
				bool GetGraphVariableImplInt(int a_id, std::int32_t& a_out) const noexcept
				{
					if (!present) return false;
					if (a_id == 9) { a_out = syncGravity; return true; }
					if (a_id == 11) { a_out = syncSwim; return true; }
					return false;
				}
			};

			// Test with TelemetryObserver's exact slot indices (6, 9, 11) and exact outer poll modulos
			// (gvFrame % 16 == 0, gvFrame % 8 == 0, gvFrame % 8 == 1) EVEN when absentPeriod == 16!
			Telemetry::GraphVarCache<16> cache;
			FakeGraphHolder holder{};
			bool recoveredGravity = false;
			bool recoveredSyncGrav = false;
			bool recoveredSyncSwim = false;

			for (int step = 0; step < 96; ++step) {
				const std::uint32_t f = cache.NextFrame();
				if (step == 16) {
					holder.present = true;
				}
				if ((f & 15u) == 0u) {
					float fv = 0.0f;
					if (cache.ReadFloat(6u, holder, 6, fv, f, /*a_forceProbe=*/false, 16u) && std::abs(fv - 0.16f) < 1e-4f) {
						recoveredGravity = true;
					}
				}
				if ((f & 7u) == 0u) {
					std::int32_t iv = 0;
					if (cache.ReadInt(9u, holder, 9, iv, f, /*a_forceProbe=*/false, 16u) && iv == 1) {
						recoveredSyncGrav = true;
					}
				}
				if ((f & 7u) == 1u) {
					std::int32_t iv = 0;
					if (cache.ReadInt(11u, holder, 11, iv, f, /*a_forceProbe=*/false, 16u) && iv == 2) {
						recoveredSyncSwim = true;
					}
				}
			}
			EXPECT(recoveredGravity);
			EXPECT(recoveredSyncGrav);
			EXPECT(recoveredSyncSwim);
		}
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
	TestDispatchRemoval<true>();
	TestDispatchRemoval<false>();
	TestLeaseChangesDuringReplay();
	TestAirborneAerialCompatYields();
	TestV11MantleTakeoverAndBlackboardCompat();
	TestDuplicateComposeAndLosingDriveAndGraphVarRetries();

	if (g_failures > 0) {
		std::fprintf(stderr, "CharacterBusTest FAILED (%d failure(s))\n", g_failures);
		return EXIT_FAILURE;
	}
	std::printf("CharacterBusTest PASSED (leases, blink carry, movement drives, pose handoff, 3-stage pose layers, graph events, aerial yields, v1.1 mantle takeover & compat)\n");
	return EXIT_SUCCESS;
}
