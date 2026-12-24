#include "Telemetry/GraphVarCache.h"
#include "Telemetry/ProfilerCommands.h"
#include "Telemetry/RuntimeProfiler.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Telemetry;

	int g_failures = 0;

	void Check(bool cond, const char* msg)
	{
		if (!cond) {
			std::fprintf(stderr, "FAIL: %s\n", msg);
			++g_failures;
		}
	}

	void TestProfilerCommands()
	{
		ProfilerCommands commands;
		Check(commands.BeginPoll() && !commands.BeginPoll(), "Coalesce overlapping profiler polls");
		Check(commands.Take().empty(), "No command is visible during file I/O");
		commands.Publish({});
		Check(commands.BeginPoll(), "Empty or rejected polls release the slot");
		std::thread worker{ [&] { commands.Publish("start"); } };
		worker.join();
		Check(!commands.BeginPoll(), "A new poll cannot overwrite a waiting command");
		Check(commands.Take() == "start" && commands.Take().empty(), "Apply a command exactly once");
		Check(commands.BeginPoll(), "The next poll can acknowledge the command");
		commands.Publish({});
	}

	void BusyWaitUs(double us)
	{
		const auto t0 = RuntimeProfiler::NowTicks();
		const double usPerTick = RuntimeProfiler::UsPerTick();
		while (static_cast<double>(RuntimeProfiler::NowTicks() - t0) * usPerTick < us) {
			_mm_pause();
		}
	}

	void TestBasicPercentilesHistogramAndJsonV1()
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		prof.RecordBootMs(BootStage::kHolsteredMmdb, 12.5);
		prof.RecordBootMs(BootStage::kHolsteredGlbs, 145.25);
		prof.RecordBootMs(BootStage::kAdditiveTables, 3.75);

		prof.StartSession(ProfilerMode::kStats, "unit-basic");
		Check(prof.IsActive(), "Profiler active after StartSession");
		Check(!prof.IsTracing(), "kStats mode does not enable tracing");

		const double ticksPerUs = 1.0 / RuntimeProfiler::UsPerTick();
		for (int i = 1; i <= 100; ++i) {
			prof.RecordTicks(PerfStage::kHookModelNodePlayerTotal, static_cast<std::int64_t>(std::llround(i * 4.0 * ticksPerUs)));
			prof.RecordTicks(PerfStage::kDriverMotionMatcherSearch, static_cast<std::int64_t>(std::llround(i * 2.0 * ticksPerUs)));
		}

		const PerfSnapshot snap = prof.StopAndSnapshot("unit-stop");
		Check(!prof.IsActive(), "Profiler inactive after StopAndSnapshot");
		Check(snap.playerFrames == 100u, "Captured exact 100 player frames");
		Check(snap.meta.label == "unit-basic", "Session label preserved");
		Check(snap.meta.allocHooks, "AllocHooks flag true in profiler test build");
		Check(snap.meta.workingSetMb > 0.0, "Process WorkingSet MB populated");
		Check(snap.bootMs[static_cast<std::size_t>(BootStage::kHolsteredMmdb)] > 12.0, "Boot timing preserved");
		Check(snap.bootMs[static_cast<std::size_t>(BootStage::kAdditiveTables)] > 3.5, "Additive table boot timing preserved");
		Check(snap.frameStats.spikesOver300Us >= 25u, "Spike >300us counter tracked high frames");
		Check(!snap.worstFrames.empty() && snap.worstFrames.front().pluginUs >= 390.0, "Worst spike frame recorded");

		bool foundSearch = false;
		for (const auto& st : snap.stages) {
			if (st.stage == PerfStage::kDriverMotionMatcherSearch) {
				foundSearch = true;
				Check(st.calls == 100u, "Search calls == 100");
				Check(st.p50Us >= 96.0 && st.p50Us <= 106.0, "Search p50 near 101 us");
				Check(st.p95Us >= 186.0 && st.p95Us <= 194.0, "Search p95 near 190 us");
				Check(st.p99Us >= 194.0 && st.p99Us <= 202.0, "Search p99 near 198 us");
				Check(st.maxUs >= 198.0 && st.maxUs <= 204.0, "Search max near 200 us");
				Check(st.histP95Us >= 100.0 && st.histP95Us <= 210.0, "Log2 histogram p95 within expected octave");
				Check(st.pctOfPlayerTotal > 45.0 && st.pctOfPlayerTotal < 55.0, "Search share ~50% of player total");
			}
		}
		Check(foundSearch, "Found Driver_MotionMatcherSearch stage in snapshot");

		const std::string logStr = RuntimeProfiler::FormatLogSummary(snap);
		Check(logStr.find("[PerfAudit]") != std::string::npos, "Log summary contains [PerfAudit]");
		Check(logStr.find("self/fr=") != std::string::npos, "Log summary includes self/fr column");

		const auto tmpPath = std::filesystem::temp_directory_path() / "osf_loco_runtime_prof_v1_test.json";
		Check(RuntimeProfiler::WriteJson(snap, tmpPath), "WriteJson v1 succeeds");
		{
			std::ifstream in(tmpPath);
			std::ostringstream ss;
			ss << in.rdbuf();
			const std::string content = ss.str();
			Check(content.find("\"schema_version\": 1") != std::string::npos, "JSON schema_version == 1");
			Check(content.find("\"ingame_runtime_profile\"") != std::string::npos, "JSON contains kind");
			Check(content.find("\"self_mean_per_frame_us\"") != std::string::npos, "JSON contains exclusive self time");
			Check(content.find("\"self_allocs_per_frame\"") != std::string::npos, "JSON contains allocation fields");
			Check(content.find("\"worst_frames\"") != std::string::npos, "JSON contains worst_frames");
			Check(content.find("\"threads\"") != std::string::npos, "JSON contains threads");
		}
		std::error_code ec;
		std::filesystem::remove(tmpPath, ec);
	}

	void TestInclusiveExclusiveSelfTimeAndAllocations()
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		prof.NameCurrentThread("TestMainThread");
		prof.StartSession(ProfilerMode::kTrace, "nest-alloc");
		Check(prof.IsTracing(), "Profiler tracing active in kTrace mode");

		std::vector<std::unique_ptr<int[]>> keep;
		keep.reserve(16);

		for (int frame = 0; frame < 5; ++frame) {
			{
				RuntimeProfiler::ScopedTimer parent(PerfStage::kHookModelNodePlayerTotal);
				// Parent does 1 direct allocation + ~80 us self work.
				keep.push_back(std::make_unique<int[]>(64)); // 256 B
				BusyWaitUs(80.0);
				{
					OSF_PERF_SCOPE(PerfStage::kDriverMotionMatcherSearch);
					// Child does 2 direct allocations + ~200 us work.
					keep.push_back(std::make_unique<int[]>(128)); // 512 B
					keep.push_back(std::make_unique<int[]>(128)); // 512 B
					BusyWaitUs(200.0);
				}
				parent.FinishNow();
				const auto t0 = RuntimeProfiler::NowTicks();
				BusyWaitUs(40.0);
				prof.AttachOrigComposeToRecentFrame(RuntimeProfiler::NowTicks() - t0);
			}
			prof.OnMainThreadFrame();
		}
		prof.Mark("mid-session-marker");

		const PerfSnapshot snap = prof.StopAndSnapshot("test-trace");
		Check(snap.playerFrames == 5u, "Nested test captured 5 player frames");
		Check(snap.markers.size() == 1u && snap.markers[0].label == "mid-session-marker", "Timeline marker captured");
		Check(snap.traceEvents.size() >= 10u, "Trace ring captured parent + child slices");

		const PerfStageStats* parentSt = nullptr;
		const PerfStageStats* childSt = nullptr;
		for (const auto& st : snap.stages) {
			if (st.stage == PerfStage::kHookModelNodePlayerTotal) parentSt = &st;
			if (st.stage == PerfStage::kDriverMotionMatcherSearch) childSt = &st;
		}
		Check(parentSt != nullptr && childSt != nullptr, "Both parent and child stages recorded");
		if (parentSt && childSt) {
			Check(parentSt->totalUs > childSt->totalUs, "Parent inclusive time > child inclusive time");
			Check(parentSt->selfTotalUs < parentSt->totalUs * 0.65, "Parent exclusive self time excludes child duration");
			Check(childSt->selfAllocs == 10u, "Child recorded exact 10 self allocations (2 x 5 frames)");
			Check(parentSt->allocs == 15u, "Parent recorded exact 15 inclusive allocations (3 x 5 frames)");
			Check(parentSt->selfAllocs == 5u, "Parent recorded exact 5 self allocations (1 x 5 frames)");
			Check(childSt->selfAllocBytes == 5120u, "Child self alloc bytes == 5120");
			Check(parentSt->selfAllocBytes == 1280u, "Parent self alloc bytes == 1280");
		}
		Check(!snap.frameTimeline.empty() && snap.frameTimeline[0].origComposeUs >= 20.0,
			"AttachOrigComposeToRecentFrame linked starfield compose duration to player frame");

		const auto tracePath = std::filesystem::temp_directory_path() / "osf_loco_runtime_prof_test.trace.json";
		Check(RuntimeProfiler::WritePerfettoTraceJson(snap, tracePath), "WritePerfettoTraceJson succeeds");
		{
			std::ifstream in(tracePath);
			std::ostringstream ss;
			ss << in.rdbuf();
			const std::string content = ss.str();
			Check(content.find("\"traceEvents\"") != std::string::npos, "Perfetto JSON contains traceEvents");
			Check(content.find("\"Hook_ModelNode_PlayerTotal\"") != std::string::npos, "Perfetto JSON contains player slice");
			Check(content.find("\"Driver_MotionMatcherSearch\"") != std::string::npos, "Perfetto JSON contains child slice");
			Check(content.find("\"mid-session-marker\"") != std::string::npos, "Perfetto JSON contains instant marker");
			Check(content.find("\"PlayerFrame_us\"") != std::string::npos, "Perfetto JSON contains frame counter track");
			Check(content.find("TestMainThread") != std::string::npos, "Perfetto JSON contains thread name metadata");
		}
		std::error_code ec;
		std::filesystem::remove(tracePath, ec);
	}

	void TestConcurrentLockFreeTraceRecording()
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		prof.SetTraceRingCapacity(16384u);
		prof.StartSession(ProfilerMode::kTrace, "concurrent-stress");

		constexpr int kThreads = 8;
		constexpr int kItersPerThread = 500;
		std::vector<std::thread> threads;
		threads.reserve(kThreads);
		for (int t = 0; t < kThreads; ++t) {
			threads.emplace_back([&, t]() {
				for (int i = 0; i < kItersPerThread; ++i) {
					OSF_PERF_SCOPE(PerfStage::kDriverOzzSampleSlots);
					prof.RecordTicks(PerfStage::kHookModelNodeNonPlayerReject, 10 + ((i + t) & 31));
				}
			});
		}
		for (auto& th : threads) th.join();

		const PerfSnapshot snap = prof.StopAndSnapshot("stress-done");
		bool foundSample = false;
		bool foundReject = false;
		for (const auto& st : snap.stages) {
			if (st.stage == PerfStage::kDriverOzzSampleSlots) {
				foundSample = true;
				Check(st.calls == static_cast<std::uint64_t>(kThreads * kItersPerThread),
					"Concurrent ScopedTimer lost zero calls across 8 threads in kTrace mode");
			}
			if (st.stage == PerfStage::kHookModelNodeNonPlayerReject) {
				foundReject = true;
				Check(st.calls == static_cast<std::uint64_t>(kThreads * kItersPerThread),
					"Concurrent RecordTicks lost zero calls across 8 threads");
				std::uint64_t ticks = 0;
				for (int t = 0; t < kThreads; ++t) {
					for (int i = 0; i < kItersPerThread; ++i) ticks += 10 + ((i + t) & 31);
				}
				const double tick = RuntimeProfiler::UsPerTick();
				Check(st.totalUs == ticks * tick && st.selfTotalUs == st.totalUs,
					"All workers contribute to inclusive and self duration");
				Check(st.minUs == 10 * tick && st.maxUs == 41 * tick && st.histP95Us == 41 * tick,
					"Concurrent extrema and full-session histogram survive ring wrap");
			}
		}
		Check(foundSample && foundReject, "Both concurrent stages present in snapshot");
		Check(snap.traceEvents.size() == static_cast<std::size_t>(kThreads * kItersPerThread),
			"Lock-free trace ring preserved all 4000 non-reject slices with zero loss");
		Check(snap.traceMeta.tornEvents == 0u, "Zero torn trace slots after synchronized stop");
	}

	void TestWorkerWindows()
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		prof.StartSession(ProfilerMode::kStats, "worker-windows");
		constexpr auto kStage = PerfStage::kDriverFootLockIK;
		const auto record = [&](int ticks) {
			for (std::size_t i = 0; i < RuntimeProfiler::kRingSize; ++i) prof.RecordTicks(kStage, ticks);
		};
		record(63);
		std::thread worker(record, 7);
		worker.join();
		const double tick = RuntimeProfiler::UsPerTick();
		const auto snap = prof.StopAndSnapshot();
		Check(snap.stages.size() == 1, "Only the active stage survives the session reset");
		if (snap.stages.size() == 1) {
			const auto& stage = snap.stages.front();
			Check(stage.calls == 2 * RuntimeProfiler::kRingSize && stage.meanPerCallUs == 35 * tick,
				"Worker switch preserves both halves of the session");
			Check(stage.p99Us == 7 * tick && stage.histP99Us == 63 * tick,
				"The rolling window follows write order while the histogram retains older samples");
		}
		prof.StartSession(ProfilerMode::kStats, "worker-reset");
		prof.RecordTicks(kStage, 3);
		const auto fresh = prof.StopAndSnapshot();
		Check(fresh.stages.size() == 1 && fresh.stages.front().calls == 1 &&
		      fresh.stages.front().totalUs == 3 * tick && fresh.stages.front().maxUs == 3 * tick,
		      "A new session clears counters for active and retired workers");
	}

	void TestGraphVarCacheTypeAndBackoff()
	{
		struct MockHolder
		{
			mutable int boolCalls = 0;
			mutable int intCalls = 0;
			mutable int floatCalls = 0;
			bool hasBoolFlag = true;
			bool boolVal = false;
			bool hasIntFlag = true;
			std::int32_t intVal = 1;
			bool hasSubGraphFlag = false;
			bool subGraphVal = false;

			bool GetGraphVariableImplBool(int id, bool& out) const noexcept
			{
				++boolCalls;
				if (id == 0 && hasBoolFlag) { out = boolVal; return true; }
				if (id == 2 && hasSubGraphFlag) { out = subGraphVal; return true; }
				return false;
			}
			bool GetGraphVariableImplInt(int id, std::int32_t& out) const noexcept
			{
				++intCalls;
				if (id == 1 && hasIntFlag) { out = intVal; return true; }
				return false;
			}
			bool GetGraphVariableImplFloat(int id, float& out) const noexcept
			{
				++floatCalls;
				if (id == 3) { out = 0.5f; return true; }
				return false;
			}
		};

		MockHolder h{};
		GraphVarCache<4> cache{};
		Check(cache.StateChanged(0) && !cache.StateChanged(0) && cache.StateChanged(7) &&
		      !cache.StateChanged(7) && cache.StateChanged(0), "State edges wake probes on the first frame");
		Check(cache.WeaponChanged(0) && !cache.WeaponChanged(0) && cache.WeaponChanged(2) &&
		      cache.WeaponChanged(0), "Weapon edges are independent of the locomotion state");
		cache.Reset();
		Check(cache.StateChanged(0) && cache.WeaponChanged(0), "Reset wakes unchanged state and weapon probes");
		cache.Reset();

		// Frame 0: discovers types (slot 0 -> Bool, slot 1 -> Int, slot 2 -> Absent).
		Check(!cache.ReadFlag(0, h, 0, 0), "Slot 0 Bool reads false");
		Check(cache.SlotKind(0) == GraphVarKind::kBool, "Slot 0 cached as kBool");
		Check(cache.ReadFlag(1, h, 1, 0), "Slot 1 Int reads true");
		Check(cache.SlotKind(1) == GraphVarKind::kInt, "Slot 1 cached as kInt");
		Check(!cache.ReadFlag(2, h, 2, 0), "Slot 2 Absent reads false");
		Check(cache.SlotKind(2) == GraphVarKind::kAbsent, "Slot 2 cached as kAbsent");

		const int bAfterInit = h.boolCalls;
		const int iAfterInit = h.intCalls;

		// Frames 1..10: slot 0 makes 1 Bool call, slot 1 makes 1 Int call (0 wasted Bool calls!),
		// slot 2 (Absent, period 16) makes 0 calls!
		h.boolVal = true;
		for (std::uint32_t f = 1; f <= 10; ++f) {
			Check(cache.ReadFlag(0, h, 0, f), "Slot 0 tracks live bool flip on frame 1");
			Check(cache.ReadFlag(1, h, 1, f), "Slot 1 tracks live int directly");
			Check(!cache.ReadFlag(2, h, 2, f, /*forceProbe=*/false, 16u), "Slot 2 skipped during backoff");
		}
		Check((h.boolCalls - bAfterInit) == 10, "Zero wasted Bool probes for kInt or kAbsent slots");
		Check((h.intCalls - iAfterInit) == 10, "Zero wasted Int probes for kBool or kAbsent slots");

		// Sub-graph attaches mid-game and forceProbe wakes slot 2 immediately on frame 0!
		h.hasSubGraphFlag = true;
		h.subGraphVal = true;
		Check(cache.ReadFlag(2, h, 2, 11, /*forceProbe=*/true, 16u), "forceProbe wakes kAbsent slot on frame 0");
		Check(cache.SlotKind(2) == GraphVarKind::kBool, "Woken slot promoted to kBool");
		Check(cache.ReadFlag(2, h, 1, 12) && cache.SlotKind(2) == GraphVarKind::kInt,
		      "A boolean replaced by an integer is visible on the first sample");
		Check(cache.ReadFlag(2, h, 0, 13) && cache.SlotKind(2) == GraphVarKind::kBool,
		      "An integer replaced by a boolean is visible on the first sample");
	}

	void TestJumpContact()
	{
		struct Holder
		{
			mutable int reads = 0;
			bool available = false;
			bool GetGraphVariableImplBool(int, bool& out) const noexcept
			{
				++reads;
				out = false;
				return available;
			}
		} holder;
		MovementGraph graph{};
		graph.hasSyncJumpState = true;
		graph.ReadGroundContact(holder, 0, false);
		Check(holder.reads == 1 && !graph.hasIsTouchingGround && !graph.Airborne(), "Missing contact defaults to grounded");
		holder.available = true;
		graph.ReadGroundContact(holder, 0, false);
		Check(holder.reads == 2 && graph.hasIsTouchingGround && graph.BlocksFirstPerson(), "Contact appears immediately at sync zero");
		graph.syncJumpState = 2;
		graph.ReadGroundContact(holder, 0, false);
		Check(holder.reads == 2 && !graph.hasIsTouchingGround && graph.BlocksFirstPerson(), "Synchronized fall needs no contact");
		graph.ReadGroundContact(holder, 0, true);
		Check(holder.reads == 3 && !graph.isTouchingGround, "Airborne diagnostics retain raw contact");
		graph.syncJumpState = 0;
		graph.inJumpState = true;
		graph.ReadGroundContact(holder, 0, false);
		Check(holder.reads == 3 && graph.Airborne(), "Jump flag with sync zero also wakes landing reads");
		graph.hasSyncJumpState = false;
		graph.ReadGroundContact(holder, 0, false);
		Check(holder.reads == 4 && graph.hasIsTouchingGround && !graph.isTouchingGround, "Unsynchronized jumps still need live contact");
	}

	void TestEnvironmentBlockers()
	{
		struct Variables
		{
			std::optional<std::int32_t> state{ 0 };
			std::optional<std::int32_t> syncGravity{ 1 };
			std::optional<std::int32_t> syncSwimState{ 2 };
			std::optional<float>        gravityScale{ 0.91f };
		} vars;
		struct Holder
		{
			mutable int intCalls = 0;
			mutable int floatCalls = 0;

			bool GetGraphVariableImplInt(std::optional<std::int32_t> value, std::int32_t& out) const noexcept
			{
				++intCalls;
				out = value.value_or(1);
				return value.has_value();
			}
			bool GetGraphVariableImplFloat(std::optional<float> value, float& out) const noexcept
			{
				++floatCalls;
				out = value.value_or(0.0f);
				return value.has_value();
			}
		} holder;
		GraphVarCache<1> cache;
		const auto sample = [&] { return cache.ReadEnvironment(holder, vars, cache.NextFrame()); };

		const auto active = sample();
		Check(active.isZeroG && active.isSwimming && active.hasGravityScale && active.nativeGravityScale == 0.0f,
			"Sync signals can override ordinary state and positive gravity");
		const auto sustained = sample();
		Check(sustained.isZeroG && sustained.isSwimming, "Valid sync signals keep control with Starfield");
		vars.syncGravity.reset();
		vars.syncSwimState.reset();
		const auto detached = sample();
		Check(!detached.stateChanged && !detached.isZeroG && !detached.isSwimming &&
		      detached.hasGravityScale && detached.nativeGravityScale == 0.91f,
			"Missing sync variables release both blockers without a state change");
		holder.intCalls = holder.floatCalls = 0;
		const auto running = sample();
		Check(!running.isZeroG && !running.isSwimming && running.nativeGravityScale == 0.91f &&
		      holder.intCalls == 1 && holder.floatCalls == 0, "Ordinary movement keeps sparse polling");
		for (int frame = 4; frame < 8; ++frame) (void)sample();
		vars.syncGravity = 1;
		Check(sample().isZeroG, "The periodic sync probe detects zero-G between scale reads");
		vars.syncGravity = 0;
		vars.gravityScale = 0.38f;
		const auto landed = sample();
		Check(!landed.isZeroG && landed.nativeGravityScale == 0.38f, "Leaving zero-G refreshes the scale immediately");

		cache.Reset();
		vars.gravityScale = 0.02f;
		Check(sample().isZeroG, "A low gravity scale alone blocks movement at the threshold");
		vars.gravityScale.reset();
		const auto missing = sample();
		Check(!missing.isZeroG && !missing.hasGravityScale && missing.nativeGravityScale == 1.0f,
			"A failed scale read cannot preserve zero gravity");
		vars.gravityScale = 0.0f;
		Check(sample().isZeroG, "A newly readable scale takes effect immediately");
		vars.gravityScale = std::numeric_limits<float>::quiet_NaN();
		const auto invalid = sample();
		Check(!invalid.isZeroG && !invalid.hasGravityScale, "Nonfinite scale releases a stale zero-G block");

		vars.state = 7;
		Check(sample().isZeroG, "Zero-G state still wins with missing sync and invalid scale");
		vars.state = 8;
		const auto swim = sample();
		Check(swim.isSwimming && !swim.isZeroG, "Swim state survives a missing sync variable");
		vars.state = 6;
		const auto bleedout = sample();
		Check(bleedout.isBleedingOut && !bleedout.isSwimming, "Bleedout remains independent of swim state");
		vars.state.reset();
		vars.syncSwimState = 1;
		cache.Reset();
		Check(sample().isSwimming, "The first sample after reset checks sync even without iState");
		vars.syncSwimState = 0;
		Check(!sample().isSwimming, "An explicit swim exit releases immediately");
	}
}

int main()
{
	TestProfilerCommands();
	TestBasicPercentilesHistogramAndJsonV1();
	TestInclusiveExclusiveSelfTimeAndAllocations();
	TestConcurrentLockFreeTraceRecording();
	TestWorkerWindows();
	TestGraphVarCacheTypeAndBackoff();
	TestJumpContact();
	TestEnvironmentBlockers();
	if (g_failures == 0) {
		std::printf("RuntimeProfilerTest: ALL PASSED\n");
		return 0;
	}
	std::fprintf(stderr, "RuntimeProfilerTest: %d FAILURE(S)\n", g_failures);
	return 1;
}
