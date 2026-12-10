#include "Telemetry/RuntimeProfiler.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{
	using namespace OSF::Locomotion::Telemetry;

	int g_failures = 0;

	void Check(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			std::fprintf(stderr, "FAIL: %s\n", a_msg);
			++g_failures;
		}
	}

	void BusyWaitUs(double a_us)
	{
		const auto t0 = RuntimeProfiler::NowTicks();
		const double usPerTick = RuntimeProfiler::UsPerTick();
		while (static_cast<double>(RuntimeProfiler::NowTicks() - t0) * usPerTick < a_us) {
			_mm_pause();
		}
	}

	void TestBasicPercentilesHistogramAndJsonV2()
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

		const auto tmpPath = std::filesystem::temp_directory_path() / "osf_loco_runtime_prof_v2_test.json";
		Check(RuntimeProfiler::WriteJson(snap, tmpPath), "WriteJson v2 succeeds");
		{
			std::ifstream in(tmpPath);
			std::ostringstream ss;
			ss << in.rdbuf();
			const std::string content = ss.str();
			Check(content.find("\"schema_version\": 2") != std::string::npos, "JSON schema_version == 2");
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
			}
		}
		Check(foundSample && foundReject, "Both concurrent stages present in snapshot");
		Check(snap.traceEvents.size() == static_cast<std::size_t>(kThreads * kItersPerThread),
			"Lock-free trace ring preserved all 4000 non-reject slices with zero loss");
		Check(snap.traceMeta.tornEvents == 0u, "Zero torn trace slots after synchronized stop");
	}
}

int main()
{
	TestBasicPercentilesHistogramAndJsonV2();
	TestInclusiveExclusiveSelfTimeAndAllocations();
	TestConcurrentLockFreeTraceRecording();
	if (g_failures == 0) {
		std::printf("RuntimeProfilerTest: ALL PASSED\n");
		return 0;
	}
	std::fprintf(stderr, "RuntimeProfilerTest: %d FAILURE(S)\n", g_failures);
	return 1;
}
