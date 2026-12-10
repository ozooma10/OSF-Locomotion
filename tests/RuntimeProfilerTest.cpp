#include "Telemetry/RuntimeProfiler.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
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

	void TestBasicPercentilesAndJson()
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		prof.RecordBootMs(BootStage::kHolsteredMmdb, 12.5);
		prof.RecordBootMs(BootStage::kHolsteredGlbs, 145.25);

		prof.StartSession();
		Check(prof.IsActive(), "Profiler active after StartSession");

		const double ticksPerUs = 1.0 / RuntimeProfiler::UsPerTick();
		for (int i = 1; i <= 100; ++i) {
			prof.RecordTicks(PerfStage::kHookModelNodePlayerTotal, static_cast<std::int64_t>(std::llround(i * 2.0 * ticksPerUs)));
			prof.RecordTicks(PerfStage::kDriverMotionMatcherSearch, static_cast<std::int64_t>(std::llround(i * 1.0 * ticksPerUs)));
		}

		const PerfSnapshot snap = prof.StopAndSnapshot();
		Check(!prof.IsActive(), "Profiler inactive after StopAndSnapshot");
		Check(snap.playerFrames == 100u, "Captured exact 100 player frames");
		Check(snap.bootMs[static_cast<std::size_t>(BootStage::kHolsteredMmdb)] > 12.0, "Boot timing preserved");

		bool foundSearch = false;
		for (const auto& st : snap.stages) {
			if (st.stage == PerfStage::kDriverMotionMatcherSearch) {
				foundSearch = true;
				Check(st.calls == 100u, "Search calls == 100");
				Check(st.p50Us >= 48.0 && st.p50Us <= 53.0, "Search p50 near 50.5 us");
				Check(st.p95Us >= 93.0 && st.p95Us <= 97.0, "Search p95 near 95 us");
				Check(st.p99Us >= 97.0 && st.p99Us <= 101.0, "Search p99 near 99 us");
				Check(st.maxUs >= 99.0 && st.maxUs <= 102.0, "Search max near 100 us");
				Check(st.pctOfPlayerTotal > 45.0 && st.pctOfPlayerTotal < 55.0, "Search share ~50% of player total");
			}
		}
		Check(foundSearch, "Found Driver_MotionMatcherSearch stage in snapshot");

		const std::string logStr = RuntimeProfiler::FormatLogSummary(snap);
		Check(logStr.find("[PerfAudit]") != std::string::npos, "Log summary contains [PerfAudit]");
		Check(logStr.find("Driver_MotionMatcherSearch") != std::string::npos, "Log summary lists search stage");

		const auto tmpPath = std::filesystem::temp_directory_path() / "osf_loco_runtime_prof_test.json";
		Check(RuntimeProfiler::WriteJson(snap, tmpPath), "WriteJson succeeds");
		{
			std::ifstream in(tmpPath);
			std::ostringstream ss;
			ss << in.rdbuf();
			const std::string content = ss.str();
			Check(content.find("\"ingame_runtime_profile\"") != std::string::npos, "JSON contains kind");
			Check(content.find("\"Driver_MotionMatcherSearch\"") != std::string::npos, "JSON contains stage");
			Check(content.find("\"HolsteredGlbs\"") != std::string::npos, "JSON contains boot timings");
		}
		std::error_code ec;
		std::filesystem::remove(tmpPath, ec);
	}

	void TestConcurrentLockFreeRecording()
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		prof.StartSession();

		constexpr int kThreads = 8;
		constexpr int kItersPerThread = 500;
		std::vector<std::thread> threads;
		threads.reserve(kThreads);
		for (int t = 0; t < kThreads; ++t) {
			threads.emplace_back([&]() {
				for (int i = 0; i < kItersPerThread; ++i) {
					OSF_PERF_SCOPE(PerfStage::kHookModelNodeNonPlayerReject);
					prof.RecordTicks(PerfStage::kDriverOzzSampleSlots, 10 + (i & 31));
				}
			});
		}
		for (auto& th : threads) th.join();

		const PerfSnapshot snap = prof.StopAndSnapshot();
		bool foundSample = false;
		bool foundReject = false;
		for (const auto& st : snap.stages) {
			if (st.stage == PerfStage::kDriverOzzSampleSlots) {
				foundSample = true;
				Check(st.calls == static_cast<std::uint64_t>(kThreads * kItersPerThread),
					"Concurrent lock-free RecordTicks lost zero calls across 8 threads");
			}
			if (st.stage == PerfStage::kHookModelNodeNonPlayerReject) {
				foundReject = true;
				Check(st.calls == static_cast<std::uint64_t>(kThreads * kItersPerThread),
					"Concurrent ScopedTimer lost zero calls across 8 threads");
			}
		}
		Check(foundSample && foundReject, "Both concurrent stages present in snapshot");
	}
}

int main()
{
	TestBasicPercentilesAndJson();
	TestConcurrentLockFreeRecording();
	if (g_failures == 0) {
		std::printf("RuntimeProfilerTest: ALL PASSED\n");
		return 0;
	}
	std::fprintf(stderr, "RuntimeProfilerTest: %d FAILURE(S)\n", g_failures);
	return 1;
}
