#pragma once

// Engine-free high-resolution statistical micro/macro benchmark harness for OSF Locomotion.
// Uses Windows QPC + RDTSC with compiler barriers, adaptive batching, exact per-op heap
// allocation counting, percentile reporting, frame-budget accounting, memory footprint
// telemetry, inline baseline diffing + regression gating, and schema v2 JSON/CSV export.

#include "Telemetry/AllocationHooks.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>
#include <Psapi.h>
#include <intrin.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace OSF::Locomotion::Bench
{
	namespace detail
	{
		inline volatile std::uint64_t g_blackholeSink = 0;

		inline double QpcFreqHz() noexcept
		{
			static const double freq = []() noexcept {
				LARGE_INTEGER f{};
				::QueryPerformanceFrequency(&f);
				return f.QuadPart > 0 ? static_cast<double>(f.QuadPart) : 1.0e7;
			}();
			return freq;
		}

		inline std::int64_t NowQpc() noexcept
		{
			LARGE_INTEGER t{};
			::QueryPerformanceCounter(&t);
			return t.QuadPart;
		}

		inline std::uint64_t NowRdtsc() noexcept
		{
			return __rdtsc();
		}

		inline std::string UtcNowIso()
		{
			const auto now = std::chrono::system_clock::now();
			const auto secs = std::chrono::time_point_cast<std::chrono::seconds>(now);
			const std::time_t tt = std::chrono::system_clock::to_time_t(secs);
			std::tm utc{};
			gmtime_s(&utc, &tt);
			char buf[32]{};
			std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
				utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
				utc.tm_hour, utc.tm_min, utc.tm_sec);
			return buf;
		}

		inline std::string ToLower(std::string_view a_s)
		{
			std::string out(a_s);
			for (char& c : out) {
				if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
			}
			return out;
		}

		inline std::string EscapeJson(std::string_view a_s)
		{
			std::string out;
			out.reserve(a_s.size() + 8);
			for (char c : a_s) {
				switch (c) {
				case '"':  out += "\\\""; break;
				case '\\': out += "\\\\"; break;
				case '\n': out += "\\n"; break;
				case '\r': out += "\\r"; break;
				case '\t': out += "\\t"; break;
				default:   out.push_back(c); break;
				}
			}
			return out;
		}

		inline double Percentile(const std::vector<double>& a_sorted, double a_p) noexcept
		{
			if (a_sorted.empty()) return 0.0;
			if (a_sorted.size() == 1) return a_sorted[0];
			const double idx = std::clamp(a_p, 0.0, 1.0) * static_cast<double>(a_sorted.size() - 1);
			const auto lo = static_cast<std::size_t>(std::floor(idx));
			const auto hi = std::min(lo + 1, a_sorted.size() - 1);
			const double frac = idx - static_cast<double>(lo);
			return a_sorted[lo] + (a_sorted[hi] - a_sorted[lo]) * frac;
		}

		inline std::string RunShortCommand(const char* a_cmd)
		{
			std::string out;
			FILE* pipe = _popen(a_cmd, "r");
			if (!pipe) return out;
			char buf[256]{};
			while (std::fgets(buf, sizeof(buf), pipe)) {
				out += buf;
			}
			_pclose(pipe);
			while (!out.empty() && (out.back() == '\n' || out.back() == '\r' || out.back() == ' ' || out.back() == '\t')) {
				out.pop_back();
			}
			return out;
		}
	}

	// Prevents MSVC from optimizing away computed values or hoisting pure calls out of loops.
	template <typename T>
	inline void DoNotOptimize(const T& a_val) noexcept
	{
		std::uint64_t bits = 0;
		const std::size_t n = std::min(sizeof(T), sizeof(bits));
		std::memcpy(&bits, &a_val, n);
		detail::g_blackholeSink = detail::g_blackholeSink ^ bits;
		_ReadWriteBarrier();
	}

	inline void ClobberMemory() noexcept
	{
		_ReadWriteBarrier();
	}

	struct BenchOptions
	{
		double                   budgetUs = 300.0;        // Target player frame budget (docs/PLAN.md: < 0.3 ms)
		double                   minBatchUs = 250.0;      // Target duration per sample batch for microbenchmarks
		std::size_t              warmupBatches = 4;
		std::size_t              measuredBatches = 41;
		double                   regressionThresholdPct = 5.0;
		bool                     failOnRegression = false;
		bool                     quick = false;
		bool                     full = false;
		bool                     includeFullStartup = false;
		bool                     listOnly = false;
		bool                     pinCore = true;
		std::vector<std::string> suites;
		std::string              filter;
		std::string              label;
		std::string              jsonOutPath;
		std::string              csvOutPath;
		std::string              baselineJsonPath;

		void ApplyModeDefaults() noexcept
		{
			if (quick) {
				minBatchUs = 120.0;
				warmupBatches = 2;
				measuredBatches = 15;
			} else if (full) {
				minBatchUs = 400.0;
				warmupBatches = 6;
				measuredBatches = 85;
				includeFullStartup = true;
			}
		}
	};

	struct BenchResult
	{
		std::string   suite;
		std::string   name;
		std::string   detail;
		std::string   unitLabel;
		double        workUnits = 1.0;
		std::uint64_t totalIters = 0;
		std::uint32_t batchIters = 1;
		std::uint32_t samples = 0;
		double        minUs = 0.0;
		double        p50Us = 0.0;
		double        meanUs = 0.0;
		double        p90Us = 0.0;
		double        p95Us = 0.0;
		double        p99Us = 0.0;
		double        maxUs = 0.0;
		double        stddevUs = 0.0;
		double        cyclesPerOp = 0.0;
		double        allocsPerOp = 0.0;
		double        allocBytesPerOp = 0.0;
		std::uint64_t totalAllocs = 0;
		std::uint64_t totalAllocBytes = 0;
		bool          isStartup = false;

		[[nodiscard]] std::string Id() const { return suite + "/" + name; }
	};

	struct PipelineStageSummary
	{
		std::string   workload;
		std::string   stage;
		std::uint32_t calls = 0;
		std::uint32_t totalFrames = 0;
		double        totalUs = 0.0;
		double        meanPerFrameUs = 0.0;
		double        meanPerCallUs = 0.0;
		double        p50CallUs = 0.0;
		double        p95CallUs = 0.0;
		double        p99CallUs = 0.0;
		double        maxCallUs = 0.0;
		double        pctOfTotal = 0.0;
		std::uint64_t totalAllocs = 0;
		std::uint64_t totalAllocBytes = 0;
		double        allocsPerFrame = 0.0;
		double        allocBytesPerFrame = 0.0;
	};

	struct AblationEntry
	{
		std::string feature;
		double      meanFrameUs = 0.0;
		double      p95FrameUs = 0.0;
		double      p99FrameUs = 0.0;
		double      deltaUs = 0.0;      // baseline - withoutFeature (positive = cost of this feature)
		double      deltaPct = 0.0;
		double      allocsPerFrame = 0.0;
		double      allocBytesPerFrame = 0.0;
	};

	struct BaselinePoint
	{
		double p50Us = 0.0;
		double p99Us = 0.0;
		double allocsPerOp = 0.0;
	};

	struct MemoryFootprint
	{
		std::uint64_t holsteredMmdbBytes = 0;
		std::uint64_t holsteredSoaIndexBytes = 0;
		std::uint64_t holsteredOzzBytes = 0;
		std::uint64_t combatMmdbBytes = 0;
		std::uint64_t combatSoaIndexBytes = 0;
		std::uint64_t combatOzzBytes = 0;
		double        workingSetMb = 0.0;
		double        peakWorkingSetMb = 0.0;
		double        privateBytesMb = 0.0;
	};

	struct BenchMetadata
	{
		std::string     buildConfig = "unknown";
		std::string     compiler = "unknown";
		std::string     cpuBrand = "unknown";
		std::string     gitCommit;
		bool            gitDirty = false;
		std::string     timestampUtc;
		std::string     label;
		bool            allocHooksEnabled = Build::kProfilingAllocHooks;
		double          qpcFreqMHz = 0.0;
		std::uint32_t   holsteredClips = 0;
		std::uint32_t   holsteredFrames = 0;
		std::uint32_t   combatClips = 0;
		std::uint32_t   combatFrames = 0;
		std::uint32_t   skeletonJoints = 0;
		std::uint32_t   drivenBones = 0;
		MemoryFootprint memory{};
	};

	inline std::string DetectCpuBrand()
	{
		int regs[4]{};
		__cpuid(regs, 0x80000000);
		const auto maxExt = static_cast<unsigned>(regs[0]);
		if (maxExt < 0x80000004u) return "x86_64";
		char brand[49]{};
		for (unsigned i = 0; i < 3u; ++i) {
			__cpuid(regs, static_cast<int>(0x80000002u + i));
			std::memcpy(brand + i * 16u, regs, 16u);
		}
		brand[48] = '\0';
		std::string s(brand);
		const auto first = s.find_first_not_of(' ');
		if (first != std::string::npos) s.erase(0, first);
		const auto last = s.find_last_not_of(' ');
		if (last != std::string::npos) s.erase(last + 1);
		return s;
	}

	inline void PopulateProcessMemory(MemoryFootprint& a_mem) noexcept
	{
		PROCESS_MEMORY_COUNTERS_EX pmc{};
		pmc.cb = sizeof(pmc);
		if (::GetProcessMemoryInfo(::GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pmc), sizeof(pmc))) {
			constexpr double kInvMb = 1.0 / (1024.0 * 1024.0);
			a_mem.workingSetMb = static_cast<double>(pmc.WorkingSetSize) * kInvMb;
			a_mem.peakWorkingSetMb = static_cast<double>(pmc.PeakWorkingSetSize) * kInvMb;
			a_mem.privateBytesMb = static_cast<double>(pmc.PrivateUsage) * kInvMb;
		}
	}

	inline bool LoadBaselineJson(
		const std::filesystem::path&                    a_path,
		std::unordered_map<std::string, BaselinePoint>& a_out)
	{
		Telemetry::ScopedAllocIgnore ignoreAlloc{};
		std::ifstream in(a_path);
		if (!in) return false;
		std::ostringstream ss;
		ss << in.rdbuf();
		const std::string text = ss.str();

		// Lightweight scan of benchmark result objects in our own JSON schema:
		// looks for `"id": "..."` followed within the same object by `"p50_us"`, `"p99_us"`, `"allocs_per_op"`.
		std::size_t pos = 0;
		while ((pos = text.find("\"id\":", pos)) != std::string::npos) {
			const auto q1 = text.find('"', pos + 5);
			if (q1 == std::string::npos) break;
			const auto q2 = text.find('"', q1 + 1);
			if (q2 == std::string::npos) break;
			const std::string id = text.substr(q1 + 1, q2 - q1 - 1);

			const auto objEnd = text.find('}', q2);
			if (objEnd == std::string::npos) break;
			const std::string_view slice(text.data() + q2, objEnd - q2);

			auto extractDouble = [&](std::string_view a_key, double& a_val) noexcept -> bool {
				const auto k = slice.find(a_key);
				if (k == std::string_view::npos) return false;
				std::size_t p = k + a_key.size();
				while (p < slice.size() && (slice[p] == ' ' || slice[p] == ':')) ++p;
				char* endPtr = nullptr;
				a_val = std::strtod(slice.data() + p, &endPtr);
				return endPtr != (slice.data() + p);
			};

			BaselinePoint bp{};
			if (extractDouble("\"p50_us\"", bp.p50Us)) {
				(void)extractDouble("\"p99_us\"", bp.p99Us);
				(void)extractDouble("\"allocs_per_op\"", bp.allocsPerOp);
				a_out[id] = bp;
			}
			pos = objEnd + 1;
		}
		return !a_out.empty();
	}

	class BenchRunner
	{
	public:
		explicit BenchRunner(BenchOptions a_opts) :
			_opts(std::move(a_opts))
		{
			_opts.ApplyModeDefaults();
			if (!_opts.baselineJsonPath.empty()) {
				_hasBaseline = LoadBaselineJson(_opts.baselineJsonPath, _baseline);
			}
		}

		[[nodiscard]] const BenchOptions& Options() const noexcept { return _opts; }
		[[nodiscard]] BenchMetadata& Metadata() noexcept { return _meta; }
		[[nodiscard]] const BenchMetadata& Metadata() const noexcept { return _meta; }
		[[nodiscard]] std::size_t RegressionCount() const noexcept { return _regressions.size(); }
		[[nodiscard]] bool HasRegressions() const noexcept { return !_regressions.empty(); }

		[[nodiscard]] bool ShouldRunSuite(std::string_view a_suite) const
		{
			if (_opts.suites.empty()) return true;
			const std::string needle = detail::ToLower(a_suite);
			for (const auto& s : _opts.suites) {
				if (detail::ToLower(s) == needle) return true;
			}
			return false;
		}

		[[nodiscard]] bool ShouldRunCase(std::string_view a_suite, std::string_view a_name) const
		{
			if (!ShouldRunSuite(a_suite)) return false;
			if (_opts.filter.empty()) return true;
			const std::string id = detail::ToLower(std::string(a_suite) + "/" + std::string(a_name));
			return id.find(detail::ToLower(_opts.filter)) != std::string::npos;
		}

		void BeginSuite(std::string_view a_suite, std::string_view a_title)
		{
			if (!ShouldRunSuite(a_suite)) return;
			if (_opts.listOnly) {
				std::printf("\n[Suite] %.*s — %.*s\n",
					static_cast<int>(a_suite.size()), a_suite.data(),
					static_cast<int>(a_title.size()), a_title.data());
				return;
			}
			std::printf("\n========================================================================================================================\n");
			std::printf("  SUITE: %.*s  (%.*s)\n",
				static_cast<int>(a_suite.size()), a_suite.data(),
				static_cast<int>(a_title.size()), a_title.data());
			std::printf("========================================================================================================================\n");
			if (_hasBaseline) {
				std::printf("  %-46s %9s %9s %9s %9s %8s %8s %11s  %s\n",
					"Benchmark", "p50 (us)", "mean (us)", "p95 (us)", "p99 (us)", "Alloc/op", "Budget%", "vs Base", "Notes");
			} else {
				std::printf("  %-46s %9s %9s %9s %9s %9s %8s %8s  %s\n",
					"Benchmark", "p50 (us)", "mean (us)", "p95 (us)", "p99 (us)", "max (us)", "Alloc/op", "Budget%", "Notes");
			}
			std::printf("  ----------------------------------------------------------------------------------------------------------------------\n");
		}

		// Adaptive batched timing + exact per-op heap allocation measurement.
		template <typename Fn>
		void Measure(
			std::string_view a_suite,
			std::string_view a_name,
			Fn&&             a_fn,
			double           a_workUnits = 1.0,
			std::string_view a_unitLabel = {},
			std::string_view a_detail = {},
			bool             a_isStartup = false)
		{
			if (!ShouldRunCase(a_suite, a_name)) return;
			if (_opts.listOnly) {
				std::printf("  - %.*s/%.*s\n",
					static_cast<int>(a_suite.size()), a_suite.data(),
					static_cast<int>(a_name.size()), a_name.data());
				return;
			}

			const double usPerTick = 1.0e6 / detail::QpcFreqHz();

			// 1. Calibration: find batchIters so one batch runs >= minBatchUs.
			a_fn();
			std::uint32_t batchIters = 1;
			for (;;) {
				const auto t0 = detail::NowQpc();
				for (std::uint32_t i = 0; i < batchIters; ++i) {
					a_fn();
				}
				const auto t1 = detail::NowQpc();
				const double elapsedUs = static_cast<double>(t1 - t0) * usPerTick;
				if (elapsedUs >= _opts.minBatchUs || batchIters >= 1'000'000u) {
					if (elapsedUs > _opts.minBatchUs * 4.0 && batchIters > 1u) {
						const double scale = _opts.minBatchUs / std::max(elapsedUs, 1.0);
						batchIters = std::max<std::uint32_t>(1u, static_cast<std::uint32_t>(batchIters * scale));
					}
					break;
				}
				if (elapsedUs < 10.0) {
					batchIters = std::min<std::uint32_t>(batchIters * 8u, 1'000'000u);
				} else {
					const double mult = std::clamp((_opts.minBatchUs * 1.15) / elapsedUs, 1.5, 8.0);
					batchIters = std::min<std::uint32_t>(
						std::max<std::uint32_t>(batchIters + 1u, static_cast<std::uint32_t>(batchIters * mult)),
						1'000'000u);
				}
			}

			// 2. Warmup batches.
			for (std::size_t w = 0; w < _opts.warmupBatches; ++w) {
				for (std::uint32_t i = 0; i < batchIters; ++i) {
					a_fn();
				}
			}

			// 3. Measured batches (pre-reserve outside alloc window so harness allocs are never counted).
			std::vector<double> perOpUs;
			perOpUs.reserve(_opts.measuredBatches);
			double totalCycles = 0.0;
			std::uint64_t totalAllocs = 0;
			std::uint64_t totalAllocBytes = 0;
			const double invBatch = 1.0 / static_cast<double>(batchIters);

			for (std::size_t s = 0; s < _opts.measuredBatches; ++s) {
				const auto a0 = Telemetry::CurrentThreadAllocs();
				const auto t0 = detail::NowQpc();
				const auto c0 = detail::NowRdtsc();
				for (std::uint32_t i = 0; i < batchIters; ++i) {
					a_fn();
				}
				const auto c1 = detail::NowRdtsc();
				const auto t1 = detail::NowQpc();
				const auto a1 = Telemetry::CurrentThreadAllocs();

				perOpUs.push_back(static_cast<double>(t1 - t0) * usPerTick * invBatch);
				totalCycles += static_cast<double>(c1 - c0) * invBatch;
				totalAllocs += (a1.allocs >= a0.allocs) ? (a1.allocs - a0.allocs) : 0u;
				totalAllocBytes += (a1.bytes >= a0.bytes) ? (a1.bytes - a0.bytes) : 0u;
			}

			RecordAndPrint(
				a_suite, a_name, a_detail, a_unitLabel, a_workUnits,
				perOpUs, batchIters, totalCycles / static_cast<double>(perOpUs.size()),
				totalAllocs, totalAllocBytes, a_isStartup);
		}

		// Direct per-call timing (batchIters == 1) for macro operations, full frames, and startup loads
		// where individual single-call tail latency (p95 / p99 / max) is meaningful.
		template <typename Fn>
		void MeasurePerCall(
			std::string_view a_suite,
			std::string_view a_name,
			Fn&&             a_fn,
			std::size_t      a_warmupCalls,
			std::size_t      a_measuredCalls,
			double           a_workUnits = 1.0,
			std::string_view a_unitLabel = {},
			std::string_view a_detail = {},
			bool             a_isStartup = false)
		{
			if (!ShouldRunCase(a_suite, a_name)) return;
			if (_opts.listOnly) {
				std::printf("  - %.*s/%.*s\n",
					static_cast<int>(a_suite.size()), a_suite.data(),
					static_cast<int>(a_name.size()), a_name.data());
				return;
			}

			const std::size_t warm = _opts.quick ? std::min<std::size_t>(a_warmupCalls, 2u) : a_warmupCalls;
			const std::size_t meas = _opts.quick
				? std::max<std::size_t>(1u, a_measuredCalls / 3u)
				: (_opts.full ? (a_measuredCalls * 2u) : a_measuredCalls);

			for (std::size_t w = 0; w < warm; ++w) {
				a_fn();
			}

			const double usPerTick = 1.0e6 / detail::QpcFreqHz();
			std::vector<double> samplesUs;
			samplesUs.reserve(meas);
			double totalCycles = 0.0;
			std::uint64_t totalAllocs = 0;
			std::uint64_t totalAllocBytes = 0;

			for (std::size_t s = 0; s < meas; ++s) {
				const auto a0 = Telemetry::CurrentThreadAllocs();
				const auto t0 = detail::NowQpc();
				const auto c0 = detail::NowRdtsc();
				a_fn();
				const auto c1 = detail::NowRdtsc();
				const auto t1 = detail::NowQpc();
				const auto a1 = Telemetry::CurrentThreadAllocs();

				samplesUs.push_back(static_cast<double>(t1 - t0) * usPerTick);
				totalCycles += static_cast<double>(c1 - c0);
				totalAllocs += (a1.allocs >= a0.allocs) ? (a1.allocs - a0.allocs) : 0u;
				totalAllocBytes += (a1.bytes >= a0.bytes) ? (a1.bytes - a0.bytes) : 0u;
			}

			RecordAndPrint(
				a_suite, a_name, a_detail, a_unitLabel, a_workUnits,
				samplesUs, 1u, totalCycles / static_cast<double>(samplesUs.size()),
				totalAllocs, totalAllocBytes, a_isStartup);
		}

		void AddPipelineStages(std::vector<PipelineStageSummary> a_stages)
		{
			for (auto& s : a_stages) {
				_pipelineStages.push_back(std::move(s));
			}
		}

		void AddAblationEntries(std::vector<AblationEntry> a_entries)
		{
			for (auto& e : a_entries) {
				_ablation.push_back(std::move(e));
			}
		}

		void PrintSummaryLeaderboard(std::size_t a_topN = 15) const
		{
			if (_opts.listOnly || _results.empty()) return;

			std::vector<const BenchResult*> perFrame;
			std::vector<const BenchResult*> allocating;
			for (const auto& r : _results) {
				if (!r.isStartup) {
					perFrame.push_back(&r);
					if (r.allocsPerOp > 0.005) {
						allocating.push_back(&r);
					}
				}
			}
			std::sort(perFrame.begin(), perFrame.end(), [](const BenchResult* a, const BenchResult* b) {
				return a->p50Us > b->p50Us;
			});

			std::printf("\n========================================================================================================================\n");
			std::printf("  TOP %zu PER-FRAME HOTSPOTS (by p50 latency, budget = %.0f us = %.2f ms)\n",
				std::min(a_topN, perFrame.size()), _opts.budgetUs, _opts.budgetUs / 1000.0);
			std::printf("========================================================================================================================\n");
			std::printf("  %-4s %-52s %10s %10s %10s %9s %8s  %s\n",
				"#", "Suite / Benchmark", "p50 (us)", "p95 (us)", "p99 (us)", "Alloc/op", "Budget%", "Status");
			std::printf("  ----------------------------------------------------------------------------------------------------------------------\n");
			const std::size_t n = std::min(a_topN, perFrame.size());
			for (std::size_t i = 0; i < n; ++i) {
				const auto* r = perFrame[i];
				const double pct = (r->p50Us / _opts.budgetUs) * 100.0;
				const char* status = pct >= 35.0 ? "HOT" : (pct >= 15.0 ? "WARN" : "OK");
				std::printf("  %-4zu %-52s %10.3f %10.3f %10.3f %9.2f %7.1f%%  %s\n",
					i + 1, r->Id().c_str(), r->p50Us, r->p95Us, r->p99Us, r->allocsPerOp, pct, status);
			}

			if (!allocating.empty()) {
				std::sort(allocating.begin(), allocating.end(), [](const BenchResult* a, const BenchResult* b) {
					return a->allocsPerOp > b->allocsPerOp;
				});
				std::printf("\n  [AllocAudit] %zu per-frame benchmark(s) performed heap allocations:\n", allocating.size());
				for (const auto* r : allocating) {
					std::printf("    ! %-52s  %.2f allocs/op  (%.0f B/op)\n",
						r->Id().c_str(), r->allocsPerOp, r->allocBytesPerOp);
				}
			} else if (_meta.allocHooksEnabled) {
				std::printf("\n  [AllocAudit] CLEAN — 0 heap allocations across all %zu per-frame benchmarks!\n", perFrame.size());
			}

			if (_hasBaseline) {
				std::printf("\n  [BaselineDiff] Faster (>=%.1f%%): %zu | Slower/Regressed: %zu | Unchanged: %zu\n",
					_opts.regressionThresholdPct, _fasterCount, _regressions.size(), _sameCount);
				for (const auto& reg : _regressions) {
					std::printf("    ! REGRESSION: %s\n", reg.c_str());
				}
			}
		}

		bool WriteJson(const std::filesystem::path& a_path) const
		{
			Telemetry::ScopedAllocIgnore ignoreAlloc{};
			if (a_path.has_parent_path()) {
				std::error_code ec;
				std::filesystem::create_directories(a_path.parent_path(), ec);
			}
			std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
			if (!out) return false;

			out << "{\n";
			out << "  \"schema_version\": 2,\n";
			out << "  \"kind\": \"offline_perf_bench\",\n";
			out << "  \"budget_us\": " << std::fixed << std::setprecision(2) << _opts.budgetUs << ",\n";
			out << "  \"metadata\": {\n";
			out << "    \"build_config\": \"" << detail::EscapeJson(_meta.buildConfig) << "\",\n";
			out << "    \"compiler\": \"" << detail::EscapeJson(_meta.compiler) << "\",\n";
			out << "    \"cpu_brand\": \"" << detail::EscapeJson(_meta.cpuBrand) << "\",\n";
			out << "    \"git_commit\": \"" << detail::EscapeJson(_meta.gitCommit) << "\",\n";
			out << "    \"git_dirty\": " << (_meta.gitDirty ? "true" : "false") << ",\n";
			out << "    \"timestamp_utc\": \"" << detail::EscapeJson(_meta.timestampUtc) << "\",\n";
			out << "    \"label\": \"" << detail::EscapeJson(_meta.label) << "\",\n";
			out << "    \"alloc_hooks\": " << (_meta.allocHooksEnabled ? "true" : "false") << ",\n";
			out << "    \"qpc_freq_mhz\": " << std::setprecision(3) << _meta.qpcFreqMHz << ",\n";
			out << "    \"holstered_clips\": " << _meta.holsteredClips << ",\n";
			out << "    \"holstered_frames\": " << _meta.holsteredFrames << ",\n";
			out << "    \"combat_clips\": " << _meta.combatClips << ",\n";
			out << "    \"combat_frames\": " << _meta.combatFrames << ",\n";
			out << "    \"skeleton_joints\": " << _meta.skeletonJoints << ",\n";
			out << "    \"driven_bones\": " << _meta.drivenBones << ",\n";
			out << "    \"memory\": {\n";
			out << "      \"holstered_mmdb_bytes\": " << _meta.memory.holsteredMmdbBytes << ",\n";
			out << "      \"holstered_soa_index_bytes\": " << _meta.memory.holsteredSoaIndexBytes << ",\n";
			out << "      \"holstered_ozz_bytes\": " << _meta.memory.holsteredOzzBytes << ",\n";
			out << "      \"combat_mmdb_bytes\": " << _meta.memory.combatMmdbBytes << ",\n";
			out << "      \"combat_soa_index_bytes\": " << _meta.memory.combatSoaIndexBytes << ",\n";
			out << "      \"combat_ozz_bytes\": " << _meta.memory.combatOzzBytes << ",\n";
			out << "      \"working_set_mb\": " << std::setprecision(2) << _meta.memory.workingSetMb << ",\n";
			out << "      \"peak_working_set_mb\": " << _meta.memory.peakWorkingSetMb << ",\n";
			out << "      \"private_bytes_mb\": " << _meta.memory.privateBytesMb << "\n";
			out << "    }\n";
			out << "  },\n";

			out << "  \"benchmarks\": [\n";
			for (std::size_t i = 0; i < _results.size(); ++i) {
				const auto& r = _results[i];
				const double opsPerSec = (r.p50Us > 1e-9) ? (1.0e6 / r.p50Us) : 0.0;
				const double nsPerUnit = (r.workUnits > 0.0) ? ((r.p50Us * 1000.0) / r.workUnits) : 0.0;
				const double budgetPct = r.isStartup ? 0.0 : ((r.p50Us / _opts.budgetUs) * 100.0);
				out << "    {"
				    << "\"id\": \"" << detail::EscapeJson(r.Id()) << "\", "
				    << "\"suite\": \"" << detail::EscapeJson(r.suite) << "\", "
				    << "\"name\": \"" << detail::EscapeJson(r.name) << "\", "
				    << "\"is_startup\": " << (r.isStartup ? "true" : "false") << ", "
				    << "\"samples\": " << r.samples << ", "
				    << "\"batch_iters\": " << r.batchIters << ", "
				    << "\"total_iters\": " << r.totalIters << ", "
				    << "\"work_units\": " << std::setprecision(2) << r.workUnits << ", "
				    << "\"unit_label\": \"" << detail::EscapeJson(r.unitLabel) << "\", "
				    << "\"min_us\": " << std::setprecision(4) << r.minUs << ", "
				    << "\"p50_us\": " << r.p50Us << ", "
				    << "\"mean_us\": " << r.meanUs << ", "
				    << "\"p90_us\": " << r.p90Us << ", "
				    << "\"p95_us\": " << r.p95Us << ", "
				    << "\"p99_us\": " << r.p99Us << ", "
				    << "\"max_us\": " << r.maxUs << ", "
				    << "\"stddev_us\": " << r.stddevUs << ", "
				    << "\"cycles_per_op\": " << std::setprecision(1) << r.cyclesPerOp << ", "
				    << "\"allocs_per_op\": " << std::setprecision(4) << r.allocsPerOp << ", "
				    << "\"alloc_bytes_per_op\": " << std::setprecision(2) << r.allocBytesPerOp << ", "
				    << "\"total_allocs\": " << r.totalAllocs << ", "
				    << "\"total_alloc_bytes\": " << r.totalAllocBytes << ", "
				    << "\"ops_per_sec\": " << std::setprecision(1) << opsPerSec << ", "
				    << "\"ns_per_unit\": " << std::setprecision(3) << nsPerUnit << ", "
				    << "\"budget_pct\": " << std::setprecision(2) << budgetPct << ", "
				    << "\"detail\": \"" << detail::EscapeJson(r.detail) << "\""
				    << "}" << (i + 1 < _results.size() ? "," : "") << "\n";
			}
			out << "  ],\n";

			out << "  \"pipeline_stages\": [\n";
			for (std::size_t i = 0; i < _pipelineStages.size(); ++i) {
				const auto& s = _pipelineStages[i];
				out << "    {"
				    << "\"workload\": \"" << detail::EscapeJson(s.workload) << "\", "
				    << "\"stage\": \"" << detail::EscapeJson(s.stage) << "\", "
				    << "\"calls\": " << s.calls << ", "
				    << "\"total_frames\": " << s.totalFrames << ", "
				    << "\"total_us\": " << std::setprecision(2) << s.totalUs << ", "
				    << "\"mean_per_frame_us\": " << std::setprecision(4) << s.meanPerFrameUs << ", "
				    << "\"mean_per_call_us\": " << s.meanPerCallUs << ", "
				    << "\"p50_call_us\": " << s.p50CallUs << ", "
				    << "\"p95_call_us\": " << s.p95CallUs << ", "
				    << "\"p99_call_us\": " << s.p99CallUs << ", "
				    << "\"max_call_us\": " << s.maxCallUs << ", "
				    << "\"pct_of_total\": " << std::setprecision(2) << s.pctOfTotal << ", "
				    << "\"total_allocs\": " << s.totalAllocs << ", "
				    << "\"total_alloc_bytes\": " << s.totalAllocBytes << ", "
				    << "\"allocs_per_frame\": " << std::setprecision(4) << s.allocsPerFrame << ", "
				    << "\"alloc_bytes_per_frame\": " << std::setprecision(2) << s.allocBytesPerFrame
				    << "}" << (i + 1 < _pipelineStages.size() ? "," : "") << "\n";
			}
			out << "  ],\n";

			out << "  \"ablation\": [\n";
			for (std::size_t i = 0; i < _ablation.size(); ++i) {
				const auto& a = _ablation[i];
				out << "    {"
				    << "\"feature\": \"" << detail::EscapeJson(a.feature) << "\", "
				    << "\"mean_frame_us\": " << std::setprecision(4) << a.meanFrameUs << ", "
				    << "\"p95_frame_us\": " << a.p95FrameUs << ", "
				    << "\"p99_frame_us\": " << a.p99FrameUs << ", "
				    << "\"delta_us\": " << a.deltaUs << ", "
				    << "\"delta_pct\": " << std::setprecision(2) << a.deltaPct << ", "
				    << "\"allocs_per_frame\": " << std::setprecision(4) << a.allocsPerFrame << ", "
				    << "\"alloc_bytes_per_frame\": " << std::setprecision(2) << a.allocBytesPerFrame
				    << "}" << (i + 1 < _ablation.size() ? "," : "") << "\n";
			}
			out << "  ]\n";
			out << "}\n";
			return out.good();
		}

		bool WriteCsv(const std::filesystem::path& a_path) const
		{
			Telemetry::ScopedAllocIgnore ignoreAlloc{};
			if (a_path.has_parent_path()) {
				std::error_code ec;
				std::filesystem::create_directories(a_path.parent_path(), ec);
			}
			std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
			if (!out) return false;
			out << "suite,name,is_startup,samples,batch_iters,work_units,unit_label,"
			       "min_us,p50_us,mean_us,p90_us,p95_us,p99_us,max_us,stddev_us,cycles_per_op,"
			       "allocs_per_op,alloc_bytes_per_op,budget_pct,detail\n";
			for (const auto& r : _results) {
				const double budgetPct = r.isStartup ? 0.0 : ((r.p50Us / _opts.budgetUs) * 100.0);
				out << r.suite << ',' << r.name << ',' << (r.isStartup ? 1 : 0) << ','
				    << r.samples << ',' << r.batchIters << ','
				    << std::fixed << std::setprecision(2) << r.workUnits << ',' << r.unitLabel << ','
				    << std::setprecision(4)
				    << r.minUs << ',' << r.p50Us << ',' << r.meanUs << ','
				    << r.p90Us << ',' << r.p95Us << ',' << r.p99Us << ','
				    << r.maxUs << ',' << r.stddevUs << ','
				    << std::setprecision(1) << r.cyclesPerOp << ','
				    << std::setprecision(4) << r.allocsPerOp << ','
				    << std::setprecision(2) << r.allocBytesPerOp << ','
				    << budgetPct << ",\"" << r.detail << "\"\n";
			}
			return out.good();
		}

		[[nodiscard]] const std::vector<BenchResult>& Results() const noexcept { return _results; }

	private:
		void RecordAndPrint(
			std::string_view     a_suite,
			std::string_view     a_name,
			std::string_view     a_detail,
			std::string_view     a_unitLabel,
			double               a_workUnits,
			std::vector<double>& a_samplesUs,
			std::uint32_t        a_batchIters,
			double               a_cyclesPerOp,
			std::uint64_t        a_totalAllocs,
			std::uint64_t        a_totalAllocBytes,
			bool                 a_isStartup)
		{
			std::sort(a_samplesUs.begin(), a_samplesUs.end());
			double sum = 0.0;
			for (double v : a_samplesUs) sum += v;
			const double mean = sum / static_cast<double>(a_samplesUs.size());
			double varSum = 0.0;
			for (double v : a_samplesUs) {
				const double d = v - mean;
				varSum += d * d;
			}
			const double stddev = std::sqrt(varSum / static_cast<double>(a_samplesUs.size()));

			BenchResult r{};
			r.suite = std::string(a_suite);
			r.name = std::string(a_name);
			r.detail = std::string(a_detail);
			r.unitLabel = std::string(a_unitLabel);
			r.workUnits = a_workUnits;
			r.samples = static_cast<std::uint32_t>(a_samplesUs.size());
			r.batchIters = a_batchIters;
			r.totalIters = static_cast<std::uint64_t>(a_samplesUs.size()) * static_cast<std::uint64_t>(a_batchIters);
			r.minUs = a_samplesUs.front();
			r.p50Us = detail::Percentile(a_samplesUs, 0.50);
			r.meanUs = mean;
			r.p90Us = detail::Percentile(a_samplesUs, 0.90);
			r.p95Us = detail::Percentile(a_samplesUs, 0.95);
			r.p99Us = detail::Percentile(a_samplesUs, 0.99);
			r.maxUs = a_samplesUs.back();
			r.stddevUs = stddev;
			r.cyclesPerOp = a_cyclesPerOp;
			r.totalAllocs = a_totalAllocs;
			r.totalAllocBytes = a_totalAllocBytes;
			const double denom = static_cast<double>(std::max<std::uint64_t>(1u, r.totalIters));
			r.allocsPerOp = static_cast<double>(a_totalAllocs) / denom;
			r.allocBytesPerOp = static_cast<double>(a_totalAllocBytes) / denom;
			r.isStartup = a_isStartup;

			char budgetBuf[16]{};
			if (r.isStartup) {
				std::snprintf(budgetBuf, sizeof(budgetBuf), "startup");
			} else {
				const double pct = (r.p50Us / _opts.budgetUs) * 100.0;
				std::snprintf(budgetBuf, sizeof(budgetBuf), "%6.2f%%", pct);
			}

			char allocBuf[16]{};
			if (r.allocsPerOp > 0.005) {
				std::snprintf(allocBuf, sizeof(allocBuf), "%7.2f", r.allocsPerOp);
			} else {
				std::snprintf(allocBuf, sizeof(allocBuf), "      0");
			}

			std::string note = r.detail;
			if (!r.unitLabel.empty() && r.workUnits > 1.0) {
				char unitBuf[64]{};
				const double nsPerUnit = (r.p50Us * 1000.0) / r.workUnits;
				std::snprintf(unitBuf, sizeof(unitBuf), "%.1f ns/%s", nsPerUnit, r.unitLabel.c_str());
				if (!note.empty()) note += " | ";
				note += unitBuf;
			}
			if (r.allocBytesPerOp >= 1.0) {
				char bBuf[32]{};
				std::snprintf(bBuf, sizeof(bBuf), "%.0f B/op", r.allocBytesPerOp);
				if (!note.empty()) note += " | ";
				note += bBuf;
			}

			if (_hasBaseline) {
				char diffBuf[24]{};
				const auto it = _baseline.find(r.Id());
				if (it != _baseline.end() && it->second.p50Us > 1e-6) {
					const double deltaUs = r.p50Us - it->second.p50Us;
					const double pct = (deltaUs / it->second.p50Us) * 100.0;
					const double dAlloc = r.allocsPerOp - it->second.allocsPerOp;
					const bool meaningful = (std::abs(deltaUs) >= 0.05) || (std::abs(dAlloc) >= 0.05);
					if (meaningful && (pct <= -_opts.regressionThresholdPct || dAlloc <= -0.5)) {
						++_fasterCount;
						std::snprintf(diffBuf, sizeof(diffBuf), "-%+6.1f%%", pct);
					} else if (meaningful && (pct >= _opts.regressionThresholdPct || dAlloc >= 0.5)) {
						char regMsg[200]{};
						std::snprintf(regMsg, sizeof(regMsg), "%s: %.3f -> %.3f us (%+.1f%%), allocs %.2f -> %.2f",
							r.Id().c_str(), it->second.p50Us, r.p50Us, pct, it->second.allocsPerOp, r.allocsPerOp);
						_regressions.emplace_back(regMsg);
						std::snprintf(diffBuf, sizeof(diffBuf), "+%+6.1f%%", pct);
					} else {
						++_sameCount;
						std::snprintf(diffBuf, sizeof(diffBuf), "~%+6.1f%%", pct);
					}
				} else {
					std::snprintf(diffBuf, sizeof(diffBuf), "    new");
				}
				std::printf("  %-46s %9.3f %9.3f %9.3f %9.3f %8s %8s %11s  %s\n",
					r.name.c_str(), r.p50Us, r.meanUs, r.p95Us, r.p99Us, allocBuf, budgetBuf, diffBuf, note.c_str());
			} else {
				std::printf("  %-46s %9.3f %9.3f %9.3f %9.3f %9.3f %8s %8s  %s\n",
					r.name.c_str(), r.p50Us, r.meanUs, r.p95Us, r.p99Us, r.maxUs, allocBuf, budgetBuf, note.c_str());
			}

			_results.push_back(std::move(r));
		}

		BenchOptions                                    _opts;
		BenchMetadata                                   _meta;
		bool                                            _hasBaseline = false;
		std::unordered_map<std::string, BaselinePoint>  _baseline;
		std::size_t                                     _fasterCount = 0;
		std::size_t                                     _sameCount = 0;
		std::vector<std::string>                        _regressions;
		std::vector<BenchResult>                        _results;
		std::vector<PipelineStageSummary>               _pipelineStages;
		std::vector<AblationEntry>                      _ablation;
	};
}
