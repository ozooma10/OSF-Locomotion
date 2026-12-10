#pragma once

// Engine-free high-resolution statistical micro/macro benchmark harness for OSF Locomotion.
// Uses Windows QPC + RDTSC with compiler barriers, adaptive batching, percentile reporting,
// frame-budget accounting, inline baseline diffing, and JSON/CSV export.

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>
#include <intrin.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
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
		bool                     quick = false;
		bool                     full = false;
		bool                     includeFullStartup = false;
		bool                     listOnly = false;
		bool                     pinCore = true;
		std::vector<std::string> suites;
		std::string              filter;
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
	};

	struct AblationEntry
	{
		std::string feature;
		double      meanFrameUs = 0.0;
		double      p95FrameUs = 0.0;
		double      p99FrameUs = 0.0;
		double      deltaUs = 0.0;      // baseline - withoutFeature (positive = cost of this feature)
		double      deltaPct = 0.0;
	};

	struct BaselinePoint
	{
		double p50Us = 0.0;
		double p99Us = 0.0;
	};

	struct BenchMetadata
	{
		std::string   buildConfig = "unknown";
		std::string   compiler = "unknown";
		std::string   cpuBrand = "unknown";
		double        qpcFreqMHz = 0.0;
		std::uint32_t holsteredClips = 0;
		std::uint32_t holsteredFrames = 0;
		std::uint32_t combatClips = 0;
		std::uint32_t combatFrames = 0;
		std::uint32_t skeletonJoints = 0;
		std::uint32_t drivenBones = 0;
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

	inline bool LoadBaselineJson(
		const std::filesystem::path&                      a_path,
		std::unordered_map<std::string, BaselinePoint>&   a_out)
	{
		std::ifstream in(a_path);
		if (!in) return false;
		std::ostringstream ss;
		ss << in.rdbuf();
		const std::string text = ss.str();

		// Lightweight scan of benchmark result objects in our own JSON schema:
		// looks for `"id": "..."` followed within the same object by `"p50_us": <num>` and `"p99_us": <num>`.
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
			std::printf("\n================================================================================================================\n");
			std::printf("  SUITE: %.*s  (%.*s)\n",
				static_cast<int>(a_suite.size()), a_suite.data(),
				static_cast<int>(a_title.size()), a_title.data());
			std::printf("================================================================================================================\n");
			if (_hasBaseline) {
				std::printf("  %-48s %9s %9s %9s %9s %8s %11s  %s\n",
					"Benchmark", "p50 (us)", "mean (us)", "p95 (us)", "p99 (us)", "Budget%", "vs Base", "Notes");
			} else {
				std::printf("  %-48s %9s %9s %9s %9s %9s %8s  %s\n",
					"Benchmark", "p50 (us)", "mean (us)", "p95 (us)", "p99 (us)", "max (us)", "Budget%", "Notes");
			}
			std::printf("  --------------------------------------------------------------------------------------------------------------\n");
		}

		// Adaptive batched timing for sub-microsecond to multi-hundred-microsecond kernels.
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

			// 3. Measured batches.
			std::vector<double> perOpUs;
			perOpUs.reserve(_opts.measuredBatches);
			double totalCycles = 0.0;
			const double invBatch = 1.0 / static_cast<double>(batchIters);

			for (std::size_t s = 0; s < _opts.measuredBatches; ++s) {
				const auto t0 = detail::NowQpc();
				const auto c0 = detail::NowRdtsc();
				for (std::uint32_t i = 0; i < batchIters; ++i) {
					a_fn();
				}
				const auto c1 = detail::NowRdtsc();
				const auto t1 = detail::NowQpc();
				perOpUs.push_back(static_cast<double>(t1 - t0) * usPerTick * invBatch);
				totalCycles += static_cast<double>(c1 - c0) * invBatch;
			}

			RecordAndPrint(
				a_suite, a_name, a_detail, a_unitLabel, a_workUnits,
				perOpUs, batchIters, totalCycles / static_cast<double>(perOpUs.size()), a_isStartup);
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

			for (std::size_t s = 0; s < meas; ++s) {
				const auto t0 = detail::NowQpc();
				const auto c0 = detail::NowRdtsc();
				a_fn();
				const auto c1 = detail::NowRdtsc();
				const auto t1 = detail::NowQpc();
				samplesUs.push_back(static_cast<double>(t1 - t0) * usPerTick);
				totalCycles += static_cast<double>(c1 - c0);
			}

			RecordAndPrint(
				a_suite, a_name, a_detail, a_unitLabel, a_workUnits,
				samplesUs, 1u, totalCycles / static_cast<double>(samplesUs.size()), a_isStartup);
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
			for (const auto& r : _results) {
				if (!r.isStartup) perFrame.push_back(&r);
			}
			std::sort(perFrame.begin(), perFrame.end(), [](const BenchResult* a, const BenchResult* b) {
				return a->p50Us > b->p50Us;
			});

			std::printf("\n================================================================================================================\n");
			std::printf("  TOP %zu PER-FRAME HOTSPOTS (by p50 latency, budget = %.0f us = 0.30 ms)\n",
				std::min(a_topN, perFrame.size()), _opts.budgetUs);
			std::printf("================================================================================================================\n");
			std::printf("  %-4s %-56s %10s %10s %10s %9s  %s\n",
				"#", "Suite / Benchmark", "p50 (us)", "p95 (us)", "p99 (us)", "Budget%", "Status");
			std::printf("  ------------------------------------------------------------------------------------------------------------------\n");
			const std::size_t n = std::min(a_topN, perFrame.size());
			for (std::size_t i = 0; i < n; ++i) {
				const auto* r = perFrame[i];
				const double pct = (r->p50Us / _opts.budgetUs) * 100.0;
				const char* status = pct >= 35.0 ? "HOT" : (pct >= 15.0 ? "WARN" : "OK");
				std::printf("  %-4zu %-56s %10.3f %10.3f %10.3f %8.1f%%  %s\n",
					i + 1, r->Id().c_str(), r->p50Us, r->p95Us, r->p99Us, pct, status);
			}
		}

		bool WriteJson(const std::filesystem::path& a_path) const
		{
			if (a_path.has_parent_path()) {
				std::error_code ec;
				std::filesystem::create_directories(a_path.parent_path(), ec);
			}
			std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
			if (!out) return false;

			out << "{\n";
			out << "  \"schema_version\": 1,\n";
			out << "  \"budget_us\": " << std::fixed << std::setprecision(2) << _opts.budgetUs << ",\n";
			out << "  \"metadata\": {\n";
			out << "    \"build_config\": \"" << detail::EscapeJson(_meta.buildConfig) << "\",\n";
			out << "    \"compiler\": \"" << detail::EscapeJson(_meta.compiler) << "\",\n";
			out << "    \"cpu_brand\": \"" << detail::EscapeJson(_meta.cpuBrand) << "\",\n";
			out << "    \"qpc_freq_mhz\": " << std::setprecision(3) << _meta.qpcFreqMHz << ",\n";
			out << "    \"holstered_clips\": " << _meta.holsteredClips << ",\n";
			out << "    \"holstered_frames\": " << _meta.holsteredFrames << ",\n";
			out << "    \"combat_clips\": " << _meta.combatClips << ",\n";
			out << "    \"combat_frames\": " << _meta.combatFrames << ",\n";
			out << "    \"skeleton_joints\": " << _meta.skeletonJoints << ",\n";
			out << "    \"driven_bones\": " << _meta.drivenBones << "\n";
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
				    << "\"ops_per_sec\": " << opsPerSec << ", "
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
				    << "\"pct_of_total\": " << std::setprecision(2) << s.pctOfTotal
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
				    << "\"delta_pct\": " << std::setprecision(2) << a.deltaPct
				    << "}" << (i + 1 < _ablation.size() ? "," : "") << "\n";
			}
			out << "  ]\n";
			out << "}\n";
			return out.good();
		}

		bool WriteCsv(const std::filesystem::path& a_path) const
		{
			if (a_path.has_parent_path()) {
				std::error_code ec;
				std::filesystem::create_directories(a_path.parent_path(), ec);
			}
			std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
			if (!out) return false;
			out << "suite,name,is_startup,samples,batch_iters,work_units,unit_label,"
			       "min_us,p50_us,mean_us,p90_us,p95_us,p99_us,max_us,stddev_us,cycles_per_op,budget_pct,detail\n";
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
				    << std::setprecision(2) << budgetPct << ",\"" << r.detail << "\"\n";
			}
			return out.good();
		}

		[[nodiscard]] const std::vector<BenchResult>& Results() const noexcept { return _results; }

	private:
		void RecordAndPrint(
			std::string_view           a_suite,
			std::string_view           a_name,
			std::string_view           a_detail,
			std::string_view           a_unitLabel,
			double                     a_workUnits,
			std::vector<double>&       a_samplesUs,
			std::uint32_t              a_batchIters,
			double                     a_cyclesPerOp,
			bool                       a_isStartup)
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
			r.isStartup = a_isStartup;

			char budgetBuf[16]{};
			if (r.isStartup) {
				std::snprintf(budgetBuf, sizeof(budgetBuf), "startup");
			} else {
				const double pct = (r.p50Us / _opts.budgetUs) * 100.0;
				std::snprintf(budgetBuf, sizeof(budgetBuf), "%6.2f%%", pct);
			}

			std::string note = r.detail;
			if (!r.unitLabel.empty() && r.workUnits > 1.0) {
				char unitBuf[64]{};
				const double nsPerUnit = (r.p50Us * 1000.0) / r.workUnits;
				std::snprintf(unitBuf, sizeof(unitBuf), "%.1f ns/%s", nsPerUnit, r.unitLabel.c_str());
				if (!note.empty()) note += " | ";
				note += unitBuf;
			}

			if (_hasBaseline) {
				char diffBuf[24]{};
				const auto it = _baseline.find(r.Id());
				if (it != _baseline.end() && it->second.p50Us > 1e-6) {
					const double pct = ((r.p50Us - it->second.p50Us) / it->second.p50Us) * 100.0;
					const char* tag = (pct <= -3.0) ? "-" : ((pct >= 3.0) ? "+" : "~");
					std::snprintf(diffBuf, sizeof(diffBuf), "%s%+6.1f%%", tag, pct);
				} else {
					std::snprintf(diffBuf, sizeof(diffBuf), "    new");
				}
				std::printf("  %-48s %9.3f %9.3f %9.3f %9.3f %8s %11s  %s\n",
					r.name.c_str(), r.p50Us, r.meanUs, r.p95Us, r.p99Us, budgetBuf, diffBuf, note.c_str());
			} else {
				std::printf("  %-48s %9.3f %9.3f %9.3f %9.3f %9.3f %8s  %s\n",
					r.name.c_str(), r.p50Us, r.meanUs, r.p95Us, r.p99Us, r.maxUs, budgetBuf, note.c_str());
			}

			_results.push_back(std::move(r));
		}

		BenchOptions                                    _opts;
		BenchMetadata                                   _meta;
		bool                                            _hasBaseline = false;
		std::unordered_map<std::string, BaselinePoint>  _baseline;
		std::vector<BenchResult>                        _results;
		std::vector<PipelineStageSummary>               _pipelineStages;
		std::vector<AblationEntry>                      _ablation;
	};
}
