#include "BenchFixture.h"
#include "BenchHarness.h"
#include "Suites.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>

namespace
{
	using namespace OSF::Locomotion::Bench;

	std::uint64_t MeasureMmdbCoreBytes(const OSF::Locomotion::Matching::MotionDatabase& db) noexcept
	{
		using namespace OSF::Locomotion::Matching;
		std::uint64_t bytes = 0;
		bytes += db.frames.size() * sizeof(MmdbFrame);
		bytes += db.clips.size() * sizeof(ClipEntry);
		bytes += db.frameClipIndex.size() * sizeof(std::uint16_t);
		bytes += db.frameLocalIndex.size() * sizeof(std::uint16_t);
		bytes += db.frameRemainingYawCcw.size() * sizeof(float);
		bytes += db.frameRemainingStopDistM.size() * sizeof(float);
		bytes += db.frameRootVelXY.size() * sizeof(db.frameRootVelXY[0]);
		return bytes;
	}

	std::uint64_t MeasureMmdbSoaBytes(const OSF::Locomotion::Matching::MotionDatabase& db) noexcept
	{
		using namespace OSF::Locomotion::Matching;
		std::uint64_t bytes = 0;
		bytes += db.soaTrajBlocks.size() * sizeof(SoaTrajBlock4);
		bytes += db.soaDirBlocks.size() * sizeof(SoaDirBlock4);
		bytes += db.soaPoseBlocks.size() * sizeof(SoaPoseBlock4);
		return bytes;
	}

	std::uint64_t MeasureClipLibraryOzzBytes(const OSF::Locomotion::Animation::ClipLibrary& lib) noexcept
	{
		std::uint64_t bytes = 0;
		if (lib.skeleton) {
			bytes += sizeof(ozz::animation::Skeleton);
			bytes += static_cast<std::uint64_t>(lib.skeleton->num_soa_joints()) * sizeof(ozz::math::SoaTransform);
			bytes += static_cast<std::uint64_t>(lib.skeleton->num_joints()) * (sizeof(std::int16_t) + sizeof(const char*));
		}
		for (const auto& anim : lib.animations) {
			if (anim) bytes += anim->size();
		}
		bytes += lib.restPose.size() * sizeof(OSF::Locomotion::Animation::JointTrs);
		return bytes;
	}

	void PrintUsage()
	{
		std::printf(
			"OSF Locomotion — Comprehensive Performance Profiling Bench\n"
			"Usage: osf-locomotion-perf-bench [options]\n\n"
			"Options:\n"
			"  --suite=<list>        Comma-separated suites to run (default: all)\n"
			"                        Suites: startup, math_rig, matching, movement, sampling_blend,\n"
			"                                pose_warping, secondary_motion, foot_ik, airborne_bus, pipeline_e2e\n"
			"  --filter=<substr>     Case-insensitive substring filter on suite/name\n"
			"  --quick               Fast pass (~5s, fewer batches)\n"
			"  --full                Thorough pass (more samples + full 494-GLB startup bench)\n"
			"  --include-startup     Include full 198+296 GLB bank load benchmarks in startup suite\n"
			"  --budget-us=<num>     Frame budget in microseconds (default: 300.0 us = 0.30 ms)\n"
			"  --label=<text>        Optional run label saved in report metadata\n"
			"  --json=<path>         Export structured schema v1 JSON report\n"
			"  --csv=<path>          Export flat CSV report\n"
			"  --baseline=<json>     Compare live results inline against a saved JSON baseline\n"
			"  --threshold=<pct>     Significance/regression threshold percent (default: 5.0)\n"
			"  --fail-on-regression  Exit with non-zero code if any benchmark regresses vs --baseline\n"
			"  --no-pin              Do not pin thread affinity to core 0\n"
			"  --list                List all suites and benchmarks without running\n"
			"  --help, -h            Show this help message\n");
	}

	bool ParseArgs(int argc, char** argv, BenchOptions& out)
	{
		for (int i = 1; i < argc; ++i) {
			const std::string_view arg(argv[i]);
			if (arg == "--help" || arg == "-h") {
				PrintUsage();
				return false;
			}
			if (arg == "--quick") {
				out.quick = true;
			} else if (arg == "--full") {
				out.full = true;
			} else if (arg == "--include-startup") {
				out.includeFullStartup = true;
			} else if (arg == "--fail-on-regression") {
				out.failOnRegression = true;
			} else if (arg == "--list") {
				out.listOnly = true;
			} else if (arg == "--no-pin") {
				out.pinCore = false;
			} else if (arg.starts_with("--suite=")) {
				const std::string_view val = arg.substr(8);
				std::size_t start = 0;
				while (start < val.size()) {
					const auto comma = val.find(',', start);
					const auto tok = (comma == std::string_view::npos)
						? val.substr(start)
						: val.substr(start, comma - start);
					if (!tok.empty()) out.suites.emplace_back(tok);
					if (comma == std::string_view::npos) break;
					start = comma + 1;
				}
			} else if (arg.starts_with("--filter=")) {
				out.filter = std::string(arg.substr(9));
			} else if (arg.starts_with("--label=")) {
				out.label = std::string(arg.substr(8));
			} else if (arg.starts_with("--json=")) {
				out.jsonOutPath = std::string(arg.substr(7));
			} else if (arg.starts_with("--csv=")) {
				out.csvOutPath = std::string(arg.substr(6));
			} else if (arg.starts_with("--baseline=")) {
				out.baselineJsonPath = std::string(arg.substr(11));
			} else if (arg.starts_with("--budget-us=")) {
				const double b = std::atof(std::string(arg.substr(12)).c_str());
				if (b > 1.0) out.budgetUs = b;
			} else if (arg.starts_with("--threshold=")) {
				const double t = std::atof(std::string(arg.substr(12)).c_str());
				if (t > 0.0) out.regressionThresholdPct = t;
			} else {
				std::fprintf(stderr, "Unknown option: %.*s\n\n", static_cast<int>(arg.size()), arg.data());
				PrintUsage();
				return false;
			}
		}
		return true;
	}
}

int main(int argc, char** argv)
{
	BenchOptions opts{};
	if (!ParseArgs(argc, argv, opts)) {
		return 0;
	}

	if (opts.pinCore && !opts.listOnly) {
		::SetThreadAffinityMask(::GetCurrentThread(), 1ull);
		::SetPriorityClass(::GetCurrentProcess(), HIGH_PRIORITY_CLASS);
	}

	BenchRunner runner(opts);

	const bool needsCombatClips =
		runner.ShouldRunSuite("pipeline_e2e") ||
		runner.ShouldRunSuite("startup");

	BenchFixture fx;
	if (!opts.listOnly) {
		std::printf("OSF Locomotion Performance Profiling Bench (Schema v1 — Timing + Allocations + Memory)\n");
		std::printf("Loading real assets (holstered.mmdb, combat.mmdb, GLB clips, .mmlp, .mmao)...\n");
	}
	if (!fx.Load(needsCombatClips)) {
		std::fprintf(stderr, "FATAL: Failed to load benchmark fixture. Run from repo root (assets/gasp_holstered/).\n");
		return 1;
	}

	auto& meta = runner.Metadata();
#ifdef NDEBUG
	meta.buildConfig = "Release/ReleaseDbg (NDEBUG)";
#else
	meta.buildConfig = "DEBUG (UNOPTIMIZED - use `xmake f -m releasedbg` for real profiling!)";
#endif
#if defined(_MSC_VER)
	meta.compiler = "MSVC " + std::to_string(_MSC_VER);
#else
	meta.compiler = "C++23";
#endif
	meta.cpuBrand = DetectCpuBrand();
	meta.qpcFreqMHz = detail::QpcFreqHz() * 1e-6;
	meta.timestampUtc = detail::UtcNowIso();
	meta.label = opts.label;
	meta.gitCommit = detail::RunShortCommand("git rev-parse --short HEAD 2>NUL");
	meta.gitDirty = !detail::RunShortCommand("git status --porcelain 2>NUL").empty();
	meta.holsteredClips = static_cast<std::uint32_t>(fx.holsteredDb.clips.size());
	meta.holsteredFrames = static_cast<std::uint32_t>(fx.holsteredDb.frames.size());
	meta.combatClips = static_cast<std::uint32_t>(fx.combatDb.clips.size());
	meta.combatFrames = static_cast<std::uint32_t>(fx.combatDb.frames.size());
	meta.skeletonJoints = static_cast<std::uint32_t>(fx.numJoints);
	meta.drivenBones = static_cast<std::uint32_t>(fx.drivenOzzIndices.size());

	meta.memory.holsteredMmdbBytes = MeasureMmdbCoreBytes(fx.holsteredDb);
	meta.memory.holsteredSoaIndexBytes = MeasureMmdbSoaBytes(fx.holsteredDb);
	meta.memory.holsteredOzzBytes = MeasureClipLibraryOzzBytes(fx.holsteredClips);
	meta.memory.combatMmdbBytes = MeasureMmdbCoreBytes(fx.combatDb);
	meta.memory.combatSoaIndexBytes = MeasureMmdbSoaBytes(fx.combatDb);
	meta.memory.combatOzzBytes = MeasureClipLibraryOzzBytes(fx.combatClips);
	PopulateProcessMemory(meta.memory);

	if (!opts.listOnly) {
		constexpr double kInvMb = 1.0 / (1024.0 * 1024.0);
		std::printf("  Build    : %s | %s | Git %s%s | AllocHooks=%s\n",
			meta.buildConfig.c_str(), meta.compiler.c_str(),
			meta.gitCommit.empty() ? "?" : meta.gitCommit.c_str(),
			meta.gitDirty ? " (dirty)" : "",
			meta.allocHooksEnabled ? "ON" : "OFF");
		std::printf("  CPU      : %s (QPC %.2f MHz)\n", meta.cpuBrand.c_str(), meta.qpcFreqMHz);
		std::printf("  Assets   : Holstered %u clips / %u frames (mmdb %.1f ms, glbs %.1f ms | %.2f MB mmdb+idx, %.2f MB ozz)\n",
			meta.holsteredClips, meta.holsteredFrames, fx.holsteredMmdbLoadMs, fx.holsteredClipsLoadMs,
			static_cast<double>(meta.memory.holsteredMmdbBytes + meta.memory.holsteredSoaIndexBytes) * kInvMb,
			static_cast<double>(meta.memory.holsteredOzzBytes) * kInvMb);
		std::printf("             Combat    %u clips / %u frames (mmdb %.1f ms, glbs %.1f ms | %.2f MB mmdb+idx, %.2f MB ozz)\n",
			meta.combatClips, meta.combatFrames, fx.combatMmdbLoadMs, fx.combatClipsLoadMs,
			static_cast<double>(meta.memory.combatMmdbBytes + meta.memory.combatSoaIndexBytes) * kInvMb,
			static_cast<double>(meta.memory.combatOzzBytes) * kInvMb);
		std::printf("  Memory   : WorkingSet %.1f MB (Peak %.1f MB) | Private %.1f MB\n",
			meta.memory.workingSetMb, meta.memory.peakWorkingSetMb, meta.memory.privateBytesMb);
		std::printf("  Skeleton : %u ozz joints, %u driven bones (%zu lower+waist, %zu upper), Leans=%s, AimOffset=%s\n",
			meta.skeletonJoints, meta.drivenBones,
			fx.lowerAndWaistOzzIndices.size(), fx.upperOnlyOzzIndices.size(),
			fx.leanLib.IsReady() ? "ready" : "missing",
			fx.aimOffsetLib.IsReady() ? "ready" : "missing");
		std::printf("  Budget   : %.0f us/frame (%.2f ms) | Mode: %s%s%s\n",
			runner.Options().budgetUs, runner.Options().budgetUs / 1000.0,
			opts.quick ? "quick" : (opts.full ? "full" : "standard"),
			meta.label.empty() ? "" : " | Label: ",
			meta.label.empty() ? "" : meta.label.c_str());
#ifndef NDEBUG
		std::printf("\n  [WARNING] Running in DEBUG mode! Switch to `xmake f -m releasedbg` for accurate timings.\n");
#endif
	}

	RunSuiteStartup(runner, fx);
	RunSuiteMathAndRig(runner, fx);
	RunSuiteMatching(runner, fx);
	RunSuiteMovement(runner, fx);
	RunSuiteSamplingAndBlend(runner, fx);
	RunSuitePoseWarping(runner, fx);
	RunSuiteSecondaryMotion(runner, fx);
	RunSuiteFootIK(runner, fx);
	RunSuiteAirborneAndBus(runner, fx);
	RunSuitePipelineE2E(runner, fx);

	PopulateProcessMemory(meta.memory);
	runner.PrintSummaryLeaderboard(15);

	if (!opts.jsonOutPath.empty() && !opts.listOnly) {
		if (runner.WriteJson(opts.jsonOutPath)) {
			std::printf("\n[Export] Wrote JSON report -> %s\n", opts.jsonOutPath.c_str());
		} else {
			std::fprintf(stderr, "\n[Export] ERROR: Failed to write JSON report -> %s\n", opts.jsonOutPath.c_str());
			return 2;
		}
	}
	if (!opts.csvOutPath.empty() && !opts.listOnly) {
		if (runner.WriteCsv(opts.csvOutPath)) {
			std::printf("[Export] Wrote CSV report  -> %s\n", opts.csvOutPath.c_str());
		} else {
			std::fprintf(stderr, "[Export] ERROR: Failed to write CSV report -> %s\n", opts.csvOutPath.c_str());
			return 2;
		}
	}

	if (opts.failOnRegression && runner.HasRegressions()) {
		std::fprintf(stderr, "\n[Gate] FAIL: %zu regression(s) exceeded +/-%.1f%% threshold vs baseline.\n",
			runner.RegressionCount(), opts.regressionThresholdPct);
		return 3;
	}

	return 0;
}
