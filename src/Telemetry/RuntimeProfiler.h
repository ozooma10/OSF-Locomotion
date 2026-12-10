#pragma once

// Lock-free, zero-release-overhead in-game runtime profiler for OSF Locomotion.
// - When OSF_LOCOMOTION_DEV_TELEMETRY == 0 (Distribution Release): compiles to zero instructions.
// - When OSF_LOCOMOTION_DEV_TELEMETRY == 1 (Dev Build): gated on a single relaxed atomic bool
//   (starts/stops automatically with F7 telemetry recording) with lock-free per-stage atomic
//   accumulators and a 2048-sample ring buffer for exact p50 / p95 / p99 / max tail latency.

#include "BuildConfig.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace OSF::Locomotion::Telemetry
{
	enum class PerfStage : std::uint8_t
	{
		// Top-level hooks
		kHookModelNodePlayerTotal = 0,
		kHookModelNodeOrigCompose,
		kHookModelNodeNonPlayerReject,
		kHookInputPerformProcessing,
		kHookDirThirdPersonUpdate,
		kHookDirFilterMovement,
		kHookDirApplyMovement,
		kHookDirCommitMoveDelta,
		kHookDirCharCtrlMove,
		kHookFootstepProcessEvent,

		// Pre-compose engine reads & bus dispatch (TelemetryObserver)
		kComposeGraphVarReads,
		kComposeSpacesuitProbe,
		kComposeCharacterBus,
		kComposeDriverUpdate,
		kComposeTelemetryCapture,

		// LocomotionDriver::PreComposeUpdate internal sub-stages
		kDriverEnsureBound,
		kDriverTrajectoryHistory,
		kDriverAirborneGroundRay,
		kDriverAirborneUpdate,
		kDriverTrajectoryPredict,
		kDriverMotionMatcherSearch,
		kDriverOzzSampleSlots,
		kDriverBlendAndUnpack,
		kDriverInertializerUpdate,
		kDriverPoseHistoryFk,
		kDriverOffsetRootAndOrientWarp,
		kDriverAdditiveLeanAndGaze,
		kDriverGroundedBodyDyn,
		kDriverArmClearance,
		kDriverCorridorTuckRays,
		kDriverCorridorTuckSolve,
		kDriverAerialBodyDyn,
		kDriverTerrainFootRays,
		kDriverFootLockIK,
		kDriverWaistBridgeAndRelease,
		kDriverInertializerRecord,
		kDriverStampDisplayedPose,
		kDriverFootstepDetect,

		kCount
	};

	enum class BootStage : std::uint8_t
	{
		kHolsteredMmdb = 0,
		kHolsteredGlbs,
		kAdditiveTables,
		kCombatMmdb,
		kCombatGlbs,
		kCount
	};

	struct PerfStageMeta
	{
		const char* name;
		const char* group;
	};

	inline constexpr PerfStageMeta kPerfStageMeta[static_cast<std::size_t>(PerfStage::kCount)] = {
		{ "Hook_ModelNode_PlayerTotal",      "hook" },
		{ "Hook_ModelNode_OrigCompose",      "engine" },
		{ "Hook_ModelNode_NonPlayerReject",  "hook" },
		{ "Hook_Input_PerformProcessing",    "hook" },
		{ "Hook_Dir_ThirdPersonUpdate",      "hook" },
		{ "Hook_Dir_FilterMovement",         "hook" },
		{ "Hook_Dir_ApplyMovement",          "hook" },
		{ "Hook_Dir_CommitMoveDelta",        "hook" },
		{ "Hook_Dir_CharCtrlMove",           "hook" },
		{ "Hook_Footstep_ProcessEvent",      "hook" },

		{ "Compose_GraphVarReads",           "compose" },
		{ "Compose_SpacesuitProbe",          "compose" },
		{ "Compose_CharacterBus",            "compose" },
		{ "Compose_DriverUpdate",            "compose" },
		{ "Compose_TelemetryCapture",        "dev_overhead" },

		{ "Driver_EnsureBound",              "driver" },
		{ "Driver_TrajectoryHistory",        "driver" },
		{ "Driver_AirborneGroundRay",        "driver_ray" },
		{ "Driver_AirborneUpdate",           "driver" },
		{ "Driver_TrajectoryPredict",        "driver" },
		{ "Driver_MotionMatcherSearch",      "driver" },
		{ "Driver_OzzSampleSlots",           "driver" },
		{ "Driver_BlendAndUnpack",           "driver" },
		{ "Driver_InertializerUpdate",       "driver" },
		{ "Driver_PoseHistoryFk",            "driver" },
		{ "Driver_OffsetRootAndOrientWarp",  "driver" },
		{ "Driver_AdditiveLeanAndGaze",      "driver" },
		{ "Driver_GroundedBodyDynamics",     "driver" },
		{ "Driver_ArmClearance",             "driver" },
		{ "Driver_CorridorTuckRays",         "driver_ray" },
		{ "Driver_CorridorTuckSolve",        "driver" },
		{ "Driver_AerialBodyDynamics",       "driver" },
		{ "Driver_TerrainFootRays",          "driver_ray" },
		{ "Driver_FootLockIK",               "driver" },
		{ "Driver_WaistBridgeAndRelease",    "driver" },
		{ "Driver_InertializerRecord",       "driver" },
		{ "Driver_StampDisplayedPose",       "driver" },
		{ "Driver_FootstepDetect",           "driver" },
	};

	inline constexpr const char* kBootStageNames[static_cast<std::size_t>(BootStage::kCount)] = {
		"HolsteredMmdb",
		"HolsteredGlbs",
		"AdditiveTables",
		"CombatMmdb",
		"CombatGlbs",
	};

	struct PerfStageStats
	{
		PerfStage     stage = PerfStage::kHookModelNodePlayerTotal;
		const char*   name = "";
		const char*   group = "";
		std::uint64_t calls = 0;
		double        totalUs = 0.0;
		double        meanPerCallUs = 0.0;
		double        meanPerPlayerFrameUs = 0.0;
		double        p50Us = 0.0;
		double        p95Us = 0.0;
		double        p99Us = 0.0;
		double        maxUs = 0.0;
		double        pctOfPlayerTotal = 0.0;
	};

	struct PerfSnapshot
	{
		double                      sessionDurationSec = 0.0;
		std::uint64_t               playerFrames = 0;
		double                      playerMeanTotalUs = 0.0;
		double                      playerP95TotalUs = 0.0;
		double                      playerP99TotalUs = 0.0;
		double                      origComposeMeanUs = 0.0;
		std::array<double, static_cast<std::size_t>(BootStage::kCount)> bootMs{};
		std::vector<PerfStageStats> stages;
	};

	class RuntimeProfiler
	{
	public:
		static constexpr std::size_t kRingSize = 2048u;
		static constexpr std::size_t kRingMask = kRingSize - 1u;
		static_assert((kRingSize & kRingMask) == 0u, "kRingSize must be a power of 2");

		static RuntimeProfiler& GetSingleton() noexcept
		{
			static RuntimeProfiler instance;
			return instance;
		}

		[[nodiscard]] static std::int64_t NowTicks() noexcept
		{
			LARGE_INTEGER t{};
			::QueryPerformanceCounter(&t);
			return t.QuadPart;
		}

		[[nodiscard]] static double UsPerTick() noexcept
		{
			static const double usPerTick = []() noexcept {
				LARGE_INTEGER f{};
				::QueryPerformanceFrequency(&f);
				return f.QuadPart > 0 ? (1.0e6 / static_cast<double>(f.QuadPart)) : 0.1;
			}();
			return usPerTick;
		}

		[[nodiscard]] bool IsActive() const noexcept
		{
			return _active.load(std::memory_order_relaxed);
		}

		void RecordBootMs(BootStage a_stage, double a_ms) noexcept
		{
			const auto idx = static_cast<std::size_t>(a_stage);
			if (idx < _bootMs.size()) {
				_bootMs[idx].store(a_ms, std::memory_order_relaxed);
			}
		}

		[[nodiscard]] double BootMs(BootStage a_stage) const noexcept
		{
			const auto idx = static_cast<std::size_t>(a_stage);
			return idx < _bootMs.size() ? _bootMs[idx].load(std::memory_order_relaxed) : 0.0;
		}

		void StartSession() noexcept
		{
			_active.store(false, std::memory_order_release);
			ResetBuckets();
			_startTicks.store(NowTicks(), std::memory_order_relaxed);
			_active.store(true, std::memory_order_release);
		}

		void RecordTicks(PerfStage a_stage, std::int64_t a_elapsedTicks) noexcept
		{
			if (a_elapsedTicks < 0) a_elapsedTicks = 0;
			const auto idx = static_cast<std::size_t>(a_stage);
			if (idx >= _buckets.size()) return;
			auto& b = _buckets[idx];
			const auto uTicks = static_cast<std::uint64_t>(a_elapsedTicks);
			b.calls.fetch_add(1u, std::memory_order_relaxed);
			b.totalTicks.fetch_add(uTicks, std::memory_order_relaxed);

			std::uint64_t curMax = b.maxTicks.load(std::memory_order_relaxed);
			while (uTicks > curMax && !b.maxTicks.compare_exchange_weak(curMax, uTicks, std::memory_order_relaxed)) {}

			const std::uint32_t slot = b.writeIdx.fetch_add(1u, std::memory_order_relaxed) & static_cast<std::uint32_t>(kRingMask);
			const std::uint32_t clamped = uTicks > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(uTicks);
			b.ring[slot].store(clamped, std::memory_order_relaxed);
		}

		[[nodiscard]] PerfSnapshot StopAndSnapshot()
		{
			_active.store(false, std::memory_order_acq_rel);
			const std::int64_t endTicks = NowTicks();
			const std::int64_t startTicks = _startTicks.load(std::memory_order_relaxed);
			const double usPerTick = UsPerTick();

			PerfSnapshot snap{};
			snap.sessionDurationSec = (endTicks > startTicks)
				? (static_cast<double>(endTicks - startTicks) * usPerTick * 1e-6)
				: 0.0;
			for (std::size_t i = 0; i < _bootMs.size(); ++i) {
				snap.bootMs[i] = _bootMs[i].load(std::memory_order_relaxed);
			}

			const auto& playerBucket = _buckets[static_cast<std::size_t>(PerfStage::kHookModelNodePlayerTotal)];
			snap.playerFrames = playerBucket.calls.load(std::memory_order_relaxed);
			const double playerTotalUs = static_cast<double>(playerBucket.totalTicks.load(std::memory_order_relaxed)) * usPerTick;

			std::vector<double> scratch;
			scratch.reserve(kRingSize);

			auto pctOf = [](const std::vector<double>& a_sorted, double a_p) noexcept -> double {
				if (a_sorted.empty()) return 0.0;
				if (a_sorted.size() == 1u) return a_sorted[0];
				const double pos = std::clamp(a_p, 0.0, 1.0) * static_cast<double>(a_sorted.size() - 1u);
				const auto lo = static_cast<std::size_t>(std::floor(pos));
				const auto hi = std::min(lo + 1u, a_sorted.size() - 1u);
				return a_sorted[lo] + (a_sorted[hi] - a_sorted[lo]) * (pos - static_cast<double>(lo));
			};

			snap.stages.reserve(_buckets.size());
			for (std::size_t i = 0; i < _buckets.size(); ++i) {
				const auto& b = _buckets[i];
				const std::uint64_t calls = b.calls.load(std::memory_order_relaxed);
				if (calls == 0u) continue;

				const double totalUs = static_cast<double>(b.totalTicks.load(std::memory_order_relaxed)) * usPerTick;
				const double maxUs = static_cast<double>(b.maxTicks.load(std::memory_order_relaxed)) * usPerTick;

				const std::size_t ringCount = static_cast<std::size_t>(std::min<std::uint64_t>(calls, kRingSize));
				scratch.clear();
				for (std::size_t k = 0; k < ringCount; ++k) {
					scratch.push_back(static_cast<double>(b.ring[k].load(std::memory_order_relaxed)) * usPerTick);
				}
				std::sort(scratch.begin(), scratch.end());

				PerfStageStats st{};
				st.stage = static_cast<PerfStage>(i);
				st.name = kPerfStageMeta[i].name;
				st.group = kPerfStageMeta[i].group;
				st.calls = calls;
				st.totalUs = totalUs;
				st.meanPerCallUs = totalUs / static_cast<double>(calls);
				st.meanPerPlayerFrameUs = (snap.playerFrames > 0u)
					? (totalUs / static_cast<double>(snap.playerFrames))
					: st.meanPerCallUs;
				st.p50Us = pctOf(scratch, 0.50);
				st.p95Us = pctOf(scratch, 0.95);
				st.p99Us = pctOf(scratch, 0.99);
				st.maxUs = maxUs;
				st.pctOfPlayerTotal = (playerTotalUs > 1e-6) ? (totalUs / playerTotalUs) * 100.0 : 0.0;

				if (st.stage == PerfStage::kHookModelNodePlayerTotal) {
					snap.playerMeanTotalUs = st.meanPerCallUs;
					snap.playerP95TotalUs = st.p95Us;
					snap.playerP99TotalUs = st.p99Us;
				} else if (st.stage == PerfStage::kHookModelNodeOrigCompose) {
					snap.origComposeMeanUs = st.meanPerCallUs;
				}
				snap.stages.push_back(st);
			}
			return snap;
		}

		[[nodiscard]] static std::string FormatLogSummary(const PerfSnapshot& a_snap)
		{
			std::ostringstream os;
			os << std::fixed;
			os << "[PerfAudit] Session=" << std::setprecision(2) << a_snap.sessionDurationSec
			   << "s | PlayerFrames=" << a_snap.playerFrames
			   << " | PlayerPluginMean=" << std::setprecision(1) << a_snap.playerMeanTotalUs
			   << "us (p95=" << a_snap.playerP95TotalUs << "us, p99=" << a_snap.playerP99TotalUs
			   << "us) | StarfieldOrigCompose=" << a_snap.origComposeMeanUs << "us\n";

			auto sorted = a_snap.stages;
			std::sort(sorted.begin(), sorted.end(), [](const PerfStageStats& a, const PerfStageStats& b) {
				return a.meanPerPlayerFrameUs > b.meanPerPlayerFrameUs;
			});

			for (const auto& st : sorted) {
				char line[220]{};
				std::snprintf(line, sizeof(line),
					"[PerfAudit]   %-32s [%-12s] calls=%7llu  mean/fr=%7.2fus  mean/call=%7.2fus  p95=%7.2fus  p99=%7.2fus  max=%8.2fus  (%5.1f%%)\n",
					st.name, st.group,
					static_cast<unsigned long long>(st.calls),
					st.meanPerPlayerFrameUs, st.meanPerCallUs,
					st.p95Us, st.p99Us, st.maxUs, st.pctOfPlayerTotal);
				os << line;
			}
			return os.str();
		}

		static bool WriteJson(const PerfSnapshot& a_snap, const std::filesystem::path& a_path)
		{
			std::ofstream out(a_path, std::ios::binary | std::ios::trunc);
			if (!out) return false;
			out << "{\n";
			out << "  \"schema_version\": 1,\n";
			out << "  \"kind\": \"ingame_runtime_profile\",\n";
			out << "  \"session_duration_sec\": " << std::fixed << std::setprecision(3) << a_snap.sessionDurationSec << ",\n";
			out << "  \"player_frames\": " << a_snap.playerFrames << ",\n";
			out << "  \"player_mean_total_us\": " << std::setprecision(4) << a_snap.playerMeanTotalUs << ",\n";
			out << "  \"player_p95_total_us\": " << a_snap.playerP95TotalUs << ",\n";
			out << "  \"player_p99_total_us\": " << a_snap.playerP99TotalUs << ",\n";
			out << "  \"orig_compose_mean_us\": " << a_snap.origComposeMeanUs << ",\n";
			out << "  \"boot_ms\": {\n";
			for (std::size_t i = 0; i < a_snap.bootMs.size(); ++i) {
				out << "    \"" << kBootStageNames[i] << "\": " << std::setprecision(3) << a_snap.bootMs[i]
				    << (i + 1 < a_snap.bootMs.size() ? "," : "") << "\n";
			}
			out << "  },\n";
			out << "  \"stages\": [\n";
			for (std::size_t i = 0; i < a_snap.stages.size(); ++i) {
				const auto& st = a_snap.stages[i];
				out << "    {"
				    << "\"name\": \"" << st.name << "\", "
				    << "\"group\": \"" << st.group << "\", "
				    << "\"calls\": " << st.calls << ", "
				    << "\"total_us\": " << std::setprecision(2) << st.totalUs << ", "
				    << "\"mean_per_frame_us\": " << std::setprecision(4) << st.meanPerPlayerFrameUs << ", "
				    << "\"mean_per_call_us\": " << st.meanPerCallUs << ", "
				    << "\"p50_us\": " << st.p50Us << ", "
				    << "\"p95_us\": " << st.p95Us << ", "
				    << "\"p99_us\": " << st.p99Us << ", "
				    << "\"max_us\": " << st.maxUs << ", "
				    << "\"pct_of_player_total\": " << std::setprecision(2) << st.pctOfPlayerTotal
				    << "}" << (i + 1 < a_snap.stages.size() ? "," : "") << "\n";
			}
			out << "  ]\n";
			out << "}\n";
			return out.good();
		}

		class ScopedTimer
		{
		public:
			explicit ScopedTimer(PerfStage a_stage) noexcept :
				_stage(a_stage),
				_enabled(RuntimeProfiler::GetSingleton().IsActive()),
				_startTicks(_enabled ? NowTicks() : 0)
			{}

			~ScopedTimer() noexcept
			{
				if (_enabled) {
					RuntimeProfiler::GetSingleton().RecordTicks(_stage, NowTicks() - _startTicks);
				}
			}

			ScopedTimer(const ScopedTimer&) = delete;
			ScopedTimer& operator=(const ScopedTimer&) = delete;

		private:
			PerfStage    _stage;
			bool         _enabled;
			std::int64_t _startTicks;
		};

	private:
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4324)
#endif
		struct alignas(64) StageBucket
		{
			std::atomic<std::uint64_t>               calls{ 0 };
			std::atomic<std::uint64_t>               totalTicks{ 0 };
			std::atomic<std::uint64_t>               maxTicks{ 0 };
			std::atomic<std::uint32_t>               writeIdx{ 0 };
			std::array<std::atomic<std::uint32_t>, kRingSize> ring{};
		};
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

		void ResetBuckets() noexcept
		{
			for (auto& b : _buckets) {
				b.calls.store(0u, std::memory_order_relaxed);
				b.totalTicks.store(0u, std::memory_order_relaxed);
				b.maxTicks.store(0u, std::memory_order_relaxed);
				b.writeIdx.store(0u, std::memory_order_relaxed);
				for (auto& slot : b.ring) {
					slot.store(0u, std::memory_order_relaxed);
				}
			}
		}

		std::atomic_bool                                                       _active{ false };
		std::atomic<std::int64_t>                                              _startTicks{ 0 };
		std::array<std::atomic<double>, static_cast<std::size_t>(BootStage::kCount)> _bootMs{};
		std::array<StageBucket, static_cast<std::size_t>(PerfStage::kCount)>   _buckets{};
	};
}

#if OSF_LOCOMOTION_DEV_TELEMETRY
#define OSF_PERF_CONCAT_IMPL(a, b) a##b
#define OSF_PERF_CONCAT(a, b) OSF_PERF_CONCAT_IMPL(a, b)
#define OSF_PERF_SCOPE(stage) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::ScopedTimer OSF_PERF_CONCAT(_osfPerfScope_, __LINE__)(stage)
#define OSF_PERF_NOW_TICKS() ::OSF::Locomotion::Telemetry::RuntimeProfiler::NowTicks()
#define OSF_PERF_RECORD_TICKS(stage, ticks) \
	do { \
		auto& _p = ::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton(); \
		if (_p.IsActive()) _p.RecordTicks(stage, ticks); \
	} while (false)
#define OSF_PERF_RECORD_BOOT_MS(stage, ms) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().RecordBootMs(stage, ms)
#define OSF_PERF_RECORD_BOOT_SINCE(stage, startTicks) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().RecordBootMs( \
		stage, \
		static_cast<double>(::OSF::Locomotion::Telemetry::RuntimeProfiler::NowTicks() - (startTicks)) * \
			::OSF::Locomotion::Telemetry::RuntimeProfiler::UsPerTick() * 1e-3)
#else
#define OSF_PERF_SCOPE(stage) ((void)0)
#define OSF_PERF_NOW_TICKS() (0LL)
#define OSF_PERF_RECORD_TICKS(stage, ticks) ((void)(ticks))
#define OSF_PERF_RECORD_BOOT_MS(stage, ms) ((void)(ms))
#define OSF_PERF_RECORD_BOOT_SINCE(stage, startTicks) ((void)(startTicks))
#endif
