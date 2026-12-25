#pragma once

// Lock-free, zero-release-overhead in-game runtime profiler for OSF Locomotion.
// Engine-free (no SFSE/CommonLibSF includes) so offline unit tests compile it directly.
//
// Build flavor guarantees:
// - OSF_LOCOMOTION_PROFILING == 0 (Distribution Release): compiles to zero instructions and omits
//   the build marker checked by `xmake release`.
// - OSF_LOCOMOTION_PROFILING == 1 (Dev Build & clean Profiling Override): gated on a single relaxed
//   atomic mode enum (kOff / kStats / kTrace).
//   * kStats: lock-free per-stage inclusive + exclusive (self) time, inclusive + self heap
//     allocations (when OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS == 1), 2048-sample exact ring +
//     32-bucket log2 full-session histogram, per-frame history + top-16 worst spikes, wall frametime
//     stats, and per-thread OS-TID CPU breakdown.
//   * kTrace: all of kStats PLUS a lock-free seq-locked trace ring buffer exporting Chrome / Perfetto
//     `*.trace.json` timelines (https://ui.perfetto.dev) with instant markers and frame counter tracks.

#include "BuildConfig.h"
#include "Telemetry/AllocationHooks.h"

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
#include <bit>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <string>
#include <string_view>
#include <vector>

namespace OSF::Locomotion::Telemetry
{
	enum class ProfilerMode : std::uint8_t
	{
		kOff = 0,
		kStats = 1,
		kTrace = 2
	};

	[[nodiscard]] inline constexpr const char* ProfilerModeName(ProfilerMode mode) noexcept
	{
		switch (mode) {
		case ProfilerMode::kOff:   return "off";
		case ProfilerMode::kStats: return "stats";
		case ProfilerMode::kTrace: return "trace";
		default:                   return "unknown";
		}
	}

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
		kComposeBusActionOverride,
		kComposeCharacterBus,
		kComposeDriverUpdate,
		kComposeTelemetryCapture,

		// LocomotionDriver::PreComposeUpdate internal sub-stages
		kDriverEnsureBound,
		kDriverWallProbe,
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
		kDriverAdditiveLeanAndLook,
		kDriverGroundedBodyDyn,
		kDriverArmClearance,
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
		{ "Compose_BusActionOverride",       "bus_ext" },
		{ "Compose_CharacterBus",            "compose" },
		{ "Compose_DriverUpdate",            "compose" },
		{ "Compose_TelemetryCapture",        "dev_overhead" },

		{ "Driver_EnsureBound",              "driver" },
		{ "Driver_WallProbe",                "driver_ray" },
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
		{ "Driver_AdditiveLeanAndLook",      "driver" },
		{ "Driver_GroundedBodyDynamics",     "driver" },
		{ "Driver_ArmClearance",             "driver" },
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
		double        selfTotalUs = 0.0;
		double        meanPerCallUs = 0.0;
		double        selfMeanPerCallUs = 0.0;
		double        meanPerPlayerFrameUs = 0.0;
		double        selfMeanPerPlayerFrameUs = 0.0;
		double        minUs = 0.0;
		double        p50Us = 0.0;
		double        p95Us = 0.0;
		double        p99Us = 0.0;
		double        maxUs = 0.0;
		double        histP50Us = 0.0;
		double        histP95Us = 0.0;
		double        histP99Us = 0.0;
		double        pctOfPlayerTotal = 0.0;
		double        selfPctOfPlayerTotal = 0.0;
		std::uint64_t allocs = 0;
		std::uint64_t allocBytes = 0;
		std::uint64_t selfAllocs = 0;
		std::uint64_t selfAllocBytes = 0;
		double        allocsPerFrame = 0.0;
		double        selfAllocsPerFrame = 0.0;
		double        allocBytesPerFrame = 0.0;
		double        selfAllocBytesPerFrame = 0.0;
	};

	struct PerfThreadStats
	{
		std::uint32_t osTid = 0;
		std::string   name;
		std::uint64_t calls = 0;
		std::uint64_t playerFrames = 0;
		double        rootTotalUs = 0.0;
		double        meanPerPlayerFrameUs = 0.0;
	};

	struct PerfSpikeFrame
	{
		std::uint64_t frameIndex = 0;
		double        offsetSec = 0.0;
		double        pluginUs = 0.0;
		double        origComposeUs = 0.0;
		std::uint32_t allocs = 0;
		std::uint32_t allocBytes = 0;
		std::uint32_t osTid = 0;
	};

	struct PerfTraceEvent
	{
		PerfStage     stage = PerfStage::kHookModelNodePlayerTotal;
		std::uint8_t  depth = 0;
		std::uint32_t osTid = 0;
		std::int64_t  beginTicks = 0;
		std::int64_t  endTicks = 0;
		std::uint32_t allocs = 0;
		std::uint32_t allocBytes = 0;
	};

	struct PerfMarker
	{
		std::int64_t  ticks = 0;
		double        offsetSec = 0.0;
		std::uint32_t osTid = 0;
		std::string   label;
	};

	struct PerfFrameSummary
	{
		double        playerP50Us = 0.0;
		double        playerMaxUs = 0.0;
		double        playerHistP95Us = 0.0;
		double        playerHistP99Us = 0.0;
		std::uint64_t spikesOver300Us = 0;
		std::uint64_t spikesOver500Us = 0;
		std::uint64_t spikesOver1000Us = 0;
		double        totalAllocsPerFrame = 0.0;
		double        totalAllocBytesPerFrame = 0.0;
		std::uint64_t wallFrames = 0;
		std::uint64_t wallGapFrames = 0;
		double        wallFpsMean = 0.0;
		double        wallP50Ms = 0.0;
		double        wallP95Ms = 0.0;
		double        wallP99Ms = 0.0;
	};

	struct PerfMeta
	{
		std::string   plugin = "OSF Locomotion";
		std::string   mode = "stats";
		std::string   label = "session";
		std::string   reason = "manual";
		std::string   startedAtUtc;
		std::string   buildId;
		std::string   cpuBrand;
		double        qpcFreqMHz = 0.0;
		bool          devTelemetry = Build::kDevTelemetry;
		bool          allocHooks = Build::kProfilingAllocHooks;
		double        workingSetMb = 0.0;
		double        peakWorkingSetMb = 0.0;
		double        privateBytesMb = 0.0;
	};

	struct PerfTraceMeta
	{
		std::uint32_t ringCapacity = 0;
		std::uint64_t totalEvents = 0;
		std::uint64_t exportedEvents = 0;
		bool          ringWrapped = false;
		std::uint64_t tornEvents = 0;
		std::uint64_t markerCount = 0;
	};

	struct PerfSnapshot
	{
		PerfMeta                                                        meta{};
		double                                                          sessionDurationSec = 0.0;
		std::int64_t                                                    sessionStartTicks = 0;
		std::uint64_t                                                   playerFrames = 0;
		double                                                          playerMeanTotalUs = 0.0;
		double                                                          playerP95TotalUs = 0.0;
		double                                                          playerP99TotalUs = 0.0;
		double                                                          origComposeMeanUs = 0.0;
		PerfFrameSummary                                                frameStats{};
		PerfTraceMeta                                                   traceMeta{};
		std::array<double, static_cast<std::size_t>(BootStage::kCount)> bootMs{};
		std::vector<PerfStageStats>                                     stages;
		std::vector<PerfThreadStats>                                    threads;
		std::vector<PerfSpikeFrame>                                     worstFrames;
		std::vector<PerfMarker>                                         markers;
		std::vector<PerfTraceEvent>                                     traceEvents;
		std::vector<PerfSpikeFrame>                                     frameTimeline;
	};

	namespace profiler_detail
	{
#if OSF_LOCOMOTION_PROFILING
		// Keep the safety build marker unstripped so `xmake release` refuses any profiling DLL.
		inline const volatile char* const g_keepProfilingBuildMarker = Build::kProfilingBuildMarker;
#endif

		[[nodiscard]] std::string EscapeJson(std::string_view s);
		[[nodiscard]] std::string UtcNowIso();
		[[nodiscard]] std::string QueryOwnModuleBuildId();
	}

	class RuntimeProfiler
	{
	public:
		static constexpr std::size_t   kRingSize = 2048u;
		static constexpr std::size_t   kRingMask = kRingSize - 1u;
		static constexpr std::size_t   kHistBuckets = 32u;
		static constexpr std::size_t   kMaxNestDepth = 32u;
		static constexpr std::size_t   kMaxThreads = 64u;
		static constexpr std::size_t   kFrameRingSize = 8192u;
		static constexpr std::size_t   kFrameRingMask = kFrameRingSize - 1u;
		static constexpr std::size_t   kWallRingSize = 8192u;
		static constexpr std::size_t   kWallRingMask = kWallRingSize - 1u;
		static constexpr std::size_t   kMaxMarkers = 2048u;
		static constexpr std::uint32_t kDefaultTraceRingCapacity = 131072u; // 128K events (~4 MB)
		static constexpr double        kGapFrameMs = 250.0;

		static_assert((kRingSize & kRingMask) == 0u, "kRingSize must be a power of 2");
		static_assert((kFrameRingSize & kFrameRingMask) == 0u, "kFrameRingSize must be a power of 2");
		static_assert((kWallRingSize & kWallRingMask) == 0u, "kWallRingSize must be a power of 2");

		static RuntimeProfiler& GetSingleton() noexcept { return s_instance; }

		[[nodiscard]] static std::int64_t NowTicks() noexcept
		{
			LARGE_INTEGER t{};
			::QueryPerformanceCounter(&t);
			return t.QuadPart;
		}

		[[nodiscard]] static double QpcFreqHz() noexcept
		{
			static const double freq = []() noexcept {
				LARGE_INTEGER f{};
				::QueryPerformanceFrequency(&f);
				return f.QuadPart > 0 ? static_cast<double>(f.QuadPart) : 1.0e7;
			}();
			return freq;
		}

		[[nodiscard]] static double UsPerTick() noexcept
		{
			static const double usPerTick = 1.0e6 / QpcFreqHz();
			return usPerTick;
		}

		[[nodiscard]] ProfilerMode Mode() const noexcept
		{
			return m_mode.load(std::memory_order_relaxed);
		}

		[[nodiscard]] bool IsActive() const noexcept
		{
			return m_mode.load(std::memory_order_relaxed) != ProfilerMode::kOff;
		}

		[[nodiscard]] bool IsTracing() const noexcept
		{
			return m_mode.load(std::memory_order_relaxed) == ProfilerMode::kTrace;
		}

		void SetTraceRingCapacity(std::uint32_t events) noexcept
		{
			const std::uint32_t clamped = std::clamp(events, 1024u, 4'194'304u);
			// Round up to next power of 2.
			const std::uint32_t pow2 = std::bit_ceil(clamped);
			m_desiredTraceCapacity.store(pow2, std::memory_order_relaxed);
		}

		[[nodiscard]] std::uint32_t TraceRingCapacity() const noexcept
		{
			return m_desiredTraceCapacity.load(std::memory_order_relaxed);
		}

		void RecordBootMs(BootStage stage, double ms) noexcept
		{
			const auto idx = static_cast<std::size_t>(stage);
			if (idx < m_bootMs.size()) {
				m_bootMs[idx].store(ms, std::memory_order_relaxed);
			}
		}

		[[nodiscard]] double BootMs(BootStage stage) const noexcept
		{
			const auto idx = static_cast<std::size_t>(stage);
			return idx < m_bootMs.size() ? m_bootMs[idx].load(std::memory_order_relaxed) : 0.0;
		}

		void NameCurrentThread(const char* name) noexcept;
		void StartSession(ProfilerMode mode = ProfilerMode::kStats, std::string_view label = "session");
		void SetMode(ProfilerMode mode);
		void ResetSession();
		void Mark(std::string_view label);

		// Call once per gameplay frame on Starfield's main thread to measure real wall frametime / FPS.
		void OnMainThreadFrame() noexcept
		{
			if (!IsActive()) return;
			const std::int64_t now = NowTicks();
			const std::int64_t prev = m_lastMainFrameTicks.exchange(now, std::memory_order_relaxed);
			if (prev <= 0 || now <= prev) return;
			const std::uint64_t dtTicks = static_cast<std::uint64_t>(now - prev);
			const double dtMs = static_cast<double>(dtTicks) * UsPerTick() * 1e-3;
			if (dtMs > kGapFrameMs) {
				m_wallGapFrames.fetch_add(1u, std::memory_order_relaxed);
				return;
			}
			m_wallFrames.fetch_add(1u, std::memory_order_relaxed);
			m_wallTotalTicks.fetch_add(dtTicks, std::memory_order_relaxed);
			const std::uint32_t slot = m_wallWriteIdx.fetch_add(1u, std::memory_order_relaxed) & static_cast<std::uint32_t>(kWallRingMask);
			const std::uint32_t clamped = dtTicks > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(dtTicks);
			m_wallRing[slot].store(clamped, std::memory_order_relaxed);
		}

		// Flat, non-nested recording (preserves exact API for tests & ultra-hot non-player fast-reject).
		void RecordTicks(PerfStage stage, std::int64_t elapsedTicks) noexcept
		{
			const std::int64_t endTicks = NowTicks();
			const std::int64_t elapsed = elapsedTicks < 0 ? 0 : elapsedTicks;
			CommitStageSample(
				stage,
				elapsed,
				elapsed,
				endTicks - elapsed,
				endTicks,
				0u, 0u, 0u, 0u,
				/*depth=*/0u,
				/*isRoot=*/true,
				/*recordTrace=*/false);
		}

		// Attach Starfield's original BGSModelNode::Update compose duration to the calling thread's
		// most recent player frame slot so spike logs and Perfetto counters show both side-by-side.
		void AttachOrigComposeToRecentFrame(std::int64_t origTicks) noexcept
		{
			if (origTicks < 0) origTicks = 0;
			auto& tls = ThreadNest();
			if (tls.lastPlayerFrameEpoch != m_epoch.load(std::memory_order_relaxed)) return;
			const std::uint32_t slotIdx = tls.lastPlayerFrameSlot & static_cast<std::uint32_t>(kFrameRingMask);
			const std::uint32_t clamped = static_cast<std::uint64_t>(origTicks) > UINT32_MAX
				? UINT32_MAX
				: static_cast<std::uint32_t>(origTicks);
			m_frameRing[slotIdx].origComposeTicks.store(clamped, std::memory_order_relaxed);
		}

		[[nodiscard]] PerfSnapshot Snapshot(bool stopSession = false, std::string_view reason = "manual", std::string_view labelOverride = {});

		[[nodiscard]] PerfSnapshot StopAndSnapshot(std::string_view reason = "stop", std::string_view labelOverride = {})
		{
			return Snapshot(/*stopSession=*/true, reason, labelOverride);
		}

		[[nodiscard]] static std::string FormatLogSummary(const PerfSnapshot& snap);
		static bool WriteJson(const PerfSnapshot& snap, const std::filesystem::path& path);
		// Exports standard Chrome Trace Event JSON directly viewable at https://ui.perfetto.dev.
		static bool WritePerfettoTraceJson(const PerfSnapshot& snap, const std::filesystem::path& path);

		class ScopedTimer
		{
		public:
			explicit ScopedTimer(PerfStage stage) noexcept :
				m_stage(stage)
			{
				auto& prof = RuntimeProfiler::GetSingleton();
				const auto mode = prof.Mode();
				if (mode == ProfilerMode::kOff) return;
				m_active = true;
				m_trace = (mode == ProfilerMode::kTrace);
				m_startTicks = NowTicks();
				m_startAllocs = CurrentThreadAllocs();
				m_epoch = prof.m_epoch.load(std::memory_order_relaxed);
				auto& tls = ThreadNest();
				if (tls.epoch != m_epoch) {
					tls.epoch = m_epoch;
					tls.depth = 0;
				}
				m_depth = tls.depth;
				if (m_depth < kMaxNestDepth) {
					tls.childTicks[m_depth] = 0;
					tls.childAllocs[m_depth] = 0;
					tls.childAllocBytes[m_depth] = 0;
				}
				++tls.depth;
			}

			~ScopedTimer() noexcept
			{
				FinishNow();
			}

			// Allows ending early (e.g., player hook before calling Starfield's original compose).
			void FinishNow() noexcept
			{
				if (!m_active) return;
				const std::int64_t endTicks = NowTicks();
				const AllocCounters endAllocs = CurrentThreadAllocs();
				auto& prof = RuntimeProfiler::GetSingleton();
				auto& tls = ThreadNest();

				std::uint64_t childT = 0;
				std::uint64_t childA = 0;
				std::uint64_t childB = 0;
				const bool validNest = (tls.epoch == m_epoch && tls.depth > 0u);
				if (validNest) {
					--tls.depth;
					if (m_depth < kMaxNestDepth) {
						childT = tls.childTicks[m_depth];
						childA = tls.childAllocs[m_depth];
						childB = tls.childAllocBytes[m_depth];
					}
				}

				const std::int64_t elapsed = std::max<std::int64_t>(0, endTicks - m_startTicks);
				const std::uint64_t uElapsed = static_cast<std::uint64_t>(elapsed);
				const std::uint64_t incA = endAllocs.allocs >= m_startAllocs.allocs ? (endAllocs.allocs - m_startAllocs.allocs) : 0u;
				const std::uint64_t incB = endAllocs.bytes >= m_startAllocs.bytes ? (endAllocs.bytes - m_startAllocs.bytes) : 0u;

				const std::int64_t selfTicks = uElapsed > childT ? static_cast<std::int64_t>(uElapsed - childT) : 0;
				const std::uint64_t selfA = incA > childA ? (incA - childA) : 0u;
				const std::uint64_t selfB = incB > childB ? (incB - childB) : 0u;

				if (validNest && tls.depth > 0u && (tls.depth - 1u) < kMaxNestDepth) {
					tls.childTicks[tls.depth - 1u] += uElapsed;
					tls.childAllocs[tls.depth - 1u] += incA;
					tls.childAllocBytes[tls.depth - 1u] += incB;
				}

				prof.CommitStageSample(
					m_stage, elapsed, selfTicks, m_startTicks, endTicks,
					incA, incB, selfA, selfB,
					static_cast<std::uint8_t>(std::min<std::uint32_t>(m_depth, 255u)),
					/*isRoot=*/(m_depth == 0u),
					/*recordTrace=*/m_trace);
				m_active = false;
			}

			ScopedTimer(const ScopedTimer&) = delete;
			ScopedTimer& operator=(const ScopedTimer&) = delete;

		private:
			PerfStage     m_stage;
			bool          m_active = false;
			bool          m_trace = false;
			std::uint32_t m_depth = 0;
			std::uint64_t m_epoch = 0;
			std::int64_t  m_startTicks = 0;
			AllocCounters m_startAllocs{};
		};

	private:
		// Keep the constructor and instance in RuntimeProfiler.cpp, and the large arrays below without {}.
		// Otherwise MSVC expands every element in each including file, which took about 5 GB per file.
		// Their elements still start at zero or their member defaults.
		RuntimeProfiler() noexcept;
		static RuntimeProfiler s_instance;

		struct ThreadBucket;

		struct ThreadNestState
		{
			std::uint64_t                           epoch = 0;
			std::uint32_t                           depth = 0;
			std::uint32_t                           osTid = 0;
			ThreadBucket*                           bucket = nullptr;
			std::uint64_t                           lastPlayerFrameEpoch = 0;
			std::uint32_t                           lastPlayerFrameSlot = 0;
			std::array<std::uint64_t, kMaxNestDepth> childTicks{};
			std::array<std::uint64_t, kMaxNestDepth> childAllocs{};
			std::array<std::uint64_t, kMaxNestDepth> childAllocBytes{};
		};

		static ThreadNestState& ThreadNest() noexcept
		{
			thread_local ThreadNestState s{};
			if (s.osTid == 0u) {
				s.osTid = ::GetCurrentThreadId();
			}
			return s;
		}

#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4324)
#endif
		static constexpr auto kStageCount = static_cast<std::size_t>(PerfStage::kCount);

		// A player update can run on a different worker every frame. Accumulate
		// totals on that worker, then merge on snapshot. Only the recent-sample
		// cursor needs a global order. The trace retains its independent sequence.
		template <class Counter>
		struct StageTotals
		{
			Counter                          totalTicks{ 0 };
			Counter                          selfTicks{ 0 };
			Counter                          minTicks{ UINT64_MAX };
			Counter                          maxTicks{ 0 };
			Counter                          allocs{ 0 };
			Counter                          allocBytes{ 0 };
			Counter                          selfAllocs{ 0 };
			Counter                          selfAllocBytes{ 0 };
			std::array<Counter, kHistBuckets> hist{};
		};
		using StageCounters = StageTotals<std::atomic<std::uint64_t>>;
		using StageRow = std::array<StageCounters, kStageCount>;

		struct alignas(64) ThreadBucket
		{
			std::atomic<std::uint32_t> osTid{ 0 };
			std::atomic<std::uint64_t> calls{ 0 };
			std::atomic<std::uint64_t> rootTicks{ 0 };
			std::atomic<std::uint64_t> playerFrames{ 0 };
			std::string                name; // Protected by m_metaLock
			StageRow                   stages{};
		};

		struct FrameSlot
		{
			std::atomic<std::int64_t>  endTicks{ 0 };
			std::atomic<std::uint32_t> pluginTicks{ 0 };
			std::atomic<std::uint32_t> origComposeTicks{ 0 };
			std::atomic<std::uint32_t> allocs{ 0 };
			std::atomic<std::uint32_t> allocBytes{ 0 };
			std::atomic<std::uint32_t> osTid{ 0 };
		};

		struct TraceSlot
		{
			std::atomic<std::uint32_t> seq{ 0 }; // odd = writing, even = committed
			std::atomic<std::uint8_t>  stage{ 0 };
			std::atomic<std::uint8_t>  depth{ 0 };
			std::atomic<std::uint32_t> osTid{ 0 };
			std::atomic<std::int64_t>  beginTicks{ 0 };
			std::atomic<std::int64_t>  endTicks{ 0 };
			std::atomic<std::uint32_t> allocs{ 0 };
			std::atomic<std::uint32_t> allocBytes{ 0 };
		};

		struct TraceRing
		{
			explicit TraceRing(std::uint32_t capacity) :
				capacity(capacity),
				mask(capacity - 1u),
				shift(static_cast<std::uint32_t>(std::countr_zero(capacity))),
				slots(new (std::nothrow) TraceSlot[capacity])
			{}

			const std::uint32_t            capacity;
			const std::uint32_t            mask;
			const std::uint32_t            shift;
			std::unique_ptr<TraceSlot[]>   slots;
			std::atomic<std::uint64_t>     head{ 0 };
		};
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

		void EnsureTraceRing(std::uint32_t capacity);

		ThreadBucket* FindOrRegisterThread(std::uint32_t osTid) noexcept
		{
			if (osTid == 0u) return nullptr;
			const std::size_t start = (osTid * 2654435761u) & (kMaxThreads - 1u);
			for (std::size_t probe = 0; probe < kMaxThreads; ++probe) {
				auto& slot = m_threads[(start + probe) & (kMaxThreads - 1u)];
				std::uint32_t cur = slot.osTid.load(std::memory_order_acquire);
				if (cur == osTid) return &slot;
				if (cur == 0u) {
					if (slot.osTid.compare_exchange_strong(cur, osTid, std::memory_order_acq_rel, std::memory_order_acquire)) {
						return &slot;
					}
					if (cur == osTid) return &slot;
				}
			}
			return nullptr;
		}

		void CommitStageSample(
			PerfStage     stage,
			std::int64_t  elapsedTicks,
			std::int64_t  selfTicks,
			std::int64_t  beginTicks,
			std::int64_t  endTicks,
			std::uint64_t incAllocs,
			std::uint64_t incBytes,
			std::uint64_t selfAllocs,
			std::uint64_t selfBytes,
			std::uint8_t  depth,
			bool          isRoot,
			bool          recordTrace) noexcept
		{
			const auto idx = static_cast<std::size_t>(stage);
			if (idx >= kStageCount) return;
			auto& tls = ThreadNest();
			// Registrations belong to the profiler singleton for its entire lifetime.
			if (!tls.bucket) tls.bucket = FindOrRegisterThread(tls.osTid);
			auto& b = tls.bucket ? tls.bucket->stages[idx] : m_overflow[idx];
			const auto uTicks = static_cast<std::uint64_t>(std::max<std::int64_t>(0, elapsedTicks));
			const auto uSelf = static_cast<std::uint64_t>(std::max<std::int64_t>(0, selfTicks));

			b.totalTicks.fetch_add(uTicks, std::memory_order_relaxed);
			b.selfTicks.fetch_add(uSelf, std::memory_order_relaxed);
			if (incAllocs > 0u) {
				b.allocs.fetch_add(incAllocs, std::memory_order_relaxed);
				b.allocBytes.fetch_add(incBytes, std::memory_order_relaxed);
			}
			if (selfAllocs > 0u) {
				b.selfAllocs.fetch_add(selfAllocs, std::memory_order_relaxed);
				b.selfAllocBytes.fetch_add(selfBytes, std::memory_order_relaxed);
			}

			std::uint64_t curMin = b.minTicks.load(std::memory_order_relaxed);
			while (uTicks < curMin && !b.minTicks.compare_exchange_weak(curMin, uTicks, std::memory_order_relaxed)) {}

			std::uint64_t curMax = b.maxTicks.load(std::memory_order_relaxed);
			while (uTicks > curMax && !b.maxTicks.compare_exchange_weak(curMax, uTicks, std::memory_order_relaxed)) {}

			const std::size_t hBucket = uTicks == 0u
				? 0u
				: std::min<std::size_t>(static_cast<std::size_t>(std::bit_width(uTicks)), kHistBuckets - 1u);
			b.hist[hBucket].fetch_add(1u, std::memory_order_relaxed);

			// Group nearby stages by sample number. Stages that run once per
			// update now write adjacent slots, each with its own rolling window.
			const auto ringSlot = m_calls[idx].fetch_add(1u, std::memory_order_relaxed) & kRingMask;
			const std::uint32_t clamped = uTicks > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(uTicks);
			m_recent[ringSlot][idx].store(clamped, std::memory_order_relaxed);

			// Include rejected NPC updates in worker totals.
			if (auto* tb = tls.bucket) {
				tb->calls.fetch_add(1u, std::memory_order_relaxed);
				if (isRoot && stage != PerfStage::kHookModelNodeOrigCompose) {
					tb->rootTicks.fetch_add(uTicks, std::memory_order_relaxed);
				}
				if (stage == PerfStage::kHookModelNodePlayerTotal) {
					tb->playerFrames.fetch_add(1u, std::memory_order_relaxed);
				}
			}

			// Player frame history + spike counters
			if (stage == PerfStage::kHookModelNodePlayerTotal) {
				const double us = static_cast<double>(uTicks) * UsPerTick();
				if (us >= 300.0) m_spikesOver300.fetch_add(1u, std::memory_order_relaxed);
				if (us >= 500.0) m_spikesOver500.fetch_add(1u, std::memory_order_relaxed);
				if (us >= 1000.0) m_spikesOver1000.fetch_add(1u, std::memory_order_relaxed);

				const std::uint64_t fIdx = m_frameWriteIdx.fetch_add(1u, std::memory_order_relaxed);
				const std::uint32_t fSlot = static_cast<std::uint32_t>(fIdx & kFrameRingMask);
				auto& fs = m_frameRing[fSlot];
				fs.endTicks.store(endTicks, std::memory_order_relaxed);
				fs.pluginTicks.store(clamped, std::memory_order_relaxed);
				fs.origComposeTicks.store(0u, std::memory_order_relaxed);
				fs.allocs.store(static_cast<std::uint32_t>(std::min<std::uint64_t>(incAllocs, UINT32_MAX)), std::memory_order_relaxed);
				fs.allocBytes.store(static_cast<std::uint32_t>(std::min<std::uint64_t>(incBytes, UINT32_MAX)), std::memory_order_relaxed);
				fs.osTid.store(tls.osTid, std::memory_order_relaxed);
				tls.lastPlayerFrameEpoch = m_epoch.load(std::memory_order_relaxed);
				tls.lastPlayerFrameSlot = fSlot;
			}

			// Exclude NPC rejections from the trace so player events remain in the ring.
			if (recordTrace && stage != PerfStage::kHookModelNodeNonPlayerReject) {
				if (auto* ring = m_activeTraceRing.load(std::memory_order_acquire); ring && ring->slots) {
					const std::uint64_t seqIdx = ring->head.fetch_add(1u, std::memory_order_relaxed);
					const std::uint32_t slotIdx = static_cast<std::uint32_t>(seqIdx & ring->mask);
					const std::uint32_t lap = static_cast<std::uint32_t>(seqIdx >> ring->shift);
					const std::uint32_t oddSeq = ((lap + 1u) << 1u) - 1u;
					auto& slot = ring->slots[slotIdx];
					slot.seq.store(oddSeq, std::memory_order_release);
					slot.stage.store(static_cast<std::uint8_t>(stage), std::memory_order_relaxed);
					slot.depth.store(depth, std::memory_order_relaxed);
					slot.osTid.store(tls.osTid, std::memory_order_relaxed);
					slot.beginTicks.store(beginTicks, std::memory_order_relaxed);
					slot.endTicks.store(endTicks, std::memory_order_relaxed);
					slot.allocs.store(static_cast<std::uint32_t>(std::min<std::uint64_t>(incAllocs, UINT32_MAX)), std::memory_order_relaxed);
					slot.allocBytes.store(static_cast<std::uint32_t>(std::min<std::uint64_t>(incBytes, UINT32_MAX)), std::memory_order_relaxed);
					slot.seq.store(oddSeq + 1u, std::memory_order_release);
				}
			}
		}

		void ResetBuckets() noexcept;

		std::atomic<ProfilerMode>                                                m_mode{ ProfilerMode::kOff };
		std::atomic<std::uint64_t>                                               m_epoch{ 1u };
		std::atomic<std::int64_t>                                                m_startTicks{ 0 };
		std::atomic<std::uint32_t>                                               m_desiredTraceCapacity{ kDefaultTraceRingCapacity };
		std::array<std::atomic<double>, static_cast<std::size_t>(BootStage::kCount)> m_bootMs{};
		std::array<std::atomic<std::uint64_t>, kStageCount>                       m_calls{};
		std::array<std::array<std::atomic<std::uint32_t>, kStageCount>, kRingSize> m_recent;
		StageRow                                                                 m_overflow;
		std::array<ThreadBucket, kMaxThreads>                                    m_threads;
		std::atomic<std::uint64_t>                                               m_frameWriteIdx{ 0 };
		std::atomic<std::uint64_t>                                               m_spikesOver300{ 0 };
		std::atomic<std::uint64_t>                                               m_spikesOver500{ 0 };
		std::atomic<std::uint64_t>                                               m_spikesOver1000{ 0 };
		std::array<FrameSlot, kFrameRingSize>                                    m_frameRing;
		std::atomic<std::int64_t>                                                m_lastMainFrameTicks{ 0 };
		std::atomic<std::uint64_t>                                               m_wallFrames{ 0 };
		std::atomic<std::uint64_t>                                               m_wallGapFrames{ 0 };
		std::atomic<std::uint64_t>                                               m_wallTotalTicks{ 0 };
		std::atomic<std::uint32_t>                                               m_wallWriteIdx{ 0 };
		std::array<std::atomic<std::uint32_t>, kWallRingSize>                    m_wallRing;
		std::mutex                                                               m_ringLock;
		std::shared_ptr<TraceRing>                                               m_traceRing;
		std::atomic<TraceRing*>                                                  m_activeTraceRing{ nullptr };
		std::mutex                                                               m_metaLock;
		std::string                                                              m_label{ "session" };
		std::string                                                              m_startedAtUtc;
		std::vector<PerfMarker>                                                  m_markers;
	};
}

#if OSF_LOCOMOTION_PROFILING
#define OSF_PERF_CONCAT_IMPL(a, b) a##b
#define OSF_PERF_CONCAT(a, b) OSF_PERF_CONCAT_IMPL(a, b)
#define OSF_PERF_SCOPE(stage) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::ScopedTimer OSF_PERF_CONCAT(_osfPerfScope_, __LINE__)(stage)
#define OSF_PERF_NOW_TICKS() ::OSF::Locomotion::Telemetry::RuntimeProfiler::NowTicks()
#define OSF_PERF_RECORD_TICKS(stage, ticks) \
	do { \
		auto& scopeProfiler = ::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton(); \
		if (scopeProfiler.IsActive()) scopeProfiler.RecordTicks(stage, ticks); \
	} while (false)
#define OSF_PERF_RECORD_BOOT_MS(stage, ms) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().RecordBootMs(stage, ms)
#define OSF_PERF_RECORD_BOOT_SINCE(stage, startTicks) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().RecordBootMs( \
		stage, \
		static_cast<double>(::OSF::Locomotion::Telemetry::RuntimeProfiler::NowTicks() - (startTicks)) * \
			::OSF::Locomotion::Telemetry::RuntimeProfiler::UsPerTick() * 1e-3)
#define OSF_PERF_MARK(label) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().Mark(label)
#define OSF_PERF_NAME_THREAD(name) \
	::OSF::Locomotion::Telemetry::RuntimeProfiler::GetSingleton().NameCurrentThread(name)
#else
#define OSF_PERF_SCOPE(stage) ((void)0)
#define OSF_PERF_NOW_TICKS() (0LL)
#define OSF_PERF_RECORD_TICKS(stage, ticks) ((void)(ticks))
#define OSF_PERF_RECORD_BOOT_MS(stage, ms) ((void)(ms))
#define OSF_PERF_RECORD_BOOT_SINCE(stage, startTicks) ((void)(startTicks))
#define OSF_PERF_MARK(label) ((void)(label))
#define OSF_PERF_NAME_THREAD(name) ((void)(name))
#endif
