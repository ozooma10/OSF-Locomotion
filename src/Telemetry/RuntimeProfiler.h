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
#include <Psapi.h>
#include <intrin.h>
#ifdef ERROR
#undef ERROR
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <sstream>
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

		inline std::string EscapeJson(std::string_view s)
		{
			std::string out;
			out.reserve(s.size() + 8);
			for (const char c : s) {
				switch (c) {
				case '"':  out += "\\\""; break;
				case '\\': out += "\\\\"; break;
				case '\n': out += "\\n"; break;
				case '\r': out += "\\r"; break;
				case '\t': out += "\\t"; break;
				default:
					if (static_cast<unsigned char>(c) < 0x20u) {
						char buf[8]{};
						std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(c)));
						out += buf;
					} else {
						out.push_back(c);
					}
					break;
				}
			}
			return out;
		}

		inline std::string UtcNowIso()
		{
			const auto now = std::chrono::system_clock::now();
			const auto secs = std::chrono::time_point_cast<std::chrono::seconds>(now);
			const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - secs).count();
			const std::time_t tt = std::chrono::system_clock::to_time_t(secs);
			std::tm utc{};
			gmtime_s(&utc, &tt);
			char buf[40]{};
			std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%03lldZ",
				utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
				utc.tm_hour, utc.tm_min, utc.tm_sec,
				static_cast<long long>(ms));
			return buf;
		}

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

		inline std::string QueryOwnModuleBuildId()
		{
			HMODULE selfMod = nullptr;
			if (!::GetModuleHandleExW(
					GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
					reinterpret_cast<LPCWSTR>(&QueryOwnModuleBuildId),
					&selfMod) ||
			    !selfMod) {
				return {};
			}
			const auto* base = reinterpret_cast<const std::uint8_t*>(selfMod);
			const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
			if (dos->e_magic != IMAGE_DOS_SIGNATURE) return {};
			const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(base + dos->e_lfanew);
			if (nt->Signature != IMAGE_NT_SIGNATURE) return {};
			const auto& dir = nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_DEBUG];
			const std::size_t imgSize = nt->OptionalHeader.SizeOfImage;
			if (!dir.VirtualAddress || dir.VirtualAddress >= imgSize || dir.Size > imgSize - dir.VirtualAddress) {
				return {};
			}
			const auto* entries = reinterpret_cast<const IMAGE_DEBUG_DIRECTORY*>(base + dir.VirtualAddress);
			const std::size_t count = dir.Size / sizeof(IMAGE_DEBUG_DIRECTORY);
			for (std::size_t i = 0; i < count; ++i) {
				const auto& e = entries[i];
				if (e.Type != IMAGE_DEBUG_TYPE_CODEVIEW || e.SizeOfData < 24 ||
				    !e.AddressOfRawData || e.AddressOfRawData >= imgSize || e.SizeOfData > imgSize - e.AddressOfRawData) {
					continue;
				}
				const std::uint8_t* rec = base + e.AddressOfRawData;
				if (std::memcmp(rec, "RSDS", 4) != 0) continue;
				char hex[48]{};
				std::size_t p = 0;
				for (int b = 0; b < 16; ++b) {
					p += static_cast<std::size_t>(std::snprintf(hex + p, sizeof(hex) - p, "%02x", rec[4 + b]));
				}
				std::uint32_t age = 0;
				std::memcpy(&age, rec + 20, sizeof(age));
				std::snprintf(hex + p, sizeof(hex) - p, "-%u", age);
				return std::string(hex);
			}
			return {};
		}

		struct ProcessMemoryMb
		{
			double workingSetMb = 0.0;
			double peakWorkingSetMb = 0.0;
			double privateBytesMb = 0.0;
		};

		inline ProcessMemoryMb QueryProcessMemoryMb() noexcept
		{
			ProcessMemoryMb out{};
			PROCESS_MEMORY_COUNTERS_EX pmc{};
			pmc.cb = sizeof(pmc);
			if (::GetProcessMemoryInfo(::GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pmc), sizeof(pmc))) {
				constexpr double kInvMb = 1.0 / (1024.0 * 1024.0);
				out.workingSetMb = static_cast<double>(pmc.WorkingSetSize) * kInvMb;
				out.peakWorkingSetMb = static_cast<double>(pmc.PeakWorkingSetSize) * kInvMb;
				out.privateBytesMb = static_cast<double>(pmc.PrivateUsage) * kInvMb;
			}
			return out;
		}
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

		void NameCurrentThread(const char* name) noexcept
		{
			if (!name || !*name) return;
			const std::uint32_t tid = ::GetCurrentThreadId();
			auto* slot = FindOrRegisterThread(tid);
			if (!slot) return;
			std::scoped_lock lk{ m_metaLock };
			slot->name = name;
		}

		void StartSession(ProfilerMode mode = ProfilerMode::kStats, std::string_view label = "session")
		{
			ScopedAllocIgnore ignoreAlloc{};
			if (mode == ProfilerMode::kOff) {
				m_mode.store(ProfilerMode::kOff, std::memory_order_release);
				return;
			}
			m_mode.store(ProfilerMode::kOff, std::memory_order_release);
			ResetBuckets();
			if (mode == ProfilerMode::kTrace) {
				EnsureTraceRing(m_desiredTraceCapacity.load(std::memory_order_relaxed));
			}
			{
				std::scoped_lock lk{ m_metaLock };
				m_label = label.empty() ? "session" : std::string(label);
				m_startedAtUtc = profiler_detail::UtcNowIso();
				m_markers.clear();
			}
			m_epoch.fetch_add(1u, std::memory_order_acq_rel);
			m_startTicks.store(NowTicks(), std::memory_order_relaxed);
			m_lastMainFrameTicks.store(0, std::memory_order_relaxed);
			m_mode.store(mode, std::memory_order_release);
		}

		void SetMode(ProfilerMode mode)
		{
			ScopedAllocIgnore ignoreAlloc{};
			if (mode == ProfilerMode::kTrace) {
				EnsureTraceRing(m_desiredTraceCapacity.load(std::memory_order_relaxed));
			}
			if (m_startTicks.load(std::memory_order_relaxed) == 0 && mode != ProfilerMode::kOff) {
				m_startTicks.store(NowTicks(), std::memory_order_relaxed);
				std::scoped_lock lk{ m_metaLock };
				if (m_startedAtUtc.empty()) m_startedAtUtc = profiler_detail::UtcNowIso();
			}
			m_mode.store(mode, std::memory_order_release);
		}

		void ResetSession()
		{
			const auto prevMode = m_mode.load(std::memory_order_acquire);
			if (prevMode == ProfilerMode::kOff) {
				ResetBuckets();
				return;
			}
			std::string curLabel;
			{
				std::scoped_lock lk{ m_metaLock };
				curLabel = m_label;
			}
			StartSession(prevMode, curLabel);
		}

		void Mark(std::string_view label)
		{
			if (!IsActive()) return;
			ScopedAllocIgnore ignoreAlloc{};
			const std::int64_t now = NowTicks();
			const std::uint32_t tid = ::GetCurrentThreadId();
			std::scoped_lock lk{ m_metaLock };
			if (m_markers.size() < kMaxMarkers) {
				PerfMarker m{};
				m.ticks = now;
				m.osTid = tid;
				m.label = label.empty() ? "mark" : std::string(label);
				m_markers.push_back(std::move(m));
			}
		}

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

		[[nodiscard]] PerfSnapshot Snapshot(bool stopSession = false, std::string_view reason = "manual", std::string_view labelOverride = {})
		{
			ScopedAllocIgnore ignoreAlloc{};
			const ProfilerMode activeMode = stopSession
				? m_mode.exchange(ProfilerMode::kOff, std::memory_order_acq_rel)
				: m_mode.load(std::memory_order_acquire);

			const std::int64_t endTicks = NowTicks();
			const std::int64_t startTicks = m_startTicks.load(std::memory_order_relaxed);
			const double usPerTick = UsPerTick();

			PerfSnapshot snap{};
			snap.sessionStartTicks = startTicks;
			snap.sessionDurationSec = (startTicks > 0 && endTicks > startTicks)
				? (static_cast<double>(endTicks - startTicks) * usPerTick * 1e-6)
				: 0.0;

			{
				std::scoped_lock lk{ m_metaLock };
				snap.meta.label = labelOverride.empty() ? m_label : std::string(labelOverride);
				snap.meta.startedAtUtc = m_startedAtUtc;
				snap.markers = m_markers;
			}
			for (auto& m : snap.markers) {
				m.offsetSec = (startTicks > 0 && m.ticks >= startTicks)
					? (static_cast<double>(m.ticks - startTicks) * usPerTick * 1e-6)
					: 0.0;
			}
			snap.meta.mode = ProfilerModeName(activeMode);
			snap.meta.reason = reason.empty() ? "manual" : std::string(reason);
			snap.meta.qpcFreqMHz = QpcFreqHz() * 1e-6;
			static const std::string kCpu = profiler_detail::DetectCpuBrand();
			static const std::string kBuildId = profiler_detail::QueryOwnModuleBuildId();
			snap.meta.cpuBrand = kCpu;
			snap.meta.buildId = kBuildId;
			const auto mem = profiler_detail::QueryProcessMemoryMb();
			snap.meta.workingSetMb = mem.workingSetMb;
			snap.meta.peakWorkingSetMb = mem.peakWorkingSetMb;
			snap.meta.privateBytesMb = mem.privateBytesMb;

			for (std::size_t i = 0; i < m_bootMs.size(); ++i) {
				snap.bootMs[i] = m_bootMs[i].load(std::memory_order_relaxed);
			}

			const auto& playerBucket = m_buckets[static_cast<std::size_t>(PerfStage::kHookModelNodePlayerTotal)];
			snap.playerFrames = playerBucket.calls.load(std::memory_order_relaxed);
			const double playerTotalUs = static_cast<double>(playerBucket.totalTicks.load(std::memory_order_relaxed)) * usPerTick;

			std::vector<double> scratch;
			scratch.reserve(kRingSize);

			auto pctOf = [](const std::vector<double>& sorted, double p) noexcept -> double {
				if (sorted.empty()) return 0.0;
				if (sorted.size() == 1u) return sorted[0];
				const double pos = std::clamp(p, 0.0, 1.0) * static_cast<double>(sorted.size() - 1u);
				const auto lo = static_cast<std::size_t>(std::floor(pos));
				const auto hi = std::min(lo + 1u, sorted.size() - 1u);
				return sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - static_cast<double>(lo));
			};

			auto histPctUs = [&](const StageBucket& bucket, std::uint64_t total, std::uint64_t maxTicks, double p) noexcept -> double {
				if (total == 0u) return 0.0;
				const std::uint64_t target = std::max<std::uint64_t>(
					1u, static_cast<std::uint64_t>(std::ceil(std::clamp(p, 0.0, 1.0) * static_cast<double>(total))));
				std::uint64_t acc = 0;
				for (std::size_t b = 0; b < kHistBuckets; ++b) {
					acc += bucket.hist[b].load(std::memory_order_relaxed);
					if (acc >= target) {
						const std::uint64_t upperTicks = (b == 0u) ? 0u : ((b >= 63u) ? maxTicks : ((1ULL << b) - 1ULL));
						const std::uint64_t clampedTicks = std::min(upperTicks, maxTicks);
						return static_cast<double>(clampedTicks) * usPerTick;
					}
				}
				return static_cast<double>(maxTicks) * usPerTick;
			};

			snap.stages.reserve(m_buckets.size());
			const double invPlayerFrames = (snap.playerFrames > 0u) ? (1.0 / static_cast<double>(snap.playerFrames)) : 0.0;

			for (std::size_t i = 0; i < m_buckets.size(); ++i) {
				const auto& b = m_buckets[i];
				const std::uint64_t calls = b.calls.load(std::memory_order_relaxed);
				if (calls == 0u) continue;

				const std::uint64_t rawTotalTicks = b.totalTicks.load(std::memory_order_relaxed);
				const std::uint64_t rawSelfTicks = b.selfTicks.load(std::memory_order_relaxed);
				const std::uint64_t rawMinTicks = b.minTicks.load(std::memory_order_relaxed);
				const std::uint64_t rawMaxTicks = b.maxTicks.load(std::memory_order_relaxed);

				const double totalUs = static_cast<double>(rawTotalTicks) * usPerTick;
				const double selfTotalUs = static_cast<double>(rawSelfTicks) * usPerTick;
				const double minUs = (rawMinTicks == UINT64_MAX) ? 0.0 : (static_cast<double>(rawMinTicks) * usPerTick);
				const double maxUs = static_cast<double>(rawMaxTicks) * usPerTick;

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
				st.selfTotalUs = selfTotalUs;
				st.meanPerCallUs = totalUs / static_cast<double>(calls);
				st.selfMeanPerCallUs = selfTotalUs / static_cast<double>(calls);
				st.meanPerPlayerFrameUs = (snap.playerFrames > 0u) ? (totalUs * invPlayerFrames) : st.meanPerCallUs;
				st.selfMeanPerPlayerFrameUs = (snap.playerFrames > 0u) ? (selfTotalUs * invPlayerFrames) : st.selfMeanPerCallUs;
				st.minUs = minUs;
				st.p50Us = pctOf(scratch, 0.50);
				st.p95Us = pctOf(scratch, 0.95);
				st.p99Us = pctOf(scratch, 0.99);
				st.maxUs = maxUs;
				st.histP50Us = histPctUs(b, calls, rawMaxTicks, 0.50);
				st.histP95Us = histPctUs(b, calls, rawMaxTicks, 0.95);
				st.histP99Us = histPctUs(b, calls, rawMaxTicks, 0.99);
				st.pctOfPlayerTotal = (playerTotalUs > 1e-6) ? (totalUs / playerTotalUs) * 100.0 : 0.0;
				st.selfPctOfPlayerTotal = (playerTotalUs > 1e-6) ? (selfTotalUs / playerTotalUs) * 100.0 : 0.0;

				st.allocs = b.allocs.load(std::memory_order_relaxed);
				st.allocBytes = b.allocBytes.load(std::memory_order_relaxed);
				st.selfAllocs = b.selfAllocs.load(std::memory_order_relaxed);
				st.selfAllocBytes = b.selfAllocBytes.load(std::memory_order_relaxed);
				st.allocsPerFrame = (snap.playerFrames > 0u) ? (static_cast<double>(st.allocs) * invPlayerFrames) : (static_cast<double>(st.allocs) / static_cast<double>(calls));
				st.selfAllocsPerFrame = (snap.playerFrames > 0u) ? (static_cast<double>(st.selfAllocs) * invPlayerFrames) : (static_cast<double>(st.selfAllocs) / static_cast<double>(calls));
				st.allocBytesPerFrame = (snap.playerFrames > 0u) ? (static_cast<double>(st.allocBytes) * invPlayerFrames) : (static_cast<double>(st.allocBytes) / static_cast<double>(calls));
				st.selfAllocBytesPerFrame = (snap.playerFrames > 0u) ? (static_cast<double>(st.selfAllocBytes) * invPlayerFrames) : (static_cast<double>(st.selfAllocBytes) / static_cast<double>(calls));

				if (st.stage == PerfStage::kHookModelNodePlayerTotal) {
					snap.playerMeanTotalUs = st.meanPerCallUs;
					snap.playerP95TotalUs = st.p95Us;
					snap.playerP99TotalUs = st.p99Us;
					snap.frameStats.playerP50Us = st.p50Us;
					snap.frameStats.playerMaxUs = st.maxUs;
					snap.frameStats.playerHistP95Us = st.histP95Us;
					snap.frameStats.playerHistP99Us = st.histP99Us;
					snap.frameStats.totalAllocsPerFrame = st.allocsPerFrame;
					snap.frameStats.totalAllocBytesPerFrame = st.allocBytesPerFrame;
				} else if (st.stage == PerfStage::kHookModelNodeOrigCompose) {
					snap.origComposeMeanUs = st.meanPerCallUs;
				}
				snap.stages.push_back(st);
			}

			// Frame ring stats: spikes + frame timeline
			snap.frameStats.spikesOver300Us = m_spikesOver300.load(std::memory_order_relaxed);
			snap.frameStats.spikesOver500Us = m_spikesOver500.load(std::memory_order_relaxed);
			snap.frameStats.spikesOver1000Us = m_spikesOver1000.load(std::memory_order_relaxed);

			const std::uint64_t totalLoggedFrames = m_frameWriteIdx.load(std::memory_order_acquire);
			const std::size_t frameCount = static_cast<std::size_t>(std::min<std::uint64_t>(totalLoggedFrames, kFrameRingSize));
			const std::uint64_t firstFrameIdx = totalLoggedFrames > kFrameRingSize ? (totalLoggedFrames - kFrameRingSize) : 0u;
			if (frameCount > 0u) {
				snap.frameTimeline.reserve(frameCount);
				for (std::size_t k = 0; k < frameCount; ++k) {
					const std::size_t idx = static_cast<std::size_t>((firstFrameIdx + k) & kFrameRingMask);
					const auto& f = m_frameRing[idx];
					const std::int64_t endT = f.endTicks.load(std::memory_order_relaxed);
					if (endT <= 0) continue;
					PerfSpikeFrame sf{};
					sf.frameIndex = firstFrameIdx + k;
					sf.offsetSec = (startTicks > 0 && endT >= startTicks)
						? (static_cast<double>(endT - startTicks) * usPerTick * 1e-6)
						: 0.0;
					sf.pluginUs = static_cast<double>(f.pluginTicks.load(std::memory_order_relaxed)) * usPerTick;
					sf.origComposeUs = static_cast<double>(f.origComposeTicks.load(std::memory_order_relaxed)) * usPerTick;
					sf.allocs = f.allocs.load(std::memory_order_relaxed);
					sf.allocBytes = f.allocBytes.load(std::memory_order_relaxed);
					sf.osTid = f.osTid.load(std::memory_order_relaxed);
					snap.frameTimeline.push_back(sf);
				}
				auto byWorst = snap.frameTimeline;
				const std::size_t topK = std::min<std::size_t>(byWorst.size(), 16u);
				std::partial_sort(byWorst.begin(), byWorst.begin() + static_cast<std::ptrdiff_t>(topK), byWorst.end(),
					[](const PerfSpikeFrame& a, const PerfSpikeFrame& b) { return a.pluginUs > b.pluginUs; });
				snap.worstFrames.assign(byWorst.begin(), byWorst.begin() + static_cast<std::ptrdiff_t>(topK));
			}

			// Wall frametime stats (main thread FPS)
			const std::uint64_t wallFrames = m_wallFrames.load(std::memory_order_relaxed);
			snap.frameStats.wallFrames = wallFrames;
			snap.frameStats.wallGapFrames = m_wallGapFrames.load(std::memory_order_relaxed);
			if (wallFrames > 0u) {
				const double wallTotalMs = static_cast<double>(m_wallTotalTicks.load(std::memory_order_relaxed)) * usPerTick * 1e-3;
				const double meanWallMs = wallTotalMs / static_cast<double>(wallFrames);
				snap.frameStats.wallFpsMean = meanWallMs > 1e-4 ? (1000.0 / meanWallMs) : 0.0;
				const std::size_t wCount = static_cast<std::size_t>(std::min<std::uint64_t>(wallFrames, kWallRingSize));
				std::vector<double> wallMs;
				wallMs.reserve(wCount);
				for (std::size_t k = 0; k < wCount; ++k) {
					wallMs.push_back(static_cast<double>(m_wallRing[k].load(std::memory_order_relaxed)) * usPerTick * 1e-3);
				}
				std::sort(wallMs.begin(), wallMs.end());
				snap.frameStats.wallP50Ms = pctOf(wallMs, 0.50);
				snap.frameStats.wallP95Ms = pctOf(wallMs, 0.95);
				snap.frameStats.wallP99Ms = pctOf(wallMs, 0.99);
			}

			// Per-thread stats
			{
				std::scoped_lock lk{ m_metaLock };
				for (const auto& t : m_threads) {
					const std::uint32_t tid = t.osTid.load(std::memory_order_acquire);
					if (tid == 0u) continue;
					const std::uint64_t calls = t.calls.load(std::memory_order_relaxed);
					if (calls == 0u) continue;
					PerfThreadStats ts{};
					ts.osTid = tid;
					ts.name = t.name;
					ts.calls = calls;
					ts.playerFrames = t.playerFrames.load(std::memory_order_relaxed);
					ts.rootTotalUs = static_cast<double>(t.rootTicks.load(std::memory_order_relaxed)) * usPerTick;
					ts.meanPerPlayerFrameUs = (snap.playerFrames > 0u) ? (ts.rootTotalUs * invPlayerFrames) : 0.0;
					if (ts.name.empty()) {
						ts.name = ts.playerFrames > 0u ? "AnimationWorker(Player)" : "WorkerThread";
					}
					snap.threads.push_back(std::move(ts));
				}
			}
			std::sort(snap.threads.begin(), snap.threads.end(), [](const PerfThreadStats& a, const PerfThreadStats& b) {
				return a.rootTotalUs > b.rootTotalUs;
			});

			// Trace ring copy (lock-free seq-lock reader)
			std::shared_ptr<TraceRing> ring;
			{
				std::scoped_lock lk{ m_ringLock };
				ring = m_traceRing;
			}
			snap.traceMeta.markerCount = snap.markers.size();
			if (ring && ring->slots) {
				const std::uint64_t head = ring->head.load(std::memory_order_acquire);
				snap.traceMeta.ringCapacity = ring->capacity;
				snap.traceMeta.totalEvents = head;
				snap.traceMeta.ringWrapped = head > ring->capacity;
				const std::uint64_t count = std::min<std::uint64_t>(head, ring->capacity);
				const std::uint64_t startIdx = head - count;
				snap.traceEvents.reserve(static_cast<std::size_t>(count));
				std::uint64_t torn = 0;
				for (std::uint64_t i = startIdx; i < head; ++i) {
					const auto& slot = ring->slots[static_cast<std::size_t>(i & ring->mask)];
					const std::uint32_t seq1 = slot.seq.load(std::memory_order_acquire);
					if ((seq1 & 1u) != 0u || seq1 == 0u) {
						++torn;
						continue;
					}
					PerfTraceEvent ev{};
					ev.stage = static_cast<PerfStage>(slot.stage.load(std::memory_order_relaxed));
					ev.depth = slot.depth.load(std::memory_order_relaxed);
					ev.osTid = slot.osTid.load(std::memory_order_relaxed);
					ev.beginTicks = slot.beginTicks.load(std::memory_order_relaxed);
					ev.endTicks = slot.endTicks.load(std::memory_order_relaxed);
					ev.allocs = slot.allocs.load(std::memory_order_relaxed);
					ev.allocBytes = slot.allocBytes.load(std::memory_order_relaxed);
					const std::uint32_t seq2 = slot.seq.load(std::memory_order_acquire);
					if (seq1 != seq2 || ev.endTicks < ev.beginTicks) {
						++torn;
						continue;
					}
					snap.traceEvents.push_back(ev);
				}
				snap.traceMeta.tornEvents = torn;
				snap.traceMeta.exportedEvents = snap.traceEvents.size();
			}

			return snap;
		}

		[[nodiscard]] PerfSnapshot StopAndSnapshot(std::string_view reason = "stop", std::string_view labelOverride = {})
		{
			return Snapshot(/*stopSession=*/true, reason, labelOverride);
		}

		[[nodiscard]] static std::string FormatLogSummary(const PerfSnapshot& snap)
		{
			std::ostringstream os;
			os << std::fixed;
			os << "[PerfAudit] Label=" << snap.meta.label
			   << " | Mode=" << snap.meta.mode
			   << " | Session=" << std::setprecision(2) << snap.sessionDurationSec
			   << "s | PlayerFrames=" << snap.playerFrames
			   << " | PlayerPluginMean=" << std::setprecision(1) << snap.playerMeanTotalUs
			   << "us (p50=" << snap.frameStats.playerP50Us
			   << "us, p95=" << snap.playerP95TotalUs
			   << "us, p99=" << snap.playerP99TotalUs
			   << "us, max=" << snap.frameStats.playerMaxUs
			   << "us) | Spikes(>300us=" << snap.frameStats.spikesOver300Us
			   << ", >1ms=" << snap.frameStats.spikesOver1000Us
			   << ") | OrigCompose=" << snap.origComposeMeanUs << "us";
			if (snap.meta.allocHooks) {
				os << " | Allocs/fr=" << std::setprecision(2) << snap.frameStats.totalAllocsPerFrame
				   << " (" << std::setprecision(0) << snap.frameStats.totalAllocBytesPerFrame << " B)";
			}
			os << " | RSS=" << std::setprecision(1) << snap.meta.workingSetMb << "MB\n";

			auto sorted = snap.stages;
			std::sort(sorted.begin(), sorted.end(), [](const PerfStageStats& a, const PerfStageStats& b) {
				return a.meanPerPlayerFrameUs > b.meanPerPlayerFrameUs;
			});

			for (const auto& st : sorted) {
				char line[280]{};
				std::snprintf(line, sizeof(line),
					"[PerfAudit]   %-32s [%-12s] calls=%7llu  inc/fr=%7.2fus  self/fr=%7.2fus  p95=%7.2fus  p99=%7.2fus  max=%8.2fus  alloc/fr=%5.2f  (%5.1f%%)\n",
					st.name, st.group,
					static_cast<unsigned long long>(st.calls),
					st.meanPerPlayerFrameUs, st.selfMeanPerPlayerFrameUs,
					st.p95Us, st.p99Us, st.maxUs, st.selfAllocsPerFrame, st.pctOfPlayerTotal);
				os << line;
			}
			return os.str();
		}

		static bool WriteJson(const PerfSnapshot& snap, const std::filesystem::path& path)
		{
			ScopedAllocIgnore ignoreAlloc{};
			if (path.has_parent_path()) {
				std::error_code ec;
				std::filesystem::create_directories(path.parent_path(), ec);
			}
			std::ofstream out(path, std::ios::binary | std::ios::trunc);
			if (!out) return false;
			out << "{\n";
			out << "  \"schema_version\": 2,\n";
			out << "  \"kind\": \"ingame_runtime_profile\",\n";
			out << "  \"metadata\": {\n";
			out << "    \"plugin\": \"" << profiler_detail::EscapeJson(snap.meta.plugin) << "\",\n";
			out << "    \"mode\": \"" << profiler_detail::EscapeJson(snap.meta.mode) << "\",\n";
			out << "    \"label\": \"" << profiler_detail::EscapeJson(snap.meta.label) << "\",\n";
			out << "    \"reason\": \"" << profiler_detail::EscapeJson(snap.meta.reason) << "\",\n";
			out << "    \"started_at_utc\": \"" << profiler_detail::EscapeJson(snap.meta.startedAtUtc) << "\",\n";
			out << "    \"build_id\": \"" << profiler_detail::EscapeJson(snap.meta.buildId) << "\",\n";
			out << "    \"cpu_brand\": \"" << profiler_detail::EscapeJson(snap.meta.cpuBrand) << "\",\n";
			out << "    \"qpc_freq_mhz\": " << std::fixed << std::setprecision(3) << snap.meta.qpcFreqMHz << ",\n";
			out << "    \"dev_telemetry\": " << (snap.meta.devTelemetry ? "true" : "false") << ",\n";
			out << "    \"alloc_hooks\": " << (snap.meta.allocHooks ? "true" : "false") << ",\n";
			out << "    \"working_set_mb\": " << std::setprecision(2) << snap.meta.workingSetMb << ",\n";
			out << "    \"peak_working_set_mb\": " << snap.meta.peakWorkingSetMb << ",\n";
			out << "    \"private_bytes_mb\": " << snap.meta.privateBytesMb << "\n";
			out << "  },\n";

			out << "  \"session_duration_sec\": " << std::setprecision(3) << snap.sessionDurationSec << ",\n";
			out << "  \"player_frames\": " << snap.playerFrames << ",\n";
			out << "  \"player_mean_total_us\": " << std::setprecision(4) << snap.playerMeanTotalUs << ",\n";
			out << "  \"player_p95_total_us\": " << snap.playerP95TotalUs << ",\n";
			out << "  \"player_p99_total_us\": " << snap.playerP99TotalUs << ",\n";
			out << "  \"orig_compose_mean_us\": " << snap.origComposeMeanUs << ",\n";

			out << "  \"frame_stats\": {\n";
			out << "    \"player_p50_us\": " << std::setprecision(4) << snap.frameStats.playerP50Us << ",\n";
			out << "    \"player_max_us\": " << snap.frameStats.playerMaxUs << ",\n";
			out << "    \"player_hist_p95_us\": " << snap.frameStats.playerHistP95Us << ",\n";
			out << "    \"player_hist_p99_us\": " << snap.frameStats.playerHistP99Us << ",\n";
			out << "    \"spikes_over_300us\": " << snap.frameStats.spikesOver300Us << ",\n";
			out << "    \"spikes_over_500us\": " << snap.frameStats.spikesOver500Us << ",\n";
			out << "    \"spikes_over_1000us\": " << snap.frameStats.spikesOver1000Us << ",\n";
			out << "    \"total_allocs_per_frame\": " << snap.frameStats.totalAllocsPerFrame << ",\n";
			out << "    \"total_alloc_bytes_per_frame\": " << std::setprecision(2) << snap.frameStats.totalAllocBytesPerFrame << ",\n";
			out << "    \"wall_frames\": " << snap.frameStats.wallFrames << ",\n";
			out << "    \"wall_gap_frames\": " << snap.frameStats.wallGapFrames << ",\n";
			out << "    \"wall_fps_mean\": " << std::setprecision(2) << snap.frameStats.wallFpsMean << ",\n";
			out << "    \"wall_p50_ms\": " << std::setprecision(3) << snap.frameStats.wallP50Ms << ",\n";
			out << "    \"wall_p95_ms\": " << snap.frameStats.wallP95Ms << ",\n";
			out << "    \"wall_p99_ms\": " << snap.frameStats.wallP99Ms << "\n";
			out << "  },\n";

			out << "  \"trace_meta\": {\n";
			out << "    \"ring_capacity\": " << snap.traceMeta.ringCapacity << ",\n";
			out << "    \"total_events\": " << snap.traceMeta.totalEvents << ",\n";
			out << "    \"exported_events\": " << snap.traceMeta.exportedEvents << ",\n";
			out << "    \"ring_wrapped\": " << (snap.traceMeta.ringWrapped ? "true" : "false") << ",\n";
			out << "    \"torn_events\": " << snap.traceMeta.tornEvents << ",\n";
			out << "    \"marker_count\": " << snap.traceMeta.markerCount << "\n";
			out << "  },\n";

			out << "  \"boot_ms\": {\n";
			for (std::size_t i = 0; i < snap.bootMs.size(); ++i) {
				out << "    \"" << kBootStageNames[i] << "\": " << std::setprecision(3) << snap.bootMs[i]
				    << (i + 1 < snap.bootMs.size() ? "," : "") << "\n";
			}
			out << "  },\n";

			out << "  \"stages\": [\n";
			for (std::size_t i = 0; i < snap.stages.size(); ++i) {
				const auto& st = snap.stages[i];
				out << "    {"
				    << "\"name\": \"" << st.name << "\", "
				    << "\"group\": \"" << st.group << "\", "
				    << "\"calls\": " << st.calls << ", "
				    << "\"total_us\": " << std::setprecision(2) << st.totalUs << ", "
				    << "\"self_total_us\": " << st.selfTotalUs << ", "
				    << "\"mean_per_frame_us\": " << std::setprecision(4) << st.meanPerPlayerFrameUs << ", "
				    << "\"self_mean_per_frame_us\": " << st.selfMeanPerPlayerFrameUs << ", "
				    << "\"mean_per_call_us\": " << st.meanPerCallUs << ", "
				    << "\"self_mean_per_call_us\": " << st.selfMeanPerCallUs << ", "
				    << "\"min_us\": " << st.minUs << ", "
				    << "\"p50_us\": " << st.p50Us << ", "
				    << "\"p95_us\": " << st.p95Us << ", "
				    << "\"p99_us\": " << st.p99Us << ", "
				    << "\"max_us\": " << st.maxUs << ", "
				    << "\"hist_p50_us\": " << st.histP50Us << ", "
				    << "\"hist_p95_us\": " << st.histP95Us << ", "
				    << "\"hist_p99_us\": " << st.histP99Us << ", "
				    << "\"pct_of_player_total\": " << std::setprecision(2) << st.pctOfPlayerTotal << ", "
				    << "\"self_pct_of_player_total\": " << st.selfPctOfPlayerTotal << ", "
				    << "\"allocs\": " << st.allocs << ", "
				    << "\"alloc_bytes\": " << st.allocBytes << ", "
				    << "\"self_allocs\": " << st.selfAllocs << ", "
				    << "\"self_alloc_bytes\": " << st.selfAllocBytes << ", "
				    << "\"allocs_per_frame\": " << std::setprecision(4) << st.allocsPerFrame << ", "
				    << "\"self_allocs_per_frame\": " << st.selfAllocsPerFrame << ", "
				    << "\"alloc_bytes_per_frame\": " << std::setprecision(2) << st.allocBytesPerFrame << ", "
				    << "\"self_alloc_bytes_per_frame\": " << st.selfAllocBytesPerFrame
				    << "}" << (i + 1 < snap.stages.size() ? "," : "") << "\n";
			}
			out << "  ],\n";

			out << "  \"threads\": [\n";
			for (std::size_t i = 0; i < snap.threads.size(); ++i) {
				const auto& t = snap.threads[i];
				out << "    {"
				    << "\"os_tid\": " << t.osTid << ", "
				    << "\"name\": \"" << profiler_detail::EscapeJson(t.name) << "\", "
				    << "\"calls\": " << t.calls << ", "
				    << "\"player_frames\": " << t.playerFrames << ", "
				    << "\"root_total_us\": " << std::setprecision(2) << t.rootTotalUs << ", "
				    << "\"mean_per_player_frame_us\": " << std::setprecision(4) << t.meanPerPlayerFrameUs
				    << "}" << (i + 1 < snap.threads.size() ? "," : "") << "\n";
			}
			out << "  ],\n";

			out << "  \"worst_frames\": [\n";
			for (std::size_t i = 0; i < snap.worstFrames.size(); ++i) {
				const auto& f = snap.worstFrames[i];
				out << "    {"
				    << "\"frame\": " << f.frameIndex << ", "
				    << "\"offset_sec\": " << std::setprecision(4) << f.offsetSec << ", "
				    << "\"plugin_us\": " << std::setprecision(3) << f.pluginUs << ", "
				    << "\"orig_compose_us\": " << f.origComposeUs << ", "
				    << "\"allocs\": " << f.allocs << ", "
				    << "\"alloc_bytes\": " << f.allocBytes << ", "
				    << "\"os_tid\": " << f.osTid
				    << "}" << (i + 1 < snap.worstFrames.size() ? "," : "") << "\n";
			}
			out << "  ],\n";

			out << "  \"markers\": [\n";
			for (std::size_t i = 0; i < snap.markers.size(); ++i) {
				const auto& m = snap.markers[i];
				out << "    {"
				    << "\"offset_sec\": " << std::setprecision(4) << m.offsetSec << ", "
				    << "\"os_tid\": " << m.osTid << ", "
				    << "\"label\": \"" << profiler_detail::EscapeJson(m.label) << "\""
				    << "}" << (i + 1 < snap.markers.size() ? "," : "") << "\n";
			}
			out << "  ]\n";
			out << "}\n";
			return out.good();
		}

		// Exports standard Chrome Trace Event JSON directly viewable at https://ui.perfetto.dev.
		static bool WritePerfettoTraceJson(const PerfSnapshot& snap, const std::filesystem::path& path)
		{
			ScopedAllocIgnore ignoreAlloc{};
			if (snap.traceEvents.empty() && snap.markers.empty() && snap.frameTimeline.empty()) {
				return false;
			}
			if (path.has_parent_path()) {
				std::error_code ec;
				std::filesystem::create_directories(path.parent_path(), ec);
			}
			std::ofstream out(path, std::ios::binary | std::ios::trunc);
			if (!out) return false;

			const double usPerTick = UsPerTick();
			std::int64_t originTicks = snap.sessionStartTicks;
			if (originTicks <= 0 && !snap.traceEvents.empty()) {
				originTicks = snap.traceEvents.front().beginTicks;
				for (const auto& ev : snap.traceEvents) {
					if (ev.beginTicks < originTicks) originTicks = ev.beginTicks;
				}
			}

			const std::uint32_t pid = ::GetCurrentProcessId();
			out << "{\"displayTimeUnit\":\"ns\",\"traceEvents\":[\n";
			bool first = true;
			auto sep = [&]() {
				if (!first) out << ",\n";
				first = false;
			};

			sep();
			out << "{\"name\":\"process_name\",\"ph\":\"M\",\"pid\":" << pid
			    << ",\"args\":{\"name\":\"Starfield — OSF Locomotion ("
			    << profiler_detail::EscapeJson(snap.meta.label) << ")\"}}";

			for (const auto& t : snap.threads) {
				sep();
				out << "{\"name\":\"thread_name\",\"ph\":\"M\",\"pid\":" << pid << ",\"tid\":" << t.osTid
				    << ",\"args\":{\"name\":\"" << profiler_detail::EscapeJson(t.name) << " [" << t.osTid << "]\"}}";
			}

			// Complete duration slices ("X")
			out << std::fixed;
			for (const auto& ev : snap.traceEvents) {
				const auto stIdx = static_cast<std::size_t>(ev.stage);
				if (stIdx >= static_cast<std::size_t>(PerfStage::kCount)) continue;
				const auto& meta = kPerfStageMeta[stIdx];
				const double tsUs = std::max(0.0, static_cast<double>(ev.beginTicks - originTicks) * usPerTick);
				const double durUs = std::max(0.0, static_cast<double>(ev.endTicks - ev.beginTicks) * usPerTick);
				sep();
				out << "{\"name\":\"" << meta.name << "\",\"cat\":\"" << meta.group << "\",\"ph\":\"X\",\"pid\":" << pid
				    << ",\"tid\":" << ev.osTid
				    << ",\"ts\":" << std::setprecision(3) << tsUs
				    << ",\"dur\":" << durUs;
				if (ev.allocs > 0u || ev.depth > 0u) {
					out << ",\"args\":{\"depth\":" << static_cast<unsigned>(ev.depth);
					if (ev.allocs > 0u) {
						out << ",\"allocs\":" << ev.allocs << ",\"alloc_bytes\":" << ev.allocBytes;
					}
					out << "}";
				}
				out << "}";
			}

			// Per-frame counter track ("C") for visual spike correlation
			for (const auto& f : snap.frameTimeline) {
				const double tsUs = std::max(0.0, f.offsetSec * 1.0e6);
				sep();
				out << "{\"name\":\"PlayerFrame_us\",\"ph\":\"C\",\"pid\":" << pid
				    << ",\"ts\":" << std::setprecision(3) << tsUs
				    << ",\"args\":{\"plugin_us\":" << std::setprecision(2) << f.pluginUs
				    << ",\"orig_compose_us\":" << f.origComposeUs << "}}";
			}

			// Instant markers ("i", global scope)
			for (const auto& m : snap.markers) {
				const double tsUs = std::max(0.0, m.offsetSec * 1.0e6);
				sep();
				out << "{\"name\":\"" << profiler_detail::EscapeJson(m.label)
				    << "\",\"cat\":\"marker\",\"ph\":\"i\",\"s\":\"g\",\"pid\":" << pid
				    << ",\"tid\":" << m.osTid
				    << ",\"ts\":" << std::setprecision(3) << tsUs << "}";
			}

			out << "\n]}\n";
			return out.good();
		}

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
				if (!m_active) return;
				const std::int64_t endTicks = NowTicks();
				const AllocCounters endAllocs = CurrentThreadAllocs();
				auto& prof = RuntimeProfiler::GetSingleton();
				auto& tls = ThreadNest();

				std::uint64_t childT = 0;
				std::uint64_t childA = 0;
				std::uint64_t childB = 0;
				bool validNest = (tls.epoch == m_epoch && tls.depth > 0u);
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
			}

			// Allows ending early (e.g., player hook before calling Starfield's original compose).
			void FinishNow() noexcept
			{
				if (!m_active) return;
				// Delegate to destructor logic cleanly by invoking a helper, then disarming.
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
		struct ThreadNestState
		{
			std::uint64_t                           epoch = 0;
			std::uint32_t                           depth = 0;
			std::uint32_t                           osTid = 0;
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
		struct alignas(64) StageBucket
		{
			std::atomic<std::uint64_t>                          calls{ 0 };
			std::atomic<std::uint64_t>                          totalTicks{ 0 };
			std::atomic<std::uint64_t>                          selfTicks{ 0 };
			std::atomic<std::uint64_t>                          minTicks{ UINT64_MAX };
			std::atomic<std::uint64_t>                          maxTicks{ 0 };
			std::atomic<std::uint64_t>                          allocs{ 0 };
			std::atomic<std::uint64_t>                          allocBytes{ 0 };
			std::atomic<std::uint64_t>                          selfAllocs{ 0 };
			std::atomic<std::uint64_t>                          selfAllocBytes{ 0 };
			std::atomic<std::uint32_t>                          writeIdx{ 0 };
			std::array<std::atomic<std::uint64_t>, kHistBuckets> hist{};
			std::array<std::atomic<std::uint32_t>, kRingSize>   ring{};
		};

		struct alignas(64) ThreadBucket
		{
			std::atomic<std::uint32_t> osTid{ 0 };
			std::atomic<std::uint64_t> calls{ 0 };
			std::atomic<std::uint64_t> rootTicks{ 0 };
			std::atomic<std::uint64_t> playerFrames{ 0 };
			std::string                name; // Protected by m_metaLock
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

		void EnsureTraceRing(std::uint32_t capacity)
		{
			std::scoped_lock lk{ m_ringLock };
			if (!m_traceRing || m_traceRing->capacity != capacity) {
				m_traceRing = std::make_shared<TraceRing>(capacity);
			} else {
				m_traceRing->head.store(0u, std::memory_order_relaxed);
				if (m_traceRing->slots) {
					for (std::uint32_t i = 0; i < m_traceRing->capacity; ++i) {
						m_traceRing->slots[i].seq.store(0u, std::memory_order_relaxed);
					}
				}
			}
			m_activeTraceRing.store(m_traceRing.get(), std::memory_order_release);
		}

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
			if (idx >= m_buckets.size()) return;
			auto& b = m_buckets[idx];
			const auto uTicks = static_cast<std::uint64_t>(std::max<std::int64_t>(0, elapsedTicks));
			const auto uSelf = static_cast<std::uint64_t>(std::max<std::int64_t>(0, selfTicks));

			b.calls.fetch_add(1u, std::memory_order_relaxed);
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

			const std::uint32_t ringSlot = b.writeIdx.fetch_add(1u, std::memory_order_relaxed) & static_cast<std::uint32_t>(kRingMask);
			const std::uint32_t clamped = uTicks > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(uTicks);
			b.ring[ringSlot].store(clamped, std::memory_order_relaxed);

			// Include rejected NPC updates in worker totals.
			auto& tls = ThreadNest();
			if (auto* tb = FindOrRegisterThread(tls.osTid)) {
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

		void ResetBuckets() noexcept
		{
			for (auto& b : m_buckets) {
				b.calls.store(0u, std::memory_order_relaxed);
				b.totalTicks.store(0u, std::memory_order_relaxed);
				b.selfTicks.store(0u, std::memory_order_relaxed);
				b.minTicks.store(UINT64_MAX, std::memory_order_relaxed);
				b.maxTicks.store(0u, std::memory_order_relaxed);
				b.allocs.store(0u, std::memory_order_relaxed);
				b.allocBytes.store(0u, std::memory_order_relaxed);
				b.selfAllocs.store(0u, std::memory_order_relaxed);
				b.selfAllocBytes.store(0u, std::memory_order_relaxed);
				b.writeIdx.store(0u, std::memory_order_relaxed);
				for (auto& h : b.hist) h.store(0u, std::memory_order_relaxed);
				for (auto& slot : b.ring) slot.store(0u, std::memory_order_relaxed);
			}
			for (auto& t : m_threads) {
				t.calls.store(0u, std::memory_order_relaxed);
				t.rootTicks.store(0u, std::memory_order_relaxed);
				t.playerFrames.store(0u, std::memory_order_relaxed);
			}
			m_frameWriteIdx.store(0u, std::memory_order_relaxed);
			m_spikesOver300.store(0u, std::memory_order_relaxed);
			m_spikesOver500.store(0u, std::memory_order_relaxed);
			m_spikesOver1000.store(0u, std::memory_order_relaxed);
			for (auto& f : m_frameRing) {
				f.endTicks.store(0, std::memory_order_relaxed);
				f.pluginTicks.store(0u, std::memory_order_relaxed);
				f.origComposeTicks.store(0u, std::memory_order_relaxed);
				f.allocs.store(0u, std::memory_order_relaxed);
				f.allocBytes.store(0u, std::memory_order_relaxed);
				f.osTid.store(0u, std::memory_order_relaxed);
			}
			m_wallFrames.store(0u, std::memory_order_relaxed);
			m_wallGapFrames.store(0u, std::memory_order_relaxed);
			m_wallTotalTicks.store(0u, std::memory_order_relaxed);
			m_wallWriteIdx.store(0u, std::memory_order_relaxed);
			for (auto& w : m_wallRing) w.store(0u, std::memory_order_relaxed);
		}

		std::atomic<ProfilerMode>                                                m_mode{ ProfilerMode::kOff };
		std::atomic<std::uint64_t>                                               m_epoch{ 1u };
		std::atomic<std::int64_t>                                                m_startTicks{ 0 };
		std::atomic<std::uint32_t>                                               m_desiredTraceCapacity{ kDefaultTraceRingCapacity };
		std::array<std::atomic<double>, static_cast<std::size_t>(BootStage::kCount)> m_bootMs{};
		std::array<StageBucket, static_cast<std::size_t>(PerfStage::kCount)>     m_buckets{};
		std::array<ThreadBucket, kMaxThreads>                                    m_threads{};
		std::atomic<std::uint64_t>                                               m_frameWriteIdx{ 0 };
		std::atomic<std::uint64_t>                                               m_spikesOver300{ 0 };
		std::atomic<std::uint64_t>                                               m_spikesOver500{ 0 };
		std::atomic<std::uint64_t>                                               m_spikesOver1000{ 0 };
		std::array<FrameSlot, kFrameRingSize>                                    m_frameRing{};
		std::atomic<std::int64_t>                                                m_lastMainFrameTicks{ 0 };
		std::atomic<std::uint64_t>                                               m_wallFrames{ 0 };
		std::atomic<std::uint64_t>                                               m_wallGapFrames{ 0 };
		std::atomic<std::uint64_t>                                               m_wallTotalTicks{ 0 };
		std::atomic<std::uint32_t>                                               m_wallWriteIdx{ 0 };
		std::array<std::atomic<std::uint32_t>, kWallRingSize>                    m_wallRing{};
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
