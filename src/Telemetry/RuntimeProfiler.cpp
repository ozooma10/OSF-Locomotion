// Out-of-line session lifecycle, snapshot aggregation, and JSON/Perfetto export
// for OSF Locomotion's RuntimeProfiler. Compiled out when OSF_LOCOMOTION_PROFILING == 0.

#include "Telemetry/RuntimeProfiler.h"

#if OSF_LOCOMOTION_PROFILING

#include <Psapi.h>
#include <intrin.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace OSF::Locomotion::Telemetry
{
	namespace
	{
		struct ProcessMemoryMb
		{
			double workingSetMb = 0.0;
			double peakWorkingSetMb = 0.0;
			double privateBytesMb = 0.0;
		};

		std::string DetectCpuBrand()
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

		ProcessMemoryMb QueryProcessMemoryMb() noexcept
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

	namespace profiler_detail
	{
		std::string EscapeJson(std::string_view s)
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

		std::string UtcNowIso()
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

		std::string QueryOwnModuleBuildId()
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
	}

	// MSVC still evaluates '= default' at compile time.
	RuntimeProfiler::RuntimeProfiler() noexcept {}
	RuntimeProfiler RuntimeProfiler::s_instance;

	void RuntimeProfiler::NameCurrentThread(const char* name) noexcept
	{
		if (!name || !*name) return;
		const std::uint32_t tid = ::GetCurrentThreadId();
		auto* slot = FindOrRegisterThread(tid);
		if (!slot) return;
		std::scoped_lock lk{ m_metaLock };
		slot->name = name;
	}

	void RuntimeProfiler::StartSession(ProfilerMode mode, std::string_view label)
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

	void RuntimeProfiler::SetMode(ProfilerMode mode)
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

	void RuntimeProfiler::ResetSession()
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

	void RuntimeProfiler::Mark(std::string_view label)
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

	PerfSnapshot RuntimeProfiler::Snapshot(bool stopSession, std::string_view reason, std::string_view labelOverride)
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
		static const std::string kCpu = DetectCpuBrand();
		static const std::string kBuildId = profiler_detail::QueryOwnModuleBuildId();
		snap.meta.cpuBrand = kCpu;
		snap.meta.buildId = kBuildId;
		const auto mem = QueryProcessMemoryMb();
		snap.meta.workingSetMb = mem.workingSetMb;
		snap.meta.peakWorkingSetMb = mem.peakWorkingSetMb;
		snap.meta.privateBytesMb = mem.privateBytesMb;

		for (std::size_t i = 0; i < m_bootMs.size(); ++i) {
			snap.bootMs[i] = m_bootMs[i].load(std::memory_order_relaxed);
		}

		using Totals = StageTotals<std::uint64_t>;
		std::array<Totals, kStageCount> totals{};
		const auto merge = [&](const StageRow& stages) {
			for (std::size_t i = 0; i < kStageCount; ++i) {
				const auto& src = stages[i];
				auto& dst = totals[i];
				dst.totalTicks += src.totalTicks.load(std::memory_order_relaxed);
				dst.selfTicks += src.selfTicks.load(std::memory_order_relaxed);
				dst.minTicks = std::min(dst.minTicks, src.minTicks.load(std::memory_order_relaxed));
				dst.maxTicks = std::max(dst.maxTicks, src.maxTicks.load(std::memory_order_relaxed));
				dst.allocs += src.allocs.load(std::memory_order_relaxed);
				dst.allocBytes += src.allocBytes.load(std::memory_order_relaxed);
				dst.selfAllocs += src.selfAllocs.load(std::memory_order_relaxed);
				dst.selfAllocBytes += src.selfAllocBytes.load(std::memory_order_relaxed);
				for (std::size_t h = 0; h < kHistBuckets; ++h) {
					dst.hist[h] += src.hist[h].load(std::memory_order_relaxed);
				}
			}
		};
		for (const auto& worker : m_threads) {
			if (worker.osTid.load(std::memory_order_acquire)) merge(worker.stages);
		}
		merge(m_overflow);
		constexpr auto kPlayer = static_cast<std::size_t>(PerfStage::kHookModelNodePlayerTotal);
		snap.playerFrames = m_calls[kPlayer].load(std::memory_order_relaxed);
		const double playerTotalUs = static_cast<double>(totals[kPlayer].totalTicks) * usPerTick;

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

		auto histPctUs = [&](const Totals& bucket, std::uint64_t total, std::uint64_t maxTicks, double p) noexcept -> double {
			if (total == 0u) return 0.0;
			const std::uint64_t target = std::max<std::uint64_t>(
				1u, static_cast<std::uint64_t>(std::ceil(std::clamp(p, 0.0, 1.0) * static_cast<double>(total))));
			std::uint64_t acc = 0;
			for (std::size_t b = 0; b < kHistBuckets; ++b) {
				acc += bucket.hist[b];
				if (acc >= target) {
					const std::uint64_t upperTicks = (b == 0u) ? 0u : ((b >= 63u) ? maxTicks : ((1ULL << b) - 1ULL));
					const std::uint64_t clampedTicks = std::min(upperTicks, maxTicks);
					return static_cast<double>(clampedTicks) * usPerTick;
				}
			}
			return static_cast<double>(maxTicks) * usPerTick;
		};

		snap.stages.reserve(kStageCount);
		const double invPlayerFrames = (snap.playerFrames > 0u) ? (1.0 / static_cast<double>(snap.playerFrames)) : 0.0;

		for (std::size_t i = 0; i < kStageCount; ++i) {
			const auto& b = totals[i];
			const std::uint64_t calls = m_calls[i].load(std::memory_order_relaxed);
			if (calls == 0u) continue;

			const std::uint64_t rawTotalTicks = b.totalTicks;
			const std::uint64_t rawSelfTicks = b.selfTicks;
			const std::uint64_t rawMinTicks = b.minTicks;
			const std::uint64_t rawMaxTicks = b.maxTicks;

			const double totalUs = static_cast<double>(rawTotalTicks) * usPerTick;
			const double selfTotalUs = static_cast<double>(rawSelfTicks) * usPerTick;
			const double minUs = (rawMinTicks == UINT64_MAX) ? 0.0 : (static_cast<double>(rawMinTicks) * usPerTick);
			const double maxUs = static_cast<double>(rawMaxTicks) * usPerTick;

			const std::size_t ringCount = static_cast<std::size_t>(std::min<std::uint64_t>(calls, kRingSize));
			scratch.clear();
			for (std::size_t k = 0; k < ringCount; ++k) {
				scratch.push_back(static_cast<double>(m_recent[k][i].load(std::memory_order_relaxed)) * usPerTick);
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

			st.allocs = b.allocs;
			st.allocBytes = b.allocBytes;
			st.selfAllocs = b.selfAllocs;
			st.selfAllocBytes = b.selfAllocBytes;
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

	std::string RuntimeProfiler::FormatLogSummary(const PerfSnapshot& snap)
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

	bool RuntimeProfiler::WriteJson(const PerfSnapshot& snap, const std::filesystem::path& path)
	{
		ScopedAllocIgnore ignoreAlloc{};
		if (path.has_parent_path()) {
			std::error_code ec;
			std::filesystem::create_directories(path.parent_path(), ec);
		}
		std::ofstream out(path, std::ios::binary | std::ios::trunc);
		if (!out) return false;
		out << "{\n";
		out << "  \"schema_version\": 1,\n";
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

	bool RuntimeProfiler::WritePerfettoTraceJson(const PerfSnapshot& snap, const std::filesystem::path& path)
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

	void RuntimeProfiler::EnsureTraceRing(std::uint32_t capacity)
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

	void RuntimeProfiler::ResetBuckets() noexcept
	{
		const auto reset = [](StageRow& stages) {
			for (auto& b : stages) {
				b.totalTicks.store(0u, std::memory_order_relaxed);
				b.selfTicks.store(0u, std::memory_order_relaxed);
				b.minTicks.store(UINT64_MAX, std::memory_order_relaxed);
				b.maxTicks.store(0u, std::memory_order_relaxed);
				b.allocs.store(0u, std::memory_order_relaxed);
				b.allocBytes.store(0u, std::memory_order_relaxed);
				b.selfAllocs.store(0u, std::memory_order_relaxed);
				b.selfAllocBytes.store(0u, std::memory_order_relaxed);
				for (auto& h : b.hist) h.store(0u, std::memory_order_relaxed);
			}
		};
		reset(m_overflow);
		for (auto& count : m_calls) count.store(0u, std::memory_order_relaxed);
		for (auto& row : m_recent) {
			for (auto& slot : row) slot.store(0u, std::memory_order_relaxed);
		}
		for (auto& t : m_threads) {
			if (t.osTid.load(std::memory_order_acquire)) reset(t.stages);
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
}

#endif
