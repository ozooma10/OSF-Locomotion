#include "Telemetry/ProfilerHost.h"

#if OSF_LOCOMOTION_PROFILING

#include "Telemetry/RuntimeProfiler.h"

#include <ShlObj.h>
#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>

namespace OSF::Locomotion::Telemetry
{
	namespace
	{
		constexpr std::size_t kMaxCommandBytes = 64u * 1024u;
		constexpr double      kPollIntervalSec = 0.50;

		std::filesystem::path ResolveProfilesDirectory()
		{
			std::filesystem::path base;
			PWSTR docs = nullptr;
			if (SUCCEEDED(::SHGetKnownFolderPath(FOLDERID_Documents, 0, nullptr, &docs)) && docs) {
				base = std::filesystem::path(docs) / L"My Games" / L"Starfield" / L"SFSE" / L"Logs" / L"OSF Locomotion" / L"profiles";
				::CoTaskMemFree(docs);
			} else {
				base = std::filesystem::path(L"OSF_Locomotion_Profiles");
			}
			std::error_code ec;
			std::filesystem::create_directories(base, ec);
			return base;
		}

		std::string SanitizeLabel(std::string_view a_label)
		{
			std::string out;
			out.reserve(std::min<std::size_t>(a_label.size(), 48u));
			for (const char c : a_label) {
				if (out.size() >= 48u) break;
				if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_') {
					out.push_back(c);
				} else if (c == ' ' || c == '.' || c == '/' || c == '\\') {
					out.push_back('-');
				}
			}
			return out.empty() ? "session" : out;
		}

		std::string MakeLocalTimestamp()
		{
			const auto now = std::chrono::system_clock::now();
			const std::time_t tt = std::chrono::system_clock::to_time_t(now);
			std::tm tmLocal{};
			localtime_s(&tmLocal, &tt);
			char buf[32]{};
			std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
				tmLocal.tm_year + 1900, tmLocal.tm_mon + 1, tmLocal.tm_mday,
				tmLocal.tm_hour, tmLocal.tm_min, tmLocal.tm_sec);
			return buf;
		}

		bool AtomicWriteFile(const std::filesystem::path& a_target, const std::string& a_content)
		{
			const auto tmp = std::filesystem::path(a_target.wstring() + L".tmp");
			{
				std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
				if (!out) return false;
				out.write(a_content.data(), static_cast<std::streamsize>(a_content.size()));
				out.flush();
				if (!out.good()) return false;
			}
			if (::MoveFileExW(tmp.c_str(), a_target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
				return true;
			}
			std::error_code ec;
			std::filesystem::remove(tmp, ec);
			return false;
		}

		// Minimal, strict flat-JSON key extractors for command.json (zero external JSON dependency).
		std::optional<std::string> ExtractJsonString(std::string_view a_json, std::string_view a_key)
		{
			const std::string needle = "\"" + std::string(a_key) + "\"";
			std::size_t pos = a_json.find(needle);
			if (pos == std::string_view::npos) return std::nullopt;
			pos += needle.size();
			while (pos < a_json.size() && (a_json[pos] == ' ' || a_json[pos] == '\t' || a_json[pos] == '\r' || a_json[pos] == '\n')) ++pos;
			if (pos >= a_json.size() || a_json[pos] != ':') return std::nullopt;
			++pos;
			while (pos < a_json.size() && (a_json[pos] == ' ' || a_json[pos] == '\t' || a_json[pos] == '\r' || a_json[pos] == '\n')) ++pos;
			if (pos >= a_json.size() || a_json[pos] != '"') return std::nullopt;
			++pos;
			std::string out;
			while (pos < a_json.size()) {
				const char c = a_json[pos++];
				if (c == '"') return out;
				if (c == '\\' && pos < a_json.size()) {
					const char esc = a_json[pos++];
					switch (esc) {
					case '"':  out.push_back('"'); break;
					case '\\': out.push_back('\\'); break;
					case '/':  out.push_back('/'); break;
					case 'n':  out.push_back('\n'); break;
					case 'r':  out.push_back('\r'); break;
					case 't':  out.push_back('\t'); break;
					default:   out.push_back(esc); break;
					}
				} else {
					out.push_back(c);
				}
			}
			return std::nullopt;
		}

		std::optional<bool> ExtractJsonBool(std::string_view a_json, std::string_view a_key)
		{
			const std::string needle = "\"" + std::string(a_key) + "\"";
			std::size_t pos = a_json.find(needle);
			if (pos == std::string_view::npos) return std::nullopt;
			pos += needle.size();
			while (pos < a_json.size() && (a_json[pos] == ' ' || a_json[pos] == '\t' || a_json[pos] == '\r' || a_json[pos] == '\n')) ++pos;
			if (pos >= a_json.size() || a_json[pos] != ':') return std::nullopt;
			++pos;
			while (pos < a_json.size() && (a_json[pos] == ' ' || a_json[pos] == '\t' || a_json[pos] == '\r' || a_json[pos] == '\n')) ++pos;
			if (a_json.substr(pos).starts_with("true")) return true;
			if (a_json.substr(pos).starts_with("false")) return false;
			return std::nullopt;
		}

		std::optional<std::uint64_t> ExtractJsonUint(std::string_view a_json, std::string_view a_key)
		{
			const std::string needle = "\"" + std::string(a_key) + "\"";
			std::size_t pos = a_json.find(needle);
			if (pos == std::string_view::npos) return std::nullopt;
			pos += needle.size();
			while (pos < a_json.size() && (a_json[pos] == ' ' || a_json[pos] == '\t' || a_json[pos] == '\r' || a_json[pos] == '\n')) ++pos;
			if (pos >= a_json.size() || a_json[pos] != ':') return std::nullopt;
			++pos;
			while (pos < a_json.size() && (a_json[pos] == ' ' || a_json[pos] == '\t' || a_json[pos] == '\r' || a_json[pos] == '\n')) ++pos;
			if (pos >= a_json.size() || a_json[pos] < '0' || a_json[pos] > '9') return std::nullopt;
			std::uint64_t val = 0;
			while (pos < a_json.size() && a_json[pos] >= '0' && a_json[pos] <= '9') {
				val = val * 10u + static_cast<std::uint64_t>(a_json[pos++] - '0');
			}
			return val;
		}

		std::optional<ProfilerMode> ParseMode(std::string_view a_s)
		{
			if (a_s == "off") return ProfilerMode::kOff;
			if (a_s == "stats") return ProfilerMode::kStats;
			if (a_s == "trace") return ProfilerMode::kTrace;
			return std::nullopt;
		}

		struct DumpRecord
		{
			bool        valid = false;
			std::string at;
			std::string label;
			std::string reason;
			std::string statsPath;
			std::string tracePath;
			std::string error;
		};

		struct CommandRecord
		{
			bool        valid = false;
			std::string at;
			std::string command;
			bool        ok = true;
			std::string message;
		};

		struct HostState
		{
			std::mutex            lock;
			bool                  initialized = false;
			bool                  statusDirty = false;
			std::filesystem::path dir;
			std::string           dllVersion;
			std::string           gameVersion;
			std::string           buildId;
			std::string           label = "session";
			std::string           captureStartedAt;
			bool                  autoDumpOnWorldReset = false;
			std::uint64_t         sequence = 0;
			CommandRecord         lastCommand{};
			DumpRecord            lastDump{};
		};

		// Intentionally leaked process-lifetime state so detached dump writer threads never race static destruction.
		HostState& GetState() noexcept
		{
			static auto* s = new HostState();
			return *s;
		}

		std::atomic_bool         g_writing{ false };
		std::atomic_bool         g_ipcManaged{ false };
		std::atomic_bool         g_namedMainThread{ false };
		std::atomic<std::int64_t> g_lastPollTicks{ 0 };

		// Caller holds st.lock.
		void WriteStatusLocked(HostState& a_st)
		{
			ScopedAllocIgnore ignoreAlloc{};
			if (a_st.dir.empty()) return;
			a_st.statusDirty = true;

			auto& prof = RuntimeProfiler::GetSingleton();
			std::ostringstream os;
			os << "{\n";
			os << "  \"sequence\": " << ++a_st.sequence << ",\n";
			os << "  \"build\": \"" << Build::kProfilingBuildMarker << "\",\n";
			os << "  \"dllVersion\": \"" << profiler_detail::EscapeJson(a_st.dllVersion) << "\",\n";
			os << "  \"buildId\": \"" << profiler_detail::EscapeJson(a_st.buildId) << "\",\n";
			os << "  \"gameVersion\": \"" << profiler_detail::EscapeJson(a_st.gameVersion) << "\",\n";
			os << "  \"devTelemetry\": " << (Build::kDevTelemetry ? "true" : "false") << ",\n";
			os << "  \"allocHooks\": " << (Build::kProfilingAllocHooks ? "true" : "false") << ",\n";
			os << "  \"mode\": \"" << ProfilerModeName(prof.Mode()) << "\",\n";
			os << "  \"label\": \"" << profiler_detail::EscapeJson(a_st.label) << "\",\n";
			os << "  \"captureStartedAt\": \"" << profiler_detail::EscapeJson(a_st.captureStartedAt) << "\",\n";
			os << "  \"autoDump\": " << (a_st.autoDumpOnWorldReset ? "true" : "false") << ",\n";
			os << "  \"ringEvents\": " << prof.TraceRingCapacity() << ",\n";
			os << "  \"busy\": " << (g_writing.load(std::memory_order_acquire) ? "true" : "false") << ",\n";
			os << "  \"dir\": \"" << profiler_detail::EscapeJson(a_st.dir.string()) << "\",\n";
			if (a_st.lastCommand.valid) {
				os << "  \"lastCommand\": {"
				   << "\"at\": \"" << profiler_detail::EscapeJson(a_st.lastCommand.at) << "\", "
				   << "\"command\": \"" << profiler_detail::EscapeJson(a_st.lastCommand.command) << "\", "
				   << "\"ok\": " << (a_st.lastCommand.ok ? "true" : "false") << ", "
				   << "\"message\": \"" << profiler_detail::EscapeJson(a_st.lastCommand.message) << "\""
				   << "},\n";
			} else {
				os << "  \"lastCommand\": null,\n";
			}
			if (a_st.lastDump.valid) {
				os << "  \"lastDump\": {"
				   << "\"at\": \"" << profiler_detail::EscapeJson(a_st.lastDump.at) << "\", "
				   << "\"label\": \"" << profiler_detail::EscapeJson(a_st.lastDump.label) << "\", "
				   << "\"reason\": \"" << profiler_detail::EscapeJson(a_st.lastDump.reason) << "\", "
				   << "\"stats\": " << (a_st.lastDump.statsPath.empty() ? "null" : ("\"" + profiler_detail::EscapeJson(a_st.lastDump.statsPath) + "\"")) << ", "
				   << "\"trace\": " << (a_st.lastDump.tracePath.empty() ? "null" : ("\"" + profiler_detail::EscapeJson(a_st.lastDump.tracePath) + "\"")) << ", "
				   << "\"error\": " << (a_st.lastDump.error.empty() ? "null" : ("\"" + profiler_detail::EscapeJson(a_st.lastDump.error) + "\""))
				   << "},\n";
			} else {
				os << "  \"lastDump\": null,\n";
			}
			os << "  \"updatedAt\": \"" << profiler_detail::UtcNowIso() << "\"\n";
			os << "}\n";

			a_st.statusDirty = !AtomicWriteFile(a_st.dir / L"status.json", os.str());
		}

		bool LaunchAsyncDump(std::string a_label, std::string a_reason, bool a_stopAfter, bool a_resetAfter)
		{
			ScopedAllocIgnore ignoreAlloc{};
			auto& st = GetState();
			if (g_writing.exchange(true, std::memory_order_acq_rel)) {
				REX::WARN("[PerfHost] dump '{}' skipped: previous dump still writing", a_label);
				return false;
			}

			try {
				auto& prof = RuntimeProfiler::GetSingleton();
				auto snap = std::make_shared<PerfSnapshot>(prof.Snapshot(a_stopAfter, a_reason, a_label));
				if (a_stopAfter) {
					g_ipcManaged.store(false, std::memory_order_release);
				} else if (a_resetAfter) {
					prof.ResetSession();
				}

				std::filesystem::path dir;
				std::string effectiveLabel;
				{
					std::scoped_lock lk{ st.lock };
					dir = st.dir;
					effectiveLabel = a_label.empty() ? st.label : a_label;
					if (a_resetAfter && !a_stopAfter) {
						st.captureStartedAt = profiler_detail::UtcNowIso();
					}
					WriteStatusLocked(st);
				}

				std::thread([snap = std::move(snap), dir = std::move(dir), effectiveLabel = std::move(effectiveLabel), reason = std::move(a_reason)]() mutable {
					ScopedAllocIgnore bgIgnore{};
					DumpRecord rec{};
					rec.valid = true;
					rec.at = profiler_detail::UtcNowIso();
					rec.label = effectiveLabel;
					rec.reason = reason;
					try {
						const std::string stamp = MakeLocalTimestamp();
						const std::string safeLabel = SanitizeLabel(effectiveLabel);
						const std::string stem = "perf_" + stamp + "_" + safeLabel;
						const auto statsFile = dir / (stem + ".json");
						if (RuntimeProfiler::WriteJson(*snap, statsFile)) {
							rec.statsPath = statsFile.string();
							REX::INFO("[PerfHost] Saved stats profile -> '{}'", rec.statsPath);
						} else {
							rec.error = "Failed to write stats JSON";
						}

						if (!snap->traceEvents.empty() || !snap->markers.empty()) {
							const auto traceFile = dir / (stem + ".trace.json");
							if (RuntimeProfiler::WritePerfettoTraceJson(*snap, traceFile)) {
								rec.tracePath = traceFile.string();
								REX::INFO("[PerfHost] Saved Perfetto trace ({} events) -> '{}'",
									snap->traceEvents.size(), rec.tracePath);
							}
						}

						const std::string summary = RuntimeProfiler::FormatLogSummary(*snap);
						std::istringstream iss(summary);
						std::string line;
						while (std::getline(iss, line)) {
							if (!line.empty()) REX::INFO("{}", line);
						}
					} catch (const std::exception& e) {
						rec.error = e.what();
						REX::ERROR("[PerfHost] dump thread failed: {}", e.what());
					} catch (...) {
						rec.error = "unknown error";
						REX::ERROR("[PerfHost] dump thread failed with unknown exception");
					}

					auto& hostSt = GetState();
					std::scoped_lock lk{ hostSt.lock };
					hostSt.lastDump = std::move(rec);
					g_writing.store(false, std::memory_order_release);
					WriteStatusLocked(hostSt);
				}).detach();
				return true;
			} catch (const std::exception& e) {
				g_writing.store(false, std::memory_order_release);
				REX::ERROR("[PerfHost] Failed to start async dump: {}", e.what());
				return false;
			}
		}

		void ProcessCommandText(std::string_view a_text)
		{
			ScopedAllocIgnore ignoreAlloc{};
			auto& st = GetState();
			auto& prof = RuntimeProfiler::GetSingleton();

			const auto cmdOpt = ExtractJsonString(a_text, "command");
			const std::string cmd = cmdOpt.value_or("");
			const auto modeStr = ExtractJsonString(a_text, "mode");
			const auto labelOpt = ExtractJsonString(a_text, "label");
			const auto autoDumpOpt = ExtractJsonBool(a_text, "autoDump");
			const auto resetOpt = ExtractJsonBool(a_text, "reset");
			const auto stopOpt = ExtractJsonBool(a_text, "stop");
			const auto ringOpt = ExtractJsonUint(a_text, "ringEvents");

			if (ringOpt) {
				prof.SetTraceRingCapacity(static_cast<std::uint32_t>(*ringOpt));
			}
			if (autoDumpOpt) {
				std::scoped_lock lk{ st.lock };
				st.autoDumpOnWorldReset = *autoDumpOpt;
			}

			CommandRecord rec{};
			rec.valid = true;
			rec.at = profiler_detail::UtcNowIso();
			rec.command = cmd;
			rec.ok = true;

			if (cmd == "start") {
				const ProfilerMode mode = modeStr ? ParseMode(*modeStr).value_or(ProfilerMode::kStats) : ProfilerMode::kStats;
				const std::string label = labelOpt.value_or("session");
				prof.StartSession(mode, label);
				g_ipcManaged.store(mode != ProfilerMode::kOff, std::memory_order_release);
				{
					std::scoped_lock lk{ st.lock };
					st.label = label;
					st.captureStartedAt = profiler_detail::UtcNowIso();
					rec.message = std::string("started mode=") + ProfilerModeName(mode) + " label=" + label;
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
				REX::INFO("[PerfHost] Session STARTED (mode={}, label={}, ringEvents={})",
					ProfilerModeName(mode), label, prof.TraceRingCapacity());
			} else if (cmd == "stop") {
				const bool doDump = ExtractJsonBool(a_text, "dump").value_or(false);
				if (doDump) {
					const std::string label = labelOpt.value_or("");
					rec.ok = LaunchAsyncDump(label, "ipc-stop", /*a_stopAfter=*/true, /*a_resetAfter=*/false);
					rec.message = rec.ok ? "stopped and queued dump" : "dump busy";
				} else {
					prof.SetMode(ProfilerMode::kOff);
					g_ipcManaged.store(false, std::memory_order_release);
					rec.message = "stopped";
				}
				{
					std::scoped_lock lk{ st.lock };
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
				REX::INFO("[PerfHost] Session STOPPED");
			} else if (cmd == "dump") {
				const std::string label = labelOpt.value_or("");
				const bool doStop = stopOpt.value_or(false);
				const bool doReset = resetOpt.value_or(false);
				rec.ok = LaunchAsyncDump(label, "ipc-dump", doStop, doReset);
				rec.message = rec.ok ? "dump queued" : "previous dump still writing";
				{
					std::scoped_lock lk{ st.lock };
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
			} else if (cmd == "mark") {
				const std::string markLabel = labelOpt.value_or("mark");
				prof.Mark(markLabel);
				rec.message = "marked " + markLabel;
				{
					std::scoped_lock lk{ st.lock };
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
				REX::INFO("[PerfHost] Timeline mark '{}'", markLabel);
			} else if (cmd == "reset") {
				prof.ResetSession();
				rec.message = "counters reset";
				{
					std::scoped_lock lk{ st.lock };
					st.captureStartedAt = profiler_detail::UtcNowIso();
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
				REX::INFO("[PerfHost] Counters RESET");
			} else if (cmd == "status") {
				rec.message = "ok";
				{
					std::scoped_lock lk{ st.lock };
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
			} else {
				rec.ok = false;
				rec.message = "unknown command: " + cmd;
				{
					std::scoped_lock lk{ st.lock };
					st.lastCommand = rec;
					WriteStatusLocked(st);
				}
				REX::WARN("[PerfHost] Unknown IPC command '{}'", cmd);
			}
		}

		void PollCommandFile()
		{
			ScopedAllocIgnore ignoreAlloc{};
			auto& st = GetState();
			std::filesystem::path dir;
			bool dirty = false;
			{
				std::scoped_lock lk{ st.lock };
				if (!st.initialized) return;
				dir = st.dir;
				dirty = st.statusDirty;
			}

			const auto cmdPath = dir / L"command.json";
			std::error_code ec;
			if (std::filesystem::exists(cmdPath, ec) && !ec) {
				std::string content;
				{
					std::ifstream in(cmdPath, std::ios::binary);
					if (in) {
						std::ostringstream ss;
						ss << in.rdbuf();
						content = ss.str();
					}
				}
				std::filesystem::remove(cmdPath, ec);
				if (!content.empty() && content.size() <= kMaxCommandBytes) {
					ProcessCommandText(content);
				}
				return;
			}

			if (dirty) {
				std::scoped_lock lk{ st.lock };
				WriteStatusLocked(st);
			}
		}
	}

	void ProfilerHost::Initialize(std::string_view a_dllVersion, std::string_view a_gameVersion)
	{
		ScopedAllocIgnore ignoreAlloc{};
		auto& st = GetState();
		std::scoped_lock lk{ st.lock };
		st.dir = ResolveProfilesDirectory();
		st.dllVersion = std::string(a_dllVersion);
		st.gameVersion = std::string(a_gameVersion);
		st.buildId = profiler_detail::QueryOwnModuleBuildId();
		st.initialized = true;
		WriteStatusLocked(st);
		REX::INFO("[PerfHost] Live profiler IPC ready -> '{}' (devTelemetry={}, allocHooks={})",
			st.dir.string(),
			Build::kDevTelemetry ? "yes" : "no",
			Build::kProfilingAllocHooks ? "yes" : "no");
	}

	void ProfilerHost::OnMainThreadFrame() noexcept
	{
		if (!g_namedMainThread.exchange(true, std::memory_order_relaxed)) {
			RuntimeProfiler::GetSingleton().NameCurrentThread("StarfieldMainThread");
		}
		RuntimeProfiler::GetSingleton().OnMainThreadFrame();

		const std::int64_t now = RuntimeProfiler::NowTicks();
		std::int64_t prev = g_lastPollTicks.load(std::memory_order_relaxed);
		const std::int64_t intervalTicks = static_cast<std::int64_t>(kPollIntervalSec * RuntimeProfiler::QpcFreqHz());
		if (prev != 0 && (now - prev) < intervalTicks) {
			return;
		}
		if (!g_lastPollTicks.compare_exchange_strong(prev, now, std::memory_order_acq_rel)) {
			return;
		}
		try {
			PollCommandFile();
		} catch (...) {
		}
	}

	void ProfilerHost::OnWorldReset(const char* a_reason)
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		if (!prof.IsActive()) return;
		const std::string tag = std::string("world-reset:") + (a_reason ? a_reason : "unknown");
		prof.Mark(tag);
		bool shouldAutoDump = false;
		std::string label;
		{
			auto& st = GetState();
			std::scoped_lock lk{ st.lock };
			shouldAutoDump = st.autoDumpOnWorldReset;
			label = st.label;
		}
		if (shouldAutoDump) {
			(void)LaunchAsyncDump(label, tag, /*a_stopAfter=*/false, /*a_resetAfter=*/true);
		}
	}

	void ProfilerHost::NotifyExternalSessionActive(bool a_active) noexcept
	{
		if (!a_active) {
			g_ipcManaged.store(false, std::memory_order_release);
		}
	}

	bool ProfilerHost::IsIpcManagedSession() const noexcept
	{
		return g_ipcManaged.load(std::memory_order_acquire);
	}
}

#endif
