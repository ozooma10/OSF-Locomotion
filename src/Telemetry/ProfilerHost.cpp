#include "Telemetry/ProfilerHost.h"

#if OSF_LOCOMOTION_PROFILING

#include "Telemetry/ProfilerCommands.h"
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
#include <exception>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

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

		std::string SanitizeLabel(std::string_view label)
		{
			std::string out;
			out.reserve(std::min<std::size_t>(label.size(), 48u));
			for (const char c : label) {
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

		bool AtomicWriteFile(const std::filesystem::path& target, const std::string& content)
		{
			const auto tmp = std::filesystem::path(target.wstring() + L".tmp");
			{
				std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
				if (!out) return false;
				out.write(content.data(), static_cast<std::streamsize>(content.size()));
				out.flush();
				if (!out.good()) return false;
			}
			if (::MoveFileExW(tmp.c_str(), target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
				return true;
			}
			std::error_code ec;
			std::filesystem::remove(tmp, ec);
			return false;
		}

		// Minimal, strict flat-JSON key extractors for command.json (zero external JSON dependency).
		std::optional<std::string> ExtractJsonString(std::string_view json, std::string_view key)
		{
			const std::string needle = "\"" + std::string(key) + "\"";
			std::size_t pos = json.find(needle);
			if (pos == std::string_view::npos) return std::nullopt;
			pos += needle.size();
			while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) ++pos;
			if (pos >= json.size() || json[pos] != ':') return std::nullopt;
			++pos;
			while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) ++pos;
			if (pos >= json.size() || json[pos] != '"') return std::nullopt;
			++pos;
			std::string out;
			while (pos < json.size()) {
				const char c = json[pos++];
				if (c == '"') return out;
				if (c == '\\' && pos < json.size()) {
					const char esc = json[pos++];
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

		std::optional<bool> ExtractJsonBool(std::string_view json, std::string_view key)
		{
			const std::string needle = "\"" + std::string(key) + "\"";
			std::size_t pos = json.find(needle);
			if (pos == std::string_view::npos) return std::nullopt;
			pos += needle.size();
			while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) ++pos;
			if (pos >= json.size() || json[pos] != ':') return std::nullopt;
			++pos;
			while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) ++pos;
			if (json.substr(pos).starts_with("true")) return true;
			if (json.substr(pos).starts_with("false")) return false;
			return std::nullopt;
		}

		std::optional<std::uint64_t> ExtractJsonUint(std::string_view json, std::string_view key)
		{
			const std::string needle = "\"" + std::string(key) + "\"";
			std::size_t pos = json.find(needle);
			if (pos == std::string_view::npos) return std::nullopt;
			pos += needle.size();
			while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) ++pos;
			if (pos >= json.size() || json[pos] != ':') return std::nullopt;
			++pos;
			while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' || json[pos] == '\n')) ++pos;
			if (pos >= json.size() || json[pos] < '0' || json[pos] > '9') return std::nullopt;
			std::uint64_t val = 0;
			while (pos < json.size() && json[pos] >= '0' && json[pos] <= '9') {
				val = val * 10u + static_cast<std::uint64_t>(json[pos++] - '0');
			}
			return val;
		}

		std::optional<ProfilerMode> ParseMode(std::string_view s)
		{
			if (s == "off") return ProfilerMode::kOff;
			if (s == "stats") return ProfilerMode::kStats;
			if (s == "trace") return ProfilerMode::kTrace;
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
			ProfilerCommands      commands;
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
			static auto* state = new HostState();
			return *state;
		}

		std::atomic_bool         g_writing{ false };
		std::atomic_bool         g_ipcManaged{ false };
		std::atomic_bool         g_namedMainThread{ false };
		std::atomic<std::int64_t> g_lastPollTicks{ 0 };

		// Caller holds st.lock.
		void WriteStatusLocked(HostState& st) noexcept
		try {
			ScopedAllocIgnore ignoreAlloc{};
			if (st.dir.empty()) return;
			st.statusDirty = true;

			auto& prof = RuntimeProfiler::GetSingleton();
			std::ostringstream os;
			os << "{\n";
			os << "  \"sequence\": " << ++st.sequence << ",\n";
			os << "  \"build\": \"" << Build::kProfilingBuildMarker << "\",\n";
			os << "  \"dllVersion\": \"" << profiler_detail::EscapeJson(st.dllVersion) << "\",\n";
			os << "  \"buildId\": \"" << profiler_detail::EscapeJson(st.buildId) << "\",\n";
			os << "  \"gameVersion\": \"" << profiler_detail::EscapeJson(st.gameVersion) << "\",\n";
			os << "  \"devTelemetry\": " << (Build::kDevTelemetry ? "true" : "false") << ",\n";
			os << "  \"allocHooks\": " << (Build::kProfilingAllocHooks ? "true" : "false") << ",\n";
			os << "  \"mode\": \"" << ProfilerModeName(prof.Mode()) << "\",\n";
			os << "  \"label\": \"" << profiler_detail::EscapeJson(st.label) << "\",\n";
			os << "  \"captureStartedAt\": \"" << profiler_detail::EscapeJson(st.captureStartedAt) << "\",\n";
			os << "  \"autoDump\": " << (st.autoDumpOnWorldReset ? "true" : "false") << ",\n";
			os << "  \"ringEvents\": " << prof.TraceRingCapacity() << ",\n";
			os << "  \"busy\": " << (g_writing.load(std::memory_order_acquire) ? "true" : "false") << ",\n";
			os << "  \"dir\": \"" << profiler_detail::EscapeJson(st.dir.string()) << "\",\n";
			if (st.lastCommand.valid) {
				os << "  \"lastCommand\": {"
				   << "\"at\": \"" << profiler_detail::EscapeJson(st.lastCommand.at) << "\", "
				   << "\"command\": \"" << profiler_detail::EscapeJson(st.lastCommand.command) << "\", "
				   << "\"ok\": " << (st.lastCommand.ok ? "true" : "false") << ", "
				   << "\"message\": \"" << profiler_detail::EscapeJson(st.lastCommand.message) << "\""
				   << "},\n";
			} else {
				os << "  \"lastCommand\": null,\n";
			}
			if (st.lastDump.valid) {
				os << "  \"lastDump\": {"
				   << "\"at\": \"" << profiler_detail::EscapeJson(st.lastDump.at) << "\", "
				   << "\"label\": \"" << profiler_detail::EscapeJson(st.lastDump.label) << "\", "
				   << "\"reason\": \"" << profiler_detail::EscapeJson(st.lastDump.reason) << "\", "
				   << "\"stats\": " << (st.lastDump.statsPath.empty() ? "null" : ("\"" + profiler_detail::EscapeJson(st.lastDump.statsPath) + "\"")) << ", "
				   << "\"trace\": " << (st.lastDump.tracePath.empty() ? "null" : ("\"" + profiler_detail::EscapeJson(st.lastDump.tracePath) + "\"")) << ", "
				   << "\"error\": " << (st.lastDump.error.empty() ? "null" : ("\"" + profiler_detail::EscapeJson(st.lastDump.error) + "\""))
				   << "},\n";
			} else {
				os << "  \"lastDump\": null,\n";
			}
			os << "  \"updatedAt\": \"" << profiler_detail::UtcNowIso() << "\"\n";
			os << "}\n";

			st.statusDirty = !AtomicWriteFile(st.dir / L"status.json", os.str());
		} catch (const std::exception& error) {
			st.statusDirty = true;
			static std::atomic_flag reported{};
			if (!reported.test_and_set()) REX::WARN("[PerfHost] Status write failed: {}", error.what());
		}

		bool LaunchAsyncDump(std::string label, std::string dumpReason, bool stopAfter, bool resetAfter)
		{
			ScopedAllocIgnore ignoreAlloc{};
			auto& st = GetState();
			if (g_writing.exchange(true, std::memory_order_acq_rel)) {
				REX::WARN("[PerfHost] dump '{}' skipped: previous dump still writing", label);
				return false;
			}

			try {
				auto& prof = RuntimeProfiler::GetSingleton();
				auto snap = prof.Snapshot(stopAfter, dumpReason, label);
				if (stopAfter) {
					g_ipcManaged.store(false, std::memory_order_release);
				} else if (resetAfter) {
					prof.ResetSession();
				}

				std::filesystem::path dir;
				std::string effectiveLabel;
				{
					std::scoped_lock lk{ st.lock };
					dir = st.dir;
					effectiveLabel = label.empty() ? st.label : label;
					if (resetAfter && !stopAfter) {
						st.captureStartedAt = profiler_detail::UtcNowIso();
					}
					st.statusDirty = true;
				}

				std::thread([snap = std::move(snap), dir = std::move(dir), effectiveLabel = std::move(effectiveLabel), reason = std::move(dumpReason)]() mutable {
					ScopedAllocIgnore bgIgnore{};
					DumpRecord rec{};
					rec.valid = true;
					rec.label = std::move(effectiveLabel);
					rec.reason = std::move(reason);
					try {
						rec.at = profiler_detail::UtcNowIso();
						const std::string stamp = MakeLocalTimestamp();
						const std::string safeLabel = SanitizeLabel(rec.label);
						const std::string stem = "perf_" + stamp + "_" + safeLabel;
						const auto statsFile = dir / (stem + ".json");
						if (RuntimeProfiler::WriteJson(snap, statsFile)) {
							rec.statsPath = statsFile.string();
							REX::INFO("[PerfHost] Saved stats profile -> '{}'", rec.statsPath);
						} else {
							rec.error = "Failed to write stats JSON";
						}

						if (!snap.traceEvents.empty() || !snap.markers.empty()) {
							const auto traceFile = dir / (stem + ".trace.json");
							if (RuntimeProfiler::WritePerfettoTraceJson(snap, traceFile)) {
								rec.tracePath = traceFile.string();
								REX::INFO("[PerfHost] Saved Perfetto trace ({} events) -> '{}'",
									snap.traceEvents.size(), rec.tracePath);
							}
						}

						const std::string summary = RuntimeProfiler::FormatLogSummary(snap);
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

					auto& host = GetState();
					std::scoped_lock lock{ host.lock };
					host.lastDump = std::move(rec);
					g_writing.store(false, std::memory_order_release);
					WriteStatusLocked(host);
				}).detach();
				return true;
			} catch (const std::exception& e) {
				g_writing.store(false, std::memory_order_release);
				REX::ERROR("[PerfHost] Failed to start async dump: {}", e.what());
				return false;
			}
		}

		void ProcessCommandText(std::string_view text)
		{
			ScopedAllocIgnore ignoreAlloc{};
			auto& st = GetState();
			auto& prof = RuntimeProfiler::GetSingleton();

			const auto cmdOpt = ExtractJsonString(text, "command");
			const std::string cmd = cmdOpt.value_or("");
			const auto modeStr = ExtractJsonString(text, "mode");
			const auto labelOpt = ExtractJsonString(text, "label");
			const auto autoDumpOpt = ExtractJsonBool(text, "autoDump");
			const auto resetOpt = ExtractJsonBool(text, "reset");
			const auto stopOpt = ExtractJsonBool(text, "stop");
			const auto ringOpt = ExtractJsonUint(text, "ringEvents");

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
				}
				REX::INFO("[PerfHost] Session STARTED (mode={}, label={}, ringEvents={})",
					ProfilerModeName(mode), label, prof.TraceRingCapacity());
			} else if (cmd == "stop") {
				const bool doDump = ExtractJsonBool(text, "dump").value_or(false);
				if (doDump) {
					const std::string label = labelOpt.value_or("");
					rec.ok = LaunchAsyncDump(label, "ipc-stop", /*stopAfter=*/true, /*resetAfter=*/false);
					rec.message = rec.ok ? "stopped and queued dump" : "dump busy";
				} else {
					prof.SetMode(ProfilerMode::kOff);
					g_ipcManaged.store(false, std::memory_order_release);
					rec.message = "stopped";
				}
				REX::INFO("[PerfHost] Session STOPPED");
			} else if (cmd == "dump") {
				const std::string label = labelOpt.value_or("");
				const bool doStop = stopOpt.value_or(false);
				const bool doReset = resetOpt.value_or(false);
				rec.ok = LaunchAsyncDump(label, "ipc-dump", doStop, doReset);
				rec.message = rec.ok ? "dump queued" : "previous dump still writing";
			} else if (cmd == "mark") {
				const std::string markLabel = labelOpt.value_or("mark");
				prof.Mark(markLabel);
				rec.message = "marked " + markLabel;
				REX::INFO("[PerfHost] Timeline mark '{}'", markLabel);
			} else if (cmd == "reset") {
				prof.ResetSession();
				rec.message = "counters reset";
				{
					std::scoped_lock lk{ st.lock };
					st.captureStartedAt = profiler_detail::UtcNowIso();
				}
				REX::INFO("[PerfHost] Counters RESET");
			} else if (cmd == "status") {
				rec.message = "ok";
			} else {
				rec.ok = false;
				rec.message = "unknown command: " + cmd;
				REX::WARN("[PerfHost] Unknown IPC command '{}'", cmd);
			}
			std::scoped_lock lock{ st.lock };
			st.lastCommand = std::move(rec);
			st.statusDirty = true;
		}

		std::string ReadCommandFile(HostState& host)
		{
			ScopedAllocIgnore ignoreAlloc{};
			std::filesystem::path path;
			{
				std::scoped_lock lock{ host.lock };
				if (!host.initialized) return {};
				if (host.statusDirty) WriteStatusLocked(host);
				path = host.dir / L"command.json";
			}

			// The client publishes by atomic replacement. A sharing violation
			// leaves the request on disk for the next poll.
			std::string content;
			{
				std::ifstream input(path, std::ios::binary | std::ios::ate);
				if (!input) return {};
				const std::streamoff size = input.tellg();
				if (size < 0) return {};
				if (size > static_cast<std::streamoff>(kMaxCommandBytes)) {
					REX::WARN("[PerfHost] Ignoring oversized command ({} bytes)", size);
				} else {
					content.resize(static_cast<std::size_t>(size));
					input.seekg(0);
					if (!input.read(content.data(), size)) return {};
				}
			}
			std::error_code error;
			if (!std::filesystem::remove(path, error)) return {};
			return content;
		}

		void CALLBACK PollCommandFile(PTP_CALLBACK_INSTANCE, void* context) noexcept
		{
			auto& host = *static_cast<HostState*>(context);
			try {
				host.commands.Publish(ReadCommandFile(host));
			} catch (const std::exception& error) {
				host.commands.Publish({});
				static std::atomic_flag reported{};
				if (!reported.test_and_set()) REX::WARN("[PerfHost] Command read failed: {}", error.what());
			}
		}
	}

	void ProfilerHost::Initialize(std::string_view dllVersion, std::string_view gameVersion)
	{
		ScopedAllocIgnore ignoreAlloc{};
		auto& st = GetState();
		std::scoped_lock lk{ st.lock };
		st.dir = ResolveProfilesDirectory();
		st.dllVersion = std::string(dllVersion);
		st.gameVersion = std::string(gameVersion);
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

		auto& host = GetState();
		const auto command = host.commands.Take();
		if (!command.empty()) {
			try {
				ProcessCommandText(command);
			} catch (const std::exception& error) {
				REX::WARN("[PerfHost] Command failed: {}", error.what());
			}
		}

		const auto now = RuntimeProfiler::NowTicks();
		const auto prev = g_lastPollTicks.load(std::memory_order_relaxed);
		const auto interval = static_cast<std::int64_t>(kPollIntervalSec * RuntimeProfiler::QpcFreqHz());
		// Send an acknowledgement immediately after a command. Ordinary frames
		// only check the clock and the command state.
		if (command.empty() && prev && now - prev < interval) return;
		if (!host.commands.BeginPoll()) return;
		g_lastPollTicks.store(now, std::memory_order_relaxed);
		if (!::TrySubmitThreadpoolCallback(PollCommandFile, &host, nullptr)) {
			host.commands.Publish({});
			static std::atomic_flag reported{};
			if (!reported.test_and_set()) REX::WARN("[PerfHost] Could not schedule IPC poll");
		}
	}

	void ProfilerHost::OnWorldReset(const char* reason)
	{
		auto& prof = RuntimeProfiler::GetSingleton();
		if (!prof.IsActive()) return;
		const std::string tag = std::string("world-reset:") + (reason ? reason : "unknown");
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
			(void)LaunchAsyncDump(label, tag, /*stopAfter=*/false, /*resetAfter=*/true);
		}
	}

	bool ProfilerHost::IsIpcManagedSession() noexcept
	{
		return g_ipcManaged.load(std::memory_order_acquire);
	}
}

#endif
