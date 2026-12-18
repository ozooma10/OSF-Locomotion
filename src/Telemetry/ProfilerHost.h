#pragma once

// Live remote control host for OSF Locomotion's in-game RuntimeProfiler.
// Compiled out completely when OSF_LOCOMOTION_PROFILING == 0 (Distribution Release).
// Owns <Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion\profiles\,
// command.json / status.json atomic IPC (driven by tools/profiling/Invoke-Profiler.ps1),
// and detached background dump writers so trace exports never hitch gameplay.

#include "BuildConfig.h"

#include <string_view>

namespace OSF::Locomotion::Telemetry::ProfilerHost
{
#if OSF_LOCOMOTION_PROFILING
	void Initialize(std::string_view dllVersion, std::string_view gameVersion);
	void OnMainThreadFrame() noexcept;
	void OnWorldReset(const char* reason);
	[[nodiscard]] bool IsIpcManagedSession() noexcept;
#else
	inline void Initialize(std::string_view, std::string_view) noexcept {}
	inline void OnMainThreadFrame() noexcept {}
	inline void OnWorldReset(const char*) noexcept {}
	[[nodiscard]] inline bool IsIpcManagedSession() noexcept { return false; }
#endif
}
