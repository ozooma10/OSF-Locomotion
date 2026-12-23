#pragma once

// Compile-time build flavor switches set by xmake.lua:
//   OSF_LOCOMOTION_DEV_TELEMETRY = 1 -> Day-to-day debug/dev build (CSV capture, F4/F6/F8 defaults,
//                                       [PoseDiag]/[Outfit]/transition diagnostics, PDB deployed to MO2).
//   OSF_LOCOMOTION_DEV_TELEMETRY = 0 -> Clean production or pure-profiling build (zero CSV capture,
//                                       dev hotkeys unbound by default, quiet production logging).
//   OSF_LOCOMOTION_PROFILING     = 1 -> Lock-free RuntimeProfiler + Perfetto trace ring + live IPC host.
//                                       Defaults to OSF_LOCOMOTION_DEV_TELEMETRY; enabled standalone in
//                                       the "OSF Locomotion Profiling" override target (DEV_TELEMETRY=0)
//                                       to profile true release-speed gameplay with zero telemetry noise.
//   OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS = 1 -> Global thread-local operator new/delete counters compiled
//                                       ONLY into the standalone bench, profiler tests, and the
//                                       "OSF Locomotion Profiling" override DLL.
#ifndef OSF_LOCOMOTION_DEV_TELEMETRY
#define OSF_LOCOMOTION_DEV_TELEMETRY 0
#endif

#ifndef OSF_LOCOMOTION_PROFILING
#define OSF_LOCOMOTION_PROFILING OSF_LOCOMOTION_DEV_TELEMETRY
#endif

#ifndef OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS
#define OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS 0
#endif

// Set by the packed "OSF Locomotion Debug" target.
#ifndef OSF_LOCOMOTION_DIAGNOSTIC
#define OSF_LOCOMOTION_DIAGNOSTIC 0
#endif

// Both daily and packed Debug DLLs can show the movement HUD.
#define OSF_LOCOMOTION_VISUALS (OSF_LOCOMOTION_DEV_TELEMETRY || OSF_LOCOMOTION_DIAGNOSTIC)

namespace OSF::Locomotion::Build
{
	inline constexpr bool kDevTelemetry = (OSF_LOCOMOTION_DEV_TELEMETRY != 0);
	inline constexpr bool kProfiling = (OSF_LOCOMOTION_PROFILING != 0);
	inline constexpr bool kProfilingAllocHooks = (OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS != 0);
	inline constexpr bool kDiagnostic = (OSF_LOCOMOTION_DIAGNOSTIC != 0);

	// Embedded in instrumented builds so `xmake release` refuses to package them by accident.
	inline constexpr char kProfilingBuildMarker[] = "OSFLocomotionProfilingBuild";
	inline constexpr char kDiagnosticBuildMarker[] = "OSFLocomotionDiagnosticBuild";
}
