#pragma once

// Compile-time build flavor switch set by xmake.lua:
//   OSF_LOCOMOTION_DEV_TELEMETRY = 1 -> Day-to-day debug/dev build (CSV capture, F6/F7/F8 defaults,
//                                       [PoseDiag]/[Outfit]/transition diagnostics, PDB deployed to MO2).
//   OSF_LOCOMOTION_DEV_TELEMETRY = 0 -> Distribution release build (zero telemetry capture code,
//                                       dev hotkeys unbound by default, quiet production logging).
#ifndef OSF_LOCOMOTION_DEV_TELEMETRY
#define OSF_LOCOMOTION_DEV_TELEMETRY 0
#endif

namespace OSF::Locomotion::Build
{
	inline constexpr bool kDevTelemetry = (OSF_LOCOMOTION_DEV_TELEMETRY != 0);
}
