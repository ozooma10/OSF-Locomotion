#pragma once

// Live remote control host for OSF Locomotion's in-game RuntimeProfiler.
// Compiled out completely when OSF_LOCOMOTION_PROFILING == 0 (Distribution Release).
// Owns <Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion\profiles\,
// command.json / status.json atomic IPC (driven by tools/profiling/Invoke-Profiler.ps1),
// and detached background dump writers so trace exports never hitch gameplay.

#include "BuildConfig.h"

#include <string_view>

namespace OSF::Locomotion::Telemetry
{
	class ProfilerHost
	{
	public:
		static ProfilerHost& GetSingleton() noexcept
		{
			static ProfilerHost instance;
			return instance;
		}

#if OSF_LOCOMOTION_PROFILING
		void Initialize(std::string_view a_dllVersion, std::string_view a_gameVersion);
		void OnMainThreadFrame() noexcept;
		void OnWorldReset(const char* a_reason);
		void NotifyExternalSessionActive(bool a_active) noexcept;
		[[nodiscard]] bool IsIpcManagedSession() const noexcept;
#else
		void Initialize(std::string_view, std::string_view) noexcept {}
		void OnMainThreadFrame() noexcept {}
		void OnWorldReset(const char*) noexcept {}
		void NotifyExternalSessionActive(bool) noexcept {}
		[[nodiscard]] bool IsIpcManagedSession() const noexcept { return false; }
#endif

	private:
		ProfilerHost() = default;
	};
}
