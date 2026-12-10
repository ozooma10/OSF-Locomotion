#pragma once

// Engine-free thread-local heap allocation counter interface for OSF Locomotion profiling & bench.
// Actual global operator new/delete overrides live in AllocationHooks.cpp and are compiled ONLY
// when OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS == 1 (bench binary, profiler tests, and the dedicated
// "OSF Locomotion Profiling" MO2 override DLL). Regular dev and release builds incur zero hook cost.

#include "BuildConfig.h"

#include <cstdint>

namespace OSF::Locomotion::Telemetry
{
	struct AllocCounters
	{
		std::uint64_t allocs = 0;
		std::uint64_t bytes = 0;
		std::uint64_t frees = 0;
	};

#if OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS
	namespace detail
	{
		extern thread_local std::uint64_t t_allocCount;
		extern thread_local std::uint64_t t_allocBytes;
		extern thread_local std::uint64_t t_freeCount;
	}

	[[nodiscard]] inline AllocCounters CurrentThreadAllocs() noexcept
	{
		return AllocCounters{
			detail::t_allocCount,
			detail::t_allocBytes,
			detail::t_freeCount
		};
	}

	// Suppresses attribution of allocations made by profiler/benchmark bookkeeping itself.
	struct ScopedAllocIgnore
	{
		std::uint64_t savedAllocs = detail::t_allocCount;
		std::uint64_t savedBytes = detail::t_allocBytes;
		std::uint64_t savedFrees = detail::t_freeCount;

		ScopedAllocIgnore() noexcept = default;
		~ScopedAllocIgnore() noexcept
		{
			detail::t_allocCount = savedAllocs;
			detail::t_allocBytes = savedBytes;
			detail::t_freeCount = savedFrees;
		}

		ScopedAllocIgnore(const ScopedAllocIgnore&) = delete;
		ScopedAllocIgnore& operator=(const ScopedAllocIgnore&) = delete;
	};
#else
	[[nodiscard]] inline AllocCounters CurrentThreadAllocs() noexcept
	{
		return AllocCounters{};
	}

	struct ScopedAllocIgnore
	{
		ScopedAllocIgnore() noexcept = default;
		~ScopedAllocIgnore() noexcept = default;
		ScopedAllocIgnore(const ScopedAllocIgnore&) = delete;
		ScopedAllocIgnore& operator=(const ScopedAllocIgnore&) = delete;
	};
#endif
}
