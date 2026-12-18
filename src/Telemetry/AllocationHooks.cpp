// Global thread-local allocation counters for OSF Locomotion profiling & offline bench.
// Compiled ONLY when OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS != 0.
//
// Maps global operator new/delete onto the dynamic CRT (/MD) malloc/free and
// _aligned_malloc/_aligned_free so heap ownership remains binary-compatible across DLLs
// sharing ucrtbase while incrementing three constant-initialized thread_local counters.

#include "Telemetry/AllocationHooks.h"

#if OSF_LOCOMOTION_PROFILING_ALLOC_HOOKS

#include <cstdlib>
#include <malloc.h>
#include <new>

namespace OSF::Locomotion::Telemetry::detail
{
	thread_local std::uint64_t t_allocCount = 0;
	thread_local std::uint64_t t_allocBytes = 0;
	thread_local std::uint64_t t_freeCount = 0;
}

namespace
{
	using OSF::Locomotion::Telemetry::detail::t_allocBytes;
	using OSF::Locomotion::Telemetry::detail::t_allocCount;
	using OSF::Locomotion::Telemetry::detail::t_freeCount;

	void* Allocate(std::size_t requestedSize)
	{
		const std::size_t size = requestedSize ? requestedSize : 1u;
		for (;;) {
			if (void* block = std::malloc(size)) {
				++t_allocCount;
				t_allocBytes += requestedSize;
				return block;
			}
			const std::new_handler handler = std::get_new_handler();
			if (!handler) {
				return nullptr;
			}
			handler();
		}
	}

	void* AllocateAligned(std::size_t requestedSize, std::align_val_t alignment)
	{
		const std::size_t size = requestedSize ? requestedSize : 1u;
		for (;;) {
			if (void* block = _aligned_malloc(size, static_cast<std::size_t>(alignment))) {
				++t_allocCount;
				t_allocBytes += requestedSize;
				return block;
			}
			const std::new_handler handler = std::get_new_handler();
			if (!handler) {
				return nullptr;
			}
			handler();
		}
	}

	void Release(void* block) noexcept
	{
		if (block) {
			++t_freeCount;
			std::free(block);
		}
	}

	void ReleaseAligned(void* block) noexcept
	{
		if (block) {
			++t_freeCount;
			_aligned_free(block);
		}
	}

	void* OrThrow(void* block)
	{
		if (!block) {
			throw std::bad_alloc();
		}
		return block;
	}

	template <class F>
	void* NoThrow(F&& allocate) noexcept
	{
		try {
			return allocate();
		} catch (...) {
			return nullptr;
		}
	}
} // namespace

void* operator new(std::size_t size) { return OrThrow(Allocate(size)); }
void* operator new[](std::size_t size) { return OrThrow(Allocate(size)); }
void* operator new(std::size_t size, const std::nothrow_t&) noexcept { return NoThrow([&] { return Allocate(size); }); }
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept { return NoThrow([&] { return Allocate(size); }); }
void* operator new(std::size_t size, std::align_val_t alignment) { return OrThrow(AllocateAligned(size, alignment)); }
void* operator new[](std::size_t size, std::align_val_t alignment) { return OrThrow(AllocateAligned(size, alignment)); }
void* operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept
{
	return NoThrow([&] { return AllocateAligned(size, alignment); });
}
void* operator new[](std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept
{
	return NoThrow([&] { return AllocateAligned(size, alignment); });
}

void operator delete(void* block) noexcept { Release(block); }
void operator delete[](void* block) noexcept { Release(block); }
void operator delete(void* block, std::size_t) noexcept { Release(block); }
void operator delete[](void* block, std::size_t) noexcept { Release(block); }
void operator delete(void* block, const std::nothrow_t&) noexcept { Release(block); }
void operator delete[](void* block, const std::nothrow_t&) noexcept { Release(block); }
void operator delete(void* block, std::align_val_t) noexcept { ReleaseAligned(block); }
void operator delete[](void* block, std::align_val_t) noexcept { ReleaseAligned(block); }
void operator delete(void* block, std::size_t, std::align_val_t) noexcept { ReleaseAligned(block); }
void operator delete[](void* block, std::size_t, std::align_val_t) noexcept { ReleaseAligned(block); }
void operator delete(void* block, std::align_val_t, const std::nothrow_t&) noexcept { ReleaseAligned(block); }
void operator delete[](void* block, std::align_val_t, const std::nothrow_t&) noexcept { ReleaseAligned(block); }

#endif
