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

	void* Allocate(std::size_t a_size)
	{
		const std::size_t size = a_size ? a_size : 1u;
		for (;;) {
			if (void* block = std::malloc(size)) {
				++t_allocCount;
				t_allocBytes += a_size;
				return block;
			}
			const std::new_handler handler = std::get_new_handler();
			if (!handler) {
				return nullptr;
			}
			handler();
		}
	}

	void* AllocateAligned(std::size_t a_size, std::align_val_t a_alignment)
	{
		const std::size_t size = a_size ? a_size : 1u;
		for (;;) {
			if (void* block = _aligned_malloc(size, static_cast<std::size_t>(a_alignment))) {
				++t_allocCount;
				t_allocBytes += a_size;
				return block;
			}
			const std::new_handler handler = std::get_new_handler();
			if (!handler) {
				return nullptr;
			}
			handler();
		}
	}

	void Release(void* a_block) noexcept
	{
		if (a_block) {
			++t_freeCount;
			std::free(a_block);
		}
	}

	void ReleaseAligned(void* a_block) noexcept
	{
		if (a_block) {
			++t_freeCount;
			_aligned_free(a_block);
		}
	}

	void* OrThrow(void* a_block)
	{
		if (!a_block) {
			throw std::bad_alloc();
		}
		return a_block;
	}

	template <class F>
	void* NoThrow(F&& a_allocate) noexcept
	{
		try {
			return a_allocate();
		} catch (...) {
			return nullptr;
		}
	}
} // namespace

void* operator new(std::size_t a_size) { return OrThrow(Allocate(a_size)); }
void* operator new[](std::size_t a_size) { return OrThrow(Allocate(a_size)); }
void* operator new(std::size_t a_size, const std::nothrow_t&) noexcept { return NoThrow([&] { return Allocate(a_size); }); }
void* operator new[](std::size_t a_size, const std::nothrow_t&) noexcept { return NoThrow([&] { return Allocate(a_size); }); }
void* operator new(std::size_t a_size, std::align_val_t a_alignment) { return OrThrow(AllocateAligned(a_size, a_alignment)); }
void* operator new[](std::size_t a_size, std::align_val_t a_alignment) { return OrThrow(AllocateAligned(a_size, a_alignment)); }
void* operator new(std::size_t a_size, std::align_val_t a_alignment, const std::nothrow_t&) noexcept
{
	return NoThrow([&] { return AllocateAligned(a_size, a_alignment); });
}
void* operator new[](std::size_t a_size, std::align_val_t a_alignment, const std::nothrow_t&) noexcept
{
	return NoThrow([&] { return AllocateAligned(a_size, a_alignment); });
}

void operator delete(void* a_block) noexcept { Release(a_block); }
void operator delete[](void* a_block) noexcept { Release(a_block); }
void operator delete(void* a_block, std::size_t) noexcept { Release(a_block); }
void operator delete[](void* a_block, std::size_t) noexcept { Release(a_block); }
void operator delete(void* a_block, const std::nothrow_t&) noexcept { Release(a_block); }
void operator delete[](void* a_block, const std::nothrow_t&) noexcept { Release(a_block); }
void operator delete(void* a_block, std::align_val_t) noexcept { ReleaseAligned(a_block); }
void operator delete[](void* a_block, std::align_val_t) noexcept { ReleaseAligned(a_block); }
void operator delete(void* a_block, std::size_t, std::align_val_t) noexcept { ReleaseAligned(a_block); }
void operator delete[](void* a_block, std::size_t, std::align_val_t) noexcept { ReleaseAligned(a_block); }
void operator delete(void* a_block, std::align_val_t, const std::nothrow_t&) noexcept { ReleaseAligned(a_block); }
void operator delete[](void* a_block, std::align_val_t, const std::nothrow_t&) noexcept { ReleaseAligned(a_block); }

#endif
