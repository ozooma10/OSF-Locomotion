#include "Audio/FootstepAudioBridge.h"

#include "RE/B/BSFixedString.h"
#include "RE/P/PlayerCharacter.h"
#include "REL/THook.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>

namespace OSF::Locomotion::Audio
{
	namespace
	{
		// Verified Starfield 1.16.244.0 PlayerCharacter BSTEventSink<BSAnimationGraphEvent> (+0x50):
		//   vtable RVA 0x4CBC3D0 -> AddressLib ID 452451
		//   slot 1 ProcessEvent  -> AddressLib ID 100684 (RVA 0x18F1490)
		//   prologue: 48 89 5C 24 10 55 56 57 41 54
		constexpr REL::ID        kPlayerGraphSinkVtbl{ 452451 };
		constexpr REL::ID        kPlayerGraphSinkProcessEvent{ 100684 };
		constexpr std::ptrdiff_t kGraphSinkOffset = 0x50;
		constexpr std::uint8_t   kExpectedPrologue[10] = {
			0x48, 0x89, 0x5C, 0x24, 0x10, 0x55, 0x56, 0x57, 0x41, 0x54
		};

		struct BSAnimationGraphEventCompat
		{
			RE::TESObjectREFR* holder = nullptr;  // +0x00
			RE::BSFixedString  tag{};             // +0x08
			RE::BSFixedString  payload{};         // +0x10
		};
		static_assert(sizeof(BSAnimationGraphEventCompat) == 0x18);

		struct CachedFootstepTags
		{
			RE::BSFixedString left{ FootstepController::StarfieldTag(FootstepKind::kLeft) };
			RE::BSFixedString right{ FootstepController::StarfieldTag(FootstepKind::kRight) };
			RE::BSFixedString sprintLeft{ FootstepController::StarfieldTag(FootstepKind::kSprintLeft) };
			RE::BSFixedString sprintRight{ FootstepController::StarfieldTag(FootstepKind::kSprintRight) };
			RE::BSFixedString sneakLeft{ FootstepController::StarfieldTag(FootstepKind::kSneakLeft) };
			RE::BSFixedString sneakRight{ FootstepController::StarfieldTag(FootstepKind::kSneakRight) };
			RE::BSFixedString slideStart{ "SlideStart" };
			RE::BSFixedString sneakStart{ "SneakStart" };
			RE::BSFixedString jumpStart{ "JumpStart" };
			RE::BSFixedString empty{ "" };

			[[nodiscard]] bool IsLocomotionTag(const RE::BSFixedString& a_tag) const noexcept
			{
				return a_tag == left ||
				       a_tag == right ||
				       a_tag == sprintLeft ||
				       a_tag == sprintRight ||
				       a_tag == sneakLeft ||
				       a_tag == sneakRight;
			}

			[[nodiscard]] const RE::BSFixedString* ForKind(FootstepKind a_kind) const noexcept
			{
				switch (a_kind) {
				case FootstepKind::kLeft:        return &left;
				case FootstepKind::kRight:       return &right;
				case FootstepKind::kSprintLeft:  return &sprintLeft;
				case FootstepKind::kSprintRight: return &sprintRight;
				case FootstepKind::kSneakLeft:   return &sneakLeft;
				case FootstepKind::kSneakRight:  return &sneakRight;
				default:                         return nullptr;
				}
			}
		};

		// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
		const CachedFootstepTags* g_cachedTags = nullptr;
		std::uintptr_t            g_expectedVtblAddr = 0;

		using ProcessEvent_t = std::uint32_t(void*, const void*, void*);
		std::optional<REL::THookVFT<ProcessEvent_t>> g_sinkHook;

		std::atomic_bool          g_rawLayoutSupported{ false };
		std::atomic_bool          g_installed{ false };
		std::atomic_bool          g_enabled{ true };
		std::atomic_bool           g_locomotionActive{ false };
		std::atomic<std::uint64_t> g_slideActiveUntilNs{ 0 };
		std::atomic<std::uint32_t> g_suppressedLogCount{ 0 };
		std::atomic<std::uint32_t> g_emittedLogCount{ 0 };

		std::uint64_t NowSteadyNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		thread_local bool g_inSyntheticDispatch = false;

		struct ScopedSyntheticGuard
		{
			bool prev = false;
			ScopedSyntheticGuard() noexcept : prev(g_inSyntheticDispatch) { g_inSyntheticDispatch = true; }
			~ScopedSyntheticGuard() noexcept { g_inSyntheticDispatch = prev; }
		};

		std::uint32_t ProcessEventThunk(void* a_sink, const void* a_event, void* a_source)
		{
			if (!g_inSyntheticDispatch && a_sink && a_event && g_cachedTags) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto  actorAddr = reinterpret_cast<std::uintptr_t>(a_sink) - static_cast<std::uintptr_t>(kGraphSinkOffset);
				if (player && actorAddr == reinterpret_cast<std::uintptr_t>(player)) {
					const auto* evt = reinterpret_cast<const BSAnimationGraphEventCompat*>(a_event);
					if (evt->tag == g_cachedTags->slideStart) {
						g_slideActiveUntilNs.store(NowSteadyNs() + 950'000'000ull, std::memory_order_relaxed);
					} else if (evt->tag == g_cachedTags->sneakStart || evt->tag == g_cachedTags->jumpStart) {
						g_slideActiveUntilNs.store(0ull, std::memory_order_relaxed);
					} else if (g_enabled.load(std::memory_order_relaxed) &&
					           g_locomotionActive.load(std::memory_order_relaxed) &&
					           g_cachedTags->IsLocomotionTag(evt->tag)) {
						const auto n = g_suppressedLogCount.fetch_add(1u, std::memory_order_relaxed);
						if (n < 6u) {
							REX::INFO("[Audio] Suppressed vanilla graph footstep '{}' (count={})", evt->tag.c_str(), n + 1u);
						}
						return 0u;  // RE::BSEventNotifyControl::kContinue
					}
				}
			}
			return (*g_sinkHook)(a_sink, a_event, a_source);
		}
	}

	FootstepAudioBridge& FootstepAudioBridge::GetSingleton()
	{
		static FootstepAudioBridge instance;
		return instance;
	}

	void FootstepAudioBridge::SetRawLayoutSupport(bool a_supported) noexcept
	{
		g_rawLayoutSupported.store(a_supported, std::memory_order_relaxed);
	}

	bool FootstepAudioBridge::InstallHook()
	{
		if (g_installed.load(std::memory_order_acquire)) {
			return true;
		}
		if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			REX::WARN("[Audio] FootstepAudioBridge skipped: unverified Starfield version");
			return false;
		}

		const REL::Relocation<std::uintptr_t*> vtbl{ kPlayerGraphSinkVtbl };
		const REL::Relocation<std::uintptr_t>  expectedFn{ kPlayerGraphSinkProcessEvent };
		if (!vtbl.address() || !expectedFn.address()) {
			REX::ERROR("[Audio] FootstepAudioBridge failed to resolve AddressLib IDs 452451 / 100684");
			return false;
		}

		const std::uintptr_t slot1 = vtbl.get()[1];
		if (slot1 != expectedFn.address()) {
			REX::WARN("[Audio] PlayerCharacter graph-sink vtable slot 1 mismatch ({:#x} != ID 100684 {:#x}); refusing footstep hook",
				slot1, expectedFn.address());
			return false;
		}

		const auto* prologue = reinterpret_cast<const std::uint8_t*>(slot1);
		if (std::memcmp(prologue, kExpectedPrologue, sizeof(kExpectedPrologue)) != 0) {
			REX::WARN("[Audio] PlayerCharacter ProcessEvent prologue mismatch at {:#x}; refusing footstep hook", slot1);
			return false;
		}

		if (!g_cachedTags) {
			g_cachedTags = new CachedFootstepTags();
		}
		g_expectedVtblAddr = vtbl.address();

		g_sinkHook.emplace("[Audio] PlayerCharacter::ProcessEvent(BSAnimationGraphEvent)", kPlayerGraphSinkVtbl, 1, &ProcessEventThunk);
		if (!g_sinkHook->Enable()) {
			REX::ERROR("[Audio] Failed to enable PlayerCharacter graph-sink vtable hook");
			return false;
		}

		g_installed.store(true, std::memory_order_release);
		REX::INFO("[Audio] FootstepAudioBridge INSTALLED (vtable ID 452451 slot 1 -> ID 100684, state={})",
			g_enabled.load(std::memory_order_relaxed) ? "ON" : "OFF");
		return true;
	}

	void FootstepAudioBridge::SetEnabled(bool a_enabled) noexcept
	{
		g_enabled.store(a_enabled, std::memory_order_relaxed);
	}

	bool FootstepAudioBridge::IsEnabled() const noexcept
	{
		return g_enabled.load(std::memory_order_relaxed);
	}

	bool FootstepAudioBridge::IsInstalled() const noexcept
	{
		return g_installed.load(std::memory_order_acquire);
	}

	void FootstepAudioBridge::SetLocomotionActive(bool a_active) noexcept
	{
		g_locomotionActive.store(a_active, std::memory_order_relaxed);
	}

	void FootstepAudioBridge::EmitFootstep(RE::PlayerCharacter* a_player, FootstepKind a_kind) noexcept
	{
		if (a_kind == FootstepKind::kNone ||
		    !a_player ||
		    !g_installed.load(std::memory_order_acquire) ||
		    !g_enabled.load(std::memory_order_relaxed) ||
		    !g_sinkHook ||
		    !g_cachedTags ||
		    !g_expectedVtblAddr) {
			return;
		}
		const RE::BSFixedString* cachedTag = g_cachedTags->ForKind(a_kind);
		if (!cachedTag || cachedTag->empty()) {
			return;
		}

		auto* sinkPtr = reinterpret_cast<void*>(
			reinterpret_cast<std::uintptr_t>(a_player) + static_cast<std::uintptr_t>(kGraphSinkOffset));
		if (*reinterpret_cast<const std::uintptr_t*>(sinkPtr) != g_expectedVtblAddr) {
			return;
		}

		BSAnimationGraphEventCompat evt{ a_player, *cachedTag, g_cachedTags->empty };

		{
			ScopedSyntheticGuard guard{};
			(void)(*g_sinkHook)(sinkPtr, &evt, nullptr);
		}

		const auto n = g_emittedLogCount.fetch_add(1u, std::memory_order_relaxed);
		if (n < 6u) {
			REX::INFO("[Audio] Emitted GASP-synced native footstep '{}' (count={})", cachedTag->c_str(), n + 1u);
		}
	}

	bool FootstepAudioBridge::IsCombatSlideActive() const noexcept
	{
		const auto until = g_slideActiveUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	void FootstepAudioBridge::OnWorldReset() noexcept
	{
		g_locomotionActive.store(false, std::memory_order_relaxed);
		g_slideActiveUntilNs.store(0ull, std::memory_order_relaxed);
		g_suppressedLogCount.store(0u, std::memory_order_relaxed);
		g_emittedLogCount.store(0u, std::memory_order_relaxed);
	}
}
