#include "Audio/FootstepAudioBridge.h"
#include "API/CharacterBus.h"
#include "Telemetry/RuntimeProfiler.h"

#include "RE/B/BSFixedString.h"
#include "RE/P/PlayerCharacter.h"
#include "REL/ASM.h"
#include "REL/FHookStore.h"
#include "REL/THook.h"
#include "REL/Trampoline.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>

namespace OSF::Locomotion::Audio
{
	namespace
	{
		// Verified Starfield 1.16.244.0 PlayerCharacter BSTEventSink<BSAnimationGraphEvent> (+0x50):
		//   vtable RVA 0x4CBC3D0 -> AddressLib ID 452451
		//   slot 1 ProcessEvent  -> AddressLib ID 100684 (RVA 0x18F1490)
		constexpr REL::ID        kPlayerGraphSinkVtbl{ 452451 };
		constexpr std::ptrdiff_t kGraphSinkOffset = 0x50;

		// Verified Starfield 1.16.244.0 IAnimationGraphManagerHolder::NotifyAnimationGraphImpl:
		//   AddressLib ID 73218 (RVA 0x0F09F60), player holder subobject at actor + 0x60.
		//   First 5 bytes are non-RIP-relative (`mov [rsp+0x10], rbx`); if another plugin already
		//   installed a JMP5/JMP6/JMP14 detour at entry, we chain directly onto its target.
		//   Hooking the concrete function entry (NOT vtable 0x4CBC2E8 slot 1) preserves
		//   GravDashMomentumFix.dll's vtable slot integrity check while catching every incoming
		//   GravDashStart_* and ORLFlightGlide* trigger sent to the player's animation graph.
		constexpr REL::ID        kNotifyAnimGraphImplId{ 73218 };
		constexpr std::ptrdiff_t kGraphHolderOffset = 0x60;
		constexpr std::size_t    kNotifyEntryStealLen = 5;

		using NotifyAnimGraph_t = std::uintptr_t (*)(void*, const RE::BSFixedString*, std::uintptr_t);
		std::atomic<std::uintptr_t> g_notifyGateway{ 0 };
		std::atomic_bool            g_notifyInstalled{ false };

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
			RE::BSFixedString slideEnd{ "SlideEnd" };
			RE::BSFixedString sneakStart{ "SneakStart" };
			RE::BSFixedString jumpStart{ "JumpStart" };
			RE::BSFixedString jumpUp{ "JumpUp" };
			RE::BSFixedString jumpLand{ "JumpLand" };
			RE::BSFixedString gravDashShort{ "GravDashStart_Short" };
			RE::BSFixedString gravDashMedium{ "GravDashStart_Medium" };
			RE::BSFixedString gravDashLong{ "GravDashStart_Long" };
			RE::BSFixedString castSelfStart{ "CastSelfStart" };
			RE::BSFixedString castTargetStart{ "CastTargetStart" };
			RE::BSFixedString beginCastLeft{ "BeginCastLeft" };
			RE::BSFixedString spellFireLeftHand{ "SpellFireLeftHand" };
			RE::BSFixedString castEnd{ "CastEnd" };
			RE::BSFixedString orlGlideOn{ "ORLFlightGlideOn" };
			RE::BSFixedString orlGlideOff{ "ORLFlightGlideOff" };
			RE::BSFixedString sightedStart{ "SightedStart" };
			RE::BSFixedString reloadStart{ "ReloadStart" };
			RE::BSFixedString fireSingle{ "FireSingle" };
			RE::BSFixedString fireAutoStart{ "FireAutoStart" };
			RE::BSFixedString weaponFire{ "WeaponFire" };
			RE::BSFixedString weaponFireLower{ "weaponFire" };
			RE::BSFixedString meleeAttackBashStart{ "MeleeAttackBashStart" };
			RE::BSFixedString bashStart{ "BashStart" };
			RE::BSFixedString meleeAttack01{ "MeleeAttack01" };
			RE::BSFixedString attackStart{ "attackStart" };
			RE::BSFixedString weaponSwing{ "weaponSwing" };
			RE::BSFixedString weaponLeftSwing{ "weaponLeftSwing" };
			RE::BSFixedString attackWinStart{ "AttackWinStart" };
			RE::BSFixedString preHitFrame{ "preHitFrame" };
			RE::BSFixedString hitFrame{ "HitFrame" };
			RE::BSFixedString partialCoverStart{ "PartialCoverStart" };
			RE::BSFixedString throwStart{ "ThrowStart" };
			RE::BSFixedString gunReady{ "GunReady" };
			RE::BSFixedString gunAlert{ "GunAlert" };
			RE::BSFixedString empty{ "" };

			[[nodiscard]] bool IsCombatRaiseTag(const RE::BSFixedString& a_tag) const noexcept
			{
				return a_tag == sightedStart ||
				       a_tag == reloadStart ||
				       a_tag == fireSingle ||
				       a_tag == fireAutoStart ||
				       a_tag == weaponFire ||
				       a_tag == weaponFireLower ||
				       a_tag == meleeAttackBashStart ||
				       a_tag == bashStart ||
				       a_tag == meleeAttack01 ||
				       a_tag == attackStart ||
				       a_tag == weaponSwing ||
				       a_tag == weaponLeftSwing ||
				       a_tag == attackWinStart ||
				       a_tag == preHitFrame ||
				       a_tag == hitFrame ||
				       a_tag == partialCoverStart ||
				       a_tag == throwStart ||
				       a_tag == gunReady ||
				       a_tag == gunAlert;
			}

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

			[[nodiscard]] const RE::BSFixedString* ForBusSoundKind(std::uint32_t a_soundKind) const noexcept
			{
				switch (a_soundKind) {
				case kOSFFootstep_Left:        return &left;
				case kOSFFootstep_Right:       return &right;
				case kOSFFootstep_SprintLeft:  return &sprintLeft;
				case kOSFFootstep_SprintRight: return &sprintRight;
				case kOSFFootstep_SneakLeft:   return &sneakLeft;
				case kOSFFootstep_SneakRight:  return &sneakRight;
				case kOSFFootstep_JumpUp:      return &jumpUp;
				case kOSFFootstep_JumpLand:    return &jumpLand;
				default:                       return nullptr;
				}
			}
		};

		// Intentionally leaked so process teardown never frees BSFixedString into a destroyed pool.
		const CachedFootstepTags* g_cachedTags = nullptr;
		std::uintptr_t            g_expectedVtblAddr = 0;

		using ProcessEvent_t = std::uint32_t(void*, const void*, void*);
		using SinkHook = REL::THookVFT<ProcessEvent_t>;
		std::optional<SinkHook>& SinkHookSlot()
		{
			(void)REL::FHookStore::GetSingleton();
			static std::optional<SinkHook> hook;
			return hook;
		}

		std::atomic_bool          g_rawLayoutSupported{ false };
		std::atomic_bool          g_installed{ false };
		std::atomic_bool          g_enabled{ true };
		std::atomic_bool           g_locomotionActive{ false };
		std::atomic_bool           g_externalStepSuppression{ false };
		using SlideEvent = Movement::SlideCoverGuard::Event;
		std::mutex g_slideCoverLock;
		Movement::SlideCoverGuard g_slideCover;
		SlideEvent g_slideEvent = SlideEvent::kNone;
		std::atomic<std::uint64_t> g_gravDashActiveUntilNs{ 0 };
		std::atomic<std::uint64_t> g_powerCastActiveUntilNs{ 0 };
		std::atomic<std::uint64_t> g_powerTargetAimUntilNs{ 0 };
		std::atomic_bool           g_powerTargetAimPendingFire{ false };
		std::atomic_bool           g_externalGlideActive{ false };
		std::atomic<std::uint64_t> g_combatRaiseEventUntilNs{ 0 };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t> g_suppressedLogCount{ 0 };
		std::atomic<std::uint32_t> g_emittedLogCount{ 0 };
#endif
#if defined(OSF_PRIVATE_WALL)
		std::atomic<std::uint32_t> g_forwardedSteps{ 0 };
		std::atomic<std::uint32_t> g_busSteps{ 0 };
#endif
		std::atomic<std::uint32_t> g_externalEventLogCount{ 0 };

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

		void ObserveExternalTriggerTag(const RE::BSFixedString& a_tag, const char* a_source) noexcept
		{
			if (!g_cachedTags) {
				return;
			}
			if (a_tag == g_cachedTags->gravDashShort) {
				g_gravDashActiveUntilNs.store(NowSteadyNs() + 550'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
				if (g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed GravDashStart_Short ({}) -> yielding locomotion (550ms)", a_source);
				}
			} else if (a_tag == g_cachedTags->gravDashMedium) {
				g_gravDashActiveUntilNs.store(NowSteadyNs() + 700'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
				if (g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed GravDashStart_Medium ({}) -> yielding locomotion (700ms)", a_source);
				}
			} else if (a_tag == g_cachedTags->gravDashLong) {
				g_gravDashActiveUntilNs.store(NowSteadyNs() + 850'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
				if (g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed GravDashStart_Long ({}) -> yielding locomotion (850ms)", a_source);
				}
			} else if (a_tag == g_cachedTags->castSelfStart) {
				// Arm short 350ms startup latch for 0-frame reaction before graph eval sets bLeftHandCasting
				// / emits BeginCastLeft; expires harmlessly if blocked by stagger/mantle/insufficient power.
				g_powerCastActiveUntilNs.store(NowSteadyNs() + 350'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
				if (g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed CastSelfStart ({}) -> yielding upper-body/stationary pose for Starborn power", a_source);
				}
			} else if (a_tag == g_cachedTags->castTargetStart) {
				const auto now = NowSteadyNs();
				g_powerCastActiveUntilNs.store(now + 350'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(true, std::memory_order_release);
				g_powerTargetAimUntilNs.store(now + 750'000'000ull, std::memory_order_relaxed);
				if (g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed CastTargetStart ({}) -> yielding upper-body/stationary pose + aim-facing for Starborn power", a_source);
				}
			} else if (a_tag == g_cachedTags->beginCastLeft) {
				// Confirmed entry into MeleeActions/GunActions CastSelf or CastTarget node.
				// Hold until CastEnd (with 2200ms safety ceiling; bLeftHandCasting also tracks live clip duration).
				const auto now = NowSteadyNs();
				g_powerCastActiveUntilNs.store(now + 2'200'000'000ull, std::memory_order_relaxed);
				if (g_powerTargetAimPendingFire.load(std::memory_order_acquire)) {
					// Extend target-aim ceiling under Phased Time slow-mo until SpellFireLeftHand fires.
					g_powerTargetAimUntilNs.store(now + 1'800'000'000ull, std::memory_order_relaxed);
				}
			} else if (a_tag == g_cachedTags->spellFireLeftHand) {
				if (g_powerTargetAimPendingFire.exchange(false, std::memory_order_acq_rel)) {
					// Keep crosshair facing for ~400ms follow-through after launch, then restore 360 mobility.
					g_powerTargetAimUntilNs.store(NowSteadyNs() + 400'000'000ull, std::memory_order_relaxed);
				}
			} else if (a_tag == g_cachedTags->castEnd) {
				// Cleared on CastSelf / CastTarget / GravDash exit; leaves GravDash momentum window untouched.
				g_powerCastActiveUntilNs.store(0ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
			} else if (a_tag == g_cachedTags->orlGlideOn) {
				g_externalGlideActive.store(true, std::memory_order_release);
				if (g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed ORLFlightGlideOn ({}) -> yielding locomotion to Glide", a_source);
				}
			} else if (a_tag == g_cachedTags->orlGlideOff || a_tag == g_cachedTags->jumpLand) {
				if (g_externalGlideActive.exchange(false, std::memory_order_acq_rel) &&
				    g_externalEventLogCount.fetch_add(1u, std::memory_order_relaxed) < 16u) {
					REX::INFO("[Compat] Observed '{}' ({}) -> releasing Glide yield", a_tag.c_str(), a_source);
				}
			} else if (g_cachedTags->IsCombatRaiseTag(a_tag)) {
				g_combatRaiseEventUntilNs.store(NowSteadyNs() + 450'000'000ull, std::memory_order_relaxed);
			}
		}

		std::uintptr_t NotifyAnimGraphThunk(void* a_holder, const RE::BSFixedString* a_eventName, std::uintptr_t a_flag)
		{
			if (!g_inSyntheticDispatch && a_holder && a_eventName && g_cachedTags) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player &&
				    reinterpret_cast<std::uintptr_t>(a_holder) ==
				        reinterpret_cast<std::uintptr_t>(player) + static_cast<std::uintptr_t>(kGraphHolderOffset)) {
					ObserveExternalTriggerTag(*a_eventName, "notify");
					auto& bus = API::CharacterBus::GetSingleton();
					if ((bus.Core().GraphEventSourceMask() & kOSFGraphEvent_Notify) != 0u) {
						bus.DispatchGraphEvent(kOSFGraphEvent_Notify, a_eventName->c_str(), "");
					}
				}
			}
			const auto fn = reinterpret_cast<NotifyAnimGraph_t>(g_notifyGateway.load(std::memory_order_acquire));
			return fn ? fn(a_holder, a_eventName, a_flag) : 0u;
		}

		bool InstallNotifyObserver()
		{
			if (g_notifyInstalled.load(std::memory_order_acquire)) {
				return true;
			}
			REL::Relocation<std::uintptr_t> entryReloc{ kNotifyAnimGraphImplId };
			const auto entryAddr = entryReloc.address();
			if (!entryAddr) {
				REX::WARN("[Compat] Failed to resolve NotifyAnimationGraphImpl (ID 73218)");
				return false;
			}
			const auto* entryBytes = reinterpret_cast<const std::uint8_t*>(entryAddr);
			bool chainedExisting = false;
			std::uintptr_t nextTarget = 0;
			if (entryBytes[0] == 0xE9) {
				chainedExisting = true;
				nextTarget = REL::ASM::JMP5::TARGET(entryAddr);
			} else if (entryBytes[0] == 0xFF && entryBytes[1] == 0x25) {
				chainedExisting = true;
				std::int32_t disp = 0;
				std::memcpy(&disp, entryBytes + 2, sizeof(disp));
				const auto ptrAddr = static_cast<std::uintptr_t>(
					static_cast<std::intptr_t>(entryAddr + 6) + static_cast<std::intptr_t>(disp));
				nextTarget = *reinterpret_cast<const std::uintptr_t*>(ptrAddr);
			} else {
				auto& trampoline = REL::GetTrampoline();
				auto* gateway = static_cast<std::byte*>(
					trampoline.allocate(kNotifyEntryStealLen + sizeof(REL::ASM::JMP14)));
				if (!gateway) {
					REX::WARN("[Compat] Trampoline allocation failed for NotifyAnimationGraphImpl observer");
					return false;
				}
				std::memcpy(gateway, reinterpret_cast<const void*>(entryAddr), kNotifyEntryStealLen);
				const REL::ASM::JMP14 jumpBack{ entryAddr + kNotifyEntryStealLen };
				std::memcpy(gateway + kNotifyEntryStealLen, &jumpBack, sizeof(jumpBack));
				nextTarget = reinterpret_cast<std::uintptr_t>(gateway);
			}
			if (!nextTarget) {
				REX::WARN("[Compat] Invalid chain target for NotifyAnimationGraphImpl (ID 73218)");
				return false;
			}
			g_notifyGateway.store(nextTarget, std::memory_order_release);

			entryReloc.write_jmp<5>(&NotifyAnimGraphThunk);
			g_notifyInstalled.store(true, std::memory_order_release);
			REX::INFO("[Compat] NotifyAnimationGraphImpl observer INSTALLED (ID 73218 entry detour{}; vt 0x4CBC2E8 untouched)",
				chainedExisting ? "; chained onto existing detour" : "");
			return true;
		}

		std::uint32_t ProcessEventThunk(void* a_sink, const void* a_event, void* a_source)
		{
			if (!g_inSyntheticDispatch && a_sink && a_event && g_cachedTags) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				const auto  actorAddr = reinterpret_cast<std::uintptr_t>(a_sink) - static_cast<std::uintptr_t>(kGraphSinkOffset);
				if (player && actorAddr == reinterpret_cast<std::uintptr_t>(player)) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookFootstepProcessEvent);
					const auto* evt = reinterpret_cast<const BSAnimationGraphEventCompat*>(a_event);
					{
						auto& bus = API::CharacterBus::GetSingleton();
						if ((bus.Core().GraphEventSourceMask() & kOSFGraphEvent_Sink) != 0u) {
							bus.DispatchGraphEvent(kOSFGraphEvent_Sink, evt->tag.c_str(), evt->payload.c_str());
						}
					}
					if (evt->tag == g_cachedTags->slideStart) {
						std::scoped_lock lock{ g_slideCoverLock };
						g_slideEvent = SlideEvent::kStart;
					} else if (evt->tag == g_cachedTags->slideEnd || evt->tag == g_cachedTags->sneakStart ||
					           evt->tag == g_cachedTags->jumpStart) {
						std::scoped_lock lock{ g_slideCoverLock };
						g_slideEvent = SlideEvent::kEnd;
					} else if (evt->tag == g_cachedTags->gravDashShort ||
					           evt->tag == g_cachedTags->gravDashMedium ||
					           evt->tag == g_cachedTags->gravDashLong ||
					           evt->tag == g_cachedTags->castSelfStart ||
					           evt->tag == g_cachedTags->castTargetStart ||
					           evt->tag == g_cachedTags->beginCastLeft ||
					           evt->tag == g_cachedTags->spellFireLeftHand ||
					           evt->tag == g_cachedTags->castEnd ||
					           evt->tag == g_cachedTags->orlGlideOn ||
					           evt->tag == g_cachedTags->orlGlideOff ||
					           evt->tag == g_cachedTags->jumpLand ||
					           g_cachedTags->IsCombatRaiseTag(evt->tag)) {
						ObserveExternalTriggerTag(evt->tag, "sink");
					} else if (g_enabled.load(std::memory_order_relaxed) &&
					           (g_locomotionActive.load(std::memory_order_relaxed) ||
					            g_externalStepSuppression.load(std::memory_order_relaxed)) &&
					           g_cachedTags->IsLocomotionTag(evt->tag)) {
#if OSF_LOCOMOTION_DEV_TELEMETRY
						const auto n = g_suppressedLogCount.fetch_add(1u, std::memory_order_relaxed);
						if (n < 6u) {
							REX::INFO("[Audio] Suppressed vanilla graph footstep '{}' (count={})", evt->tag.c_str(), n + 1u);
						}
#endif
						return 0u;  // RE::BSEventNotifyControl::kContinue
					}
#if defined(OSF_PRIVATE_WALL)
					if (g_cachedTags->IsLocomotionTag(evt->tag)) {
						g_forwardedSteps.fetch_add(1u, std::memory_order_relaxed);
					}
#endif
				}
			}
			return (*SinkHookSlot())(a_sink, a_event, a_source);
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
		if (!vtbl.address()) {
			REX::ERROR("[Audio] FootstepAudioBridge failed to resolve AddressLib ID 452451");
			return false;
		}

		if (!g_cachedTags) {
			g_cachedTags = new CachedFootstepTags();
		}
		g_expectedVtblAddr = vtbl.address();

		auto& sinkHook = SinkHookSlot();
		sinkHook.emplace("[Audio] PlayerCharacter::ProcessEvent(BSAnimationGraphEvent)", kPlayerGraphSinkVtbl, 1, &ProcessEventThunk);
		if (!sinkHook->Enable()) {
			sinkHook.reset();
			REX::ERROR("[Audio] Failed to enable PlayerCharacter graph-sink vtable hook");
			return false;
		}

		g_installed.store(true, std::memory_order_release);
		(void)InstallNotifyObserver();
		REX::INFO("[Audio] FootstepAudioBridge INSTALLED (vtable ID 452451 slot 1, state={})",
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

#if defined(OSF_PRIVATE_WALL)
	Telemetry::FootstepTrace FootstepAudioBridge::ReadStepCounts() const noexcept
	{
		return { g_emittedLogCount.load(std::memory_order_relaxed),
			g_suppressedLogCount.load(std::memory_order_relaxed),
			g_forwardedSteps.load(std::memory_order_relaxed),
			g_busSteps.load(std::memory_order_relaxed) };
	}
#endif

	void FootstepAudioBridge::SetLocomotionActive(bool a_active) noexcept
	{
		g_locomotionActive.store(a_active, std::memory_order_relaxed);
	}

	void FootstepAudioBridge::SetExternalStepSuppression(bool a_suppress) noexcept
	{
		g_externalStepSuppression.store(a_suppress, std::memory_order_relaxed);
	}

	void FootstepAudioBridge::EmitFootstep(RE::PlayerCharacter* a_player, FootstepKind a_kind) noexcept
	{
		const auto& sinkHook = SinkHookSlot();
		if (a_kind == FootstepKind::kNone ||
		    !a_player ||
		    !g_installed.load(std::memory_order_acquire) ||
		    !g_enabled.load(std::memory_order_relaxed) ||
		    !sinkHook ||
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
			(void)(*SinkHookSlot())(sinkPtr, &evt, nullptr);
		}

#if OSF_LOCOMOTION_DEV_TELEMETRY
		const auto n = g_emittedLogCount.fetch_add(1u, std::memory_order_relaxed);
		if (n < 6u) {
			REX::INFO("[Audio] Emitted GASP-synced native footstep '{}' (count={})", cachedTag->c_str(), n + 1u);
		}
#endif
	}

	bool FootstepAudioBridge::EmitBusSoundKind(RE::PlayerCharacter* a_player, std::uint32_t a_soundKind) noexcept
	{
		const auto& sinkHook = SinkHookSlot();
		if (!a_player ||
		    !g_installed.load(std::memory_order_acquire) ||
		    !sinkHook ||
		    !g_cachedTags ||
		    !g_expectedVtblAddr) {
			return false;
		}
		const RE::BSFixedString* cachedTag = g_cachedTags->ForBusSoundKind(a_soundKind);
		if (!cachedTag || cachedTag->empty()) {
			return false;
		}

		auto* sinkPtr = reinterpret_cast<void*>(
			reinterpret_cast<std::uintptr_t>(a_player) + static_cast<std::uintptr_t>(kGraphSinkOffset));
		if (*reinterpret_cast<const std::uintptr_t*>(sinkPtr) != g_expectedVtblAddr) {
			return false;
		}

		BSAnimationGraphEventCompat evt{ a_player, *cachedTag, g_cachedTags->empty };
		{
			ScopedSyntheticGuard guard{};
			(void)(*SinkHookSlot())(sinkPtr, &evt, nullptr);
		}
#if defined(OSF_PRIVATE_WALL)
		if (g_cachedTags->IsLocomotionTag(*cachedTag)) {
			g_busSteps.fetch_add(1u, std::memory_order_relaxed);
		}
#endif
		return true;
	}

	bool FootstepAudioBridge::NotifyPlayerAnimGraph(RE::PlayerCharacter* a_player, const char* a_eventTag) noexcept
	{
		if (!a_player || !a_eventTag || a_eventTag[0] == '\0' ||
		    !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			return false;
		}
		const auto gateway = g_notifyGateway.load(std::memory_order_acquire);
		const NotifyAnimGraph_t fn = gateway
			? reinterpret_cast<NotifyAnimGraph_t>(gateway)
			: REL::Relocation<NotifyAnimGraph_t>{ kNotifyAnimGraphImplId }.get();
		if (!fn) {
			return false;
		}
		void* holder = reinterpret_cast<void*>(
			reinterpret_cast<std::uintptr_t>(a_player) + static_cast<std::uintptr_t>(kGraphHolderOffset));
		const RE::BSFixedString tag{ a_eventTag };
		ScopedSyntheticGuard guard{};
		(void)fn(holder, &tag, 0u);
		return true;
	}

	void FootstepAudioBridge::PauseSlideAndCover() noexcept
	{
		std::scoped_lock lock{ g_slideCoverLock };
		g_slideCover.Pause();
	}

	Movement::SlideCoverGuard::State FootstepAudioBridge::UpdateSlideAndCover(
		std::uint64_t a_nowNs, bool a_sliding, bool a_cover, bool a_jumpStart) noexcept
	{
		std::scoped_lock lock{ g_slideCoverLock };
		const auto event = a_jumpStart ? SlideEvent::kEnd : g_slideEvent;
		g_slideEvent = SlideEvent::kNone;
		return g_slideCover.Update(a_nowNs, a_sliding, a_cover, event);
	}

	bool FootstepAudioBridge::IsGravDashActive() const noexcept
	{
		const auto until = g_gravDashActiveUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	bool FootstepAudioBridge::IsPowerCastingActive() const noexcept
	{
		const auto until = g_powerCastActiveUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	bool FootstepAudioBridge::IsPowerTargetAimActive() const noexcept
	{
		const auto until = g_powerTargetAimUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	void FootstepAudioBridge::ClearPowerCastState() noexcept
	{
		g_powerCastActiveUntilNs.store(0ull, std::memory_order_relaxed);
		g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
		g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
	}

	bool FootstepAudioBridge::IsExternalGlideActive() const noexcept
	{
		return g_externalGlideActive.load(std::memory_order_acquire);
	}

	void FootstepAudioBridge::ClearExternalGlide() noexcept
	{
		g_externalGlideActive.store(false, std::memory_order_release);
	}

	bool FootstepAudioBridge::IsCombatRaiseEventActive() const noexcept
	{
		const auto until = g_combatRaiseEventUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	void FootstepAudioBridge::OnWorldReset() noexcept
	{
		g_locomotionActive.store(false, std::memory_order_relaxed);
		g_externalStepSuppression.store(false, std::memory_order_relaxed);
		{
			std::scoped_lock lock{ g_slideCoverLock };
			g_slideCover.Reset();
			g_slideEvent = SlideEvent::kNone;
		}
		g_gravDashActiveUntilNs.store(0ull, std::memory_order_relaxed);
		g_powerCastActiveUntilNs.store(0ull, std::memory_order_relaxed);
		g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
		g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
		g_externalGlideActive.store(false, std::memory_order_release);
		g_combatRaiseEventUntilNs.store(0ull, std::memory_order_relaxed);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_suppressedLogCount.store(0u, std::memory_order_relaxed);
		g_emittedLogCount.store(0u, std::memory_order_relaxed);
#endif
#if defined(OSF_PRIVATE_WALL)
		g_forwardedSteps.store(0u, std::memory_order_relaxed);
		g_busSteps.store(0u, std::memory_order_relaxed);
#endif
		g_externalEventLogCount.store(0u, std::memory_order_relaxed);
	}
}
