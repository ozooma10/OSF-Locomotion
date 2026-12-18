#include "Audio/FootstepAudioBridge.h"
#include "API/CharacterBus.h"
#include "Telemetry/RuntimeProfiler.h"
#include "State/EngineBindings.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <utility>

namespace OSF::Locomotion::Audio
{
	namespace
	{
		// PlayerCharacter's BSAnimationGraphEvent sink is the +0x50 subobject on .244.
		constexpr auto kPlayerGraphSinkVtbl = RE::VTABLE::PlayerCharacter[36];
		constexpr REL::ID kNotifyAnimGraphImplId{ 73218 };
		using GraphSink = RE::BSTEventSink<RE::BSAnimationGraphEvent>;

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

			[[nodiscard]] bool IsCombatRaiseTag(const RE::BSFixedString& tag) const noexcept
			{
				return tag == sightedStart ||
				       tag == reloadStart ||
				       tag == fireSingle ||
				       tag == fireAutoStart ||
				       tag == weaponFire ||
				       tag == weaponFireLower ||
				       tag == meleeAttackBashStart ||
				       tag == bashStart ||
				       tag == meleeAttack01 ||
				       tag == attackStart ||
				       tag == weaponSwing ||
				       tag == weaponLeftSwing ||
				       tag == attackWinStart ||
				       tag == preHitFrame ||
				       tag == hitFrame ||
				       tag == partialCoverStart ||
				       tag == throwStart ||
				       tag == gunReady ||
				       tag == gunAlert;
			}

			[[nodiscard]] bool IsLocomotionTag(const RE::BSFixedString& tag) const noexcept
			{
				return tag == left ||
				       tag == right ||
				       tag == sprintLeft ||
				       tag == sprintRight ||
				       tag == sneakLeft ||
				       tag == sneakRight;
			}

			[[nodiscard]] const RE::BSFixedString* ForKind(FootstepKind kind) const noexcept
			{
				switch (kind) {
				case FootstepKind::kLeft:        return &left;
				case FootstepKind::kRight:       return &right;
				case FootstepKind::kSprintLeft:  return &sprintLeft;
				case FootstepKind::kSprintRight: return &sprintRight;
				case FootstepKind::kSneakLeft:   return &sneakLeft;
				case FootstepKind::kSneakRight:  return &sneakRight;
				default:                         return nullptr;
				}
			}

			[[nodiscard]] const RE::BSFixedString* ForBusSoundKind(std::uint32_t soundKind) const noexcept
			{
				switch (soundKind) {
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

		std::uint64_t NowSteadyNs() noexcept
		{
			return static_cast<std::uint64_t>(
				std::chrono::duration_cast<std::chrono::nanoseconds>(
					std::chrono::steady_clock::now().time_since_epoch())
					.count());
		}

		thread_local bool g_inSyntheticDispatch = false;

		void StartGravDash(std::chrono::milliseconds duration) noexcept
		{
			const auto delay = std::chrono::duration_cast<std::chrono::nanoseconds>(duration);
			g_gravDashActiveUntilNs.store(NowSteadyNs() + delay.count(), std::memory_order_relaxed);
			g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
			g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
		}

		bool ObserveExternalTriggerTag(const RE::BSFixedString& tag) noexcept
		{
			using namespace std::chrono_literals;
			if (tag == g_cachedTags->gravDashShort) {
				StartGravDash(550ms);
			} else if (tag == g_cachedTags->gravDashMedium) {
				StartGravDash(700ms);
			} else if (tag == g_cachedTags->gravDashLong) {
				StartGravDash(850ms);
			} else if (tag == g_cachedTags->castSelfStart) {
				// Arm short 350ms startup latch for 0-frame reaction before graph eval sets bLeftHandCasting
				// / emits BeginCastLeft; expires harmlessly if blocked by stagger/mantle/insufficient power.
				g_powerCastActiveUntilNs.store(NowSteadyNs() + 350'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
			} else if (tag == g_cachedTags->castTargetStart) {
				const auto now = NowSteadyNs();
				g_powerCastActiveUntilNs.store(now + 350'000'000ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(true, std::memory_order_release);
				g_powerTargetAimUntilNs.store(now + 750'000'000ull, std::memory_order_relaxed);
			} else if (tag == g_cachedTags->beginCastLeft) {
				// Confirmed entry into MeleeActions/GunActions CastSelf or CastTarget node.
				// Hold until CastEnd (with 2200ms safety ceiling; bLeftHandCasting also tracks live clip duration).
				const auto now = NowSteadyNs();
				g_powerCastActiveUntilNs.store(now + 2'200'000'000ull, std::memory_order_relaxed);
				if (g_powerTargetAimPendingFire.load(std::memory_order_acquire)) {
					// Extend target-aim ceiling under Phased Time slow-mo until SpellFireLeftHand fires.
					g_powerTargetAimUntilNs.store(now + 1'800'000'000ull, std::memory_order_relaxed);
				}
			} else if (tag == g_cachedTags->spellFireLeftHand) {
				if (g_powerTargetAimPendingFire.exchange(false, std::memory_order_acq_rel)) {
					// Keep crosshair facing for ~400ms follow-through after launch, then restore 360 mobility.
					g_powerTargetAimUntilNs.store(NowSteadyNs() + 400'000'000ull, std::memory_order_relaxed);
				}
			} else if (tag == g_cachedTags->castEnd) {
				// Cleared on CastSelf / CastTarget / GravDash exit; leaves GravDash momentum window untouched.
				g_powerCastActiveUntilNs.store(0ull, std::memory_order_relaxed);
				g_powerTargetAimPendingFire.store(false, std::memory_order_relaxed);
				g_powerTargetAimUntilNs.store(0ull, std::memory_order_relaxed);
			} else if (tag == g_cachedTags->orlGlideOn) {
				g_externalGlideActive.store(true, std::memory_order_release);
			} else if (tag == g_cachedTags->orlGlideOff || tag == g_cachedTags->jumpLand) {
				g_externalGlideActive.store(false, std::memory_order_release);
			} else if (g_cachedTags->IsCombatRaiseTag(tag)) {
				g_combatRaiseEventUntilNs.store(NowSteadyNs() + 450'000'000ull, std::memory_order_relaxed);
			} else {
				return false;
			}
			return true;
		}

		// Hook the concrete entry to preserve GravDashMomentumFix's holder vtable check.
		struct NotifyAnimationGraph
		{
			static std::uintptr_t Modified(void* holder, const RE::BSFixedString* eventName, std::uintptr_t flag)
			{
				if (!g_inSyntheticDispatch && holder && eventName &&
					holder == static_cast<const RE::IAnimationGraphManagerHolder*>(RE::PlayerCharacter::GetSingleton())) {
					ObserveExternalTriggerTag(*eventName);
					auto& bus = API::CharacterBus::GetSingleton();
					if ((bus.Core().GraphEventSourceMask() & kOSFGraphEvent_Notify) != 0u) {
						bus.DispatchGraphEvent(kOSFGraphEvent_Notify, eventName->c_str(), "");
					}
				}
				return Original.load(std::memory_order_acquire)(holder, eventName, flag);
			}

			inline static std::atomic<decltype(&Modified)> Original{};
		};

		struct PlayerGraphEvent
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Audio] PlayerCharacter::ProcessEvent(BSAnimationGraphEvent)",
					kPlayerGraphSinkVtbl, 1, Modified };
				return hook;
			}

			static std::uint32_t Modified(void* sink, const void* event, void* source);
		};

		std::uint32_t PlayerGraphEvent::Modified(void* sink, const void* event, void* source)
		{
			if (!g_inSyntheticDispatch && sink && event && g_cachedTags) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && sink == static_cast<const GraphSink*>(player)) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookFootstepProcessEvent);
					const auto* evt = reinterpret_cast<const BSAnimationGraphEventCompat*>(event);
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
					} else if (!ObserveExternalTriggerTag(evt->tag) &&
					           g_enabled.load(std::memory_order_relaxed) &&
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
			return Original()(sink, event, source);
		}

		bool DispatchSyntheticStep(RE::PlayerCharacter& player, const RE::BSFixedString* tag) noexcept
		{
			if (!tag || tag->empty()) return false;
			auto* sink = static_cast<GraphSink*>(&player);
			if (*reinterpret_cast<const std::uintptr_t*>(sink) != g_expectedVtblAddr) return false;

			BSAnimationGraphEventCompat event{ &player, *tag, g_cachedTags->empty };
			const bool previous = std::exchange(g_inSyntheticDispatch, true);
			const REX::TScopeExit restore{ [previous]() noexcept { g_inSyntheticDispatch = previous; } };
			(void)PlayerGraphEvent::Original()(sink, &event, nullptr);
			return true;
		}
	}

	void Footsteps::SetRawLayoutSupport(bool supported) noexcept
	{
		g_rawLayoutSupported.store(supported, std::memory_order_relaxed);
	}

	bool Footsteps::InstallHook()
	{
		if (g_installed.load(std::memory_order_acquire)) {
			return true;
		}
		if (!g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			REX::WARN("[Audio] FootstepAudioBridge skipped: unverified Starfield version");
			return false;
		}

		if (!State::OptionalBinding::Rva(kPlayerGraphSinkVtbl)) {
			REX::WARN("[Audio] Player graph sink unavailable");
			return false;
		}
		if (!g_cachedTags) {
			g_cachedTags = new CachedFootstepTags();
		}
		g_expectedVtblAddr = kPlayerGraphSinkVtbl.address();

		auto& hook = PlayerGraphEvent::Original();
		if (!hook.Init() || !hook.Enable()) {
			REX::WARN("[Audio] Failed to enable the player graph sink");
			return false;
		}

		// Publish the tag cache and predecessor before accepting synthetic steps.
		g_installed.store(true, std::memory_order_release);
		if (!State::InstallEntryHook<5>(kNotifyAnimGraphImplId, NotifyAnimationGraph::Modified, NotifyAnimationGraph::Original)) {
			REX::WARN("[Audio] NotifyAnimationGraph observer unavailable, using sink events only");
		}
		return true;
	}

	void Footsteps::SetEnabled(bool enabled) noexcept
	{
		g_enabled.store(enabled, std::memory_order_relaxed);
	}

	bool Footsteps::IsEnabled() noexcept
	{
		return g_enabled.load(std::memory_order_relaxed);
	}

#if defined(OSF_PRIVATE_WALL)
	Telemetry::FootstepTrace Footsteps::ReadStepCounts() noexcept
	{
		return { g_emittedLogCount.load(std::memory_order_relaxed),
			g_suppressedLogCount.load(std::memory_order_relaxed),
			g_forwardedSteps.load(std::memory_order_relaxed),
			g_busSteps.load(std::memory_order_relaxed) };
	}
#endif

	void Footsteps::SetLocomotionActive(bool active) noexcept
	{
		g_locomotionActive.store(active, std::memory_order_relaxed);
	}

	void Footsteps::SetExternalStepSuppression(bool suppress) noexcept
	{
		g_externalStepSuppression.store(suppress, std::memory_order_relaxed);
	}

	void Footsteps::EmitFootstep(RE::PlayerCharacter* player, FootstepKind kind) noexcept
	{
		if (kind == FootstepKind::kNone || !player || !g_installed.load(std::memory_order_acquire) ||
			!g_enabled.load(std::memory_order_relaxed)) return;
		const auto* cachedTag = g_cachedTags->ForKind(kind);
		if (!DispatchSyntheticStep(*player, cachedTag)) return;

#if OSF_LOCOMOTION_DEV_TELEMETRY
		const auto n = g_emittedLogCount.fetch_add(1u, std::memory_order_relaxed);
		if (n < 6u) {
			REX::INFO("[Audio] Emitted GASP-synced native footstep '{}' (count={})", cachedTag->c_str(), n + 1u);
		}
#endif
	}

	bool Footsteps::EmitBusSoundKind(RE::PlayerCharacter* player, std::uint32_t soundKind) noexcept
	{
		// Bus clients supply their own steps even when automatic step emission is off.
		if (!player || !g_installed.load(std::memory_order_acquire)) return false;
		const auto* cachedTag = g_cachedTags->ForBusSoundKind(soundKind);
		if (!DispatchSyntheticStep(*player, cachedTag)) return false;
#if defined(OSF_PRIVATE_WALL)
		if (g_cachedTags->IsLocomotionTag(*cachedTag)) {
			g_busSteps.fetch_add(1u, std::memory_order_relaxed);
		}
#endif
		return true;
	}

	bool Footsteps::NotifyPlayerAnimGraph(RE::PlayerCharacter* player, const char* eventTag) noexcept
	{
		if (!player || !eventTag || eventTag[0] == '\0' ||
		    !g_rawLayoutSupported.load(std::memory_order_relaxed)) {
			return false;
		}
		auto fn = NotifyAnimationGraph::Original.load(std::memory_order_acquire);
		if (!fn) {
			static const auto fallback = reinterpret_cast<decltype(fn)>(State::OptionalBinding::Code(kNotifyAnimGraphImplId));
			fn = fallback;
		}
		if (!fn) {
			return false;
		}
		auto* holder = static_cast<RE::IAnimationGraphManagerHolder*>(player);
		const RE::BSFixedString tag{ eventTag };
		const bool previous = std::exchange(g_inSyntheticDispatch, true);
		const REX::TScopeExit restore{ [previous]() noexcept { g_inSyntheticDispatch = previous; } };
		(void)fn(holder, &tag, 0u);
		return true;
	}

	void Footsteps::PauseSlideAndCover() noexcept
	{
		std::scoped_lock lock{ g_slideCoverLock };
		g_slideCover.Pause();
	}

	Movement::SlideCoverGuard::State Footsteps::UpdateSlideAndCover(
		std::uint64_t nowNs, bool sliding, bool cover, bool jumpStart) noexcept
	{
		std::scoped_lock lock{ g_slideCoverLock };
		const auto event = jumpStart ? SlideEvent::kEnd : g_slideEvent;
		g_slideEvent = SlideEvent::kNone;
		return g_slideCover.Update(nowNs, sliding, cover, event);
	}

	bool Footsteps::IsGravDashActive() noexcept
	{
		const auto until = g_gravDashActiveUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	bool Footsteps::IsPowerCastingActive() noexcept
	{
		const auto until = g_powerCastActiveUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	bool Footsteps::IsPowerTargetAimActive() noexcept
	{
		const auto until = g_powerTargetAimUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	bool Footsteps::IsExternalGlideActive() noexcept
	{
		return g_externalGlideActive.load(std::memory_order_acquire);
	}

	void Footsteps::ClearExternalGlide() noexcept
	{
		g_externalGlideActive.store(false, std::memory_order_release);
	}

	bool Footsteps::IsCombatRaiseEventActive() noexcept
	{
		const auto until = g_combatRaiseEventUntilNs.load(std::memory_order_relaxed);
		return until != 0ull && NowSteadyNs() < until;
	}

	void Footsteps::OnWorldReset() noexcept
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
	}
}
