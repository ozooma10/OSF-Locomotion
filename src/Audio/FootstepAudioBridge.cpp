#include "Audio/FootstepAudioBridge.h"
#include "API/CharacterBus.h"
#include "Math/LocomotionMath.h"
#include "Telemetry/RuntimeProfiler.h"
#include "State/EngineBindings.h"
#include "State/EntryPoints.h"
#include "State/InterOp.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <utility>

namespace OSF::Locomotion::Audio
{
	namespace
	{
		// PlayerCharacter's BSAnimationGraphEvent sink is the +0x50 subobject on .244.
		constexpr auto kPlayerGraphSinkVtbl = RE::VTABLE::PlayerCharacter[36];
		using GraphSink = RE::BSTEventSink<RE::BSAnimationGraphEvent>;
		using GraphSource = RE::BSTEventSource<RE::BSAnimationGraphEvent>;

		// The pin forward-declares this event. The sink borrows all fields for the call.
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
			RE::BSFixedString initializeMovement{ "InitializeMTGraph" };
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

			struct Evade
			{
				RE::BSFixedString         start;
				std::chrono::milliseconds limit;
			};
			// SHiFT's fast, slow and heavy rolls, and how long it waits itself when the end event is lost.
			// Starfield only sends the first two to NPCs.
			std::array<Evade, 3> evades{
				Evade{ RE::BSFixedString{ "EvadeLeftStart" }, std::chrono::milliseconds{ 1650 } },
				Evade{ RE::BSFixedString{ "EvadeRightStart" }, std::chrono::milliseconds{ 2950 } },
				Evade{ RE::BSFixedString{ "to_PoseC" }, std::chrono::milliseconds{ 1350 } },
			};
			// ReactionEnd finishes a roll. The others take the graph out of one early.
			std::array<RE::BSFixedString, 19> evadeEnds{
				RE::BSFixedString{ "ReactionEnd" },
				RE::BSFixedString{ "ActionInterrupt" },
				RE::BSFixedString{ "CriticalHitStart" },
				RE::BSFixedString{ "StaggerStart" },
				RE::BSFixedString{ "StunStart" },
				RE::BSFixedString{ "JumpStart" },
				RE::BSFixedString{ "JumpLand" },
				RE::BSFixedString{ "JumpBoost" },
				RE::BSFixedString{ "JumpLandAdditive" },
				RE::BSFixedString{ "JumpTraversal" },
				RE::BSFixedString{ "MantleStart" },
				RE::BSFixedString{ "SwimStart" },
				RE::BSFixedString{ "SwimStart_Gun" },
				RE::BSFixedString{ "SwimStart_Melee" },
				RE::BSFixedString{ "GravityOff" },
				RE::BSFixedString{ "LadderEnterClimbUp" },
				RE::BSFixedString{ "LadderEnterClimbDown" },
				RE::BSFixedString{ "Unequip" },
				RE::BSFixedString{ "Equip" },
			};

			[[nodiscard]] bool IsAttackTag(const RE::BSFixedString& tag) const noexcept
			{
				return tag == sightedStart ||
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
				       tag == throwStart;
			}

			// Starfield raises the weapon without an attack.
			[[nodiscard]] bool IsHandlingTag(const RE::BSFixedString& tag) const noexcept
			{
				return tag == reloadStart ||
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
		// Set before MarkGameplayReady.
		const CachedFootstepTags* g_cachedTags = nullptr;

		std::atomic_bool          g_installed{ false };
		std::atomic_bool          g_enabled{ true };
		std::atomic_bool           g_locomotionActive{ false };
		std::atomic_bool           g_externalStepSuppression{ false };
		using SlideEvent = Movement::SlideCoverGuard::Event;
		std::mutex g_slideCoverLock;
		Movement::SlideCoverGuard g_slideCover;
		SlideEvent g_slideEvent = SlideEvent::kNone;
		using Power = Movement::PowerCast;
		std::mutex g_powerLock;
		Power g_power;
		std::atomic<Power::State> g_castState{ Power::State::kIdle };
		std::atomic_bool           g_externalGlideActive{ false };
		constexpr std::uint64_t    kWeaponEventNs = 450'000'000ull;
		std::atomic<std::uint64_t> g_attackEventUntilNs{ 0 };
		std::atomic<std::uint64_t> g_handlingEventUntilNs{ 0 };
#if OSF_LOCOMOTION_DEV_TELEMETRY
		std::atomic<std::uint32_t> g_suppressedLogCount{ 0 };
		std::atomic<std::uint32_t> g_emittedLogCount{ 0 };
		std::atomic<std::uint32_t> g_forwardedSteps{ 0 };
		std::atomic<std::uint32_t> g_busSteps{ 0 };
#endif

		thread_local bool g_inSyntheticDispatch = false;

		void ObservePower(Power::Event event) noexcept
		{
			std::scoped_lock lock{ g_powerLock };
			g_castState.store(g_power.Observe(event, Math::NowSteadyNs()));
		}

		bool ObserveExternalTriggerTag(const RE::BSFixedString& tag) noexcept
		{
			if (tag == g_cachedTags->gravDashShort || tag == g_cachedTags->gravDashMedium || tag == g_cachedTags->gravDashLong) {
				ObservePower(Power::Event::kDash);
			} else if (tag == g_cachedTags->castSelfStart) {
				ObservePower(Power::Event::kSelf);
			} else if (tag == g_cachedTags->castTargetStart) {
				ObservePower(Power::Event::kTarget);
			} else if (tag == g_cachedTags->beginCastLeft) {
				ObservePower(Power::Event::kBegin);
			} else if (tag == g_cachedTags->spellFireLeftHand) {
				ObservePower(Power::Event::kFire);
			} else if (tag == g_cachedTags->castEnd || tag == g_cachedTags->initializeMovement) {
				// Earthbound entering gravity rebuilds the graph without CastEnd.
				ObservePower(Power::Event::kEnd);
			} else if (tag == g_cachedTags->orlGlideOn) {
				g_externalGlideActive.store(true, std::memory_order_release);
			} else if (tag == g_cachedTags->orlGlideOff || tag == g_cachedTags->jumpLand) {
				g_externalGlideActive.store(false, std::memory_order_release);
			} else if (g_cachedTags->IsAttackTag(tag)) {
				g_attackEventUntilNs.store(Math::NowSteadyNs() + kWeaponEventNs, std::memory_order_relaxed);
			} else if (g_cachedTags->IsHandlingTag(tag)) {
				g_handlingEventUntilNs.store(Math::NowSteadyNs() + kWeaponEventNs, std::memory_order_relaxed);
			} else {
				return false;
			}
			return true;
		}

		// Only pass events the player graph took. A refused roll plays nothing.
		void ObserveEvade(const RE::BSFixedString& tag) noexcept
		{
			if (const auto evade = std::ranges::find(g_cachedTags->evades, tag, &CachedFootstepTags::Evade::start);
				evade != g_cachedTags->evades.end()) {
				std::scoped_lock lock{ g_slideCoverLock };
				g_slideCover.StartEvade(std::chrono::nanoseconds{ evade->limit }.count());
			} else if (std::ranges::contains(g_cachedTags->evadeEnds, tag)) {
				std::scoped_lock lock{ g_slideCoverLock };
				g_slideCover.EndEvade();
			}
		}

		// Hook the concrete entry to preserve GravDashMomentumFix's holder vtable check.
		struct NotifyAnimationGraph
		{
			static bool Modified(RE::IAnimationGraphManagerHolder* holder, const RE::BSFixedString& eventName, bool notifySinks)
			{
				const bool observed = !g_inSyntheticDispatch && holder && State::InterOp::GameplayReady() &&
					holder == static_cast<const RE::IAnimationGraphManagerHolder*>(RE::PlayerCharacter::GetSingleton());
				if (observed) {
					ObserveExternalTriggerTag(eventName);
					auto& bus = API::CharacterBus::GetSingleton();
					if ((bus.Core().GraphEventSourceMask() & kOSFGraphEvent_Notify) != 0u) {
						bus.DispatchGraphEvent(kOSFGraphEvent_Notify, eventName.c_str(), "");
					}
				}
				const bool accepted = Original(holder, eventName, notifySinks);
				if (observed && accepted) ObserveEvade(eventName);
				return accepted;
			}

			inline static REL::TEntryHook Original{ Entry::kNotifyAnimationGraph, Modified };
			inline static bool installed{};

			static void Install()
			{
				if (!State::OptionalBinding::Code(Entry::kNotifyAnimationGraph.id)) {
					REX::WARN("[Audio] NotifyAnimationGraph unavailable, using sink events only");
					return;
				}
				const auto result = REL::InstallEntryHooks(Original);
				if (!result) {
					REX::WARN("[Audio] NotifyAnimationGraph observer failed ({}), using sink events only", result.error().reason);
					return;
				}
				installed = true;
			}

			// The Character Bus only dispatches after gameplay startup. Bypass our
			// observer when installed and keep native dispatch available without it.
			[[nodiscard]] static bool Dispatch(RE::IAnimationGraphManagerHolder* holder, const RE::BSFixedString& tag)
			{
				if (installed) {
					(void)Original(holder, tag, false);
				} else {
					static const REL::Relocation<decltype(Modified)> native{ State::OptionalBinding::Code(Entry::kNotifyAnimationGraph.id) };
					if (!native) return false;
					(void)native(holder, tag, false);
				}
				return true;
			}
		};

		struct PlayerGraphEvent
		{
			static auto& Original()
			{
				static REL::THookVFT hook{ "[Audio] PlayerCharacter::ProcessEvent(BSAnimationGraphEvent)",
					kPlayerGraphSinkVtbl, 1, Modified };
				return hook;
			}

			static RE::BSEventNotifyControl Modified(GraphSink* sink, const BSAnimationGraphEventCompat* event, GraphSource* source);
		};

		RE::BSEventNotifyControl PlayerGraphEvent::Modified(
			GraphSink* sink, const BSAnimationGraphEventCompat* event, GraphSource* source)
		{
			if (!g_inSyntheticDispatch && sink && event && State::InterOp::GameplayReady()) {
				const auto* player = RE::PlayerCharacter::GetSingleton();
				if (player && sink == static_cast<const GraphSink*>(player)) {
					OSF_PERF_SCOPE(Telemetry::PerfStage::kHookFootstepProcessEvent);
					const auto& tag = event->tag;
					auto& bus = API::CharacterBus::GetSingleton();
					if ((bus.Core().GraphEventSourceMask() & kOSFGraphEvent_Sink) != 0u) {
						bus.DispatchGraphEvent(kOSFGraphEvent_Sink, tag.c_str(), event->payload.c_str());
					}
					ObserveEvade(tag);
					if (tag == g_cachedTags->slideStart) {
						std::scoped_lock lock{ g_slideCoverLock };
						g_slideEvent = SlideEvent::kStart;
					} else if (tag == g_cachedTags->slideEnd || tag == g_cachedTags->sneakStart ||
					           tag == g_cachedTags->jumpStart) {
						std::scoped_lock lock{ g_slideCoverLock };
						g_slideEvent = SlideEvent::kEnd;
					} else if (!ObserveExternalTriggerTag(tag) &&
					           g_enabled.load(std::memory_order_relaxed) &&
					           (g_locomotionActive.load(std::memory_order_relaxed) ||
					            g_externalStepSuppression.load(std::memory_order_relaxed)) &&
					           g_cachedTags->IsLocomotionTag(tag)) {
#if OSF_LOCOMOTION_DEV_TELEMETRY
						const auto n = g_suppressedLogCount.fetch_add(1u, std::memory_order_relaxed);
						if (n < 6u) {
							REX::DEBUG("[Audio] Suppressed vanilla graph footstep '{}' (count={})", tag.c_str(), n + 1u);
						}
#endif
						return RE::BSEventNotifyControl::kContinue;
					}
#if OSF_LOCOMOTION_DEV_TELEMETRY
					if (g_cachedTags->IsLocomotionTag(tag)) {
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

			BSAnimationGraphEventCompat event{ &player, *tag, g_cachedTags->empty };
			const bool previous = std::exchange(g_inSyntheticDispatch, true);
			const REX::TScopeExit restore{ [previous]() noexcept { g_inSyntheticDispatch = previous; } };
			(void)PlayerGraphEvent::Original()(sink, &event, nullptr);
			return true;
		}
	}

	bool Footsteps::InstallHook()
	{
		if (!State::OptionalBinding::Rva(kPlayerGraphSinkVtbl)) {
			REX::WARN("[Audio] Player graph sink unavailable");
			return false;
		}

		auto& hook = PlayerGraphEvent::Original();
		if (!hook.Init() || !hook.Enable()) {
			REX::WARN("[Audio] Failed to enable the player graph sink");
			return false;
		}

		NotifyAnimationGraph::Install();
		// Publish the predecessor before accepting synthetic steps.
		g_installed.store(true, std::memory_order_release);
		return true;
	}

	void Footsteps::Start()
	{
		g_cachedTags = new CachedFootstepTags();
	}

	void Footsteps::SetEnabled(bool enabled) noexcept
	{
		g_enabled.store(enabled, std::memory_order_relaxed);
	}

	bool Footsteps::IsEnabled() noexcept
	{
		return g_enabled.load(std::memory_order_relaxed);
	}

#if OSF_LOCOMOTION_DEV_TELEMETRY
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
#if OSF_LOCOMOTION_DEV_TELEMETRY
		if (g_cachedTags->IsLocomotionTag(*cachedTag)) {
			g_busSteps.fetch_add(1u, std::memory_order_relaxed);
		}
#endif
		return true;
	}

	bool Footsteps::NotifyPlayerAnimGraph(RE::PlayerCharacter* player, const char* eventTag) noexcept
	{
		if (!player || !eventTag || eventTag[0] == '\0') {
			return false;
		}
		const RE::BSFixedString tag{ eventTag };
		const bool previous = std::exchange(g_inSyntheticDispatch, true);
		const REX::TScopeExit restore{ [previous]() noexcept { g_inSyntheticDispatch = previous; } };
		return NotifyAnimationGraph::Dispatch(player, tag);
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

	Movement::PowerCast::State Footsteps::SamplePowerCast(std::uint64_t nowNs, std::optional<float> composeStep) noexcept
	{
		if (g_castState.load() == Power::State::kIdle) return Power::State::kIdle;
		std::scoped_lock lock{ g_powerLock };
		const auto state = g_power.Sample(nowNs, composeStep);
		g_castState.store(state);
		return state;
	}

	bool Footsteps::IsGravDashActive() noexcept
	{
		return g_castState.load() == Power::State::kDash;
	}

	bool Footsteps::IsPowerTargetAimActive() noexcept
	{
		return g_castState.load() == Power::State::kAiming;
	}

	bool Footsteps::IsExternalGlideActive() noexcept
	{
		return g_externalGlideActive.load(std::memory_order_acquire);
	}

	void Footsteps::ClearExternalGlide() noexcept
	{
		g_externalGlideActive.store(false, std::memory_order_release);
	}

	bool Footsteps::IsAttackEventActive() noexcept
	{
		return Math::NowSteadyNs() < g_attackEventUntilNs.load(std::memory_order_relaxed);
	}

	bool Footsteps::IsWeaponHandlingEventActive() noexcept
	{
		return Math::NowSteadyNs() < g_handlingEventUntilNs.load(std::memory_order_relaxed);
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
		ObservePower(Power::Event::kEnd);
		g_externalGlideActive.store(false, std::memory_order_release);
		g_attackEventUntilNs.store(0ull, std::memory_order_relaxed);
		g_handlingEventUntilNs.store(0ull, std::memory_order_relaxed);
#if OSF_LOCOMOTION_DEV_TELEMETRY
		g_suppressedLogCount.store(0u, std::memory_order_relaxed);
		g_emittedLogCount.store(0u, std::memory_order_relaxed);
		g_forwardedSteps.store(0u, std::memory_order_relaxed);
		g_busSteps.store(0u, std::memory_order_relaxed);
#endif
	}
}
