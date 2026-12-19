#include "State/InterOp.h"
#include "Config/SettingsBridge.h"
#include "State/EngineBindings.h"
#include "State/HudNotices.h"

#include <atomic>
#include <cstdint>
#include <exception>
#include <new>

#ifndef NOGDI
#define NOGDI
#endif
#include <Windows.h>
#ifdef ERROR
#undef ERROR
#endif

namespace OSF::Locomotion::State
{
	namespace
	{
		// Minimal ABI-compatible subset of OSFSceneAPI.h v2.0 (zero header/link dependency).
		constexpr std::uint32_t kOSFSceneAPIVersion2 = (2u << 16) | 0u;
		struct OpaqueStartOptions;
		struct IOSFSceneAPIPrefix
		{
			virtual std::uint32_t GetInterfaceVersion() = 0;
			virtual void          GetPluginVersion(std::uint32_t&, std::uint32_t&, std::uint32_t&) = 0;
			virtual bool          IsReady() = 0;
			virtual std::int32_t  StartScene(RE::Actor* const*, std::uint32_t, const char*, const OpaqueStartOptions&) = 0;
			virtual std::int32_t  StartSceneRoles(RE::Actor* const*, std::uint32_t, const char*, const char* const*, std::uint32_t, const OpaqueStartOptions&) = 0;
			virtual std::int32_t  StartSceneFiles(RE::Actor* const*, const char* const*, std::uint32_t, const OpaqueStartOptions&) = 0;
			virtual bool          StopScene(std::int32_t) = 0;
			virtual bool          StopSceneForActor(RE::Actor*) = 0;
			virtual bool          SetStage(std::int32_t, std::int32_t) = 0;
			virtual bool          Advance(std::int32_t) = 0;
			virtual bool          Navigate(std::int32_t, const char*) = 0;
			virtual bool          Play(RE::Actor*, const char*, const char*) = 0;
			virtual bool          Stop(RE::Actor*) = 0;
			virtual bool          SetSpeed(RE::Actor*, float) = 0;
			virtual float         GetSpeed(RE::Actor*) = 0;
			virtual bool          IsPlaying(RE::Actor*) = 0;
		};

		using RequestSceneAPI_t = IOSFSceneAPIPrefix* (*)(std::uint32_t);
		using GetActorPlaybackFlagsV1_t = std::uint32_t (__cdecl *)(RE::Actor*) noexcept;

		std::atomic_bool                       g_stridePresent{ false };
		std::atomic_bool                       g_osfPresent{ false };
		std::atomic<IOSFSceneAPIPrefix*>       g_osfApi{ nullptr };
		std::atomic<GetActorPlaybackFlagsV1_t> g_osfPlaybackFlagsFn{ nullptr };
		HudNotices g_notices;
		std::atomic_bool g_retryTimerPending{};

		void DrainNotices(std::uint64_t world) noexcept
		{
			using Queue = RE::BSService::TaskQueue;
			if (!g_notices.Current(world)) return;
			// AddTask may have fallen back to inline execution during shutdown.
			const bool onDrain = Queue::IsQueueEnabled() && Queue::GetDrainOwnerThreadID() == ::GetCurrentThreadId();
			auto* source = onDrain ? RE::ShowHUDMessageEvent::GetEventSource() : nullptr;
			for (const auto& message : g_notices.Finish(world, source != nullptr)) {
				if (!g_notices.Current(world)) return;
				try {
					RE::ShowHUDMessageEvent event{};
					event.text = RE::BSFixedString(message.c_str());
					source->Notify(event);
				} catch (...) {
					static std::atomic_flag reported{};
					if (!reported.test_and_set()) REX::WARN("[HUD] A notification failed during dispatch");
				}
			}
		}

		VOID CALLBACK DeferredHudNoticeTimerProc(PTP_CALLBACK_INSTANCE, PVOID, PTP_TIMER timer) noexcept
		{
			g_retryTimerPending.store(false, std::memory_order_release);
			if (timer) {
				::CloseThreadpoolTimer(timer);
			}
			InterOp::FlushQueuedHudNotices();
		}

		void ScheduleDeferredHudNoticeFlush() noexcept
		{
			if (g_retryTimerPending.exchange(true, std::memory_order_acq_rel)) {
				return;
			}
			PTP_TIMER timer = ::CreateThreadpoolTimer(&DeferredHudNoticeTimerProc, nullptr, nullptr);
			if (!timer) {
				g_retryTimerPending.store(false, std::memory_order_release);
				return;
			}
			// 16 ms relative negative FILETIME (100-ns units) to bounce out of an active drain.
			constexpr std::int64_t kDelay100Ns = -16LL * 10'000LL;
			FILETIME due{};
			due.dwLowDateTime = static_cast<DWORD>(static_cast<std::uint64_t>(kDelay100Ns) & 0xFFFFFFFFull);
			due.dwHighDateTime = static_cast<DWORD>(static_cast<std::uint64_t>(kDelay100Ns) >> 32);
			::SetThreadpoolTimer(timer, &due, 0, 0);
		}

		bool IsWorldReplacingLoad(RE::SaveLoadEvent::OpType op) noexcept
		{
			using Op = RE::SaveLoadEvent::OpType;
			return op == Op::kLoadMostRecent ||
			       op == Op::kQuickload ||
			       op == Op::kLoad ||
			       op == Op::kLoadNamedFile ||
			       op == Op::kExitSaveToMainMenu ||
			       op == Op::kExitSaveToDesktop;
		}

		class WorldResetSink final :
			public RE::BSTEventSink<RE::SaveLoadEvent>,
			public RE::BSTEventSink<RE::TESLoadGameEvent>
		{
		public:
			explicit WorldResetSink(InterOp::WorldResetCallback onReset) : m_onReset(onReset) {}

			RE::BSEventNotifyControl ProcessEvent(const RE::SaveLoadEvent& event,
				RE::BSTEventSource<RE::SaveLoadEvent>*) override
			{
				if (event.status == RE::SaveLoadEvent::Status::kBegin && IsWorldReplacingLoad(event.opType)) {
					if (event.opType == RE::SaveLoadEvent::OpType::kExitSaveToDesktop) Config::SettingsBridge::Shutdown();
					DispatchReset("SaveLoadEvent");
				}
				return RE::BSEventNotifyControl::kContinue;
			}

			RE::BSEventNotifyControl ProcessEvent(const RE::TESLoadGameEvent&,
				RE::BSTEventSource<RE::TESLoadGameEvent>*) override
			{
				DispatchReset("TESLoadGameEvent");
				InterOp::FlushQueuedHudNotices();
				return RE::BSEventNotifyControl::kContinue;
			}

		private:
			void DispatchReset(const char* reason) const noexcept
			{
				// Startup failure notices can precede the first loaded world.
				if (InterOp::GameplayReady()) g_notices.Reset();
				try {
					m_onReset(reason);
				} catch (const std::exception& error) {
					REX::ERROR("[State] Reset during {} failed: {}", reason, error.what());
				} catch (...) {
					REX::ERROR("[State] Reset during {} failed", reason);
				}
			}

			const InterOp::WorldResetCallback m_onReset;
		};
	}

	void InterOp::Initialize()
	{
		const auto strideMod = REX::W32::GetModuleHandleW(L"DyMC.dll");
		g_stridePresent.store(strideMod != nullptr, std::memory_order_relaxed);

		const auto osfMod = REX::W32::GetModuleHandleW(L"OSF Animation.dll");
		g_osfPresent.store(osfMod != nullptr, std::memory_order_relaxed);
		if (osfMod) {
			if (const auto req = reinterpret_cast<RequestSceneAPI_t>(
					REX::W32::GetProcAddress(osfMod, "OSF_RequestSceneAPI"))) {
				auto* api = req(kOSFSceneAPIVersion2);
				if (api && (api->GetInterfaceVersion() >> 16) == 2u) {
					g_osfApi.store(api, std::memory_order_release);
				}
			}
			if (const auto flagsFn = reinterpret_cast<GetActorPlaybackFlagsV1_t>(
					REX::W32::GetProcAddress(osfMod, "OSF_GetActorPlaybackFlagsV1"))) {
				g_osfPlaybackFlagsFn.store(flagsFn, std::memory_order_release);
			}
		}

		const auto aerialMod = REX::W32::GetModuleHandleW(L"GravDashMomentumFix.dll");

		REX::INFO("[Boot] Sibling check — Stride (DyMC.dll): {}, OSF Animation: {} (SceneAPI v2: {}, PlaybackFlagsV1: {}), AerialMovement (GravDashMomentumFix.dll): {}",
			strideMod ? "PRESENT" : "ABSENT",
			osfMod ? "PRESENT" : "ABSENT",
			g_osfApi.load(std::memory_order_acquire) != nullptr ? "CONNECTED" : "UNAVAILABLE",
			g_osfPlaybackFlagsFn.load(std::memory_order_acquire) != nullptr ? "CONNECTED" : "UNAVAILABLE",
			aerialMod ? "PRESENT" : "ABSENT");
	}

	bool InterOp::IsStridePresent() noexcept
	{
		return g_stridePresent.load(std::memory_order_relaxed);
	}

	bool InterOp::IsOSFAnimationPresent() noexcept
	{
		return g_osfPresent.load(std::memory_order_relaxed);
	}

	OSFPlaybackQuery InterOp::QueryOSFPlaybackOn(RE::Actor* actor) noexcept
	{
		if (!actor) return {};
		if (const auto flagsFn = g_osfPlaybackFlagsFn.load(std::memory_order_acquire)) {
			const auto flags = flagsFn(actor);
			return { .flags = flags, .hasDetailedFlags = true, .legacyPlaying = (flags & 1u) != 0u };
		}
		auto* api = g_osfApi.load(std::memory_order_acquire);
		if (!api) return {};
		try {
			return { .legacyPlaying = api->IsPlaying(actor) };
		} catch (...) {
			static std::atomic_flag reported{};
			if (!reported.test_and_set()) REX::WARN("[Compat] Legacy OSF Animation playback query failed");
			return {};
		}
	}

	void InterOp::RegisterWorldResetSinks(WorldResetCallback onReset)
	{
		static WorldResetSink sink{ onReset };
		if (auto* source = RE::SaveLoadEvent::GetEventSource()) source->RegisterSink(&sink);
		if (auto* source = RE::TESLoadGameEvent::GetEventSource()) source->RegisterSink(&sink);
	}

	void InterOp::ShowHudNotice(std::string_view text) noexcept
	{
		QueueHudNotice(text);
		FlushQueuedHudNotices();
	}

	void InterOp::QueueHudNotice(std::string_view text) noexcept
	{
		try {
			g_notices.Enqueue(text);
		} catch (const std::bad_alloc&) {
			REX::WARN("[HUD] Could not allocate a notice");
		}
	}

	void InterOp::FlushQueuedHudNotices() noexcept
	{
		if (!g_notices.Ready()) return;
		static const bool available = TaskQueueAvailable() && OptionalBinding::Rva(RE::ID::ShowHUDMessageEvent::GetEventSource);
		if (!available) return;

		using Queue = RE::BSService::TaskQueue;
		auto* queue = Queue::GetSingleton();
		if (!queue || !Queue::IsQueueEnabled()) return;
		if (Queue::GetDrainOwnerThreadID() == ::GetCurrentThreadId()) {
			ScheduleDeferredHudNoticeFlush();
			return;
		}

		const auto world = g_notices.Claim();
		if (!world) return;
		try {
			queue->AddTask([world]() noexcept { DrainNotices(world); });
		} catch (const std::bad_alloc&) {
			(void)g_notices.Finish(world, false);
			static std::atomic_flag reported{};
			if (!reported.test_and_set()) REX::WARN("[HUD] Unable to post a notice, will retry");
		}
	}
}
