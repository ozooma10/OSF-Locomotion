#include "State/InterOp.h"

#include "RE/B/BSService.h"
#include "REX/W32/KERNEL32.h"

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
		std::atomic_bool                       g_aerialPresent{ false };
		std::atomic<IOSFSceneAPIPrefix*>       g_osfApi{ nullptr };
		std::atomic<GetActorPlaybackFlagsV1_t> g_osfPlaybackFlagsFn{ nullptr };
		std::mutex                           g_resetLock;
		std::function<void(const char*)>     g_onReset;
		std::atomic_bool                     g_hasQueuedNotices{ false };
		std::atomic_bool                     g_retryTimerPending{ false };
		std::mutex                           g_noticeLock;
		std::vector<std::string>             g_queuedNotices;

		bool HasResolvedTaskQueueIds() noexcept
		{
			static const bool kResolved = []() noexcept {
				try {
					return RE::ID::BSService::TaskQueue::Singleton.address() != 0 &&
					       RE::ID::BSService::TaskQueue::QueueTask.address() != 0 &&
					       RE::ID::BSService::TaskQueue::Enabled.address() != 0 &&
					       RE::ID::BSService::TaskQueue::DrainOwnerThreadID.address() != 0;
				} catch (...) {
					return false;
				}
			}();
			return kResolved;
		}

		void NotifyHudNoticeDirect(const std::string& a_msg) noexcept
		{
			try {
				if (auto* source = RE::ShowHUDMessageEvent::GetEventSource()) {
					RE::ShowHUDMessageEvent event{};
					event.text = RE::BSFixedString(a_msg.c_str());
					event.sound = RE::BSFixedString();
					event.canThrottle = false;
					event.isWarning = false;
					source->Notify(event);
				}
			} catch (...) {}
		}

		void RequeueHudNotices(const std::vector<std::string>& a_msgs) noexcept
		{
			try {
				std::scoped_lock l{ g_noticeLock };
				for (const auto& m : a_msgs) {
					if (g_queuedNotices.size() >= 8u) {
						break;
					}
					g_queuedNotices.push_back(m);
				}
				if (!g_queuedNotices.empty()) {
					g_hasQueuedNotices.store(true, std::memory_order_release);
				}
			} catch (...) {}
		}

		VOID CALLBACK DeferredHudNoticeTimerProc(PTP_CALLBACK_INSTANCE, PVOID, PTP_TIMER a_timer) noexcept
		{
			g_retryTimerPending.store(false, std::memory_order_release);
			if (a_timer) {
				::CloseThreadpoolTimer(a_timer);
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

		void DispatchReset(const char* a_reason)
		{
			std::function<void(const char*)> cb;
			{
				std::scoped_lock l{ g_resetLock };
				cb = g_onReset;
			}
			if (cb) cb(a_reason);
		}

		bool IsWorldReplacingLoad(RE::SaveLoadEvent::OpType a_op) noexcept
		{
			using Op = RE::SaveLoadEvent::OpType;
			return a_op == Op::kLoadMostRecent ||
			       a_op == Op::kQuickload ||
			       a_op == Op::kLoad ||
			       a_op == Op::kLoadNamedFile ||
			       a_op == Op::kExitSaveToMainMenu ||
			       a_op == Op::kExitSaveToDesktop;
		}

		class SaveLoadSink : public RE::BSTEventSink<RE::SaveLoadEvent>
		{
		public:
			static SaveLoadSink* GetSingleton()
			{
				static SaveLoadSink instance;
				return &instance;
			}

			RE::BSEventNotifyControl ProcessEvent(const RE::SaveLoadEvent& a_event,
				RE::BSTEventSource<RE::SaveLoadEvent>*) override
			{
				if (a_event.status == RE::SaveLoadEvent::Status::kBegin && IsWorldReplacingLoad(a_event.opType)) {
					DispatchReset("SaveLoadEvent");
				}
				return RE::BSEventNotifyControl::kContinue;
			}
		};

		class LoadGameSink : public RE::BSTEventSink<RE::TESLoadGameEvent>
		{
		public:
			static LoadGameSink* GetSingleton()
			{
				static LoadGameSink instance;
				return &instance;
			}

			RE::BSEventNotifyControl ProcessEvent(const RE::TESLoadGameEvent&,
				RE::BSTEventSource<RE::TESLoadGameEvent>*) override
			{
				DispatchReset("TESLoadGameEvent");
				return RE::BSEventNotifyControl::kContinue;
			}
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
		g_aerialPresent.store(aerialMod != nullptr, std::memory_order_relaxed);

		REX::INFO("[Boot] Sibling check — Stride (DyMC.dll): {}, OSF Animation: {} (SceneAPI v2: {}, PlaybackFlagsV1: {}), AerialMovement (GravDashMomentumFix.dll): {}",
			g_stridePresent.load(std::memory_order_relaxed) ? "PRESENT" : "ABSENT",
			g_osfPresent.load(std::memory_order_relaxed) ? "PRESENT" : "ABSENT",
			g_osfApi.load(std::memory_order_acquire) != nullptr ? "CONNECTED" : "UNAVAILABLE",
			g_osfPlaybackFlagsFn.load(std::memory_order_acquire) != nullptr ? "CONNECTED" : "UNAVAILABLE",
			g_aerialPresent.load(std::memory_order_relaxed) ? "PRESENT" : "ABSENT");
	}

	bool InterOp::IsStridePresent() noexcept
	{
		return g_stridePresent.load(std::memory_order_relaxed);
	}

	bool InterOp::IsOSFAnimationPresent() noexcept
	{
		return g_osfPresent.load(std::memory_order_relaxed);
	}

	bool InterOp::IsAerialMovementPresent() noexcept
	{
		return g_aerialPresent.load(std::memory_order_relaxed);
	}

	OSFPlaybackQuery InterOp::QueryOSFPlaybackOn(RE::Actor* a_actor) noexcept
	{
		if (!a_actor) return {};
		if (const auto flagsFn = g_osfPlaybackFlagsFn.load(std::memory_order_acquire)) {
			try {
				const auto flags = flagsFn(a_actor);
				return {
					.flags = flags,
					.hasDetailedFlags = true,
					.legacyPlaying = (flags & 1u) != 0u,
				};
			} catch (...) {
				return {};
			}
		}
		auto* api = g_osfApi.load(std::memory_order_acquire);
		if (!api) return {};
		try {
			return {
				.flags = 0u,
				.hasDetailedFlags = false,
				.legacyPlaying = api->IsPlaying(a_actor),
			};
		} catch (...) {
			return {};
		}
	}

	bool InterOp::IsOSFScenePlayingOn(RE::Actor* a_actor) noexcept
	{
		const auto q = QueryOSFPlaybackOn(a_actor);
		return q.legacyPlaying;
	}

	void InterOp::RegisterWorldResetSinks(std::function<void(const char*)> a_onReset)
	{
		{
			std::scoped_lock l{ g_resetLock };
			g_onReset = std::move(a_onReset);
		}
		if (auto* src = RE::SaveLoadEvent::GetEventSource()) {
			src->RegisterSink(SaveLoadSink::GetSingleton());
		}
		if (auto* src = RE::TESLoadGameEvent::GetEventSource()) {
			src->RegisterSink(LoadGameSink::GetSingleton());
		}
	}

	void InterOp::ShowHudNotice(std::string_view a_text) noexcept
	{
		QueueHudNotice(a_text);
		FlushQueuedHudNotices();
	}

	void InterOp::QueueHudNotice(std::string_view a_text) noexcept
	{
		try {
			std::scoped_lock l{ g_noticeLock };
			if (g_queuedNotices.size() < 8u) {
				g_queuedNotices.emplace_back(a_text);
				g_hasQueuedNotices.store(true, std::memory_order_release);
			}
		} catch (...) {}
	}

	void InterOp::FlushQueuedHudNotices() noexcept
	{
		if (!g_hasQueuedNotices.load(std::memory_order_acquire)) {
			return;
		}
		if (!HasResolvedTaskQueueIds()) {
			return;
		}
		try {
			// Guard 1: Queue-enabled gate (when disabled, AddTask would run inline on the caller's thread).
			auto* queue = RE::BSService::TaskQueue::GetSingleton();
			if (!queue || !RE::BSService::TaskQueue::IsQueueEnabled()) {
				return;
			}
			// Guard 2: Inside-drain deferral (AddTask runs synchronously inline if caller owns the drain).
			if (RE::BSService::TaskQueue::GetDrainOwnerThreadID() == ::GetCurrentThreadId()) {
				ScheduleDeferredHudNoticeFlush();
				return;
			}

			std::vector<std::string> pending;
			{
				std::scoped_lock l{ g_noticeLock };
				if (g_queuedNotices.empty()) {
					g_hasQueuedNotices.store(false, std::memory_order_release);
					return;
				}
				pending.swap(g_queuedNotices);
				g_hasQueuedNotices.store(false, std::memory_order_release);
			}

			queue->AddTask([msgs = std::move(pending)]() {
				// Guard 3: Inside-callback verification — bail out & re-queue if the engine took the inline fallback.
				if (RE::BSService::TaskQueue::GetDrainOwnerThreadID() != ::GetCurrentThreadId()) {
					RequeueHudNotices(msgs);
					return;
				}
				for (const auto& msg : msgs) {
					NotifyHudNoticeDirect(msg);
				}
			});
		} catch (...) {}
	}
}
