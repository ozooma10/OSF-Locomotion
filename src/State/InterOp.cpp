#include "State/InterOp.h"

#include "REX/W32/KERNEL32.h"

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
		std::mutex                           g_noticeLock;
		std::vector<std::string>             g_queuedNotices;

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
		try {
			if (auto* source = RE::ShowHUDMessageEvent::GetEventSource()) {
				std::string msg{ a_text };
				RE::ShowHUDMessageEvent event{};
				event.text = RE::BSFixedString(msg.c_str());
				event.sound = RE::BSFixedString();
				event.canThrottle = false;
				event.isWarning = false;
				source->Notify(event);
			}
		} catch (...) {}
	}

	void InterOp::QueueHudNotice(std::string_view a_text) noexcept
	{
		try {
			std::scoped_lock l{ g_noticeLock };
			if (g_queuedNotices.size() < 4) {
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
		for (const auto& msg : pending) {
			ShowHudNotice(msg);
		}
	}
}
