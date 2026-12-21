// Test-only client of the installed Animation and Locomotion APIs. The paired
// Papyrus fixture is supplied by OSF Animation's author tests, never shipped.
#include "API/OSFEngineAPI.h"
#include "API/OSFPlaybackQuery.h"
#include "OSF/LocomotionAPI.h"

#include <process.h>

namespace
{
	using namespace OSF::API;
	using Clock = std::chrono::steady_clock;
	const OSFEngineAPI* engine{};
	IOSFSceneAPI* scenes{};
	const OSFLocomotionAPIv1* bus{};
	GetActorPlaybackFlagsV1_t flags{};
	std::string token;
	std::mutex mutex;
	RE::NiPointer<RE::Actor> spawned;
	std::atomic_bool retired{};

	void ReportPeer(RE::BSScript::IVirtualMachine&, std::uint32_t, std::monostate, RE::BSFixedString run, RE::Actor* actor)
	{
		std::lock_guard lock(mutex);
		if (token == run.c_str() && !spawned) spawned.reset(actor);
	}

	void ReportRetired(RE::BSScript::IVirtualMachine&, std::uint32_t, std::monostate, RE::BSFixedString run)
	{
		if (token == run.c_str()) retired = true;
	}

	bool RequestPeer(RE::NiPointer<RE::Actor> peer = {})
	{
		auto* game = RE::GameVM::GetSingleton();
		auto* vm = game ? game->GetVM() : nullptr;
		if (!vm) return false;
		if (!peer) {
			vm->BindNativeMethod("OSFAnimationSmoke", "ReportPeer", &ReportPeer, true, false);
			vm->BindNativeMethod("OSFAnimationSmoke", "ReportRetired", &ReportRetired, true, false);
		}
		return vm->DispatchStaticCall("OSFAnimationSmoke", peer ? "RetirePeer" : "SpawnPeer",
			[peer](RE::BSScrapArray<RE::BSScript::Variable>& args) {
				args.clear();
				args.resize(peer ? 2 : 1);
				RE::BSScript::PackVariable(args[0], RE::BSFixedString(token));
				if (peer) RE::BSScript::PackVariable(args[1], peer.get());
				return true;
			}, RE::BSTSmartPointer<RE::BSScript::IStackCallbackFunctor>(), 0);
	}

	enum Phase { Spawn, Ready, Playing, Paused, Resumed, Released, Retiring };
	Phase phase{};
	Clock::time_point deadline;
	int roundIndex{}, handle{}, samples{}, held{}, resumed{}, recovered{};
	double lastStamp{};
	float frozen{};
	constexpr auto clip = "meshes/actors/human/animations/common/cower_idle.af";

	void Finish(const char* reason)
	{
		REX::INFO("[Pair] token={} done=1 rounds={} retired={} phase={} result={}",
			token, roundIndex, int(retired.load()), int(phase), reason);
	}

	// Called only from the verified frame queue. Count distinct blackboard
	// updates, not polls. Allow the normal entry and exit blends to finish.
	const char* Tick()
	{
		if (Clock::now() > deadline) return "timeout";
		auto* player = RE::PlayerCharacter::GetSingleton();
		if (!player) return "player";
		if (phase == Spawn) {
			if (scenes->IsPlaying(player) || !RequestPeer()) return "spawn";
			phase = Ready;
			return nullptr;
		}
		RE::NiPointer<RE::Actor> peer;
		{
			std::lock_guard lock(mutex);
			if (phase == Retiring && retired) {
				spawned.reset();
				return "ok";
			}
			peer = spawned;
		}
		if (phase == Retiring || !peer) return nullptr;
		if (peer.get() == player) return "duplicate";
		OSFLocomotionBlackboardV1 bb{};
		bb.structSize = sizeof(bb);
		if (!bus->GetPlayerBlackboard(&bb) || lastStamp == bb.timestampSec) return nullptr;
		lastStamp = bb.timestampSec;
		const bool active = bb.extFlags & kOSFBBExt_OSFSceneActive;
		const bool driving = !active && bb.locomotionActive && bb.clipIndex >= 0;
		RE::Actor* cast[]{player, peer.get()};
		if (roundIndex) std::swap(cast[0], cast[1]);
		if (phase == Ready) {
			{
				const auto data = peer->loadedData.LockRead();
				if (!*data || !(*data)->data3D || !driving) return nullptr;
			}
			OSFStartOptions options{};
			options.playerInputLockMode = roundIndex;
			options.sceneControlsMode = options.fadeMode = 0;
			options.followActorMode = 1;
			std::memcpy(options.camera, "none", 5);
			const char* clips[]{clip, clip};
			handle = scenes->StartSceneFiles(cast, clips, 2, options);
			if (!handle) return "start";
			REX::INFO("[Pair] token={} handle={} playerSlot={} lock={}", token, handle, roundIndex, roundIndex);
			samples = held = resumed = recovered = 0;
			phase = Playing;
			return nullptr;
		}
		if (phase == Released) {
			const bool bothFree = !scenes->IsPlaying(player) && !scenes->IsPlaying(peer.get()) &&
				!scenes->GetSceneForActor(player) && !scenes->GetSceneForActor(peer.get()) &&
				!flags(player) && !flags(peer.get());
			recovered = bothFree && driving ? recovered + 1 : 0;
			if (recovered < 40) return nullptr;
			REX::INFO("[Pair] token={} handle={} yielded={} paused={} resumed={} recovered={}",
				token, handle, samples, held, resumed, recovered);
			if (++roundIndex == 2) {
				if (!RequestPeer(peer)) return "retire";
				phase = Retiring;
			} else {
				phase = Ready;
			}
			return nullptr;
		}
		ScenePlaybackTime time{};
		RE::Actor* roster[2]{};
		const auto playerFlags = flags(player);
		constexpr auto required = ActorPlaybackFlags::kPlaying | ActorPlaybackFlags::kDrivesLowerBody;
		const bool paired = (playerFlags & required) == required && (flags(peer.get()) & required) == required &&
			scenes->GetSceneForActor(player) == handle && scenes->GetSceneForActor(peer.get()) == handle &&
			scenes->GetSceneParticipants(handle, roster, 2) == 2 && roster[0] == cast[0] && roster[1] == cast[1] &&
			engine->ReadScenePlayback(handle, &time);
		if (!paired || !active || bb.locomotionActive) {
			if (samples) return "ownership";
			return nullptr;
		}
		if (bool(playerFlags & ActorPlaybackFlags::kLocksPlayerInput) != bool(roundIndex)) return "input";
		if (phase == Playing) {
			if (++samples < 60) return nullptr;
			if (time.time <= 0 || !scenes->SetSpeed(peer.get(), 0) || scenes->GetSpeed(player) != 0) return "pause";
			phase = Paused;
		} else if (phase == Paused) {
			if (!held) frozen = time.time;
			if (time.speed != 0 || std::abs(time.time - frozen) > .001f) return "drift";
			if (++held < 24) return nullptr;
			if (!scenes->SetSpeed(player, 1.5f) || scenes->GetSpeed(peer.get()) != 1.5f) return "speed";
			phase = Resumed;
		} else if (phase == Resumed) {
			if (time.speed != 1.5f) return "clock";
			if (++resumed < 48) return nullptr;
			if (std::abs(time.time - frozen) < .01f) return "stalled";
			if (!(roundIndex ? scenes->StopSceneForActor(peer.get()) : scenes->StopScene(handle))) return "stop";
			phase = Released;
		}
		return nullptr;
	}

	void Frame(void*, bool execute) noexcept
	{
		try {
			if (!execute) return Finish("reset");
			if (auto reason = Tick()) return Finish(reason);
			if (!engine->Post(Frame, nullptr)) Finish("post");
		} catch (...) { Finish("exception"); }
	}

	void Poll()
	{
		static std::atomic_flag busy{};
		if (busy.test_and_set()) return;
		std::ifstream in(std::filesystem::temp_directory_path() / ("OSFPairProbe-" + std::to_string(_getpid()) + ".start"));
		if (!(in >> token) || token.size() != 32) { busy.clear(); return; }
		using namespace REX::W32;
		auto animation = GetModuleHandleW(L"OSF Animation.dll");
		auto locomotion = GetModuleHandleW(L"OSF Locomotion.dll");
		if (!animation || !locomotion) return Finish("modules");
		auto request = reinterpret_cast<OSF_RequestLocomotionAPI_t>(GetProcAddress(locomotion, "OSF_RequestLocomotionAPI"));
		bus = request ? request(OSF_LOCOMOTION_API_VERSION_1) : nullptr;
		flags = reinterpret_cast<GetActorPlaybackFlagsV1_t>(GetProcAddress(animation, kGetActorPlaybackFlagsV1));
		engine = RequestEngineAPI();
		scenes = RequestSceneAPI();
		deadline = Clock::now() + std::chrono::seconds(32);
		if (!OSF_IsLocomotionAPIv1(bus) || !bus->GetPlayerBlackboard || !flags || !scenes || !engine || !engine->Post(Frame, nullptr)) Finish("api");
	}
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* sfse)
{
	SFSE::Init(sfse);
	SFSE::GetMessagingInterface()->RegisterListener([](SFSE::MessagingInterface::Message* msg) {
		if (msg->type == SFSE::MessagingInterface::kPostPostDataLoad) SFSE::GetTaskInterface()->AddPermanentTask(Poll);
	});
	return true;
}
