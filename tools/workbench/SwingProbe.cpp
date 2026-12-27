// Private observer for Test-SaberTiming.ps1. No input, graph writes or movement claims.
#include <Windows.h>
#undef ERROR

#include "OSF/LocomotionAPI.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <new>

namespace
{
	// Same time base as FightProbe trial markers and BladeSweepProbe S rows.
	struct Row
	{
		std::int64_t us;
		std::uint32_t source;  // 0 for a pose sample, otherwise OSFGraphEventSource.
		std::uint32_t frame;
		std::int32_t tail, attack;
		float tailFloat;
		std::int32_t tailBool;
		char tag[48], payload[48];
	};
	static_assert(sizeof(Row) == 128);

	struct Recording
	{
		LONG ready, count, dropped, version;
		std::array<Row, 65536> rows;
	};
	Recording* g_recording{};
	SRWLOCK g_lock = SRWLOCK_INIT;

	std::int64_t Now() noexcept
	{
		using namespace std::chrono;
		return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
	}

	void Publish(const Row& row) noexcept
	{
		AcquireSRWLockExclusive(&g_lock);
		const auto index = static_cast<std::size_t>(g_recording->count);
		if (index < g_recording->rows.size()) {
			g_recording->rows[index] = row;
			InterlockedIncrement(&g_recording->count);
		} else {
			InterlockedIncrement(&g_recording->dropped);
		}
		ReleaseSRWLockExclusive(&g_lock);
	}

	void Graph(const OSFGraphEventV1* event, void*) noexcept
	{
		if (!event || !event->tag) return;
		Row row{ .us = Now(), .source = event->source };
		strncpy_s(row.tag, event->tag, _TRUNCATE);
		if (event->payload) strncpy_s(row.payload, event->payload, _TRUNCATE);
		Publish(row);
	}

	struct Keys
	{
		RE::BSFixedString tail{ "bTailAttack" };
		RE::BSFixedString attack{ "iAttackState0" };
	};

	void Pose(const OSFPoseLayerContextV1* context, void* data) noexcept
	{
		if (!context || !context->playerActor || !context->blackboard) return;
		const auto& player = *static_cast<const RE::PlayerCharacter*>(context->playerActor);
		const auto& graph = static_cast<const RE::IAnimationGraphManagerHolder&>(player);
		// A b-prefix does not tell us whether we can read the numeric values in the clips.
		const auto& keys = *static_cast<const Keys*>(data);
		Row row{ .frame = context->blackboard->engineFrameStamp };
		if (!graph.GetGraphVariableImplInt(keys.tail, row.tail)) row.tail = -1;
		if (!graph.GetGraphVariableImplInt(keys.attack, row.attack)) row.attack = -1;
		if (!graph.GetGraphVariableImplFloat(keys.tail, row.tailFloat)) row.tailFloat = -1;
		bool flag = false;
		row.tailBool = graph.GetGraphVariableImplBool(keys.tail, flag) ? static_cast<int>(flag) : -1;
		row.us = Now();
		Publish(row);
	}

	void Connect(SFSE::MessagingInterface::Message* message)
	{
		if (message->type != SFSE::MessagingInterface::kPostPostDataLoad || g_recording) return;
		const auto* bus = OSF_FindLocomotionAPIv1();
		if (!bus || !bus->RegisterGraphEventListener || !bus->RegisterPoseLayer) {
			REX::ERROR("[SwingProbe] Missing Locomotion graph or pose API");
			return;
		}
		wchar_t name[64]{};
		swprintf_s(name, L"Local\\OSFSwingProbe-%lu", GetCurrentProcessId());
		const auto file = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(Recording), name);
		if (!file) {
			REX::ERROR("[SwingProbe] Cannot create recording ({})", GetLastError());
			return;
		}
		if (GetLastError() != ERROR_ALREADY_EXISTS) {
			g_recording = static_cast<Recording*>(MapViewOfFile(file, FILE_MAP_WRITE, 0, 0, sizeof(Recording)));
		}
		if (!g_recording) {
			CloseHandle(file);
			REX::ERROR("[SwingProbe] Recording unavailable or already in use");
			return;
		}
		// The process owns this mapping, interned strings and listeners until exit.
		g_recording->version = 1;
		auto* keys = new (std::nothrow) Keys;
		if (!keys || !bus->RegisterGraphEventListener("SwingProbe", kOSFGraphEvent_All, Graph, nullptr) ||
			!bus->RegisterPoseLayer("SwingProbe", kOSFPoseStage_PostLocomotion, 0, Pose, keys)) {
			REX::ERROR("[SwingProbe] Cannot subscribe to both streams");
			return;
		}
		InterlockedExchange(&g_recording->ready, 1);
	}
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* sfse)
{
	SFSE::Init(sfse);
	return SFSE::GetMessagingInterface()->RegisterListener(Connect);
}
