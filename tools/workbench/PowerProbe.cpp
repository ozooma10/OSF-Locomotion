// Disposable release test. Observe the player in the same pre-compose pass
// that publishes the movement decision. No rig writes, leases or game hooks.
#include <Windows.h>
#undef ERROR
#include "OSF/LocomotionAPI.h"
#include "RE/A/ActorValueInfo.h"

namespace
{
	struct Row
	{
		std::int64_t tick;
		LONG marker;
		std::uint32_t source;
		union {
			float values[28];
			char tag[112];
		};
	};
	static_assert(sizeof(Row) == 128);

	struct Recording
	{
		LONG marker, count;
		std::int64_t frequency;
		Row rows[65536];
	};
	Recording* g_trace{};
	SRWLOCK g_writer = SRWLOCK_INIT;

	void Publish(Row& row) noexcept
	{
		AcquireSRWLockExclusive(&g_writer);
		const auto i = g_trace->count;
		if (i >= 0 && static_cast<std::size_t>(i) < std::size(g_trace->rows) &&
			row.marker == InterlockedCompareExchange(&g_trace->marker, 0, 0)) {
			LARGE_INTEGER now{};
			QueryPerformanceCounter(&now);
			row.tick = now.QuadPart;
			g_trace->rows[i] = row;
			InterlockedExchange(&g_trace->count, i + 1);
		}
		ReleaseSRWLockExclusive(&g_writer);
	}

	void Graph(const OSFGraphEventV1* event, void*) noexcept
	{
		Row row{};
		row.marker = InterlockedCompareExchange(&g_trace->marker, 0, 0);
		if (!row.marker || !event || !event->tag) return;
		row.source = event->source;
		strncpy_s(row.tag, event->tag, _TRUNCATE);
		Publish(row);
	}

	void Observe(const OSFPoseLayerContextV1* context, void*) noexcept
	{
		const auto marker = InterlockedCompareExchange(&g_trace->marker, 0, 0);
		if (!marker || !context || !context->playerActor || !context->blackboard) return;
		const auto& bb = *context->blackboard;
		auto& player = *static_cast<RE::PlayerCharacter*>(context->playerActor);
		auto& owner = static_cast<RE::ActorValueOwner&>(static_cast<RE::TESObjectREFR&>(player));
		const auto* av = RE::ActorValue::GetSingleton();
		if (!av) return;
		const auto read = [&](RE::ActorValueInfo* value) { return value ? owner.GetActorValue(*value) : NAN; };
		// Starfield.esm JumpMult and ResourceBuildTest01 have no typed slot.
		auto* jump = RE::TESForm::LookupByID<RE::ActorValueInfo>(0x40CDC);
		auto* stage = RE::TESForm::LookupByID<RE::ActorValueInfo>(0x2407E4);
		Row row{ 0, marker, 0, { {
			player.GetPositionX(), player.GetPositionY(), player.GetPositionZ(), player.data.angle.z,
			read(av->speedMult), read(jump), read(av->starPower), read(av->oxygen), read(stage),
			float(player.IsParalyzed()), bb.simDtSec, bb.gravityScaleG, bb.inputMoveX, bb.inputMoveY,
			float(bb.inputFlags), float(bb.flags), float(bb.extFlags), float(bb.extFlags2),
			float(bb.locomotionActive), float(bb.airbornePhase), bb.horizontalSpeedMps, bb.desiredSpeedMps,
			bb.cameraYawRad, bb.localTimeSec, float(bb.clipIndex), bb.speedScale, float(bb.weaponState), read(av->health)
		} } };
		Publish(row);
	}

	void Connect(SFSE::MessagingInterface::Message* msg)
	{
		if (msg->type != SFSE::MessagingInterface::kPostPostDataLoad || g_trace) return;
		const auto module = GetModuleHandleW(L"OSF Locomotion.dll");
		const auto request = module ? reinterpret_cast<OSF_RequestLocomotionAPI_t>(
			GetProcAddress(module, "OSF_RequestLocomotionAPI")) : nullptr;
		const auto* bus = request ? request(OSF_LOCOMOTION_API_VERSION_1_5) : nullptr;
		if (!bus || bus->structSize < sizeof(*bus) || (bus->apiVersion >> 16) != OSF_LOCOMOTION_API_MAJOR ||
			bus->apiVersion < OSF_LOCOMOTION_API_VERSION_1_5 || !bus->RegisterGraphEventListener || !bus->RegisterPoseLayer) {
			REX::ERROR("[PowerProbe] Missing Locomotion API 1.5");
			return;
		}
		// The process owns the mapping and both subscriptions for its entire lifetime.
		wchar_t name[64]{};
		swprintf_s(name, L"Local\\OSFPowerProbe-%lu", GetCurrentProcessId());
		const auto file = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(Recording), name);
		if (!file) return;
		if (GetLastError() == ERROR_ALREADY_EXISTS) {
			CloseHandle(file);
			return;
		}
		g_trace = static_cast<Recording*>(MapViewOfFile(file, FILE_MAP_WRITE, 0, 0, sizeof(Recording)));
		if (!g_trace) {
			CloseHandle(file);
			return;
		}
		if (!bus->RegisterGraphEventListener("PowerProbe", kOSFGraphEvent_All, Graph, nullptr) ||
			!bus->RegisterPoseLayer("PowerProbe", kOSFPoseStage_PostLocomotion, 0, Observe, nullptr)) return;
		LARGE_INTEGER frequency{};
		QueryPerformanceFrequency(&frequency);
		g_trace->frequency = frequency.QuadPart;
	}
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* sfse)
{
	SFSE::Init(sfse);
	return SFSE::GetMessagingInterface()->RegisterListener(Connect);
}
