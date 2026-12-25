// Private test peer. Observe each end of the deployed DLL's movement hooks.
// Only the public bus supplies inputs. No edits to native deltas or rig buffers.
#include "Movement/DirectionalState.h"
#include "State/HookInstall.h"
#include "OSF/LocomotionAPI.h"
#include <Windows.h>
#undef ERROR

namespace
{
	using namespace OSF::Locomotion::Movement;
	using namespace DirectionalDetail;
	const OSFLocomotionAPIv1* g_bus{};

	enum Kind : LONG { kStep = 1, kPose, kGraph };
	struct Row
	{
		LONG marker, kind;
		std::int64_t tick;
		union {
			float data[16];
			char tag[64];
		};
	};
	struct Trace
	{
		LONG marker, count;
		std::int64_t frequency;
		Row rows[65536];
	};
	static_assert(sizeof(Row) == 80 && offsetof(Trace, rows) == 16);
	Trace* g_trace{};
	SRWLOCK g_writer = SRWLOCK_INIT;

	LONG Marker() noexcept
	{
		return g_trace ? InterlockedCompareExchange(&g_trace->marker, 0, 0) : 0;
	}

	void Record(Row& row) noexcept
	{
		AcquireSRWLockExclusive(&g_writer);
		const auto n = g_trace->count;
		if (n >= 0 && static_cast<std::size_t>(n) < std::size(g_trace->rows)) {
			LARGE_INTEGER now{};
			QueryPerformanceCounter(&now);
			row.tick = now.QuadPart;
			g_trace->rows[n] = row;
			InterlockedExchange(&g_trace->count, n + 1);
		}
		ReleaseSRWLockExclusive(&g_writer);
	}

	// One row per player move. A nested move has its own row. The outer
	// observers record entry and the inner observers see the forwarded data.
	thread_local Row* g_step{};
	struct PlayerMoveProbe
	{
		static auto& Original()
		{
			static REL::THookVFT hook{ "StepProbe.Apply", kPlayerApplyMoveVtbl, 1, Modified };
			return hook;
		}
		static std::uint64_t Modified(void* sink, void* motion)
		{
			const auto* player = RE::PlayerCharacter::GetSingleton();
			const auto marker = Marker();
			if (!marker || !motion || !player || sink != static_cast<const RE::BSTEventSink<RE::BSTransformDeltaEvent>*>(player))
				return Original()(sink, motion);

			Row row{ marker, kStep };
			row.data[0] = *reinterpret_cast<const float*>(static_cast<const std::byte*>(motion) + kMotionDataDeltaTimeOffset);
			// Sustained vertical motion can keep Starfield on the airborne direct
			// path. Separate ground pulses by native steps to re-enter the arbiter.
			if (marker == 26 || marker == 27) {
				static std::atomic_uint down{}, up{};
				const bool rising = marker == 27;
				const auto index = (rising ? up : down).fetch_add(1, std::memory_order_relaxed);
				if (index % (rising ? 48u : 24u) == 0) row.data[1] = rising ? 3.f : -3.f;
			} else if (marker == 20 || marker == 22) {
				row.data[1] = 3.0f;
			} else if (marker == 21 || marker == 24) {
				row.data[1] = -3.0f;
			}
			// Hold the request for precisely this move, including a commit that
			// bypasses the arbiter. Never reuse a drive across a load or pause.
			OSFMovementDriveHandle drive{};
			if (row.data[1] != 0.0f && ResolveMoveStep(row.data[0])) {
				OSFMovementDriveV1 request{ sizeof(request), kOSFMoveDrive_AdditiveZ, 100, 300 };
				request.velWorld[2] = row.data[1];
				drive = g_bus->SubmitMovementDrive("StepProbe", &request);
				row.data[2] = drive ? 1.0f : -1.0f;
			}
			auto* previous = g_step;
			g_step = &row;
			const REX::TScopeExit finish{ [&]() noexcept {
				g_step = previous;
				if (drive) g_bus->ReleaseMovementDrive(drive);
				Record(row);
			} };
			return Original()(sink, motion);
		}
	};

	template <bool Before>
	struct Arbiter
	{
		static auto& Original()
		{
			static REL::THookVFT hook{ Before ? "StepProbe.ArbiterIn" : "StepProbe.ArbiterOut",
				kArbiterSetDeltaVtbl, 1, Modified };
			return hook;
		}
		static void Modified(void* arbiter, float* pos, const float* rot)
		{
			if (g_step && pos) {
				++g_step->data[Before ? 3 : 4];
				g_step->data[Before ? 5 : 6] = pos[2];
			}
			Original()(arbiter, pos, rot);
		}
	};

	template <bool Before>
	struct Commit
	{
		static auto& Original()
		{
			// Same verified CALL5 as CommitMovementDelta in MovementFilterHooks.cpp.
			static REL::THook hook{ Before ? "StepProbe.CommitIn" : "StepProbe.CommitOut",
				kApplyMovementId, 0x899, Modified };
			return hook;
		}
		static void Modified(void* actor, void* ctrl, float dt, float* pos, float* rot, void* extra)
		{
			if (g_step && pos && actor == RE::PlayerCharacter::GetSingleton()) {
				auto* data = g_step->data;
				++data[Before ? 7 : 8];
				data[Before ? 9 : 10] = pos[2];
				data[Before ? 11 : 12] = std::hypot(pos[0], pos[1]);
				data[13] = dt;
			}
			Original()(actor, ctrl, dt, pos, rot, extra);
		}
	};

	// Pausing in the menu can stop player composition completely. In this
	// isolated route, request a second Locomotion pass with the same live
	// arguments just before the engine update. Forward to native exactly once.
	struct Pass
	{
		RE::BGSModelNode* model;
		bool repeat{};
		bool repeating{};
	};
	thread_local Pass* g_pass{};

	struct BeforePose
	{
		static auto& Original()
		{
			static REL::THookVFT hook{ "StepProbe.BeforePose", RE::VTABLE::BGSModelNode[0], 2, Modified };
			return hook;
		}
		static std::uint64_t Modified(RE::BGSModelNode* model, void* parent, void* data, void* output)
		{
			const auto marker = Marker();
			if (marker != 2 && marker != 3) return Original()(model, parent, data, output);
			Pass pass{ model };
			auto* previous = g_pass;
			g_pass = &pass;
			const REX::TScopeExit restore{ [previous]() noexcept { g_pass = previous; } };
			return Original()(model, parent, data, output);
		}
	};

	struct AfterPose
	{
		static auto& Original()
		{
			static REL::THookVFT hook{ "StepProbe.AfterPose", RE::VTABLE::BGSModelNode[0], 2, Modified };
			return hook;
		}
		static std::uint64_t Modified(RE::BGSModelNode* model, void* parent, void* data, void* output)
		{
			if (g_pass && g_pass->model == model && g_pass->repeat && !g_pass->repeating) {
				g_pass->repeating = true;
				return BeforePose::Original()(model, parent, data, output);
			}
			return Original()(model, parent, data, output);
		}
	};

	struct Controls
	{
		OSFLocomotionLeaseHandle lease{};
		OSFSurfaceHandle surface{};
		double lastTime{};
		bool replay{};
		bool released{};
		bool requested{};
		LONG marker{};
	};
	Controls g_controls{};
	SRWLOCK g_controlLock = SRWLOCK_INIT;

	void Control(const OSFPoseLayerContextV1* ctx, void*) noexcept
	{
		if (!ctx || !ctx->blackboard) return;
		const auto marker = Marker();
		AcquireSRWLockExclusive(&g_controlLock);
		const REX::TScopeExit unlock{ []() noexcept { ReleaseSRWLockExclusive(&g_controlLock); } };
		auto& c = g_controls;
		const auto& bb = *ctx->blackboard;
		c.replay = bb.timestampSec == c.lastTime && bb.simDtSec == 0;
		c.lastTime = bb.timestampSec;
		if (c.marker != marker) c.released = c.requested = false;
		c.marker = marker;
		if (marker == 3 && c.replay) c.released = true;
		if (marker >= 2 && marker <= 4 && !c.released) {
			if (!c.lease || !g_bus->RefreshLease(c.lease, kOSFLease_FirstPersonPose, 1000))
				c.lease = g_bus->AcquireLease("StepProbe", kOSFLease_FirstPersonPose, 1000, 0);
		} else if (c.lease) {
			g_bus->ReleaseLease(c.lease);
			c.lease = 0;
		}
		const auto scale = marker % 10;
		if (marker / 10 == 1 || marker / 10 == 4 || marker / 10 == 5) {
			OSFSurfaceModifierV1 surface{ sizeof(surface), 500, 100 };
			surface.brakeMultiplier = float(scale);
			if (!c.surface || !g_bus->UpdateSurfaceModifier(c.surface, &surface))
				c.surface = g_bus->SubmitSurfaceModifier("StepProbe", &surface);
		} else if (c.surface) {
			g_bus->ReleaseSurfaceModifier(c.surface);
			c.surface = 0;
		}
	}

	void Pose(const OSFPoseLayerContextV1* ctx, void*) noexcept
	{
		if (!Marker() || !ctx || !ctx->blackboard) return;
		const auto& b = *ctx->blackboard;
		AcquireSRWLockExclusive(&g_controlLock);
		const auto c = g_controls;
		const bool scoped = g_pass && g_pass->model == ctx->bgsModelNode;
		if (scoped && !c.requested && !c.replay && (c.marker == 2 || c.marker == 3) &&
			(b.flags & kOSFBB_FirstPerson) && b.locomotionActive && (b.activeLeaseMask & kOSFLease_FirstPersonPose)) {
			g_pass->repeat = true;
			g_controls.requested = true;
		}
		ReleaseSRWLockExclusive(&g_controlLock);
		if (!c.marker) return;
		Row row{ c.marker, kPose, 0, { {
			float(b.flags), float(b.extFlags), float(b.extFlags2), float(b.activeLeaseMask),
			float(b.locomotionActive), b.simDtSec, b.horizontalSpeedMps, float(scoped && g_pass->repeating),
			float(c.replay), float(c.released), float(c.surface != 0), float(b.cameraState),
			b.capsulePos[0], b.capsulePos[1], b.capsulePos[2], float(b.airbornePhase)
		} } };
		Record(row);
	}

	void Graph(const OSFGraphEventV1* event, void*) noexcept
	{
		const auto marker = Marker();
		if (!marker || !event || !event->tag) return;
		Row row{ marker, kGraph };
		strncpy_s(row.tag, event->tag, _TRUNCATE);
		Record(row);
	}

	// Below Locomotion's hooks, which go in at plugin load.
	[[nodiscard]] bool InstallInnerHooks()
	{
		REL::IHook* inner[]{ &PlayerMoveProbe::Original(), &Arbiter<false>::Original(), &Commit<false>::Original(), &AfterPose::Original() };
		return OSF::Locomotion::State::InstallMovementHooks(inner);
	}

	void Connect(SFSE::MessagingInterface::Message* msg)
	{
		try {
			if (msg->type != SFSE::MessagingInterface::kPostPostDataLoad || g_trace) return;
			const auto module = GetModuleHandleW(L"OSF Locomotion.dll");
			const auto request = module ? reinterpret_cast<OSF_RequestLocomotionAPI_t>(
				GetProcAddress(module, "OSF_RequestLocomotionAPI")) : nullptr;
			g_bus = request ? request(OSF_LOCOMOTION_API_VERSION_1) : nullptr;
			if (!OSF_IsLocomotionAPIv1(g_bus)) {
				REX::ERROR("[StepProbe] Cannot acquire Locomotion API v1");
				return;
			}
			REL::IHook* outer[]{ &Arbiter<true>::Original(), &Commit<true>::Original(), &BeforePose::Original() };
			if (!OSF::Locomotion::State::InstallMovementHooks(outer)) return;
			if (!g_bus->RegisterPoseLayer("StepProbe", kOSFPoseStage_ActionOverride, 0, Control, nullptr) ||
				!g_bus->RegisterPoseLayer("StepProbe", kOSFPoseStage_PostLocomotion, 0, Pose, nullptr) ||
				!g_bus->RegisterGraphEventListener("StepProbe", kOSFGraphEvent_All, Graph, nullptr)) {
				REX::ERROR("[StepProbe] Event or pose registration failed");
				return;
			}

			wchar_t name[64]{};
			swprintf_s(name, L"Local\\OSFStepProbe-%lu", GetCurrentProcessId());
			const auto file = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(Trace), name);
			if (!file || GetLastError() == ERROR_ALREADY_EXISTS) {
				REX::ERROR("[StepProbe] Cannot create recording {}", GetLastError());
				if (file) CloseHandle(file);
				return;
			}
			// Keep the named handle and view alive for the process, as in PowerProbe.
			// The runner opens the mapping by name only after the save has loaded.
			g_trace = static_cast<Trace*>(MapViewOfFile(file, FILE_MAP_WRITE, 0, 0, sizeof(Trace)));
			if (!g_trace) {
				REX::ERROR("[StepProbe] Cannot map recording {}", GetLastError());
				CloseHandle(file);
				return;
			}
			LARGE_INTEGER hz{};
			QueryPerformanceFrequency(&hz);
			g_trace->frequency = hz.QuadPart;
			REX::INFO("[StepProbe] Ready for process {}", GetCurrentProcessId());
		} catch (const std::exception& e) {
			REX::ERROR("[StepProbe] Startup failed: {}", e.what());
		}
	}
}

// SFSE preloads every plugin that asks for it before it loads the first one.
SFSE_PLUGIN_PRELOAD(const SFSE::PreLoadInterface* sfse)
{
	SFSE::Init(sfse, { .trampoline = true, .trampolineSize = 128 });
	return sfse->RuntimeVersion() == SFSE::RUNTIME_SF_1_16_244 && InstallInnerHooks();
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* sfse)
{
	SFSE::Init(sfse, { .hook = false });  // Would write the inner hooks again, over Locomotion's.
	return SFSE::GetMessagingInterface()->RegisterListener(Connect);
}
