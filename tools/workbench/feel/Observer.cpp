// No Locomotion dependency or engine hooks. Record actor position and yaw at
// the same game-queue drain for all four runs. The harness owns the recording.
#include <Windows.h>
#include "RE/B/BSFadeNode.h"
#include "RE/P/ThirdPersonState.h"

namespace
{
    using Queue = RE::BSService::TaskQueue;
    struct Sample
    {
        std::int64_t tick;
        float x, y, z, yaw, cameraYaw;
        std::uint32_t cell;
    };
    struct Feet
    {
        float points[4][3];
    };
    static_assert(sizeof(Feet) == 48);
    // Recovery only. Keep the original actor and foot arrays at their published
    // offsets. Each camera row uses the tick of the corresponding actor row.
    struct CameraSample
    {
        float freeX, orbit, zoomTarget, zoomCurrent, field22C, field230;
        std::uint8_t freeRotation, screenSpace, aiming, reserved;
        std::uint32_t stateId;
    };
    static_assert(sizeof(CameraSample) == 32);
    struct Recording
    {
        LONG recording, count;
        std::int64_t frequency;
        Sample rows[32768];
        Feet feet[32768];
        std::uint32_t cameraVersion;
        LONG recordCamera;
        CameraSample camera[32768];
    };
    static_assert(sizeof(Sample) == 32 && offsetof(Recording, rows) == 16);
    static_assert(offsetof(Recording, camera) == 16 + 80 * 32768 + 8);
    Recording* trace{};
    std::atomic<ULONGLONG> pending{};

    CameraSample ReadCamera(const void* state) noexcept
    {
        // Steam .244 ThirdPersonState::Update and SetFreeRotationMode. The
        // partial CommonLib view exposes the two pairs but omits mode flags.
        const auto* bytes = static_cast<const std::byte*>(state);
        std::uintptr_t table{};
        std::memcpy(&table, bytes, sizeof(table));
        if (table != RE::VTABLE::ThirdPersonState[0].address()) return {};
        CameraSample sample{};
        std::memcpy(&sample.stateId, bytes + 0x50, sizeof(sample.stateId));
        if (sample.stateId != RE::CameraState::kThirdPerson) return {};
        std::memcpy(&sample.freeX, bytes + 0x1E4, sizeof(float));
        std::memcpy(&sample.orbit, bytes + 0x220, sizeof(float));
        const auto& third = *static_cast<const RE::ThirdPersonState*>(state);
        sample.zoomTarget = third.targetZoomOffset;
        sample.zoomCurrent = third.currentZoomOffset;
        sample.field22C = third.trackDistTarget;
        sample.field230 = third.trackDistCurrent;
        sample.freeRotation = std::to_integer<std::uint8_t>(bytes[0x288]);
        sample.screenSpace = std::to_integer<std::uint8_t>(bytes[0x28F]);
        sample.aiming = std::to_integer<std::uint8_t>(bytes[0x290]);
        return sample;
    }

    // Same third-person world buffer as TelemetryObserver. Copy coordinates only,
    // while the loaded player root is held. Missing bones invalidate the sample.
    void ReadFeet(RE::PlayerCharacter& player, Feet& sample)
    {
        for (auto& p : sample.points) std::fill_n(p, 3, NAN);
        auto loaded = player.loadedData.LockRead();
        if (!*loaded || !(*loaded)->data3D) return;
        auto* root = static_cast<RE::BSFadeNode*>((*loaded)->data3D.get());
        const auto* model = root->bgsModelNode.get();
        if (!model || !model->rig || !model->rig->world || !model->rig->world->data) return;
        const auto* world = model->rig->world->data;
        for (const auto& entry : model->nodes) {
            if (!entry.node || entry.rigIndex >= model->rigBoneCount) continue;
            const char* name = entry.node->name.c_str();
            if (!name || (name[0] != 'L' && name[0] != 'R') || name[1] != '_') continue;
            const bool toe = _stricmp(name + 2, "Toe") == 0;
            if (!toe && _stricmp(name + 2, "Foot") != 0) continue;
            const auto& p = world[entry.rigIndex].translate;
            auto& dest = sample.points[(name[0] == 'R' ? 2 : 0) + int(toe)];
            dest[0] = p.x;
            dest[1] = p.y;
            dest[2] = p.z;
        }
    }

    void Record() noexcept
    {
        try {
            if (!Queue::IsQueueEnabled() || Queue::GetDrainOwnerThreadID() != GetCurrentThreadId() ||
                InterlockedCompareExchange(&trace->recording, 1, 1) != 1) return;
            const auto index = trace->count;
            if (index < 0 || index >= static_cast<LONG>(std::size(trace->rows))) return;
            auto* player = RE::PlayerCharacter::GetSingleton();
            auto* camera = RE::PlayerCamera::GetSingleton();
            auto* ui = RE::UI::GetSingleton();
            if (!player || !player->parentCell || !ui || ui->pauseRequestCount ||
                !camera || !camera->cameraRoot || !camera->currentState ||
                camera->currentState != camera->cameraStates[RE::CameraState::kThirdPerson]) return;
            const auto& fwd = camera->cameraRoot->world.rotate.entry[1];
            LARGE_INTEGER now{};
            QueryPerformanceCounter(&now);
            trace->rows[index] = { now.QuadPart, player->GetPositionX(), player->GetPositionY(),
                player->GetPositionZ(), player->data.angle.z, std::atan2(fwd.x, fwd.y), player->parentCell->GetFormID() };
            if (trace->cameraVersion == 1 && trace->recordCamera)
                trace->camera[index] = ReadCamera(camera->currentState);
            ReadFeet(*player, trace->feet[index]);
            InterlockedExchange(&trace->count, index + 1);
        } catch (...) {}
    }

    void Pump() noexcept
    {
        if (InterlockedCompareExchange(&trace->recording, 1, 1) != 1) return;
        auto prev = pending.load();
        auto stamp = GetTickCount64();
        if ((prev && stamp - prev < 250) || !pending.compare_exchange_strong(prev, stamp)) return;
        try {
            auto* queue = Queue::GetSingleton();
            if (queue && Queue::IsQueueEnabled() && Queue::GetDrainOwnerThreadID() != GetCurrentThreadId()) {
                queue->AddTask([stamp]() noexcept {
                    if (pending.load() == stamp && GetTickCount64() - stamp < 250) Record();
                    auto expected = stamp;
                    pending.compare_exchange_strong(expected, 0);
                });
                return;
            }
        } catch (...) {}
        pending.compare_exchange_strong(stamp, 0);
    }
}

SFSE_PLUGIN_LOAD(const SFSE::LoadInterface* sfse)
{
    try {
        SFSE::Init(sfse);
        const auto name = L"Local\\OSFFeelProbe-" + std::to_wstring(GetCurrentProcessId());
        // Keep the name available to the desktop runner until this disposable process exits.
        static const HANDLE file = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(Recording), name.c_str());
        if (!file || GetLastError() == ERROR_ALREADY_EXISTS) return false;
        trace = static_cast<Recording*>(MapViewOfFile(file, FILE_MAP_WRITE, 0, 0, sizeof(Recording)));
        if (!trace) return false;
        LARGE_INTEGER frequency{};
        QueryPerformanceFrequency(&frequency);
        trace->frequency = frequency.QuadPart;
        if (sfse->RuntimeVersion() == SFSE::RUNTIME_SF_1_16_244) trace->cameraVersion = 1;
        SFSE::GetMessagingInterface()->RegisterListener([](SFSE::MessagingInterface::Message* msg) noexcept {
            try {
                if (msg->type == SFSE::MessagingInterface::kPostPostDataLoad)
                    SFSE::GetTaskInterface()->AddPermanentTask(Pump);
            } catch (...) {}
        });
        return true;
    } catch (...) { return false; }
}
