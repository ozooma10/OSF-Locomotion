# Player compose callbacks

The [compose header](../include/OSF/OSFComposeAPI.h) works with either updated DLL. With both
installed, Animation owns the single `BGSModelNode::Update` hook and Locomotion joins
it. Either DLL returns the same function table. Each can also run alone. The
contract covers the **third-person player model** including vanilla movement, idle
and paused updates, even with no scene or clip. It excludes separate first-person
NiNode trees and NPCs.

Resolve `OSF_RequestComposeAPI` once the plugins have finished startup. If a query
during SFSE startup returns null, retry after `kPostPostDataLoad`. Standalone
Locomotion exposes the table after its gameplay hooks are ready. Register once per
consumer. This C++ example uses the public header and Windows loader functions.

```cpp
#include <Windows.h>
#include "OSFComposeAPI.h"

const OSF::API::ComposeAPIv1* FindCompose()
{
    using namespace OSF::API;
    const wchar_t* names[] = { L"OSF Animation.dll", L"OSF Locomotion.dll" };
    for (auto name : names) {
        if (auto module = GetModuleHandleW(name)) {
            auto request = reinterpret_cast<RequestComposeAPI>(
                GetProcAddress(module, kRequestComposeAPI));
            if (auto api = request ? request(kComposeVersion) : nullptr) {
                if (api->size >= sizeof(*api) && api->version == kComposeVersion)
                    return api;
            }
        }
    }
    return nullptr;
}

// Once at startup. Store the table and token in the plugin until shutdown.
const OSF::API::ComposeAPIv1* api = nullptr;
std::uint64_t token = 0;
bool Subscribe()
{
    if (token) return true;
    api = FindCompose();
    if (!api) return false;
    token = api->Register(
        [](const OSF::API::PreComposeV1* pose, void*) {
            // Verify the model and joint indices. Read pose->locals and write
            // only your own extra joints at locals + 16 * rigIndex.
        },
        [](const OSF::API::PostComposeV1* pose, void*) {
            if (!pose->world) return;
            // Copy the world transforms you need and publish by composeId.
        }, nullptr, 0);
    return token != 0;
}
```

The order for one model update is as follows. Stages belonging to an absent
plugin are skipped.

1. Locomotion runs action overrides, motion matching, IK and post-locomotion layers.
2. Animation blends its scene, pins the root and applies contact adjustments.
3. After releasing the graph locks, the owner runs Character Bus stage 200
   (`PreComposeFinal`) and then the public pre-compose callbacks.
4. The owner calls the chained native update once.
5. Public post-compose callbacks read the composed world buffer before
   Animation restores its temporary contact edits.

The same `composeId` identifies both phases. There can be several calls in one
frame. Each phase runs in ascending priority and registration order. Either
callback can be null. Registration returns zero on failure or when all 32 slots
are occupied. Registrations survive world changes. Invalidate cached joint
mappings when the skeleton changes. Animation alone refreshes the player model
on its frame maintenance tick, so a new model can take a tick to bind.

Callbacks run synchronously on engine jobs with borrowed pointers and no OSF graph
or callback registry locks held. Keep them short and thread-safe. Avoid engine
calls, blocking, allocation and file IO. The buffers use 16-float NiTransform
slots with padded rotation rows, translation at 12–14 and uniform scale at 15.
The root and parent indices can be null. A post callback still closes the pair
if native composition replaces the rig or local buffer. In that case both views
are null and the count is zero. Skip publishing when the world view is null.

Call `api->Unregister(token)` outside composition before releasing callback code
or context. It waits for in-flight pairs. Registration changes from within a
pair are rejected. Keep the code and context alive until removal succeeds.

Animation 2.1 lacks the shared hook. Updated Locomotion keeps the old hook
chain with that build and returns null for this API because Animation could
still edit the pose after Locomotion's final stage.
