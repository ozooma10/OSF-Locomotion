# Player compose callbacks

Use [OSFComposeAPI.h](../include/OSF/OSFComposeAPI.h) to edit the final local pose or read world transforms on the third-person player model. This works during vanilla playback. NPCs and the separate first-person skeleton are outside the API.

## Register once

Add OSF Locomotion's `include` directory to your include path. Call `Subscribe` after SFSE finishes dispatching `kPostPostDataLoad`. Supply at least one callback and pass `nullptr` for the other if you only need one phase.

```cpp
#include <Windows.h>
#include "OSF/OSFComposeAPI.h"

bool Subscribe(OSF::API::PreComposeCallbackV1 pre,
               OSF::API::PostComposeCallbackV1 post, void* userData)
{
    auto mod = GetModuleHandleW(L"OSF Locomotion.dll");
    if (!mod) return false;
    auto add = reinterpret_cast<OSF::API::RegisterComposeV1>(
        GetProcAddress(mod, OSF::API::kRegisterComposeV1));
    return add && add(pre, post, userData);
}
```

OSF Locomotion installs its hooks during `kPostPostDataLoad`. If an earlier call returns `false`, retry once after that message.

**Keep the callback code and user data alive until the game exits.** There is no unregister function. The registry holds 32 entries. Registering the same callbacks and user data twice succeeds without duplication.

## Read or edit a pose

Both phases run in registration order and share a `composeId`. Multiple updates can occur in a frame.

- **Pre-compose** runs after [Character Bus stage 200](LOCOMOTION_BUS_SPEC.md#choose-a-pose-stage). Write only joints you own in `locals`. Each transform uses 16 floats with padded rotation rows, translation at 12–14 and uniform scale at 15. `parents` and `root` can be null.
- **Post-compose** runs after Starfield updates the model, before any contact restoration. Copy the transforms you need if `world` is available. If the rig or local buffer changed, both views are null and `boneCount` is zero. Recheck joint indices on the new model.

Callbacks run synchronously on engine jobs. Never block, throw, re-enter the engine or retain pose pointers.
