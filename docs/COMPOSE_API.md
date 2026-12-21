# Player compose callbacks

Starfield calculates each bone's world transform from its local transform and the transforms of its parents. This step is called **composition**. [OSFComposeAPI.h](../include/OSF/OSFComposeAPI.h) lets you edit the local pose just before that step or read the resulting world transforms immediately afterward.

Callbacks cover the third-person player model, including vanilla playback. NPCs and the separate first-person skeleton are outside the API.

## Why Compose is separate from the Character Bus

Use the [Character Bus](LOCOMOTION_BUS_SPEC.md#choose-a-pose-stage) for movement state and ordered pose edits. Its last pose stage (200) still runs **before** Starfield calculates each bone's world transform for that update.

The Character Bus belongs to OSF Locomotion. The plugin that handles the player model update provides Compose. Keeping the APIs separate lets mods that only need bone transforms use Compose even without the Character Bus.

If your mod uses OSF Locomotion, register through `OSF Locomotion.dll`. It forwards registrations when another plugin handles the update, so you don't need to install your own hook.

**A footprint mod can use both APIs.** At bus stage 200, it reads the player's gait and looks up the ankle and toe indices. In post-compose, it copies the ankle and toe positions in world space. The ankle gives the print's location and the direction from ankle to toe gives its orientation.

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

If an earlier call returns `false`, retry once after `kPostPostDataLoad`. If registration still fails, treat Compose as unavailable. This can happen when another plugin owns the model update but lacks support for shared callbacks.

**Keep the callback code and user data alive until the game exits.** There is no unregister function. The registry holds 32 entries. Registering the same callbacks and user data twice succeeds without duplication.

## Read or edit a pose

Both phases run in registration order and share a `composeId`. Multiple updates can occur in a frame.

- **Pre-compose** runs after [Character Bus stage 200](LOCOMOTION_BUS_SPEC.md#choose-a-pose-stage). Write only joints you own in `locals`. Each transform uses 16 floats with padded rotation rows, translation at 12–14 and uniform scale at 15. `parents` and `root` can be null.
- **Post-compose** runs after Starfield updates the model, before any contact restoration. Copy the transforms you need if `world` is available. If the rig or local buffer changed, both views are null and `boneCount` is zero. Recheck joint indices on the new model.

Callbacks run synchronously on engine jobs. Never block, throw, re-enter the engine or retain pose pointers.
