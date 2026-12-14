# Player compose callbacks

Use [OSFComposeAPI.h](../include/OSF/OSFComposeAPI.h) to register once after SFSE plugin startup.
Either DLL works alone. When both are installed, Animation owns the hook and
Locomotion forwards registrations to it. Callbacks run on the **third-person
player model** even with no OSF clip. NPCs and separate first-person NiNode
trees are outside this API.

```cpp
#include <Windows.h>
#include "OSFComposeAPI.h"

bool Subscribe(OSF::API::PreComposeCallbackV1 pre,
               OSF::API::PostComposeCallbackV1 post, void* userData)
{
    auto mod = GetModuleHandleW(L"OSF Animation.dll");
    if (!mod) mod = GetModuleHandleW(L"OSF Locomotion.dll");
    if (!mod) return false;
    auto add = reinterpret_cast<OSF::API::RegisterComposeV1>(
        GetProcAddress(mod, OSF::API::kRegisterComposeV1));
    return add && add(pre, post, userData);
}
```

Supply either callback or both. **Keep the code and user data alive for the
process lifetime.** Each phase runs in registration order. Repeating the same
callbacks and user data succeeds without adding another entry. A new registration
takes effect on the next complete update. The limit is 32 registrations.

- **Pre-compose** runs after motion matching, scene blending, root pinning,
  contact edits and Character Bus stage 200. Read `locals` and write only your
  own extra joints. Each NiTransform occupies 16 floats with padded rotation
  rows, translation at 12–14 and uniform scale at 15.
- **Post-compose** runs immediately after the native update, before contact
  cleanup. Copy the world transforms you need. Skip publication if `world` is
  null. A rig or local buffer replacement yields null views and zero bones.

Both phases share a `composeId`. Several updates can occur in one frame.
Callbacks run synchronously on engine jobs outside graph locks. Avoid blocking,
engine calls and file IO. All pose pointers are borrowed. Check joint mappings
after skeleton changes. Animation alone can take a maintenance tick to bind
a new player model.

A missing export or `false` means registration failed. If called during startup,
retry after `kPostPostDataLoad`. With Animation 2.1, Locomotion retains the
legacy hook chain and declines registration because it cannot guarantee final
pose ordering.
