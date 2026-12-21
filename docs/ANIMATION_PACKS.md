# Animation packs

A pack replaces individual animations, called **slots**. Leave a slot out to keep the next matching pack or the built-in animation.

- **Using your own GLBs?** Start with the [standalone tool](../tools/pack/README.md). Drop a folder containing `walk.forward.glb` onto `osf-locomotion-pack.exe` to replace the forward walk. The tool includes a rig and a list of slots.
- **Reusing a built-in clip or combining conditions?** [Build a manifest](#build-an-animation-pack) from a source checkout. You can set priorities and select animations by equipment, gravity, surface or player sex.

Install the resulting `.ozzpack` [alongside other add-ons](../README.md#optional-animation-packs) and restart Starfield. Keep the base pack in place.

## Animation slots

Use the exact slot name from `slots.txt` or `--slots`. Choose a clip that matches the slot's purpose and loop flag. A replacement keeps the original movement role, so a stop or jump still needs timing appropriate to that action.

| Slot | Scope |
| --- | --- |
| `walk.forward`, `run.forward` | Holstered bank, straight travel on level ground |
| `walk.uphill`, `run.arc.wide.left` | Specific slope or curve |
| `walk.stop.left.180.right_foot` | One direction, angle and foot variant of a walking stop |
| `combat.walk.forward` | Forward walk in the strafe bank |

## Build an animation pack

Use a manifest to reuse built-in clips, set priorities or combine conditions. Start with an ID and the slots you want to replace. This [complete manifest](../tools/pack/examples/simple-female-walk.json) uses an existing neutral walk for female players. Male players keep their usual walk. All other movement falls back to the next matching pack or the built-in animations.

```json
{
  "id": "FemaleWalk",
  "female": {
    "walk.forward": "M_Neutral_Walk_Loop_F"
  }
}
```

Follow the [source build instructions](internal/DEVELOPMENT.md#build-from-a-fresh-checkout) through motion library generation. The compiler needs a motion database and the matching GLBs. Run these commands from the repository root.

```powershell
xmake build osf-locomotion-pack
$tool = '.\build\windows\x64\releasedbg\osf-locomotion-pack.exe'
& $tool --slots
& $tool --addon tools/pack/examples/simple-female-walk.json assets/gasp_combat/combat.mmdb build/female_walk.ozzpack
```

For a visible test on either sex, build the [crouch-walk example](../tools/pack/examples/test-crouch-walk.json) and install it as the only add-on. Walk straight ahead on level ground in third person with your weapon holstered. Hold forward for at least eight seconds. The start can last more than three seconds, so a short walk may never reach the replacement. Compare seconds 5.5–8 with a clean run. The character should crouch during the walk loop without entering sneak mode. Jogging should still use the built-in animation.

```powershell
& $tool --addon tools/pack/examples/test-crouch-walk.json assets/gasp_combat/combat.mmdb build/test_crouch_walk.ozzpack
```

### Manifest shortcuts

| Shortcut | Applies to |
| --- | --- |
| `default` | Everyone, including players whose other sets omit that slot |
| `male`, `female` | Player sex |
| `pistol`, `rifle`, `shotgun`, `heavy`, `melee` | Equipped primary [weapon type](#weapon-types), even when holstered |
| `spacesuit`, `lowGravity` | A visible suit or low gravity, respectively |
| `weaponDrawn`, `holstered` | Weapon drawn or put away |
| `unarmed` | A confirmed empty primary slot |

- Give each pack a unique `id` with 1 to 63 ASCII letters, digits, underscores or hyphens. Simple manifests convert IDs to lowercase, so `FemaleWalk` and `femalewalk` refer to the same ID. The ID `base` is reserved.
- Omit `version`. The compiler chooses the archive format. Optional `priority` defaults to 0. A larger signed 32-bit integer wins per slot. See the [tie rules](#which-pack-wins).
- Map slot keys to exact source clip names in the MMDB. `--slots` lists the slot key, built-in example and loop requirement. You can mix holstered and combat destinations. Loop flags must match. Use one key per slot.
- Supply GLBs relative to the MMDB using the same Starfield locomotion skeleton as the built-in bank. Each clip needs its own matching motion features. A loose GLB alone lacks the original root travel needed for matching. The manifest compiler consumes baked data and does not infer movement from an in-place GLB.
- Distribute just the verified output file under `SFSE/Plugins/OSF/Locomotion/Packs/`. The settings and selected clips are embedded. Recompile after editing the manifest. The loader limits each file to 256 MiB and the combined accepted input to 512 MiB.

## Conditional animation packs

Use an optional [`sets` array](#multiple-sets-in-one-pack) for combinations, negative conditions or individual equipment records. Every field in a set's `when` object must match. Omitted conditions impose no restriction. In a simple manifest, `when.sex` accepts `male`, `female` or `universal`. You can also put `sex` directly on the set. Specify it only once.

The [low-gravity example](../tools/pack/examples/low-g-suit.json) swaps the forward walk while a suit is visible in low gravity and the player has their weapon holstered. It uses an existing neutral walk so you can build it with the same source database as the female example.

```powershell
& $tool --addon tools/pack/examples/low-g-suit.json assets/gasp_combat/combat.mmdb build/demo_low_g_suit.ozzpack
```

| Field in `when` | Values | Match |
| --- | --- | --- |
| `spacesuit` | Boolean | Whether a suit is visible, including the game's hide-suit setting. |
| `surface` | `"Provider.State"` | The active [Character Bus surface](LOCOMOTION_BUS_SPEC.md#named-surfaces). ASCII case is ignored. |
| `lowGravity` | Boolean | True above 0.02 G and below 0.8 G. False at 0.8 G or higher. Missing gravity and zero-G match neither value. |
| `weaponDrawn` | Boolean | Includes a lowered weapon and draw or holster transitions while the native weapon state is nonzero. |
| `weaponType` | `"pistol"`, `"rifle"`, `"shotgun"`, `"heavy"` or `"melee"` | [Category](#weapon-types) of the equipped primary base record. Use either this field or `equippedWeapon` per set. |
| `equippedWeapon` | `"any"`, `"none"` or `"Plugin.esm:localHex"` | Primary equipped base record, independent of draw state. Unknown equipment matches none of these choices. |

To add a new surface, choose a namespaced key in your plugin and use the same key in `when.surface`. The [example](../tools/pack/examples/named-surface.json) uses an existing slope clip. The compiler chooses v5 automatically. Combine the key with other conditions in the same set.

```powershell
& $tool --addon tools/pack/examples/named-surface.json assets/gasp_holstered/holstered.mmdb build/demo_mud.ozzpack
```

For example, a pack with the following manifest targets a particular primary item while drawn. The example plugin and local ID are illustrative.

```json
{
  "version": 2,
  "id": "example_drawn_walk",
  "priority": 20,
  "when": {
    "equippedWeapon": "Example.esm:001234",
    "weaponDrawn": true
  },
  "overrides": {
    "combat.walk.forward": "M_Neutral_Walk_Loop_F"
  }
}
```

Supply the plugin filename and one to six hexadecimal digits of the local record ID. The loader resolves full, medium and light plugin indices at startup. An absent plugin or out-of-range local ID skips the affected set. The condition compares the primary base record across instances. For a holstered override, select an appropriate holstered slot and set `weaponDrawn` to `false`. Conditions select clips within the active bank. A drawn state alone does not force the strafe bank.

### Which pack wins?

Locomotion chooses a winner for each slot separately. The highest `priority` wins. At equal priority, apply these tie-breakers in order.

1. A matching sex-specific set.
2. More matching conditions.
3. An exact equipment match, followed by a weapon type match.
4. The alphabetically first pack ID.
5. Within the same pack, the first matching entry in `sets`. Shortcuts follow in the order in the [shortcut table](#manifest-shortcuts), regardless of JSON key order.

For example, give a universal suit walk a higher priority than a female walk to use the suit animation for both sexes. When the suit is hidden, the female walk can win again.

## Multiple sets in one pack

Combine shortcut blocks with `sets` in one manifest. This [working example](../tools/pack/examples/simple-movement.json) gives female players a distinct walk, shares a run, and changes the strafe walk for three weapon types. The advanced set applies only when a female player has a pistol equipped and a suit visible. The example uses existing slope clips to make changes easy to spot.

```json
{
  "id": "MyMovementPack",
  "default": {
    "walk.forward": "M_Relaxed_Walk_Loop_F",
    "run.forward": "M_Relaxed_Run_Loop_F"
  },
  "female": { "walk.forward": "M_Relaxed_Walk_Slope_down_Loop_F" },
  "pistol": { "combat.walk.forward": "M_Relaxed_Walk_Loop_F" },
  "rifle": { "combat.walk.forward": "M_Relaxed_Walk_Slope_up_Loop_F" },
  "melee": { "combat.walk.forward": "M_Relaxed_Walk_Slope_down_Loop_F" },
  "spacesuit": { "run.forward": "M_Relaxed_Run_Slope_up_Loop_F" },
  "sets": [
    {
      "when": { "sex": "female", "weaponType": "pistol", "spacesuit": true },
      "overrides": { "combat.walk.forward": "M_Relaxed_Walk_Slope_down_Loop_F" }
    }
  ]
}
```

Build all clips from one source database and distribute the single output file.

```powershell
& $tool --addon tools/pack/examples/simple-movement.json assets/gasp_holstered/holstered.mmdb build/my_movement_pack.ozzpack
```

- Use `sets` alone or alongside shortcuts. Each entry needs `overrides` and can include `when` and `priority`. A set priority replaces the pack priority. Omit `when` for a shared set.
- Repeat a slot across sets as needed. Each slot can appear only once per set. Identical slot and clip pairs share one compiled record. One file supports up to 128 sets including shortcuts, 4,096 distinct pairs and a 1 MiB manifest.
- Invalid sets prevent publication. A missing optional plugin at runtime disables only the sets referencing it. Duplicate pack IDs across files disable both files.

### Existing versioned manifests

The compiler uses v5 for named surfaces. Without a surface, a single `default`, `male` or `female` shortcut produces v1 and other single shortcuts produce v2. Multiple shortcuts or a nonempty `sets` array produce v3. Older loaders skip unsupported versions.

Explicit [v1](../tools/pack/examples/female-walk.json), [v2](../tools/pack/examples/low-g-suit.json) and [v3](../tools/pack/examples/weapon-sets.json) manifests still work. Keep their original lowercase IDs and field layout. In v3, `sex` belongs on the pack or set and each set inherits the pack defaults. To use shortcuts, omit `version` and follow the examples above.

## Weapon types

Use `when.weaponType` to cover a category with a single pack. The [pistol example](../tools/pack/examples/pistol-walk.json) applies the relaxed walk to the forward strafe slot while a pistol is drawn. Build it from the **holstered** source library.

```json
{
  "version": 2,
  "id": "demo_pistol_walk",
  "when": {
    "weaponType": "pistol",
    "weaponDrawn": true
  },
  "overrides": {
    "combat.walk.forward": "M_Relaxed_Walk_Loop_F"
  }
}
```

```powershell
& $tool --addon tools/pack/examples/pistol-walk.json assets/gasp_holstered/holstered.mmdb build/demo_pistol_walk.ozzpack
```

The category follows the primary item even while holstered. Omit `weaponDrawn` to match either state. You can combine the category with `sex`, `spacesuit`, `lowGravity` and `weaponDrawn`. To combine categories, give each its own shortcut block. For an individual exception, put `equippedWeapon` in its own set and give it higher priority. Only its specified slots change. The remaining slots still inherit the applicable category animations.

| Value | Direct Starfield.esm keywords on the base record |
| --- | --- |
| `pistol` | `WeaponTypePistol` |
| `rifle` | `WeaponTypeRifle`, `WeaponTypeAssaultRifle`, `WeaponTypeSniper` |
| `shotgun` | `WeaponTypeShotgun` |
| `heavy` | `WeaponTypeHeavyGun`, `WeaponTypeMinigun` |
| `melee` | `WeaponTypeMelee1H`, `WeaponTypeMelee2H` |

Mod-added records work when they use these same keywords directly. Instance changes, folder-only keywords and display labels do not affect the category. Multiple keywords in one category agree. Missing or conflicting categories leave exact record matches, `"any"` and ordinary fallback rules available. Use `"equippedWeapon": "none"` for an empty primary slot.
