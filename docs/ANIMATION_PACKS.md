# Animation packs

**Already have an `.ozzpack`?** Install it as a separate mod directly in `Data/SFSE/Plugins/OSF/Locomotion/Packs/`. Keep the original `Locomotion.ozzpack` one folder above. Restart Starfield after adding, updating or removing packs.

**Making a pack?** Use the [standalone tool](../tools/pack/README.md) for your own GLBs. Use a [JSON manifest](#build-an-animation-pack) to reuse built-in clips, combine conditions or set [priority](#which-pack-wins).

## Replace a walk with your own GLB

1. Create a folder called `My Walk`.
2. Put your [exported animation](../tools/pack/README.md#prepare-the-animation) inside as `walk.forward.glb`. Include the distance traveled on `Root`.
3. Drag **the whole folder** onto `osf-locomotion-pack.exe`. The tool writes `my_walk.ozzpack` next to the folder. Install it as above.

### Animation slots

Each file replaces one movement, called a **slot**. Other slots keep their animations from matching packs or OSF Locomotion. For example, replacing the forward walk leaves uphill walking and running alone.

| Movement to replace | File inside `My Walk/` |
| --- | --- |
| Forward walk on level ground | `walk.forward.glb` |
| Forward run | `run.forward.glb` |
| Uphill walk | `walk.uphill.glb` |
| Forward walk for female players | `female/walk.forward.glb` |
| Run with a visible spacesuit | `spacesuit/run.forward.glb` |
| Forward strafe walk with a pistol equipped | `pistol/combat.walk.forward.glb` |
| Walk on a [plugin-defined surface](LOCOMOTION_BUS_SPEC.md#named-surfaces) | `surface.DynamicMud.Deep/walk.forward.glb` |

Check `slots.txt` for exact names and loop requirements. Match the timing of actions like stops and jumps. The tool reads [one level of subfolders](../tools/pack/README.md#limit-a-replacement). To require two conditions at once, use [`sets`](#conditional-animation-packs).

### If nothing changes

- For `walk.forward`, holster your weapon and walk straight on level ground in third person for **at least eight seconds**. The start animation plays before the loop.
- Check `Documents/My Games/Starfield/SFSE/Logs/OSF Locomotion.log` for your pack ID and warnings. Two packs with the same ID are both skipped.
- If two packs change the same slot, check [which pack wins](#which-pack-wins).

## Build an animation pack

A JSON manifest maps a **destination slot** to a **source clip**. This [complete example](../tools/pack/examples/simple-female-walk.json) gives female players the built-in neutral walk. Change `female` to `default` to give everyone that walk.

```json
{
  "id": "FemaleWalk",
  "female": { "walk.forward": "M_Neutral_Walk_Loop_F" }
}
```

[Set up the source checkout and generate the motion libraries](internal/DEVELOPMENT.md#build-from-a-fresh-checkout). Run from the repository root in PowerShell.

```powershell
xmake build osf-locomotion-pack
$tool = '.\build\windows\x64\releasedbg\osf-locomotion-pack.exe'
& $tool --slots
& $tool --addon tools/pack/examples/simple-female-walk.json assets/gasp_combat/combat.mmdb build/female_walk.ozzpack
```

- Choose a unique `id` of 1–63 ASCII letters, digits, underscores or hyphens. The tool lowercases IDs. `base` is reserved. Omit `version`.
- Use `--slots` to find slot names, built-in clips and loop requirements. Match the loop flag.
- Choose the `.mmdb` containing your **source clip**. Here the neutral walk comes from `combat.mmdb` even though it replaces a holstered walk.

Rebuild after editing the JSON. Share only the resulting `.ozzpack`.

### Manifest shortcuts

| Key | When it applies |
| --- | --- |
| `default` | Everyone |
| `male`, `female` | Player sex |
| `pistol`, `rifle`, `shotgun`, `heavy`, `melee` | Equipped [weapon type](#weapon-types), even when holstered |
| `spacesuit`, `lowGravity` | Visible suit or low gravity, respectively |
| `weaponDrawn`, `holstered` | Weapon drawn or put away |
| `unarmed` | Empty primary weapon slot |

## Conditional animation packs

Every condition in `when` must match. Omitted fields have no effect. This example changes the forward walk only with a visible suit, low gravity and a holstered weapon. Build it with `combat.mmdb`.

```json
{
  "id": "LowGravityWalk",
  "sets": [
    {
      "when": { "spacesuit": true, "lowGravity": true, "weaponDrawn": false },
      "overrides": { "walk.forward": "M_Neutral_Walk_Loop_F" }
    }
  ]
}
```

<details>
<summary>All <code>when</code> fields and exact weapon matches</summary>

| Field | Values and behavior |
| --- | --- |
| `sex` | `"male"`, `"female"` or `"universal"`. In an unversioned manifest, put it in `when` or directly on the set, once. |
| `spacesuit` | `true` if visible, `false` if hidden or absent. Respects the game's hide-suit setting. |
| `lowGravity` | `true` above 0.02 G and below 0.8 G, `false` at 0.8 G or higher. Unknown gravity and zero-G match neither. |
| `weaponDrawn` | `true` includes lowered weapons and transitions while the native weapon state is nonzero. Use `false` for holstered. |
| `weaponType` | One [weapon category](#weapon-types). Choose either `weaponType` or `equippedWeapon` per set. |
| `equippedWeapon` | `"any"`, `"none"` or a base record such as `"Example.esm:001234"`. Unknown equipment matches none of these. |
| `surface` | The active [Character Bus name](LOCOMOTION_BUS_SPEC.md#named-surfaces), such as `"DynamicMud.Deep"`. Case is ignored. |

For one specific weapon, use the plugin filename and 1–6 hex digits of its local record ID. For example, `"when": { "equippedWeapon": "Example.esm:001234", "weaponDrawn": true }` matches any instance of that weapon while drawn. The loader resolves full, medium and light plugins at startup. A missing plugin or out-of-range local ID disables only the affected set.

</details>

### Multiple sets in one pack

Combine shortcuts and `sets` for different situations. Each set needs `overrides`. Omit `when` for a shared set. A slot can appear once per set.

### Ready-to-build examples

| Manifest to use with `--addon` | Source database |
| --- | --- |
| [Crouch while walking without sneaking](../tools/pack/examples/test-crouch-walk.json) | `assets/gasp_combat/combat.mmdb` |
| [Walk in a suit in low gravity](../tools/pack/examples/low-g-suit.json) | `assets/gasp_combat/combat.mmdb` |
| [Share a run and vary walks by sex, suit and weapon](../tools/pack/examples/simple-movement.json) | `assets/gasp_holstered/holstered.mmdb` |
| [Change the strafe walk with a drawn pistol](../tools/pack/examples/pistol-walk.json) | `assets/gasp_holstered/holstered.mmdb` |
| [Match a named surface](../tools/pack/examples/named-surface.json) | `assets/gasp_holstered/holstered.mmdb` |

## Which pack wins?

**Highest priority wins per slot.** Add `"priority": 10` beside `"id"` to beat the default of 0. A set can override the pack priority. Both accept signed 32-bit integers.

For equal priorities, check these rules in order.

1. A matching sex-specific set.
2. More matching conditions.
3. An exact weapon record, then a weapon type.
4. Alphabetically first pack ID.
5. First matching entry in `sets`, then [shortcuts in table order](#manifest-shortcuts), regardless of JSON key order.

## Weapon types

The category follows the equipped primary weapon even when holstered. Add `"weaponDrawn": true` in `when` to require a drawn weapon. Drawing alone doesn't force strafing. Choose a `combat.` slot for strafe movement.

<details>
<summary>How weapons are classified</summary>

| Value | Direct Starfield.esm keywords on the base record |
| --- | --- |
| `pistol` | `WeaponTypePistol` |
| `rifle` | `WeaponTypeRifle`, `WeaponTypeAssaultRifle`, `WeaponTypeSniper` |
| `shotgun` | `WeaponTypeShotgun` |
| `heavy` | `WeaponTypeHeavyGun`, `WeaponTypeMinigun` |
| `melee` | `WeaponTypeMelee1H`, `WeaponTypeMelee2H` |

Modded weapons work with these keywords. Instance changes, folder-only keywords and display names have no effect. Multiple keywords in one category agree. Missing or conflicting categories still allow exact record matches, `"any"` and ordinary fallback.

</details>

## Existing versioned manifests

<details>
<summary>Compiler versions and size limits</summary>

- A single `default`, `male` or `female` uses v1, another single shortcut uses v2, and multiple shortcuts or a nonempty `sets` array use v3. Named surfaces require v5. Older loaders skip unsupported versions.
- Keep lowercase IDs and the original layout for explicit [v1](../tools/pack/examples/female-walk.json), [v2](../tools/pack/examples/low-g-suit.json) and [v3](../tools/pack/examples/weapon-sets.json) manifests. In v3, sets inherit pack defaults. Put `sex` on the pack or set.
- Use one database with matching GLBs at its relative paths. Each clip needs baked motion features and a matching loop flag. Invalid sets fail the build.
- A manifest can contain up to 128 sets including shortcuts and 4,096 distinct slot and clip pairs. Identical pairs share a record. Limits are 1 MiB per manifest, 256 MiB per pack and 512 MiB total accepted input.

</details>
