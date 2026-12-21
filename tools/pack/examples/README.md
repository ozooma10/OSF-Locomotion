# Animation pack manifests

Use a manifest to combine game conditions, set priorities or reuse built-in clips. For your own GLBs with a default set or one condition per set, use the [standalone tool](../README.md).

## Build a set for several conditions

[Set up a source checkout and generate the motion libraries](../../../docs/internal/DEVELOPMENT.md#build-from-a-fresh-checkout). The manifest compiler reads a motion database (`.mmdb`) and the matching GLBs at the paths stored in that database.

This set uses the built-in neutral animations while the suit is visible, gravity is low and the weapon is holstered. **Every field in `when` must match.**

```json
{
  "id": "SuitMovement",
  "sets": [
    {
      "when": { "spacesuit": true, "lowGravity": true, "weaponDrawn": false },
      "overrides": {
        "idle.standing": "M_Neutral_Stand_Idle_Loop",
        "walk.forward": "M_Neutral_Walk_Loop_F",
        "run.forward": "M_Neutral_Run_Loop_F"
      }
    }
  ]
}
```

The [full example](suit-movement.json) adds walk and run starts and stops for both feet. Build it from the repository root in PowerShell.

```powershell
xmake build osf-locomotion-pack
$tool = '.\build\windows\x64\releasedbg\osf-locomotion-pack.exe'
& $tool --addon tools/pack/examples/suit-movement.json assets/gasp_combat/combat.mmdb build/suit_movement.ozzpack
```

Install [the resulting pack](../../../README.md#optional-animation-packs) and restart Starfield. To test the conditions, holster your weapon and compare movement with the suit visible in low and normal gravity. Hide the suit in low gravity to check that the usual set returns.

## Adapt the example

- Pick a unique `id` of 1–63 ASCII letters, digits, underscores or hyphens. The tool lowercases IDs. `base` is reserved. Omit `version`.
- Map each destination slot to a source clip in `overrides`. Run `& $tool --slots` to see built-in clips and loop flags. The slot and clip must agree on whether they loop.
- Pick one database containing all your **source clips**. Here the neutral clips come from `combat.mmdb` even though they replace holstered movements.
- Add one entry per set. Omit `when` for a shared set. A slot can appear once per set. Rebuild after editing the JSON.

### Manifest shortcuts

For a shared set, map slots to clips under `default`. For one condition, use the [folder name](../../../docs/ANIMATION_PACKS.md#multiple-sets-in-one-pack) without the slash, such as `spacesuit` or `rifle`. Named surfaces use `when.surface`.

### Ready-to-build examples

| Manifest for `--addon` | Source database |
| --- | --- |
| [Idle, walk, run, starts and stops for a suit in low gravity](suit-movement.json) | `assets/gasp_combat/combat.mmdb` |
| [Share a run and vary walks by sex, suit and weapon](simple-movement.json) | `assets/gasp_holstered/holstered.mmdb` |
| [Give three weapon types different walks and a shared run](weapon-sets.json) | `assets/gasp_holstered/holstered.mmdb` |
| [Match a named surface](named-surface.json) | `assets/gasp_holstered/holstered.mmdb` |

## Conditions

| Field | Values and behavior |
| --- | --- |
| `sex` | `"male"`, `"female"` or `"universal"`. In an unversioned manifest, put it in `when` or directly on the set, once. |
| `spacesuit` | `true` if visible, `false` if hidden or absent. Respects the game's hide-suit setting. |
| `lowGravity` | `true` above 0.02 G and below 0.8 G, `false` at 0.8 G or higher. Unknown gravity and zero-G match neither. |
| `weaponDrawn` | `true` includes lowered weapons and transitions while the native weapon state is nonzero. Use `false` for holstered. |
| `weaponType` | One [weapon category](#weapon-types). Choose either `weaponType` or `equippedWeapon` per set. |
| `equippedWeapon` | `"any"`, `"none"` or a base record such as `"Example.esm:001234"`. Unknown equipment matches none of these. |
| `surface` | The active [surface name](../../../docs/LOCOMOTION_BUS_SPEC.md#named-surfaces) reported through the OSF Locomotion API, such as `"DynamicMud.Deep"`. Case is ignored. |

For one specific weapon, use the plugin filename and 1–6 hex digits of its local record ID. For example, `"when": { "equippedWeapon": "Example.esm:001234", "weaponDrawn": true }` matches any instance of that weapon while drawn. The loader resolves full, medium and light plugins at startup. A missing plugin or out-of-range local ID disables only the affected set.

## Which pack wins?

**Highest priority wins per slot.** Add `"priority": 10` beside `"id"` to beat the default of 0. A set can override the pack priority. Both accept signed 32-bit integers.

At equal priority, apply these rules in order.

1. A matching sex-specific set.
2. More matching conditions.
3. An exact weapon record, then a weapon type.
4. Alphabetically first pack ID.
5. First matching entry in `sets`, then shortcuts in the order below, regardless of JSON key order.

Shortcut order is `default`, `male`, `female`, `pistol`, `rifle`, `shotgun`, `heavy`, `melee`, `spacesuit`, `lowGravity`, `weaponDrawn`, `holstered`, `unarmed`.

## Weapon types

The category follows the equipped primary weapon even when holstered. Add `"weaponDrawn": true` in `when` to require a drawn weapon. Drawing alone doesn't force strafing. Choose a `combat.` slot for strafe movement.

| Value | Direct Starfield.esm keywords on the base record |
| --- | --- |
| `pistol` | `WeaponTypePistol` |
| `rifle` | `WeaponTypeRifle`, `WeaponTypeAssaultRifle`, `WeaponTypeSniper` |
| `shotgun` | `WeaponTypeShotgun` |
| `heavy` | `WeaponTypeHeavyGun`, `WeaponTypeMinigun` |
| `melee` | `WeaponTypeMelee1H`, `WeaponTypeMelee2H` |

Modded weapons work with these keywords. Instance changes, folder-only keywords and display names have no effect. Multiple keywords in one category agree. Missing or conflicting categories still allow exact record matches, `"any"` and ordinary fallback.

## Existing versioned manifests

- A single `default`, `male` or `female` uses v1, another single shortcut uses v2, and multiple shortcuts or a nonempty `sets` array use v3. Named surfaces require v5. Older loaders skip unsupported versions.
- Keep lowercase IDs and the original layout for explicit [v1](female-walk.json), [v2](low-g-suit.json) and [v3](weapon-sets.json) manifests. In v3, sets inherit pack defaults. Put `sex` on the pack or set.

## Limits

A manifest can contain up to 128 sets including shortcuts and 4,096 distinct slot and clip pairs. Identical pairs share a record. Limits are 1 MiB per manifest, 256 MiB per pack and 512 MiB total accepted input.
