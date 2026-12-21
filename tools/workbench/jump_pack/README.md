# Private jump and ground movement packs

These instructions reproduce the historical RC4 study. For current development and release builds, use the [standard asset builders](../../../docs/internal/DEVELOPMENT.md#generate-the-motion-libraries). They include the expanded clips and slides, and the DLL embeds the wall poses. The old study pack lacks the slides and uses different indices.

| `--append` | Required input | Added clips | Holstered / combat count |
|---|---|---|---|
| `jumps` (default) | RC4 | 30 holstered jumps and landings | 228 / 296 |
| `ground` | Verified jump pack | 6 sprint, 10 shuffle and 8 switch clips for holstered movement | 252 / 296 |
| `combat` | Verified ground pack | The same 10 shuffles and 8 switches in the combat bank | 252 / 314 |

## Inputs and outputs

- Use the unmodified RC4 `Locomotion.ozzpack` and the verified private motion library containing `library.mmdb`, `catalog.csv` and `clips/`. The builder pins both inputs and checks the individual GLB hashes.
- Indices 198–227 follow ascending source names. Starts and moving landings use B, LL and RL for backward, left and right. Standing landings use LR for left. Moving landings lack a foot suffix.
- Holstered indices 228–251 and combat indices 296–313 are sorted by source name within each addition. Only the two 20° sprint variants loop. Their source tracks travel diagonally without yaw. Curved paths require steering. The lateral shuffles and switches change the leading leg while moving in one direction. No slide clips are included.
- `Locomotion.ozzpack` is the combined workbench payload. `holstered.mmdb` and the final stage’s `combat.mmdb` are analysis fixtures. Their GLB paths span the original library and the private bake. `pack.json` lists the added entries, source windows and file hashes. `loader.log` records the production reader check.
- The builder validates the original MMDB records and frame bytes, the updated archive’s original prefix and all unmodified sections. The production reader reloads the output, including the new animation durations. These checks cover data integrity only. Clip selection and on-screen timing need runtime verification.

## Build from the repository root

Point the first three variables at local private files. Use a separate empty folder for output. The helper compiles the project's existing reader and animation compiler without building the DLL. A second run permits byte-identical output only.

```powershell
$rc4 = 'D:\private\RC4\Locomotion.ozzpack'
$library = 'D:\private\motion-lab\library'
$dest = 'D:\private\jump-study'
$env:XSE_SF_MODS_PATH = $null
$project = (Resolve-Path 'tools/workbench/jump_pack/xmake.lua').Path
$build = New-Item -ItemType Directory -Path "$dest/tool" -Force
Push-Location -LiteralPath $build.FullName
try {
    xmake f -P $build.FullName -F $project -m release --runtimes=MD -y
    if ($LASTEXITCODE) { throw 'Configuration failed' }
    xmake build -P $build.FullName -F $project -y private-jump-pack
    if ($LASTEXITCODE) { throw 'Compiler build failed' }
} finally {
    Pop-Location
}
$exe = Join-Path $build.FullName 'build/windows/x64/release/private-jump-pack.exe'
$base = $rc4
foreach ($addition in 'jumps', 'ground', 'combat') {
    $output = Join-Path $dest $addition
    foreach ($step in 'build', 'verify') {
        python -B "tools/workbench/jump_pack/$step.py" --base $base --library $library --tool $exe --output $output --append $addition
        if ($LASTEXITCODE) { throw "$step failed for $addition" }
    }
    $base = Join-Path $output 'Locomotion.ozzpack'
}
```

`verify.py` compares per-clip records, feature hashes and names against the source catalog, rebuilds in a temporary folder and checks rejection of an incorrect baseline, a corrupted pack and an invalid library. Run the private C++ helper through the Python entry point. Keep the main project's release packer and its exact catalog checks intact.
