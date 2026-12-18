# Settings baseline

Phase 1 of the [settings plan](SETTINGS_PLAN.md) starts from `1d4b4a1b77c817c4ce7397309570ed4f1f1b8f15`. Keep the release, the independent recorder and the engine-free replay separate. The replay compares exact decisions. Live runs measure what reached the player. Neither a matching trace nor a passing speed check clears a visual defect.

## Frozen inputs

December 18, 2026. Steam 1.16.244.0, MSVC 2026 x64, releasedbg, CommonLibSF `fb50440`, commonlib-shared `9fbb74d`. The private source snapshot excludes concurrent Starborn changes. The standard banks contain 198 holstered and 296 combat clips. No private wall or expanded jump assets. The standalone course excludes Settings, Animation, Stride and Parkour. Use the [workbench setup](WORKBENCH.md#compare-vanilla-movement-and-presets) and keep one worker, save, probe, input driver and harness per comparison.

| File | SHA-256 |
| --- | --- |
| Release DLL | `41799F805F1339E89D527B56E92052D7CDCEFDFA969FF375FB2772FDC732455A` |
| Locomotion.ozzpack | `44FF5FEC4A73784F98A855B7293F000EC871969CC0E57812A319611208F352FE` |
| Release INI before per-run edits | `73B261784267CBBDF028B5DC8C3743232644E6E78D2C12616CB1C700E9DC24C3` |
| Settings schema | `4DB231EB8EB710D76BD0BCE3CE72DC67FFC9BA8EE3AF1AFDD438F2414ED34243` |
| OSFFeelProbe.dll | `CEB93A865C9033D5ED042350F0B843062EF7399B264577D550E664350159A424` |

## Deterministic stop replay

Run from the project root with the same generated source assets. For a comparison against the original code, build the same [test source](../tests/MatchingTest.cpp) in a separate checkout of the starting commit. Use fresh output names. Save the console results alongside the CSV.

```powershell
xmake test
$matching = 'build/windows/x64/releasedbg/osf-locomotion-matching-test.exe'
& $matching --settings-trace build/settings-before.csv *> build/settings-before.log
$LASTEXITCODE
Get-FileHash build/settings-before.csv
```

The optional trace applies the existing full-body stop checks to a broader set. It starts at steady speed and releases after one second. Each combination walks and jogs at 30, 60, 120 and 144 Hz. The extra Responsive INI uses the Balanced alias, 1.55 m/s walk, custom keys, acceleration 6.4, blend 0.95, pelvis 0.75 and slope 0.60. The flat test checks parsing and motion. It cannot exercise physical key dispatch or slope appearance.

The CSV records input, capsule travel, speed, predicted braking distance, clip, phase, rate, contact weights, foot locks, pelvis displacement, ankle and toe positions. Compare on the same toolchain and inputs. Keep diagnostics for every changed tick. Exit 1 retains failed assertions and the trace. Exit 2 indicates an output problem. The ordinary suite and expanded matrix have separate verdicts.

### Before configuration changes

All 18 standard targets passed. The 549 rapid zigzags reached maximum locked-foot drift of 0.98, 1.01 and 1.36 cm per frame at 30, 60 and 120 Hz. The 224 interrupted walks reached 0.66 cm retreat and 0.47 cm stance drift.

**Expanded replay failed 23 of 80 cases.** Two runs produced 25,885 identical rows each, SHA-256 `209A5DF7F735146C810A0EF7FD2F4FFC58E70BEDF1BE4128232BC58EB239FC64`. Local evidence is under `build/p1/` in `baseline.csv`, `baseline.log`, `baseline-repeat.csv`, `match-before.log` and `quality-before.log`.

| Failing cases | Count | Observation |
| --- | ---: | --- |
| Snappy walk, Matched and Fast Sprint at 60, 120, 144 Hz | 6 | Low braking ankle retreated 19.60–19.99 cm against the existing 5 cm limit. |
| Weighted walk, Matched and Fast Sprint at all four rates | 8 | Retreat reached 10.94–14.49 cm. |
| Snappy walk, Vanilla at all rates plus Matched and Fast Sprint at 30 Hz | 6 | Walk loop passed straight into idle. The missing stop also invalidated dependent recovery checks. |
| Snappy jog at 30 Hz, all three profiles | 3 | Braking contact check failed. The two matched jog speeds also exceeded the short recovery limit. |

All 24 default Responsive cases and eight tuned cases passed. The speed profiles share some endpoints, so counts include repeated speeds. Preserve these regressions when judging refactor equivalence. Resolve or separately qualify them before extending the affected movement ranges. A decision to keep current behavior in the configuration change does not establish that these cases look correct.

For live comparison, [travel scoring](WORKBENCH.md#compare-steady-travel-speeds) also measures backward movement of each low ankle along the approach axis in the first 350 ms after walk release. The game recorder sees world positions without the selected support foot or clip. It uses a longer approach and can include swing. Compare the observations separately from the support-specific offline threshold.

### Checking the walk release in game

Also check the toe over continuous intervals of at least 30 ms within 2.5 cm of the flat ground. For each foot, measure the largest retreat from a previous high point along the approach direction. End the interval when the toe lifts or the ankle exceeds 12.5 cm. Repeat with a 17 cm ankle limit to allow heel rise. The report takes the larger value across the feet. A dash means no qualifying interval. This is a check for possible sliding. The independent observer cannot identify a loaded foot.

On the original release, Snappy at Matched speed showed **7.07, 7.58 and 7.35 cm** of low toe retreat in three walks. Allowing heel rise gave 11.59, 11.99 and 11.58 cm. Low ankle travel was 18.31–18.89 cm. Responsive at the same speed showed 0.20–0.28 cm of low toe retreat and at most 0.02 cm of low ankle retreat. Keep this difference visible when evaluating stops even if both setups pass steady travel.

## Reference video

Cloud job `3ee32c9f14234bdc926071fbd0b1c20a`, runner-remote, Responsive and Matched. Three 1920 × 1080 videos, 3,359 actor samples and the corresponding feet are together under the harness's `artifacts/cloud-runs/<job>`. The disposable fixture was removed. Sampled frames show the whole body in the lane through both reversals. The reference covers a suited player on level ground. It does not qualify the other presets, foot sliding, frame pacing on other hardware or new sliders.

| MP4 | Action | Decoded frames | Mean fps | Longest gap | Approach / return |
| --- | --- | ---: | ---: | ---: | ---: |
| m01 | Release W after jogging | 263 | 59.96 | 20.87 ms | 11.16 / 0 m |
| m02 | Jog A to D | 218 | 59.99 | 20.85 ms | 3.13 / 3.63 m |
| m03 | Sprint D to A | 217 | 60.03 | 20.87 ms | 4.23 / 3.64 m |

Use the same isolated packed inputs as the feel course. Stage the harness's `media/Capture.ps1`, `record.py`, `OSFTestInput.exe` and `encoder.zip` containing `ffmpeg.exe` as for cloud review. Submit the custom Locomotion case `SettingsVideo` with script `tools/Test-Locomotion.ps1` and arguments `-Interactive -Packed -SkipBuild -MeasureFeel Responsive -ReviewRoute Settings -CaptureId <new 32-digit GUID in N format> -CaptureMode Visual`. This uses the standard release pack. The private wall course needs additional assets.

The job passed, the media service acknowledged all 67,015,711 bytes and the route check below passed. The relay's generic Locomotion fetch still reports incomplete evidence because it requires the five wall-course names. Keep that verdict separate. After `Receive-CloudMedia.ps1 -JobId <job>`, check the three names, receipt, hashes, timing and actual movement together.

```powershell
python tools/workbench/feel/review_capture.py "../OSF Test Harness/artifacts/cloud-runs/3ee32c9f14234bdc926071fbd0b1c20a"
```
