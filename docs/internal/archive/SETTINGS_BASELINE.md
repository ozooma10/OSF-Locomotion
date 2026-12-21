# Settings baseline

> Archived evidence from earlier builds. See the [current settings](../../../README.md#settings) and [test procedures](../WORKBENCH.md) for current behavior.

Phase 1 of the [settings plan](SETTINGS_PLAN.md) starts from `1d4b4a1b77c817c4ce7397309570ed4f1f1b8f15`. The [live baseline](#live-baseline-before-the-resolver) passed steady travel. The [resolver comparison](#resolver-comparison) reproduced the original traces exactly. The [walk-stop correction](#walk-stop-correction) fixed all 20 failing walks and preserved every Responsive trace. The [Snappy jog correction](#snappy-jog-correction) closed the three 30 Hz failures. All 80 stop traces pass. [Weighted cadence at Vanilla speed](#weighted-cadence-investigation) remains sensitive to the control and the start of the measurement window.

## Frozen inputs

December 18, 2026. Steam 1.16.244.0, MSVC 2026 x64, releasedbg, CommonLibSF `fb50440`, commonlib-shared `9fbb74d`. The private source snapshot excludes concurrent Starborn changes. The standard banks contain 198 holstered and 296 combat clips. No private wall or expanded jump assets. The standalone course excludes Settings, Animation, Stride and Parkour. Use the [workbench setup](../WORKBENCH.md#compare-vanilla-movement-and-presets) and keep one worker, save, probe, input driver and harness per comparison.

| File | SHA-256 |
| --- | --- |
| Release DLL | `41799F805F1339E89D527B56E92052D7CDCEFDFA969FF375FB2772FDC732455A` |
| Locomotion.ozzpack | `44FF5FEC4A73784F98A855B7293F000EC871969CC0E57812A319611208F352FE` |
| Release INI before per-run edits | `73B261784267CBBDF028B5DC8C3743232644E6E78D2C12616CB1C700E9DC24C3` |
| Settings schema | `4DB231EB8EB710D76BD0BCE3CE72DC67FFC9BA8EE3AF1AFDD438F2414ED34243` |
| OSFFeelProbe.dll | `CEB93A865C9033D5ED042350F0B843062EF7399B264577D550E664350159A424` |

## Deterministic stop replay

Run from the project root with the same generated source assets. For a comparison against the original code, build the same [test source](../../../tests/MatchingTest.cpp) in a separate checkout of the starting commit. Use fresh output names. Save the console results alongside the CSV.

```powershell
xmake test
$matching = 'build/windows/x64/releasedbg/osf-locomotion-matching-test.exe'
& $matching --settings-trace build/settings-before.csv > build/settings-before.log 2> build/settings-before.err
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

All 24 default Responsive cases and eight tuned cases passed. The speed profiles share some endpoints, so counts include repeated speeds. Keep the failed cases visible when judging refactor equivalence. Resolve or separately qualify them before extending the affected movement ranges.

For live comparison, [travel scoring](../WORKBENCH.md#compare-steady-travel-speeds) also measures backward movement of each low ankle along the approach axis in the first 350 ms after walk release. The game recorder sees world positions without the selected support foot or clip. It uses a longer approach and can include swing. Compare the observations separately from the support-specific offline threshold.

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

## Live baseline before the resolver

All 20 selected course sessions completed and removed their disposable fixtures. There were 251,018 actor samples. Each worker ran one control without Locomotion and all nine combinations on the frozen DLL. OSF Settings was absent. The vendored client matches v1.3.1. The controls, saves and harness builds are specific to their course. Compare within each course.

- **Travel** used runner-remote. Three walks, jogs and sprints per setup gave 90 measured legs including the control. The control measured 1.092 / 5.020 / 7.691 m/s.
- **Feel** used runner-lan. Five repetitions per setup gave 150 scored jog releases, reversals and right turns including the control. No selected trials were excluded. The control reached 90% jog speed in 580 ms and took 380 ms and 81.0 cm to settle after release.
- **All 27 named gait comparisons passed** the 1% speed and 2% cadence checks. Maximum deviations were 0.413% and 1.961%. Cadence compares against the control at native speeds and the three-style median elsewhere. Launch, stop time and stop distance kept the expected ordering. These checks leave the walk-stop findings open.

Speed and cadence show walk / jog / sprint medians. Jog timing shows time to 90% / time to settle within 1 cm of rest. Jog distance is from release to rest. The last column reports the largest low toe retreat in each walk trial using the 12.5 cm ankle cutoff above.

| Speed | Feel | Travel (m/s) | Steps/min | Jog (ms) | Jog stop (cm) | Walk toe retreat (cm) |
| --- | --- | --- | --- | --- | ---: | --- |
| Matched | Responsive | 1.697 / 3.819 / 5.974 | 118.3 / 166.7 / 207.6 | 495 / 470 | 99.2 | 0.27 / 0.28 / 0.20 |
| Matched | Snappy | 1.686 / 3.825 / 5.982 | 117.4 / 163.5 / 207.6 | 300 / 165 | 31.4 | 7.07 / 7.58 / 7.35 |
| Matched | Weighted | 1.690 / 3.819 / 5.981 | 117.6 / 165.7 / 208.3 | 595 / 400 | 73.2 | 9.19 / 7.12 / 5.83 |
| Fast Sprint | Responsive | 1.687 / 3.818 / 7.744 | 118.1 / 166.7 / 241.9 | 490 / 465 | 96.3 | 0.26 / 0.24 / 0.17 |
| Fast Sprint | Snappy | 1.688 / 3.822 / 7.735 | 117.2 / 163.5 / 241.9 | 295 / 165 | 31.1 | 6.68 / 7.98 / 6.67 |
| Fast Sprint | Weighted | 1.687 / 3.815 / 7.740 | 117.6 / 164.4 / 241.9 | 595 / 400 | 73.6 | 9.07 / 4.92 / 5.33 |
| Vanilla | Responsive | 1.091 / 4.985 / 7.736 | 84.7 / 189.3 / 241.0 | 560 / 510 | 135.9 | 0.24 / 0.28 / 0.23 |
| Vanilla | Snappy | 1.089 / 5.002 / 7.737 | 84.0 / 190.5 / 243.9 | 340 / 165 | 39.8 | 18.53 / 17.97 / 19.03 |
| Vanilla | Weighted | 1.092 / 4.996 / 7.751 | 84.9 / 191.1 / 241.9 | 695 / 485 | 107.6 | 12.93 / 0.28 / 12.78 |

The worst low toe retreat was 19.03 cm on Snappy at Vanilla speed. Weighted at Vanilla speed varied substantially between repetitions. Retain all three observations and investigate approach phase and support before changing braking or gait ranges. The recorder cannot establish which clip was playing.

### Evidence and rescoring

The first aligned control (`61cc8a6b62c440839cc3dc7c1aeab5f3`) lost a reversal approach and a right turn as the course drifted toward cargo. Keep that attempt and the initial Responsive run (`e989559848e44960bc0fb00c227dd162`) outside the centered comparison. All selected feel trials used the same [lane correction](../WORKBENCH.md#live-tests) before the timed return. The trial inputs and scoring limits stayed fixed.

Raw evidence is under the sibling harness's `artifacts/cloud-runs/<job>`. Keep `job.json`, `result.json`, the fixture and module records, INI and logs, input markers, `actor.bin` and travel's `feet.bin`. In the local `build/p1` folder, `accepted-jobs.json` records the selected runs. Each `travel-<profile>` and `lane-<profile>` folder contains Markdown and JSON. Control rows use the name Vanilla in the scorers. The Vanilla **speed profile** still loads Locomotion.

| Setup | Travel job | Feel job |
| --- | --- | --- |
| No Locomotion | `bdd9742cc7da41618f2f4d617a29d585` | `3181e703ccd74e8ba990e8eab9099903` |
| Matched, Responsive | `b35c04ed02084a36b67c9404817c6cb7` | `49149f457c924676b9a342af32959199` |
| Matched, Snappy | `957d5531806c48d7825c14194757bccf` | `7df9954efcf14081b2e5f833d5baddd7` |
| Matched, Weighted | `26e61042b8de4cebb4f03cd50479d65f` | `20ad16aede85443ea70ef5d0422b6f32` |
| Fast Sprint, Responsive | `71c51cfd281a4f05bedf000c37257ce7` | `3f217abb61ef401aad70b23e2eb72d3d` |
| Fast Sprint, Snappy | `3bbf9347bd774c219e16afb30eed2b5e` | `8c9dbddaa800441f8457d212a807b099` |
| Fast Sprint, Weighted | `5b288d51daee46b8959dca251cea54f7` | `b771faf51f1d4622900e7adcee9fd130` |
| Vanilla, Responsive | `be770076d23b4c61ac8d301200626cbb` | `324721b0a8fb4f8e977e38def8fdb516` |
| Vanilla, Snappy | `0e2382c1115d4a958b767503f266dc3f` | `cdb7ee4da5eb429a8e459d26f3c4c808` |
| Vanilla, Weighted | `19cd59c105c340a4819fda997b455167` | `c616b8d407e9419984dc19b3c19f7f0c` |

Cloud archives omit the C# source. Preserve each submitted driver with the Python scorer. The scorer checks it against the signed job. Travel used the frozen driver (`3026A69CF02B` SHA-256 prefix), feel used the centered driver (`8D4547691EEA`). The pinned workbench predates separate changes to the power test driver. For example, rescore Matched from the repository root in fresh output folders.

```powershell
$evidence = Resolve-Path '../OSF Test Harness/artifacts/cloud-runs'
$jobs = Get-Content build/p1/accepted-jobs.json -Raw | ConvertFrom-Json
foreach ($course in 'travel','lane') {
    $paths = foreach ($name in 'control','Matched-Responsive','Matched-Snappy','Matched-Weighted') {
        Join-Path $evidence ($jobs | Where-Object name -EQ "$course-$name").id
    }
    $script = if ($course -eq 'travel') { 'score/feel/travel.py' } else { 'score-lane/feel/compare.py' }
    python "build/p1/$script" @paths --out "build/p1/rescore-$course"
    if ($LASTEXITCODE) { throw "Review $course results" }
}
```

## Resolver comparison

The [resolver](../../../src/Config/LocomotionConfig.h) builds each profile from fresh preset values. It reapplies INI overrides and the live arm selection, resolves speed-dependent launch and braking, scales body contributions once and synchronizes prediction last. A full read of the existing seven settings publishes one revision if anything changed. Missing or rejected values keep their previous selection. No user-facing ranges changed.

The [settings tests](../../../tests/SettingsTest.cpp) exercise real schema defaults and enum labels, a simulated reader, invalid inputs and reset, shortcut cycling, repeated edits in opposite orders and custom INI keys. The private percentage inputs are neutral at 100%. A zero INI slope or pelvis scale stays off and the product caps at 2. The tests do not establish visual safety for those percentages.

- The isolated test build and the working tree both reproduced the original motion CSV byte for byte after the change. The same 23 of 80 extended cases failed. Across the 25,885 ticks there were 174 clip changes, 100 input edges, 100 crossings of the 0.01 m/s rest threshold and 862 crossings of 0.5 contact weight. Counts exclude the initial state of each case. These are simulation events. Audio dispatch was outside the fixture.
- Run `build/windows/x64/releasedbg/osf-locomotion-settings-test.exe --profiles` after `xmake test` to print the effective field projections. The 18 stock and tuned projections matched the pre-change export exactly, SHA-256 `6CED09C077876C952E4B3974CE4FA02C89898BD887E03D48A6E4574E2A5BF5C8`. Local copies are `build/p1/profiles-before.jsonl` and `build/p1/worktree-after-profiles.jsonl`.
- All 19 standard targets with the new settings test passed in the isolated tree. The working tree also passed the private wall test for 20 total. All 25 Python tests under `tools/workbench/feel` passed.
- `xmake release --no-zip` staged the working tree at `dc01c00`. Release DLL SHA-256 `D30BBDD73481318B50DBFA0C8C19E6D0E38D3A6172320B8D2CB7A9F08D4E9F03`. Pack, schema and release INI matched the frozen hashes. The public headers were unchanged. There was no deployment or live test of this candidate. Live OSF Settings integration and edit timing during movement remain for phase 2.

## Walk-stop correction

The [matcher](../../../src/Matching/MotionMatcher.h) and [foot locks](../../../src/Animation/StopFootLock.h) in `6ff5bd1` and `49c9993` keep a straight walking stride eligible for a stop even if braking finishes during the input debounce. The matcher requires both walk-stop clips before it excludes idle. Snappy and Weighted now acquire a late heel strike, limit backward motion of the trailing foot and shift the hips earlier to keep the braking foot within reach. During a potential restart, the returning foot waits for the tap filter. A rejected tap lets it finish at a bounded speed. Responsive keeps its existing spring timing. Movement parameters, menu and published data formats are unchanged.

The first candidate passed the one-second walking replay. In game, Snappy at Vanilla speed still showed 16.51–17.96 cm of low toe retreat (job `946282a9afaf41d38b66b91a8fea0cc4`). A separate diagnostic build (`4d39efbacda5471eb7b40d2d8c7dfa1f`) showed the left foot planted at release. The 3.4 s approach from rest was still in Walk_Start. At zero speed the matcher went from frame 78 directly to idle. The follow-up includes established forward starts, tracks heel contact during the debounce and retains idle for brief taps. Diagnostic builds are excluded from the release comparison.

### Offline comparison

The [full-body replay](../../../tests/MatchingTest.cpp) now uses the incoming frame for settle measurements on clip switches. The previous check could compare the outgoing walk frame with the new stop's settle window. All limits are unchanged. Rebuilding the prior implementation with the same test source reproduced the frozen CSV hash and all 23 original case failures.

| One-second approach | Cases passing before → after | Worst low braking heel retreat before → after |
| --- | ---: | ---: |
| Snappy walk | 0/12 → 12/12 | 19.99 → 0.10 cm |
| Weighted walk | 4/12 → 12/12 | 14.49 → 0.01 cm |
| Responsive walk, including tuned | 16/16 → 16/16 | 0.38 → 0.38 cm |

All six previously missing Snappy stops entered the walk-stop clip. Grouping CSV rows by fixture, speed, style, gait and rate gave **byte-identical results for all 32 Responsive cases** (11,593 ticks) and all 40 jog cases (11,280 ticks). The groups overlap. Only the 24 Snappy and Weighted walks changed. Their approach rows and the capsule position, speed and predicted stop distance during common release ticks matched. Some corrected stops now include a restart after gathering the feet.

The extended trace still exits 1 with **77/80 passing**. Three Snappy jog stops at 30 Hz fail the existing contact check, and two also exceed the short recovery limit. Qualify those separately before extending jog braking. Both corrected traces have 26,533 rows and SHA-256 `A6E1D185C913BE512F1F5169737ADB1A690564C96127009797139ED0116A44F9`.

The standard suite now includes 1,448 extra walk cases across the two distinct walk speeds and four update rates. These cover 80 starts from rest with 0.7–3.4 s of input, 448 releases across the stride, 896 restarts at frames 57, 59, 69 and 78, and 24 single-tick Weighted taps during recovery. Both feet must appear in late landings, holds and interruptions. The same tests on the previous implementation recorded 1,293 failed assertions including dependent checks. All passed on the correction.

| Approach | Maximum low heel retreat | Peak settle speed | Worst interrupted retreat | Stance drift |
| --- | ---: | ---: | ---: | ---: |
| Snappy, Matched | 4.71 cm | 0.950 m/s | 0.08 cm | 0.14 cm |
| Snappy, Vanilla | 3.67 cm | 0.950 m/s | 0.07 cm | 0.14 cm |
| Weighted, Matched | 4.73 cm | 0.950 m/s | 0.05 cm | 0.29 cm |
| Weighted, Vanilla | 1.97 cm | 0.950 m/s | 0.08 cm | 0.32 cm |

The separate Responsive stride sweep retained its 3.01 cm worst low heel retreat. The 224 interrupted Responsive walks retained their 0.66 cm worst retreat and 0.47 cm stance drift. All 20 standard C++ targets and 25 feel scorer tests passed. The 18 effective settings projections retained their original hash. Local evidence under `build/stop/` includes `final/original.csv`, `start80.csv`, `final/repeat.csv`, `final/original.out`, `start5.out`, `final/full.log` and `profiles.jsonl`.

### Live comparison after the correction

The private release of `49c9993` used DLL SHA-256 `18E05E8F31B4315DC0DB0F95DD9BE0FA9A8F17D6EC280CA8EE275280128AA035`. Pack, default INI, schema and probe matched the [frozen inputs](#frozen-inputs). Each course retained its worker, save, input driver and harness build. All 20 selected sessions completed, with 249,631 actor samples, 90 travel legs, 150 feel trials, no exclusions and all temporary fixtures removed. OSF Settings was absent. The comparison uses recorded motion on flat ground. It does not cover slopes, physical controller input or a new visual review.

**Worst low toe retreat across nine walks per style** fell from 19.03 to 0.40 cm for Snappy and 12.93 to 0.27 cm for Weighted. Responsive peaked at 0.24 cm against 0.28 cm before. The [low toe measure](#checking-the-walk-release-in-game) uses the 12.5 cm ankle cutoff. The last two columns show the largest low ankle retreat and the largest toe retreat allowing heel rise on the corrected build. All distances are in centimetres.

| Speed | Style | Low toe before | Low toe after | Low ankle | Toe with heel rise |
| --- | --- | --- | --- | ---: | ---: |
| Matched | Responsive | 0.27 / 0.28 / 0.20 | 0.16 / 0.17 / 0.24 | 0.09 | 3.47 |
| Matched | Snappy | 7.07 / 7.58 / 7.35 | 0.20 / 0.24 / 0.23 | 0.11 | 1.45 |
| Matched | Weighted | 9.19 / 7.12 / 5.83 | 0.26 / 0.18 / 0.23 | 1.87 | 7.30 |
| Fast Sprint | Responsive | 0.26 / 0.24 / 0.17 | 0.22 / 0.16 / 0.21 | 0.00 | 2.52 |
| Fast Sprint | Snappy | 6.68 / 7.98 / 6.67 | 0.40 / 0.16 / 0.30 | 0.15 | 1.82 |
| Fast Sprint | Weighted | 9.07 / 4.92 / 5.33 | 0.26 / 0.26 / 0.25 | 1.86 | 7.32 |
| Vanilla | Responsive | 0.24 / 0.28 / 0.23 | 0.23 / 0.20 / 0.15 | 0.34 | 0.23 |
| Vanilla | Snappy | 18.53 / 17.97 / 19.03 | 0.08 / 0.04 / 0.11 | 0.14 | 0.11 |
| Vanilla | Weighted | 12.93 / 0.28 / 12.78 | 0.22 / 0.26 / 0.27 | 0.00 | 0.27 |

In the first Weighted walk at each faster walking speed, the larger toe movement came from the trailing left boot as its heel rose. In Fast Sprint the left ankle rose from about 14 to 17 cm while the right ankle advanced and settled. These samples cannot establish load on the toe. Keep heel rise separate from the low-ankle result when reviewing future changes.

All three feel comparisons retained the preset ordering. Responsive's median time to 90% jog speed changed by at most 10 ms, stop time by at most 5 ms and stop distance by at most 2.3 cm. All 27 steady speed checks passed with a maximum deviation of 0.291%. **26 of 27 cadence checks passed against the fresh control.** The Vanilla speed report exits 1 because Weighted jog cadence was 2.229% above the control, outside the 2% limit. Weighted measured 191.08 steps/min in both builds. The no-mod control moved from 187.50 to 186.92. Rescoring the two builds against each control separately gives the same outcome for both builds, passing against the original reference and failing against the fresh one. Retain that sensitivity when evaluating jog changes.

Use the [rescoring instructions](#evidence-and-rescoring) with the job list and output directories under `build/stop/final/`. Keep the original scorers under `build/p1/`. The `frozen-swap-<profile>` reports pair the original release with the fresh control. The `updated-swap-<profile>` reports pair the corrected release with the original control.

| Setup | Travel job | Feel job |
| --- | --- | --- |
| No Locomotion | `243af9cceca9422f839a4ce75156996f` | `7a5a5ced93944da8b0660f4d94866a81` |
| Matched, Responsive | `e05ef1e8310549cd8da63aa9a20b012c` | `9734c4cf3086482099332368f665da89` |
| Matched, Snappy | `8c2296e5518e4b58b7049c30634e4220` | `616da7005db54d318c2e8db9b2596d90` |
| Matched, Weighted | `14d9a4f646244874975539d0af2939f3` | `22ad299235ff4eecb88f2bc757473fda` |
| Fast Sprint, Responsive | `8bb96d16f8dc4efe965fe7f2c256e208` | `345bb385b04442aab903e0a8c91a2efe` |
| Fast Sprint, Snappy | `d0e529d9306843ca94ee7cc31f9c4e30` | `4efd71d887f948788a1747a6d8831641` |
| Fast Sprint, Weighted | `88b5edffea1c49aea2b81f857d102c0f` | `4972146838f14e64add75c6950227cf5` |
| Vanilla, Responsive | `09c93995f2bf44e3886c69af9abb4bf3` | `023878bd8760423098d7f4c2076ccafb` |
| Vanilla, Snappy | `33bb7e409ab24ad4aaef71915d487a1d` | `1dbfc2158d6842b7854577707828cb1a` |
| Vanilla, Weighted | `aa3009b2759540ea92cc9318d371f13e` | `0ed2289f3e0a4c8f9561d9f9eb398377` |

## Snappy jog correction

Use `c6f6069` as the Phase 1 stop reference with the [frozen inputs](#frozen-inputs). The private release DLL has SHA-256 `1249E324A135E6E523435170A6BEECFD94C104930E151CFB95DFF610377AF0E1`. The pack, default INI, schema and probe match the original hashes. The comparison excludes concurrent slide work.

### Stop timing and regression coverage

At 30 Hz the 35 ms debounce kept the old loop for two intervals (66.7 ms). By then the jog had slowed below the short-brake selection threshold. [StopReady](../../../src/Matching/MotionMatcher.h) now accepts the nearer neutral sample for a short, straight Snappy jog brake. It still requires a second neutral sample. The earlier match distinguishes smaller differences in swing foot height and starts the same quintic blend half a tick farther along. The initial weight stays at or below 21%. Walk, spring, sprint and Weighted stops retain their timing.

| 30 Hz Snappy jog | Peak support ankle speed before → after | Maximum recovery before → after | Rest to idle blend before → after |
| --- | ---: | ---: | ---: |
| Matched and Fast Sprint | 0.65 → 0.00 m/s | 37.9 → 12.3 cm | 967 → 800 ms |
| Vanilla | 4.20 → 0.00 m/s | 27.1 → 15.6 cm | 967 → 800 ms |

These values describe the one-second release in the settings replay. The incoming foot swings faster before it plants. The largest horizontal foot movement in a stop tick rose from 16.6 to 28.6 cm at Matched speed and from 14.1 to 30.1 cm at Vanilla speed. The peak hip second difference was 4.40 cm against a 5 cm limit. Include the swing in visual review at low frame rates.

**80/80 cases passed**, up from 77/80. The two new traces contain 26,518 rows each, SHA-256 `C90B079B8D59031891073737FC26BF06090B30444330FF4EF0B0914E03F16A3E`. Only the three Snappy jogs above changed. Their approach and all common capsule position, speed and predicted distance samples matched. The other 77 traces were byte-identical to the [walk-stop correction](#offline-comparison), including all 32 Responsive cases (11,593 ticks), 40 walks (15,253 ticks) and 24 Weighted cases (7,680 ticks). These groups overlap.

The [full-body test](../../../tests/MatchingTest.cpp) also passed 6,480 Snappy releases at both distinct jog speeds. It varies release by one frame for three seconds, starting after one second at pace or three seconds from a standing launch. It checks both leads at each integer rate from 29 through 43 Hz. At 30 Hz the 360 releases peaked at 0.033 m/s on the planted ankle and 18.92 cm of recovery. Across the sweep these peaked at 0.081 m/s and 25.91 cm, below the unchanged 0.30 m/s and 30 cm limits. All 20 C++ targets passed. The 18 settings projections retained their original hash. A separate workspace snapshot with the slide assets passed 21 targets and reproduced the same trace hash.

Local evidence under `build/jog/` includes `prior.csv`, `prior.out`, `candidate80.out`, `repeat.csv`, `repeat20.csv`, `final/equivalence.json`, `full20.log`, `profiles.jsonl`, `integration.log` and `integrated.csv`.

### Weighted cadence investigation

Weighted's jog at Vanilla speed sits near the 2% limit. [Travel scoring](../../../tools/workbench/feel/travel.py) fits a full left-right cycle in 2 ms steps over 1.9 s ending 100 ms before release. At 628 ms per cycle (191.08 steps/min), a no-mod median of 640 ms gives +1.91%. A control just one bin longer gives +2.23%. The difference in the measured cycles is real. The pass decision is sensitive to the particular control.

The table pairs each run with its own control on the original travel worker. A and B repeat the walk-corrected DLL in opposite orders. Each duration is the median of three jogs, in ms, **control / Weighted**. The last two columns use the same estimator on the 1.6 s speed window. This diagnostic excludes the first 300 ms of the scored interval. It never replaces the official result.

| Release | Scored cycles | Difference | Speed-window cycles | Diagnostic difference |
| --- | ---: | ---: | ---: | ---: |
| Original | 640 / 628 | +1.911% pass | 638 / 638 | 0.000% |
| Walk correction | 642 / 628 | +2.229% fail | 640 / 638 | +0.313% |
| A, Weighted first | 644 / 628 | +2.548% fail | 642 / 638 | +0.627% |
| B, control first | 642 / 630 | +1.905% pass | 640 / 640 | 0.000% |
| Snappy jog correction | 642 / 630 | +1.905% pass | 642 / 640 | +0.313% |

The score starts 1.4 s into a 3.4 s jog. In a separate engine-free replay at Vanilla speed, Weighted reached the jog loop 1.87–1.90 s after a standing launch. Its mean playback rate over 1.4–1.7 s was 1.301×. All three styles held 1.135× in the straight loop after settling. For this diagnostic, vary the [settings replay](../../../tests/MatchingTest.cpp) to hold for seven seconds at 30, 60, 120 and 144 Hz, both from idle and already moving. Log the active clip name in place of its index. The local capture is `build/jog/cruise.csv`.

The later window and the replay point to the faster start animation affecting the short course. The release probe observes feet and actor motion, so the live clip transition time remains unconfirmed. Keep the existing 2% gate and leave Weighted's loop rate unchanged. Before changing the cadence reference or extending the speed range, compare longer uninterrupted jogs after the start ends, at the same speed and with matched controls.

The [travel report](../../../tools/workbench/feel/travel.py) now shows both cycle fits per jog. Only the original window contributes to acceptance. All 27 feel scorer tests passed. Rescoring both earlier releases across all three profiles preserved every original metric and verdict. See `build/jog/cadence-pairs.json` and the `check-*.md` reports. To reproduce the extra columns with the archived jobs, use the updated travel scorer alongside the [original input driver](#evidence-and-rescoring).

| Pair | No-mod travel job | Weighted travel job |
| --- | --- | --- |
| A | `da3442d5d9af4d888a04c43aa954a760` | `c6e761702a3d41049ea6779d54df5618` |
| B | `bbdb127925da40959b7aa9d8bd08b73d` | `fe9fc1b5da83427d8f53ca80faf254fa` |

### Live checks after the jog correction

The candidate comparison covers Matched and Vanilla, the two distinct jog and walk speeds. Fast Sprint shares Matched's speeds for both gaits and was replayed offline only. The 14 selected sessions produced 173,735 actor samples, 63 travel legs and 105 feel trials. Each course kept the [original worker, driver and probe](#evidence-and-rescoring). The first Matched Snappy feel session (`1a622d9d31fe4908ae21482ee65035a5`) lost 74.6 ms on the fifth right turn. Keep its incomplete report. A fresh session completed all five repetitions without exclusions. The selected reports are in `build/jog/final/`, including `lane-Matched-repeat/`. All temporary fixtures were removed.

Both feel comparisons preserved preset ordering. The table shows the [walk-corrected release](#live-comparison-after-the-correction) followed by the candidate. Low toe retreat is the worst of three walks, using the 12.5 cm ankle cutoff. The feel values are medians over five jogs.

| Speed and style | Low toe retreat (cm) | Start to 90% (ms) | Stop (ms) | Stop distance (cm) |
| --- | ---: | ---: | ---: | ---: |
| Matched Responsive | 0.24 → 0.28 | 495 → 485 | 465 → 465 | 96.97 → 97.26 |
| Matched Snappy | 0.24 → 0.31 | 300 → 300 | 165 → 170 | 31.51 → 31.34 |
| Matched Weighted | 0.26 → 0.26 | 595 → 600 | 400 → 385 | 71.67 → 69.45 |
| Vanilla Responsive | 0.23 → 0.28 | 570 → 565 | 510 → 515 | 136.29 → 138.44 |
| Vanilla Snappy | 0.11 → 0.20 | 340 → 340 | 155 → 160 | 37.62 → 35.79 |
| Vanilla Weighted | 0.27 → 0.27 | 700 → 690 | 480 → 480 | 108.14 → 109.56 |

All 18 speed checks passed, with at most 0.377% error. **17/18 cadence checks passed in the first comparison.** Vanilla passed all nine. Matched exited 1 for Responsive jog cadence at +2.521% against the median of the three presets. Matched uses that median because its target differs from native speed. This differs from the [Vanilla-speed comparison](#weighted-cadence-investigation), which uses the no-mod control.

The original Matched Responsive measurement was 166.67 steps/min on the walk-corrected build. The new measurement was 168.07 (+0.84%). The reference moved from 166.67 to 163.93 as Weighted's median cycle length changed from 716 to 734 ms. Holding both other styles at their previous values would put the new Responsive result 0.28% above the three-style median. This is a diagnostic comparison only.

We repeated only Responsive on each build, holding its two comparison presets and no-mod control fixed within that build. Both [travel](../../../tools/workbench/feel/travel.py) reports passed. The walk-fix repeat measured 165.29 steps/min (726 ms per cycle, job `467edc3e7ed64277ba8c71d76b937aa7`). The candidate repeat measured 166.67 (720 ms, +1.667%, job `4817b79dabb14aa3a27377f4fe5cc6a7`). See `build/jog/r-old/report.json`, `r-new/report.json` and `matched-peers.json`. Keep the initial failure with these repeats. The observations do not establish a persistent Responsive regression.

A separate seven-second Responsive replay, starting both at pace and from idle, produced identical traces before and after the change. The 32 cases cover all four settings fixtures at 30, 60, 120 and 144 Hz. See `build/jog/resp-old.csv` and `resp-new.csv`, SHA-256 `99A01200E18961873C62D6055F9CF0225BAB9592855ABC90E92B34B1FDE746C0`. The cloud feel sessions sampled at about 60 Hz. Exact 30 Hz acceptance is engine-free. The cloud checks covered flat-ground movement with keyboard input, without a new visual review or OSF Settings loaded.

| Setup | Travel job | Feel job |
| --- | --- | --- |
| No Locomotion | `dc079ef48ad140b2b9fd39ee78b078dd` | `d0376db0daec496c885059891a3ab261` |
| Matched, Responsive | `82775292bf8649a997122336ed48db15` | `8b6833491d2a442db59562e3a5126cdc` |
| Matched, Snappy | `9f78ae7eb38049f499a4fcaf2a33df93` | `39e325bdf14a4c09bcb4e286f33c99bb` |
| Matched, Weighted | `71a7c8030b144f42a52f0b2a8520d239` | `b25b4bc47dca480b903cf903b976db28` |
| Vanilla, Responsive | `75f428d917834cc590643fe35ddee02e` | `9f5701b66b8b4b60a9682ec631e6bf77` |
| Vanilla, Snappy | `11e74f56809e4d8ba6948faddd3f74d0` | `f3abc3f6b16f49ca83aa50c683c66625` |
| Vanilla, Weighted | `ef07f323cf5d4abe99790bcd7d33d307` | `6cfe44c66da845b9a4cd5e858d8f004a` |

## Snappy jog video at 30 Hz

December 18, 2026. The [corrected release](#snappy-jog-correction) held the plant in all 12 stops reviewed frame by frame. Both leads settled into idle without a visible second slide, backward snap or hip pop. The incoming boot still swings quickly, up to 32.6 cm horizontally in one tick. The clearest abrupt landing is Matched, oblique, trial 2. The right ankle travels 18.9 cm in the last interval into rest, then holds. See the middle panel around 10.8 s in the quarter-speed comparison.

| Speed | Rear job | Oblique job |
| --- | --- | --- |
| Matched | `6d43f276eb3a46ad874359d801d915c0` | `f90d3a7b35084cbc80c966c89ea1a1d6` |
| Vanilla | `e55dd3b5a1a844eea7e887141b453584` | `acee18bd4acd40e6994eb12204d82b86` |

The private [video route](#reference-video) on `runner-lan` used 3.00, 3.21 and 3.39 s approaches on level ground. Rear trials used W. The supplementary view used W+D with a 45° camera offset to keep the same travel direction. The private observer paced the game thread during recording. Actor samples measured 30.00 Hz from 0.5 s before to 1.25 s after release. Video averaged 29.91–30.00 fps with occasional 50 ms gaps, including during braking in the oblique Vanilla view. The actor trace remained evenly spaced.

For a live check, take the lower ankle at the first horizontal actor speed ≤0.08 m/s after release, using successive positions. Over the next 100 ms its horizontal displacement stayed below 0.01 mm and the corresponding toe moved at most 7.1 mm. This infers support from joint positions. It cannot establish the precise contact frame or the internal clip state.

All four sessions removed their fixtures. The generic relay fetch still flags incomplete evidence because it expects five wall and jump clips. The media receipts, job and capture IDs, hashes, frame counts and timestamps verified separately for all three jog clips per job. Local files under `build/steady/` include the private probe, `check_video.py` (pass `vidM`, `angleM`, `vidV` or `angleV`), `review/Snappy-30Hz-realtime.mp4` and `review/Snappy-30Hz.mp4`. The comparisons align on key release without motion interpolation.

## Longer steady jogs

**No sustained cadence miss for Weighted or Responsive.** All six style and speed combinations were within 0.56% of reference over 2.2–5.8 s. Every individual settled jog was within 1% of target speed. Keep the 2% cadence gate and the existing loop rates.

On `runner-remote`, the same corrected release, travel probe and fixture ran three straight jogs per setup, holding input for 6.0, 6.1 and 6.2 s with a return between runs. All seven sessions removed their fixtures. This separate diagnostic used the unchanged [cadence estimator](../../../tools/workbench/feel/travel.py) on the same 21 recordings. Times are relative to key down. Each column uses medians of three trials. Vanilla compares with the no-mod control and Matched with the three-style median for that window.

| Setup | Early 1.4–3.3 s | Late 3.9–5.8 s | Settled 2.2–5.8 s | Settled steps/min | Cloud job |
| --- | ---: | ---: | ---: | ---: | --- |
| No mod | — | — | — | 187.50 | `0de24c24ff8a4654841cd9ac414d7a05` |
| Vanilla Weighted | **+2.56%** | +1.27% | +0.31% | 188.09 | `d40b295ee0474d6abb13c322221fcfcb` |
| Vanilla Responsive | +0.63% | +1.27% | +0.31% | 188.09 | `7df9b339ddce49f493233644ae7c7060` |
| Vanilla Snappy | +1.26% | +1.27% | +0.31% | 188.09 | `6d9cba5be3d24a60bea4a2e6cf98b51f` |
| Matched Weighted | +1.39% | +0.28% | +0.55% | 165.75 | `5c0fd9b7d1354b0386237a14be0e74ab` |
| Matched Responsive | 0.00% | 0.00% | 0.00% | 164.84 | `2629e07d7b3545d2aee38fbc8d58dfb9` |
| Matched Snappy | −0.54% | **−2.16%** | 0.00% | 164.84 | `0ed3822b288b43b9b17a1b5c1ddbfd8c` |

The early window approximates the original course. Weighted at Vanilla speed reproduced the miss with a 626 ms median cycle against 642 ms. The shorter launch strides are real. In trials 2 and 3, successive same-direction ankle-height crossings gave cycles of 594 and 571 ms ending around 2.1 s, then 634 and 632 ms ending around 2.45 s. All three settled fits were 638 ms against a 640 ms control median.

Matched Responsive's [previous miss](#live-checks-after-the-jog-correction) did not recur. Sliding the 1.9 s window in 100 ms increments from 2.2 to 3.9 s kept Weighted and Responsive within 2% at both speeds throughout. Matched Snappy crossed the limit only in the final window. These overlapping windows test sensitivity to timing. They are not independent trials.

Two cross-checks on the settled interval put every median within 0.55% of its corresponding reference. One fits a lag of three cycles to the ankle and toe heights. The other fits a line to successive rising crossings of left minus right ankle height. Local evidence under `build/steady/` includes `course/`, `jobs.json`, `results.json` and `summary.txt`. From the project root, run `python build/steady/rescore.py` for the fits and `python build/steady/start_cycles.py` for the early crossings.

## Phase 2 settings and shortcuts

The `cfc6f49` release uses the [frozen toolchain and motion pack](#frozen-inputs). DLL SHA-256 `25CFE9DE76E6C22DFF4B0F19E26AC13D9860FD77CA68425BE333815CF44825CA`. The schema passed validation against OSF Settings v1.3.1. Both actions are unbound, the master defaults to On and the other seven controls keep their existing IDs.

**Offline comparison.** All 18 stock and tuned profiles and all 26,518 rows of the 80 stop cases matched the [corrected reference](#snappy-jog-correction) byte for byte, including the 30 Hz Snappy jogs. See `build/p2/profilesfinal.jsonl` and `build/p2/finalstops.csv`. All 20 C++ targets and 27 feel tests passed. The workspace including the separate slide changes passed 21 targets and reproduced the same stop trace. The live results below use the isolated release.

### Preset comparisons

Repeat the [travel and feel comparisons](#evidence-and-rescoring) using the original no-mod controls, respectively `dc079ef48ad140b2b9fd39ee78b078dd` on runner-remote and `d0376db0daec496c885059891a3ab261` on runner-lan. Use the driver pinned for each route with the current scorer. The private copies are under `build/p2/travelScore/feel` and `build/p2/laneScore/feel`. No Settings provider in these sessions. Fast Sprint was covered offline.

All nine Matched gait medians passed, within 0.34% of target speed and 1.12% of reference cadence. Keep the 1% and 2% gates. The table compares the [corrected Phase 1 measurements](#live-checks-after-the-jog-correction) with Phase 2. Low toe retreat is the worst of three Matched walks (12.5 cm ankle cutoff). The other columns use five Vanilla-speed jogs per style.

| Style | Low toe (cm) | Start to 90% (ms) | Stop (ms) | Stop distance (cm) | Turn 80° (ms) | Reverse (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Responsive | 0.28 → 0.28 | 565 → 575 | 515 → 515 | 138.44 → 138.03 | 355 → 355 | 370 → 375 |
| Snappy | 0.31 → 0.33 | 340 → 350 | 160 → 160 | 35.79 → 39.24 | 220 → 215 | 285 → 295 |
| Weighted | 0.26 → 0.29 | 690 → 695 | 480 → 480 | 109.56 → 107.90 | 485 → 485 | 405 → 410 |

Weighted's larger [heel-rise measurement](#checking-the-walk-release-in-game) was 7.71 cm against 7.69 cm previously. The external probe cannot determine support from this measure.

| Style | Matched travel job | Vanilla feel job |
| --- | --- | --- |
| Responsive | `b51e131f6b0e4d10a1c174ec6dc1313e` | `f43e7cc59273411da9bd84769c730a05` |
| Snappy | `d157db31e5f243d38a8d63919a186548` | `73e352d27ef04a429b0a55151e27e511` |
| Weighted | `6039c6a59b4d45069889da38bebc2cc0` | `f0c3321ff55244cb9e7c8db57e5840f8` |

The first Snappy feel run (`a2f9b778f5874c7eb6677d4c2de7748a`) lost 77.3 ms on the fourth right turn. The replacement run completed all five repetitions, including turns and reversals. The first run’s five straight stops measured 160 ms and 39.73 cm at the median. On the 80 ms centered velocity estimate, travel after first crossing 75% of approach speed was 26.44 cm versus 26.36 cm in Phase 1. The median crossing moved from 21.7 to 30.6 ms after release. The repeat measured 29.7 ms with the same 26.44 cm remaining. Its 39.24 cm median was inside the original 33.17–44.54 cm range. This localizes most of the difference to the first part of braking. It cannot identify exactly when the engine consumed input.

Local results are under `build/p2/final/`. Use `selected.json`, `travel-Matched/` and `lane-Vanilla-repeat/` for the final comparison. The incomplete report is in `lane-Vanilla/`. The earlier six-run comparison under `build/p2/` used the build before the last readiness change (DLL hash prefix `0BD2240A`). It passed both scorers and is separate from the final results.

### Live Settings checks

Use the private OSF Settings v1.3.1 harness build with an isolated values directory. The observer reads the saved master and style from the SDK and pose activity from the Character Bus. In each job's `settings-check.csv` the bits are 1 for enabled, 2 for active pose, and 4, 8 or 16 for Responsive, Snappy or Weighted. Require advancing engine frame stamps when the pack loads. The observer runs in a separate test DLL.

- **Stock schema** · `1401892a88cd4f6684911821b60f8540`. Saved Off overrode an enabled INI. F6 and F8 stayed unbound despite INI assignments. SDK changes exercised all three styles, speed, master and motion matching. During a held jog the 320 ms position fits ending 6.4 and 7.4 s into `actor.bin` measured 3.83 and 4.99 m/s before and after switching to Vanilla. Reset restored enabled Responsive and cleared the saved overrides. All 13 checks passed.
- **Assigned shortcuts** · `2e5bf711fba14f38b508ee1fd159bce9`. With F6 and F8 assigned by a private schema and reversed in the INI, 360 ms holds toggled once or advanced a single style. Checked saved Off, activation, movement, a full cycle, a jump and recovery. All nine checks passed. The final saved file contained On and Responsive.
- **Missing pack** · `2043c33995d047229297b9dd23201d38`. Withheld the isolated pack before launch and confirmed the load error. The SDK saved On. Gameplay hooks stayed inactive, the blackboard frame stamp stayed zero while actor samples advanced and neither bound shortcut changed the saved values.
- **Restart, aim and pause** · `94b2b4a9de7c41df889ca5f22426980e`. Loaded the earlier shortcut run's saved On file (`8e00427688c44d34a70ab21477c5fbd9`) over a disabled INI. Swapped both bindings to match the INI. A full cycle returned to Responsive. Camera samples confirmed aiming during Off and On. Both shortcut presses during the pause sequence left gameplay preferences unchanged.
- **Save reload** · `4581ff89a63a45d58b28270536e23585`. Enabled Snappy, moved 3.22 m and reloaded the isolated save. Confirmed the original position, unchanged save hash, active Snappy and correct subsequent toggles and cycles.
- **OSF Animation** · `8e734dccf46e4b1c92076978173554fe`. During playback the scene flag (32) remained set through SDK Off and On. Locomotion resumed after release. Animation owned the shared hook. All 145 pre/post callback pairs and stage 200 writes agreed, with zero reported joint error across 40 idle, 40 playback, 25 fade and 40 released samples.

All listed sessions removed their fixtures. These checks used SDK calls and keyboard input. Visible menu layout, rebinding through Controls, controller input, fresh visual and audio review and performance sign-off remain open. Focus loss and failed writes were tested offline.

## Phase 3 body controls

The [six percentages](../../../README.md#body-movement) default to 100. The isolated build used Phase 2 (`3bbe491`) plus `e7bef54` and `be6b627` with the frozen banks. It excludes concurrent slide work. The release DLL was `03EB6656CCC93730F291F9A2A23BF7F852D8930EF3C7037F7853A10B3283EEA9`. The four-file distribution kept the original pack hash. The schema passed validation against the Settings SDK.

### Range decisions

- **Weight transfer · 0–105%.** The first rejected step was 110%. A suited Snappy jog at Vanilla speed, released after one second at 60 Hz, settled 6.54 mm low against the existing 6.5 mm limit. The 110–125% test produced 16 failures in 576 cases, including three in clothing at 125%. To reproduce privately, change the sweep in `TestFullBodyStopFluidity` to 110 through 125 by 5 and use only 30, 60, 120 and 144 Hz. See `build/p3/weightunsafe.log`.
- **Snappy jog transition.** The original quick brake could produce a hip jerk around 51 Hz. Reducing weight transfer exposed it across more frame rates. A fast jog entering a walk stop now gets up to 12 ms more blending as downward hip speed rises from 0.8 to 0.9 m/s. The early jog, ordinary walk and sprint branches keep their previous timings. The 51 Hz zero-dip case runs in the default suite.
- **Spacesuit arm clearance · 75–125%.** At −6°, 0° and +6° arm spread, the loaded idle rig’s wrist span went from 51.8 to 53.9, 59.6 to 63.4 and 69.0 to 72.5 cm. Clothing stayed at 35.3, 45.2 and 55.0 cm respectively. Individual outfit collisions still need visual inspection.
- **Turning lean, acceleration and braking lean, slope posture · 0–125%. Head follows camera · 0–100%.** The two lean axes increased independently on the gentle ramp. Camera yaw and pitch increased monotonically on both captured and procedural paths. At zero camera influence, turn anticipation and external targets still worked. Downhill pitch and landing compression increased with their respective settings. The SDK and INI tests include values halfway between steps, invalid values and reset.

### Regression checks

Use the [offline commands](../WORKBENCH.md#offline-tests) and [baseline replay](#resolver-comparison). Local Phase 3 reports are under `build/p3/`.

- `Last.jsonl` and `Last.csv` matched Phase 2 byte for byte across all 18 stock and tuned profiles and 26,518 samples in 80 stop cases. The original 549 zigzags matched five pre-change runs. Peak joint steps were 40.9°, 25.2° and 18.0° at 30, 60 and 120 Hz. Maximum locked-foot drift was 0.98, 1.01 and 1.36 cm per frame.
- `--body-stops` passed all 8,052 cases. The 22 weight settings and two outfit states gave the same clip, entry frame, rest and idle timing in each of 183 comparisons. All nine style and speed combinations cover walk and jog at 30, 60, 120 and 144 Hz. Snappy at Vanilla jog speed also covers every intermediate integer rate.
- The extra 216 zigzags use 240 and 800 ms approaches, 140 ms cuts, a suit and low, neutral and high lean, gaze and weight settings. Both starts exercise interrupted blending in all nine combinations at all four rates. The 972 split-stair cases use 27 deterministic rows covering every pair of minimum, default and maximum values. Both boots stayed within 3 mm of their treads through uneven timesteps, a 50 ms hitch and a 6.6 m/s impact.
- All 20 isolated and 21 integrated C++ targets passed, as did 27 Python feel tests. The integrated build reproduced the stop trace and the full sweep. Run the suites separately or give them distinct temporary directories. One overlapping run failed the profiler test, which uses shared temporary filenames. Five isolated repeats and subsequent suites passed.

### Vanilla-speed feel in Starfield

Five complete repetitions per style on runner-lan, using the [Phase 2 control and scorer](#phase-2-settings-and-shortcuts). All three sessions loaded the selected release without a Settings provider and removed their fixtures. Each cell compares Phase 2 with Phase 3. See `lane-Vanilla/comparison.json`.

| Style | 90% jog (ms) | Stop (ms) | Stop (cm) | Turn 80° (ms) | Reverse (ms) | Job |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Responsive | 575 → 575 | 515 → 515 | 138.03 → 139.18 | 355 → 355 | 375 → 375 | `366103e6a2524c62ac8af425b6997331` |
| Snappy | 350 → 350 | 160 → 155 | 39.24 → 38.28 | 215 → 215 | 295 → 285 | `ce9082580d7748efa30964a097597e36` |
| Weighted | 695 → 695 | 480 → 480 | 107.90 → 107.60 | 485 → 490 | 410 → 410 | `543994546c9a4e3d971c956858d09d06` |

### Matched travel in Starfield

A fresh no-mod control (`10bae806b39b4b859936594701c7c825`) and three Phase 3 runs used runner-lan, the [pinned travel scorer](#preset-comparisons) and no Settings provider. All four sessions removed their fixtures. Phase 2 used runner-remote. All nine gait medians passed the existing 1% speed and 2% cadence checks. The entries give measured m/s and cadence deviation from the three-style median. See `build/p3/travel-Matched/travel.json`.

| Style | Walk | Jog | Sprint | Job |
| --- | --- | --- | --- | --- |
| Responsive | 1.694 / +0.59% | 3.839 / +0.28% | 5.992 / 0% | `d0088df70ead4a2ab2349f528f806de9` |
| Snappy | 1.695 / 0% | 3.839 / 0% | 5.993 / −0.35% | `1470510d71194b68be2a73f5cb2b8a1b` |
| Weighted | 1.695 / −0.20% | 3.838 / −1.35% | 5.993 / 0% | `7535139731294339815f4097a7a57974` |

### Live body adjustments

The isolated Settings host and a private recorder exercised all six body settings together at their minimum, maximum and intermediate values. The host read each write back. The middle group included 52.5%, 67.5% and 82.5% to check values between menu steps. The first session (`ab3e65dc787a49aab7f032fe650e5ebb`) passed its SDK checks but ran into an obstruction. Use the aligned repeat (`1d0862fdb99b48a8858f22325e4fe2ad`) for motion measurements. Both removed their fixtures.

All 19 checkpoints agreed with the expected style and ownership, including reset. The recorder captured 2,231 finite samples with a maximum gap of 40.9 ms. Jog speed uses the last 18 samples at each endpoint. At rest, player heading and camera yaw held steady about 49° apart. The last 12 paired head orientations at each setting give the median angular difference from 0% camera follow. This checks the combined pose and includes idle motion.

| Style | Low / high jog (m/s) | Head at 35% | Head at 100% |
| --- | --- | ---: | ---: |
| Responsive | 3.840 / 3.842 | 14.84° | 48.48° |
| Snappy | 3.829 / 3.842 | 18.71° | 48.60° |
| Weighted | 3.826 / 3.840 | 18.88° | 46.95° |

## Complete menu

The combined check used `ee11a7b` and the [Custom workbench updates](../WORKBENCH.md#compare-vanilla-movement-and-presets) in `cd7843c`. The isolated release used the frozen banks and excluded concurrent slide work. The four-file stage passed pack and schema validation.

| File | SHA-256 |
| --- | --- |
| OSF Locomotion.dll | `57FB11ED8F260AE68E50DF7A99A1DC1B3AFF1591153052B2F1B240AAD53A2A19` |
| OSF Locomotion.ini | `380AA08369264BFE1F22CCFE377995D8E65A4612E5F8CBA880FD74FC4F21D216` |
| osf.locomotion.json | `716D93B6CC6DC2962113395FD3754AA2F008FCB65F2A7583795C400FAB19BACA` |
| Locomotion.ozzpack | `44FF5FEC4A73784F98A855B7293F000EC871969CC0E57812A319611208F352FE` |

### Offline results

- The [resolver and stop replays](#resolver-comparison) reproduced Phase 2 byte for byte. All 18 stock and tuned profiles, 26,518 samples in 80 stops and the 549 original zigzags matched. The [weight transfer sweep](#regression-checks) passed again in all 8,052 cases.
- [MovementRanges](../../../tests/SettingsTest.cpp) exercised each step in all nine named style and speed combinations at 240 Hz. The time to reach 90% speed, distance after release and time to turn 80° at jog or sprint changed in the advertised direction. The approach reached its target within 0.01 m/s. Movement and prediction used identical velocities and yaw rates. Custom reproduced the three named triples and their tuning.
- [Forward loop checks](../../../tests/MatchingTest.cpp) in `626b44c` covered every 0.01 m/s step on every frame of the three straight loops. Neither cadence nor stride decreased as the target increased. Walking required 0.886–1.000× stride (61 speeds × 124 frames), jogging 1.000–1.149× (118 × 88) and sprinting 1.000–1.117× (178 × 69). Both builds passed. See `gaits.log` and `gaits-root.log`. This measures the solver's requested stride before contact and pose blending.
- [Jump handoff](../../../tests/AirborneTest.cpp) covers edits in both directions, falls, one touchdown per native landing, a quick second jump and cancellation. [Wall contact](../../../tests/BodyDynamicsTest.cpp) retains obstruction handling while the visual weight fades.
- All 20 isolated and 21 integrated C++ targets passed. The Python workbench and feel suites passed 48 and 27 tests respectively. Local evidence is in `build/p5/` under `kitE.*`, `rootE.log`, `motionE.log`, `weightE.log`, `menuE.log` and `customE.log`.

### Stopping distance and Custom speeds

**95–120%** is the common stopping distance range. With the proposed 80–120% range, 11 Snappy jogs at 80%, 85% or 90% failed the existing plant, recovery or foot lock checks (`menuB.log`). At 95%, a finer sweep found 26 failures from 4.50 to 4.62 m/s at 30 Hz (`menuD.log`). Interpolating stop selection thresholds between the Matched and Vanilla speeds removed the abrupt switch at 4.50 m/s. The acceptance limits stayed fixed.

[Run the full sweep](../WORKBENCH.md#offline-tests) with `--menu-stops`. All 11,928 cases passed in both builds at 30, 60, 120 and 144 Hz.

| Cases | Inputs |
| ---: | --- |
| 432 | Walk and jog, three styles, three named speeds and all six stopping distance steps |
| 5,832 | Walk and jog, three styles, 27 low/mid/high Custom triples, three acceleration and weight pairings and three stopping distances |
| 5,664 | Snappy jog at every 0.01 m/s from 3.83 to 5.00, all six stopping distances, clothing with zero weight transfer and a suit at 105% |

### Live checks with the complete menu

Job `a8edabaf5936460baf3a31d918f1352a` on runner-lan loaded the release DLL and pack above. A private observer used the Settings SDK to set and read back values. The Character Bus and actor recordings covered 2,861 samples, with a maximum gap of 43.4 ms. All 26 checkpoints passed and the session removed its fixtures.

The first jog used minimum body and movement sliders and Custom speeds of 1.09 / 4.50 / 5.98 m/s. The return used maximum sliders and 1.69 / 5.00 / 7.75 m/s. Each measurement uses horizontal displacement and elapsed time over the final 18 samples of one hold. These runs checked jog speed only. The [repeated travel comparison](#matched-travel-in-starfield) used the earlier body build.

| Style | Target 4.50 m/s | Target 5.00 m/s |
| --- | ---: | ---: |
| Responsive | 4.495 | 5.011 |
| Snappy | 4.516 | 4.997 |
| Weighted | 4.508 | 5.017 |

Reset restored Responsive and the measured jog returned to 3.837 m/s (Matched target 3.83). The largest absolute error in these seven holds was below 0.4%.

With jump animations disabled, the first jump rose 1.36 m. OSF released its pose over about 150 ms and stayed out of its jump and landing phases. Re-enabling animations about 280 ms after takeoff left Starfield in control until the player returned to the floor. The next jump rose 1.34 m and showed one OSF jump start, one landing and a return to grounded. The test also toggled wall bracing in open space. Contact behavior was checked offline.

### Local release preflight

The Settings row exporter loaded all 23 editable controls from the staged release schema. All 14 sliders matched the declared minimum, maximum, step and default. See `build/p6/rows.json`.

The Settings 1.3.1 native store loaded the same schema in four separate processes per endpoint. The first checked defaults, the second wrote all 23 choices, the third read them back and reset the mod, and the fourth checked defaults again. Both passes used Custom speeds, inverted switches and every slider at one end of its range. The minimum pass used Snappy and the maximum pass used Weighted. All eight checks passed. The local fixture is `build/p2/host/tests/loco-store.cpp`, with results in `build/p6/store.log`, `min.json` and `max.json`. This checks file persistence independently of Starfield and its menu.

On the local Ryzen 9 7950X, `xmake bench --suite=matching,pipeline_e2e --no-pin` recorded zero heap allocations across 31 benchmarks. The highest mean was 18.89 µs for a holstered run search, and the highest p95 was 23.01 µs for a 180° reversal. See `build/p6/bench.json`. The [live timing runs](#local-live-performance) cover more than 13,000 player frames per route.

### Local in-game menu and restart

December 19, 2026 · Steam 1.16.244.0 · Settings 1.3.1. The local watcher launched isolated games with the packed release DLL (`57FB11ED`), INI (`380AA083`) and pack (`44FF5FEC`). These are SHA-256 prefixes. The four-file stage is under `build/p6/local/build/release/dist`. The Settings test host redirected preferences to each run's directory. The detailed checks used a menu build with extra state reporting. The shipping menu check used the release SWFs with the same isolated host.

Look under `build/p6/local/artifacts/game-tests/<id>-LocomotionFeelResponsive` for screenshots, input events, the scenario source and `result.json`. The folder suffix identifies the launcher. The selected style can change during a run.

| Local run ID | Observation |
| --- | --- |
| `20261219-172858-867` | Using F10 and keyboard navigation, changed all 14 sliders, both selectors, jump animations and wall bracing. All 18 values agreed on disk, after reopening and after restarting Starfield (60400 → 49444). The file hash stayed unchanged. Reset Head follows camera from 95% to 100% and resumed movement. |
| `20261219-174956-767`, `20261219-175413-724` | Read all five shortened labels at large and normal text sizes. The three speed labels retain m/s and Custom only. The normal-text capture reached the last row, then the driver tried to navigate down to an offscreen earlier row. Count only the screenshots from that run. |
| `20261219-180033-850` | Physical controller input recorded Right and Left on Acceleration. The value went from 100% to 105% and back to 100%. Controller prompts appeared. |
| `20261219-180248-465` | Mouse arrows selected Weighted and returned to Responsive. Dragged Stopping distance to 95% and 120%, then typed 97.5%. Bound Cycle movement style to F6. Holding it for 600 ms in gameplay switched once to Snappy. Reopening showed Snappy and 97.5%. The original ControlMap file matched its pre-test SHA-256 after cleanup. |
| `20261219-180433-179` | With the shipping menu, selected Weighted and 105% Acceleration. The preferences file matched byte for byte across restart (58620 → 19040). Both values were visible in `ship-movement.png` and `restored-movement.png`. |

Only five labels changed between the first schema (`716D93B6`) and the final one (`BE590302`). The controller, drag, hotkey and shipping menu tests used the final schema. An earlier controller timeout, foreground interruptions and incomplete navigation attempts are excluded. The harness removed the temporary profiles.

### Local animation review at the limits

Used the same packed DLL and spacesuit in the flat test cell, with Custom speeds active. Set all 14 sliders together to minimum, default or maximum. The observer checked the preset while the harness checked each stored setting against the schema. The minimum and default videos predate the five label changes. All longer foot measurements use the final schema.

| Evidence | Local run IDs |
| --- | --- |
| Minimum, default and maximum | `20261219-174121-936`, `20261219-174708-869`, `20261219-174956-767` |
| Minimum and maximum with longer approaches and foot positions | `20261219-180624-767`, `20261220-001514-162` |
| Repeat trials at minimum and maximum | `20261220-000632-403`, `20261220-001056-845` |

Reviewed sampled frames from 18 clips, aligned by release, plus full-speed cuts. The comparisons in `build/p6/review` are muted. The individual clips retain game audio. Sampled footfalls and landings had no obvious doubles or gaps. Snappy settled earlier than Weighted. The sampled turns and landings showed no abrupt knee or hip reversal, repeated pivot or extra touchdown. The flat surface does not exercise slope posture. This test cannot isolate a single body control or establish clearance for other suits.

The independent observer recorded ankle and toe positions on repeated runs. Each row gives median speed in m/s over three holds per gait. The walk and sprint medians include one forward approach and a forward and return pair. Jogs lasted 6.0, 6.1 and 6.2 seconds. Speed uses the 1.6 s ending 100 ms before release. The last column uses the [settled jog](#longer-steady-jogs) interval from 2.2 to 5.8 s after key down.

| Slider positions | Style | Walk | Jog | Sprint | Settled steps/min |
| --- | --- | ---: | ---: | ---: | ---: |
| Minimum | Responsive | 1.084 | 3.813 | 5.954 | 164.84 |
| Minimum | Snappy | 1.084 | 3.809 | 5.946 | 164.84 |
| Minimum | Weighted | 1.085 | 3.809 | 5.946 | 164.38 |
| Maximum | Responsive | 1.680 | 4.978 | 7.706 | 186.92 |
| Maximum | Snappy | 1.684 | 4.981 | 7.728 | 187.50 |
| Maximum | Weighted | 1.687 | 4.977 | 7.715 | 186.34 |

All 54 speeds were within 0.79% of the Custom targets (1.09 / 3.83 / 5.98 and 1.69 / 5.00 / 7.75 m/s). The three-trial cadence medians differed by at most 1.22% from the three-style median at each speed. This compares Custom endpoints across styles. The named-profile control remains separate.

Weighted at minimum recorded 165.75 steps/min in a single 3.7 s approach, 2.49% above the style median. The repeated jogs were 2.21% above the median in the early 1.4–3.3 s window and 0.27% below it once settled. The early difference persists. There was no sustained miss. See `build/p6/endpoints.json` and the individual `foot-results.json` files. Interrupted runs are excluded.

#### Walk-stop follow-up

The [low-toe check](#checking-the-walk-release-in-game) uses a 12.5 cm ankle cutoff. Its worst readings over three walks were 1.14 / 0.25 / 0.21 cm at minimum and 0.18 / 0.26 / 0.41 cm at maximum, in Responsive / Snappy / Weighted order. With a 17 cm cutoff that includes heel rise, the largest retreats were 18.42 cm for Snappy at minimum and 13.90 cm for Snappy at maximum. The old three-run Matched and Vanilla samples used different approach lengths and foot phases.

Compared both directions from the side at the same 1.09 m/s Custom walk speed. Runs `20261220-002124-134` and `20261220-002445-774` used neutral and minimum tuning respectively. Both held each direction for 8.05 s. The 66 ms gap in the minimum run fell between takes. All release windows passed the existing sample coverage checks.

| Style | Low toe, neutral → minimum (cm) | Including heel rise, neutral → minimum (cm) |
| --- | --- | --- |
| Responsive | 0.24 / 1.75 → 0.31 / 0.81 | 12.06 / 9.43 → 11.05 / 0.81 |
| Snappy | 0.29 / 0.32 → 0.22 / 0.18 | 11.51 / 7.58 → 14.21 / 15.93 |
| Weighted | 0.12 / 0.14 → 0.15 / 0.18 | 0.12 / 0.14 → 1.65 / 1.51 |

The baseline return showed about 16 cm of backward travel in 142 ms as the ankle rose from 13.0 to 16.3 cm. See the second Snappy stop around 19.6 s in `build/p6/review/Walk-stops.mp4`. The low-toe check missed most of the motion.

#### Slow Snappy walk-stop correction

The outgoing loop pulled the trailing boot back while the capsule braked, before the incoming heel took support. An ankle pin alone also let the ball move back as the heel rose. For straight, flat Snappy walks below Matched speed, `171cdf0` carries the last low toe position through the handoff and eases toward the recorded stance as the heel lifts. The slider ranges and braking model are unchanged.

Repeated both 8.05 s walks on this PC with release DLL `6D1FA14D`, the same pack `44FF5FEC` and the original slider values. Local runs `20261220-010654-885` (minimum) and `20261220-010906-572` (neutral) loaded the expected DLLs and removed their temporary profiles. The test build excluded the unrelated slide work in progress. Each cell shows the worst continuous toe retreat across both feet, outbound / return, including heel rise. Units are cm.

| Style | Minimum before → after | Neutral before → after |
| --- | --- | --- |
| Responsive | 11.05 / 0.81 → 11.74 / 0.93 | 12.06 / 9.43 → 12.07 / 14.40 |
| Snappy | 14.21 / 15.93 → 0.18 / 0.20 | 11.51 / 7.58 → 0.30 / 0.34 |
| Weighted | 1.65 / 1.51 → 0.09 / 0.17 | 0.12 / 0.14 → 0.29 / 0.29 |

**The two Snappy minimum stops passed visual review.** At release, the trailing ankle was 14.8–16.0 cm behind the capsule before and 15.1–15.7 cm behind afterward. In the aligned frames the boot rolls up without the previous backward scrape. No new hitch was visible in the Responsive or Weighted comparisons. Live foot phase varies, particularly on the Responsive return. Compare the fixed-timing traces below for regressions. Local quarter-speed clips under `build/p7/review` include `Snappy-minimum.mp4` and each tuning's `Walk-stops.mp4` in `SideLow` and `SideNeutral`.

- The matching test now checks 7.35, 8.00, 8.05 and 8.10 s releases from idle at 30, 60, 120 and 144 Hz. It measures continuous passes lasting at least 30 ms in the first 350 ms, with ankle height ≤17 cm and toe height ≤2.5 cm. The 2 cm limit caught 15 of 16 cases before the fix. All 16 passed afterward, worst 0.42 cm.
- A wider diagnostic sweep of 47 release ticks per rate reduced peak retreat from 29.3 to 4.0 cm. Four of 188 cases still exceeded 2 cm, down from 75. These were 429 ticks at 60 Hz, 858 at 120 Hz and 1,033 and 1,236 at 144 Hz. See `build/p7/ref188.log` and `new13.log`.
- All 80 reference stops reproduced the same 26,518 samples (SHA-256 `C90B079B8D59031891073737FC26BF06090B30444330FF4EF0B0914E03F16A3E`). All 11,928 menu and 8,052 body cases passed, along with matching, foot lock, motion quality and settings tests.
- A separate 176-case slow Custom replay varied release timing around 8.05 s for Responsive and Weighted, using neutral and minimum acceleration, stopping distance and weight transfer. Before and after CSVs in `build/p7/controls-*.csv` matched byte for byte (SHA-256 `1EEF14B6109F89D42CADD60ECF88EC0D0F56116A5AB1F845D7C60B960FE76CC9`). Both builds passed 174 cases. At 30 Hz and minimum tuning, Responsive releases after 241 and 242 ticks had 1.55 and 1.56 cm of braking toe drift against the existing 1.50 cm limit. This measures the incoming foot after support starts.

### Local live performance

Used a separate packed profiling DLL (`241BA867`) with Responsive and Custom speeds. After one warm-up, each run repeated the same jog, camera orbit, sprint cut and reversal six times. Recentring between repetitions took slightly different amounts of time. The profiler captured about 120 frames per second, with zero reported wall gaps and zero observed allocations. See each run's `timings.json`.

| Tuning | Local run ID | Player frames | Plugin mean / p95 (µs) | Native compose mean / p95 (µs) | Plugin frames over 300 µs |
| --- | --- | ---: | ---: | ---: | ---: |
| Neutral | `20261220-002657-131` | 13,093 | 40.61 / 61.73 | 63.62 / 81.70 | 4 |
| Maximum | `20261220-003004-150` | 13,465 | 40.51 / 65.30 | 62.88 / 87.07 | 0 |

Both runs passed the 300 µs mean and p95 budget. The worst individual frames were 596.6 µs at neutral and 291.0 µs at maximum. This is a paired timing check for Responsive. Snappy and Weighted were included in the release movement tests.

### Remaining release checks

Review wall contacts, footwear, outfit clearance, both rigs, replacement packs and the [compatibility cases](../MANUAL_TESTING.md#manual-test-cases) in game. Follow up on the two Responsive 30 Hz cases and the four remaining Snappy timing outliers in the [slow walk review](#slow-snappy-walk-stop-correction). The wider [release matrix](SETTINGS_PLAN.md#release-sign-off) remains open.
