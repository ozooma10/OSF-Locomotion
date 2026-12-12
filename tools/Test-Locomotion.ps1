#requires -Version 7.2
<#
.SYNOPSIS
    Automated interactive live-game test runner for OSF Locomotion (Phase 3+).
.DESCRIPTION
    Reuses OSF Test Harness's disposable MO2 profile/mod machinery, isolated
    fixture save, OSFTestHarness.dll handshake, and OSFTestInput.exe to drive
    standing 360-degree mouse orbit, WASD camera-relative jogs, W->S 180-degree
    reversal, and weapon draw/sheath while recording OSF Locomotion CSV telemetry.
    -Workbench runs the input regression scenarios instead of the screenshot
    suite, using a private DLL with a simulated stick and a disposable save.
    -Stress includes the workbench and twelve additional movement scenarios.
    -SprintCurves isolates the three sprint circles on a fresh fixture.
#>
[CmdletBinding()]
param(
    [switch]$Interactive,
    [switch]$Workbench,
    [switch]$Stress,
    [switch]$SprintCurves,
    [switch]$SkipBuild,
    [switch]$KeepGame,
    [string]$HarnessRoot = 'C:\Modding\Starfield\OSF Test Harness'
)

$ErrorActionPreference = 'Stop'
if ($Stress -and $SprintCurves) { throw 'Select either -Stress or -SprintCurves.' }
if ($Stress -or $SprintCurves) { $Workbench = $true }
if (-not $Interactive) {
    throw '[blocked] Test-Locomotion.ps1 sends foreground keyboard/mouse input and requires explicit -Interactive.'
}

$ProjectRoot = Split-Path $PSScriptRoot -Parent
$HarnessRoot = [IO.Path]::GetFullPath($HarnessRoot)
# Read configured roots before preflight. The harness scripts own process
# identity, fixture and temporary-directory checks for both test modes.
. (Join-Path $HarnessRoot 'scripts\Common.ps1')
. (Join-Path $HarnessRoot 'scripts\Environment.ps1')
. (Join-Path $HarnessRoot 'scripts\Reports.ps1')
$PayloadSource = Join-Path $script:ModRoot 'OSF Locomotion'
$scenarioName = if ($Workbench) { 'LocomotionWorkbench' } else { 'LocomotionPhase3' }
if ($Workbench) {
    if ($KeepGame) { throw '[blocked] Workbench gameplay must be disposable.' }
    $workbenchSource = Join-Path $ProjectRoot 'build\workbench\bin\OSF Locomotion.dll'
    Add-Type -Path (Join-Path $PSScriptRoot 'workbench\MovementInput.cs')
    . (Join-Path $PSScriptRoot 'workbench\RunLive.ps1')
}

if (-not $SkipBuild) {
    Write-Host '[LocomotionTest] Building and unit-testing OSF Locomotion...'
    Push-Location $ProjectRoot
    try {
        if ($Workbench) { & xmake build 'OSF Locomotion Workbench' } else { & xmake }
        if ($LASTEXITCODE -ne 0) { throw "[blocked] xmake build failed (exit $LASTEXITCODE)" }
        & xmake test
        if ($LASTEXITCODE -ne 0) { throw "[blocked] xmake test failed (exit $LASTEXITCODE)" }
        if ($Workbench) {
            & python -m unittest discover -s tools/workbench
            if ($LASTEXITCODE -ne 0) { throw '[failed] Workbench analyzer tests failed.' }
        }
    } finally {
        Pop-Location
    }
}

foreach ($required in @(
    (Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll'),
    (Join-Path $HarnessRoot 'build\bin\OSFTestHarness.dll'),
    (Join-Path $HarnessRoot 'build\bin\OSFTestInput.exe'),
    (Join-Path $HarnessRoot 'fixtures\fixture.json')
)) {
    if (-not (Test-Path -LiteralPath $required -PathType Leaf)) {
        throw "[blocked] Missing required binary or fixture: $required"
    }
}

if ($Workbench) {
    if (-not (Test-Path -LiteralPath $workbenchSource -PathType Leaf)) {
        throw '[blocked] Build the isolated workbench target before using -SkipBuild.'
    }
    $null = Get-Command python -ErrorAction Stop
}
$script:AllowInteractive = $true
$script:Config.TestProfile = 'OSF Locomotion Testing'
$script:ProfileRoot = Join-Path $script:Config.MO2 ('profiles\' + $script:Config.TestProfile)
$script:HarnessModName = 'OSF Locomotion Testing - Harness'
$script:AutoLoadModName = 'OSF Locomotion Testing - Auto Load'
$script:PayloadModName = 'OSF Locomotion Testing - Payload'
$script:OutputModName = 'OSF Locomotion Testing Output'
$script:StateRoot = Join-Path $script:HarnessRoot 'state\locomotion'
$script:SavePrefix = 'OSFLocomotionTestingFixture'
$script:ArtifactRoot = Join-Path $ProjectRoot 'artifacts\game-tests'

[IO.Directory]::CreateDirectory((Join-Path $script:HarnessRoot 'state')) | Out-Null
[IO.Directory]::CreateDirectory($script:StateRoot) | Out-Null
[IO.Directory]::CreateDirectory($script:ArtifactRoot) | Out-Null

$lock = $null
$outcome = 'blocked'
$message = 'Aborted before completion.'
$capturedCsv = $null
$analyzerExit = 1

function Send-MouseOrbit([int]$StepDx, [int]$Steps, [int]$IntervalMs = 35) {
    for ($i = 0; $i -lt $Steps; $i++) {
        $null = Invoke-Input 'move' @('--dx', [string]$StepDx, '--dy', '0')
        Start-Sleep -Milliseconds $IntervalMs
    }
}

function Drop-Marker {
    Send-Key 119 60  # VK_F8
    Start-Sleep -Milliseconds 150
}

function Start-BurstCapture([string]$Name, [int]$Frames = 6, [int]$IntervalMs = 110) {
    $game = Get-OwnedGame
    if (-not $game) { throw '[blocked] Owned game has exited before burst capture.' }
    $id = Get-ProcessIdentity $game
    $helper = Join-Path $script:HarnessRoot 'build\bin\OSFTestInput.exe'
    $outPath = Join-Path $script:Run.path "$Name.png"
    $argsList = @(
        'capture',
        '--pid', [string]$id.pid,
        '--start-filetime', $id.processStartFileTime,
        '--path', ('"' + $outPath + '"'),
        '--frames', [string]$Frames,
        '--interval-ms', [string]$IntervalMs,
        '--timeout-ms', '15000'
    )
    return Start-Process -FilePath $helper -ArgumentList $argsList -NoNewWindow -PassThru
}

function Wait-BurstCapture($Proc, [string]$Label) {
    if ($Proc) {
        $null = $Proc.WaitForExit(16000)
        if (-not $Proc.HasExited) {
            try { $Proc.Kill() } catch {}
            Write-Warning "[LocomotionTest] Burst capture '$Label' timed out."
        } elseif ($Proc.ExitCode -ne 0) {
            Write-Warning "[LocomotionTest] Burst capture '$Label' exited with code $($Proc.ExitCode)."
        } else {
            Write-Host "[LocomotionTest] Captured burst '$Label' -> $($script:Run.path)"
        }
    }
}

try {
    try {
        $lock = [IO.File]::Open(
            (Join-Path $script:HarnessRoot 'state\runner.lock'),
            [IO.FileMode]::OpenOrCreate,
            [IO.FileAccess]::ReadWrite,
            [IO.FileShare]::None)
    } catch {
        throw '[blocked] Another OSF Test Harness runner is currently holding runner.lock.'
    }

    if (@(Get-GameProcess).Count) {
        throw '[blocked] Starfield is already running. Close it before running automated tests.'
    }

    $null = Start-RunArtifacts $scenarioName
    Write-Host "[LocomotionTest] Artifacts $($script:Run.path)"
    if ($Workbench) {
        $sourceCopy = Join-Path $script:Run.path 'scenario-source\locomotion'
        [IO.Directory]::CreateDirectory($sourceCopy) | Out-Null
        Copy-Item -LiteralPath $PSCommandPath -Destination $sourceCopy
        Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'workbench') -File |
            Copy-Item -Destination $sourceCopy
        Push-Location $ProjectRoot
        try {
            $matrix = & 'build/windows/x64/releasedbg/osf-locomotion-workbench-test.exe'
            if ($LASTEXITCODE -ne 0 -or @($matrix).Count -ne 20) { throw '[failed] Offline input matrix incomplete.' }
            @('case,hz,result') + $matrix | Set-Content -LiteralPath (Join-Path $script:Run.path 'offline.csv')
            if ($Stress) {
                $soak = & 'build/windows/x64/releasedbg/osf-locomotion-stress-test.exe'
                if ($LASTEXITCODE -ne 0 -or @($soak).Count -ne 36) { throw '[failed] Movement stress matrix incomplete.' }
                $columns = 'preset,hz,scale,frames,denied_ticks,sprint_target,mixed_peak,curve_peak,curve_rad_s,peak_frame,above_sprint,result'
                @($columns) + $soak | Set-Content -LiteralPath (Join-Path $script:Run.path 'stress.csv')
            }
        } finally { Pop-Location }
    }
    $script:SaveRoot = Assert-ChildPath (Join-Path $script:GameDocuments $script:SavePrefix) (Join-Path $script:GameDocuments ($script:SavePrefix + '\' + $script:Run.id))
    $script:Run.saveDirectory = $script:SaveRoot

    # Close idle MO2 normally before preparing temporary profile.
    $moExe = Join-Path $script:Config.MO2 'ModOrganizer.exe'
    foreach ($mo in @(Get-Process -Name ModOrganizer -ErrorAction SilentlyContinue | Where-Object { $_.Path -eq $moExe })) {
        $null = $mo.CloseMainWindow()
        if (-not $mo.WaitForExit(10000)) {
            throw '[blocked] Idle MO2 could not close normally before profile preparation.'
        }
    }

    # Prepare disposable MO2 profile and staged mod directories (auto-cleaned by Finish-RunArtifacts).
    $sourceProfileDir = Join-Path $script:Config.MO2 ('profiles\' + $script:Config.SourceProfile)
    if (-not (Test-Path -LiteralPath (Join-Path $sourceProfileDir 'modlist.txt'))) {
        throw "[blocked] Source profile missing: $sourceProfileDir"
    }

    Assert-TemporaryMO2Reuse $script:ProfileRoot
    New-TemporaryMO2Directory profiles $script:ProfileRoot
    foreach ($file in Get-ChildItem -LiteralPath $sourceProfileDir -File) {
        Copy-Item -LiteralPath $file.FullName -Destination $script:ProfileRoot -Force
    }
    Write-JsonFile (Join-Path $script:ProfileRoot '.osf-test-harness.json') @{
        harnessRoot = $script:HarnessRoot
        scenario = $scenarioName
        sourceProfile = $script:Config.SourceProfile
        createdAt = [DateTimeOffset]::UtcNow.ToString('o')
    }

    $tempMods = @($script:OutputModName, $script:PayloadModName, $script:HarnessModName, $script:AutoLoadModName)
    foreach ($mod in $tempMods) {
        $dest = Assert-ChildPath $script:ModRoot (Join-Path $script:ModRoot $mod)
        Assert-TemporaryMO2Reuse $dest
        New-TemporaryMO2Directory mods $dest
    }

    # Stage OSF Locomotion payload, OSFTestHarness.dll, and Auto Load.
    Copy-Tree $PayloadSource (Join-Path $script:ModRoot $script:PayloadModName)
    if ($Workbench) {
        $target = Join-Path $script:ModRoot ($script:PayloadModName + '\SFSE\Plugins')
        $script:WorkbenchDll = Join-Path $target 'OSF Locomotion.dll'
        Copy-Item -LiteralPath $workbenchSource, ([IO.Path]::ChangeExtension($workbenchSource,'pdb')) -Destination $target -Force
        Copy-Item -LiteralPath (Join-Path $ProjectRoot 'assets\dev\OSF Locomotion.ini') -Destination $target -Force
        $script:Run.workbenchSha256 = (Get-FileHash -LiteralPath $script:WorkbenchDll).Hash
        Assert-Test ($script:Run.workbenchSha256 -eq (Get-FileHash -LiteralPath $workbenchSource).Hash) 'Private workbench DLL hash matches build'
    }
    $harnessPluginDir = Join-Path $script:ModRoot ($script:HarnessModName + '\SFSE\Plugins')
    [IO.Directory]::CreateDirectory($harnessPluginDir) | Out-Null
    foreach ($f in @('OSFTestHarness.dll', 'OSFTestHarness.pdb')) {
        $src = Join-Path $script:HarnessRoot ('build\bin\' + $f)
        if (Test-Path -LiteralPath $src) {
            Copy-Item -LiteralPath $src -Destination $harnessPluginDir -Force
        }
    }
    $autoLoadSrc = Join-Path $script:ModRoot 'Auto Load'
    if (-not (Test-Path -LiteralPath $autoLoadSrc)) {
        $autoLoadSrc = Join-Path $script:ModRoot 'OSF Testing - Auto Load'
    }
    Copy-Tree $autoLoadSrc (Join-Path $script:ModRoot $script:AutoLoadModName)

    # Build clean modlist: enable our staged mods, disable Stride (DyMC), live OSF Locomotion, and other harness/RE mods.
    $disableNames = @(
        'Stride - Dynamic Movement and Camera',
        'OSF Locomotion',
        'OSF Locomotion Release',
        'OSF Locomotion Profiling',
        'OSF RE',
        'Auto Load',
        'OSF Test Harness',
        'OSF Testing - Auto Load',
        'OSF Testing - Settings',
        'OSF Testing - Character Studio',
        'OSF Testing Output',
        'OSF Settings',
        'OSF Settings Slim',
        'CharacterStudio',
        'CK Output'
    )
    $sourceLines = @(Get-Content -LiteralPath (Join-Path $sourceProfileDir 'modlist.txt'))
    $filtered = foreach ($line in $sourceLines) {
        $trimmed = $line.TrimStart('+', '-')
        if ($trimmed -in $tempMods) { continue }
        if ($line.StartsWith('+') -and $trimmed -in $disableNames) {
            '-' + $trimmed
        } else {
            $line
        }
    }
    $finalModlist = @($tempMods | ForEach-Object { '+' + $_ }) + @($filtered)
    [IO.File]::WriteAllLines((Join-Path $script:ProfileRoot 'modlist.txt'), $finalModlist, [Text.UTF8Encoding]::new($false))

    # Configure isolated saves + local INIs.
    $settingsIni = Join-Path $script:ProfileRoot 'settings.ini'
    Set-IniValue $settingsIni 'General' 'LocalSaves' 'false'
    Set-IniValue $settingsIni 'General' 'LocalSettings' 'true'
    Set-IniValue $settingsIni 'custom_overwrites' ($script:Config.Executable.Replace(' ', '%20')) $script:OutputModName

    $customIni = Join-Path $script:ProfileRoot 'StarfieldCustom.ini'
    Set-IniValue $customIni 'Archive' 'bInvalidateOlderFiles' '1'
    Set-IniValue $customIni 'Archive' 'sResourceDataDirsFinal' ''
    $saveRel = [IO.Path]::GetRelativePath($script:GameDocuments, $script:SaveRoot) + '\'
    Set-IniValue $customIni 'General' 'sLocalSavePath' $saveRel
    Set-IniValue (Join-Path $script:ProfileRoot 'Starfield.ini') 'General' 'sLocalSavePath' $saveRel
    foreach ($k in @('bSaveOnPause', 'bSaveOnTravel', 'bSaveOnWait', 'bSaveOnRest')) {
        Set-IniValue (Join-Path $script:ProfileRoot 'StarfieldPrefs.ini') 'GamePlay' $k '0'
    }

    $saveDir = Assert-ChildPath $script:GameDocuments $script:SaveRoot
    [IO.Directory]::CreateDirectory($saveDir) | Out-Null
    Write-JsonFile (Join-Path $saveDir '.osf-test-harness.json') @{ harnessRoot = $script:HarnessRoot }

    Write-Host '[LocomotionTest] Launching Starfield via MO2 (isolated profile, Stride disabled)...'
    $state = Start-TestGame -RequiredTestMods @($script:HarnessModName, $script:AutoLoadModName, $script:PayloadModName) -RefocusAfterLoad
    Assert-Test ($state.loaded -and -not $state.snapshotStale) 'Loaded baseline gameplay in isolated profile' $state

    # Ensure full-body 3rd-person camera (scroll wheel down repeatedly to max zoom-out so feet & ground are visible).
    Write-Host '[LocomotionTest] Ensuring full-body 3rd-person camera...'
    $null = Invoke-Input 'focus'
    Start-Sleep -Milliseconds 250
    for ($i = 0; $i -lt 16; $i++) {
        $null = Invoke-Input 'wheel' @('--dy', '-120')
        Start-Sleep -Milliseconds 70
    }
    Start-Sleep -Milliseconds 400
    $null = Invoke-Input 'focus'
    Start-Sleep -Milliseconds 150

    if ($Workbench) {
        Invoke-LocomotionWorkbench -Stress:$Stress -SprintCurves:$SprintCurves
        $outcome = 'passed'
        $message = 'Input assertions passed. See workbench.md for coverage and observations.'
        $review = (Read-JsonFile (Join-Path $script:Run.path 'workbench.json')).checks
        foreach ($key in $review.Keys) {
            if ($review[$key][0] -eq 'review') { $message += " Review $key ($($review[$key][1]))." }
        }
    } else {
    # --- Visual Side-by-Side Screenshot Suite (OSF Locomotion ON vs Vanilla F6 OFF) ---
    Write-Host '[LocomotionTest] Capturing visual comparison screenshots (MM ON vs Vanilla F6 OFF)...'
    # Orbit ~80 deg and pitch slightly down so camera frames full body head-to-toe in 3/4 side profile.
    Send-MouseOrbit -StepDx 75 -Steps 9 -IntervalMs 35
    for ($i = 0; $i -lt 4; $i++) {
        $null = Invoke-Input 'move' @('--dx', '0', '--dy', '35')
        Start-Sleep -Milliseconds 30
    }
    Start-Sleep -Milliseconds 350
    try { $null = Save-Capture '01_mm_idle_3q' } catch { Write-Warning "01_mm_idle_3q warning: $_" }

    # Jog sideways across camera (D) while capturing 8 mid-stride frames (OSF Locomotion ON).
    $cap = Start-BurstCapture '03_mm_jog_side' 8 110
    Start-Sleep -Milliseconds 150
    Send-Key 68 1000
    Wait-BurstCapture $cap '03_mm_jog_side'
    Start-Sleep -Milliseconds 450

    # Toggle F6 OFF -> Vanilla Starfield comparison!
    Send-Key 117 80  # VK_F6 OFF
    Start-Sleep -Milliseconds 500
    try { $null = Save-Capture '02_vanilla_idle_3q' } catch { Write-Warning "02_vanilla_idle_3q warning: $_" }

    # Jog back the opposite way (A) while capturing 8 mid-stride frames (Vanilla Starfield).
    $cap = Start-BurstCapture '04_vanilla_jog_side' 8 110
    Start-Sleep -Milliseconds 150
    Send-Key 65 1000
    Wait-BurstCapture $cap '04_vanilla_jog_side'
    Start-Sleep -Milliseconds 450

    # Toggle F6 back ON for full telemetry + rear/pivot screenshots.
    Send-Key 117 80  # VK_F6 ON
    Start-Sleep -Milliseconds 450
    $null = Invoke-Input 'focus'
    Start-Sleep -Milliseconds 150

    $csvDir = Join-Path $script:GameDocuments 'SFSE\Logs\OSF Locomotion'
    $recordStartUtc = [DateTime]::UtcNow

    Write-Host '[LocomotionTest] Starting telemetry recording (F7)...'
    Send-Key 118 80  # VK_F7 start
    Start-Sleep -Milliseconds 350

    # Marker 1: Standing 360-degree mouse orbit
    Write-Host '[LocomotionTest] M1: Standing mouse orbit...'
    Drop-Marker
    Send-MouseOrbit -StepDx 80 -Steps 16 -IntervalMs 35
    Start-Sleep -Milliseconds 300

    # Marker 2: W (camera-forward) + rear 3/4 burst capture
    Write-Host '[LocomotionTest] M2: Hold W (850 ms) + rear capture...'
    Drop-Marker
    $cap = Start-BurstCapture '05_mm_jog_rear' 4 140
    Start-Sleep -Milliseconds 80
    Send-Key 87 850
    Wait-BurstCapture $cap '05_mm_jog_rear'
    Start-Sleep -Milliseconds 400

    # Marker 3: D (camera-right)
    Write-Host '[LocomotionTest] M3: Hold D (850 ms)...'
    Drop-Marker
    Send-Key 68 850
    Start-Sleep -Milliseconds 400

    # Marker 4: S (camera-back)
    Write-Host '[LocomotionTest] M4: Hold S (850 ms)...'
    Drop-Marker
    Send-Key 83 850
    Start-Sleep -Milliseconds 400

    # Marker 5: A (camera-left)
    Write-Host '[LocomotionTest] M5: Hold A (850 ms)...'
    Drop-Marker
    Send-Key 65 850
    Start-Sleep -Milliseconds 400

    # Marker 6: Mid-jog 180-degree reversal (W -> S immediately) + pivot burst capture
    Write-Host '[LocomotionTest] M6: 180-deg reversal (W 750 ms -> S 950 ms) + pivot capture...'
    Drop-Marker
    Send-Key 87 750
    $cap = Start-BurstCapture '06_mm_pivot' 6 120
    Send-Key 83 950
    Wait-BurstCapture $cap '06_mm_pivot'
    Start-Sleep -Milliseconds 450

    # Marker 7: Draw weapon (tap R) -> orbit -> sheath (hold R 650 ms) -> orbit
    Write-Host '[LocomotionTest] M7: Draw/orbit/sheath (tap R -> orbit -> hold R -> orbit)...'
    Drop-Marker
    Send-Key 82 80
    Start-Sleep -Milliseconds 800
    Send-MouseOrbit -StepDx 65 -Steps 8 -IntervalMs 35
    Start-Sleep -Milliseconds 250
    Send-Key 82 650
    Start-Sleep -Milliseconds 900
    Send-MouseOrbit -StepDx 65 -Steps 8 -IntervalMs 35
    Start-Sleep -Milliseconds 300

    Write-Host '[LocomotionTest] Stopping telemetry recording (F7)...'
    Send-Key 118 80  # VK_F7 stop + flush
    Start-Sleep -Milliseconds 700

    # Locate the flushed CSV.
    if (Test-Path -LiteralPath $csvDir) {
        $latest = Get-ChildItem -LiteralPath $csvDir -Filter 'locomotion_*.csv' -File |
            Where-Object { $_.LastWriteTimeUtc -ge $recordStartUtc.AddSeconds(-2) } |
            Sort-Object LastWriteTimeUtc -Descending |
            Select-Object -First 1
        if ($latest) {
            $capturedCsv = Join-Path $script:Run.path $latest.Name
            Copy-Item -LiteralPath $latest.FullName -Destination $capturedCsv -Force
            Write-Host "[LocomotionTest] Captured telemetry CSV: $capturedCsv"
        }
    }

    if (-not $capturedCsv) {
        throw '[failed] Telemetry CSV was not written after F7 stop.'
    }

    $outcome = 'passed'
    $message = 'Captured live Phase 3 telemetry run; see analyzer summary.'
    }
} catch {
    $errText = $_.Exception.Message
    if ($errText.StartsWith('[failed]')) { $outcome = 'failed' } else { $outcome = 'blocked' }
    $message = $errText
    Write-Warning $errText
} finally {
    if ($lock -and $script:Run -and $script:Session -and -not $KeepGame) {
        try { Stop-TestGame } catch { Write-Warning "Stop-TestGame warning: $_" }
    }
    try {
        Finish-RunArtifacts $outcome $message
        if ($Workbench -and $script:Run -and $script:Run.ContainsKey('temporaryMO2Journal') -and
            $script:Run.temporaryCleanup.status -ne 'removed') { $outcome = 'blocked' }
    } catch {
        if ($Workbench) { $outcome = 'blocked' }
        Write-Warning "Finish-RunArtifacts warning: $_"
    }
    if ($lock) {
        $lock.Dispose()
    }
}

if ($capturedCsv -and (Test-Path -LiteralPath $capturedCsv)) {
    Write-Host ''
    Write-Host '================ PHASE 3 TELEMETRY ANALYSIS ================'
    $analyzer = Join-Path $PSScriptRoot 'analyze_locomotion_run.py'
    & python $analyzer $capturedCsv
    $analyzerExit = $LASTEXITCODE
    Write-Host '============================================================'
    if ($outcome -eq 'passed' -and $analyzerExit -ne 0) {
        exit $analyzerExit
    }
}

if ($outcome -eq 'passed') { exit 0 }
elseif ($outcome -eq 'failed') { exit 1 }
else { exit 2 }
