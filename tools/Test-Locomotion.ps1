#requires -Version 7.2
<#
.SYNOPSIS
    Run OSF Locomotion tests in Starfield using a disposable MO2 profile.
.DESCRIPTION
    Requires -Interactive and foreground control. The default development run
    records orbit, movement, reversal and weapon transitions with seven markers.

    -Packed checks the staged release. Add -WithAnimation for scene playback
    and -MultiActor for both cast orders. -PeerScript overrides the peer fixture.
    -Packed -Powers Movement|Casting|Stacking|Impacts runs a Starborn course
    with OSFPowerProbe. Impacts also needs the private Papyrus fixture.

    -Workbench, -Stress and -SprintCurves use the instrumented DLL with loose
    clips or, with -Packed, the release pack. -Packed -Combat records combat
    transitions and accepts -WithAnimation. Add -SkipBuild, -CaptureMode Visual
    and a -CaptureId to film fists, a pistol, a rifle and a knife. -ReviewDll
    films another workbench build on the same route for comparison. Use -Walk
    instead of -Combat to film holstered walks, a jog and a sprint. -TurnLean
    sets that slider. -Idle without -Packed films the installed mod standing still.
    -Guns without -Packed films it with a pistol, a rifle and a heavy weapon.
    -FreePlay hands the installed mod to the player with those guns and records until
    Starfield closes. Add -Packed to play the staged release, or a ZIP named with
    -FeelArchive. The release records nothing. -Wall checks four side-on contacts from the pinned
    fixture. See docs/internal/WORKBENCH.md.

    -MeasureFeel Vanilla|Natural|Snappy|Weighted uses an independent
    recorder and requires -Packed -SkipBuild. Vanilla omits Locomotion.
    Add -TravelSpeeds for steady walking, jogging and sprinting with foot samples.
    -SpeedProfile selects Matched, FastSprint, Vanilla or Custom for a disposable preset or workbench run.
    -ReviewRoute adds a separate capture route to -MeasureFeel Natural or Vanilla.
#>
[CmdletBinding()]
param(
    [switch]$Interactive,
    [switch]$Handoffs,
    [ValidateSet('Vanilla','Natural','Snappy','Weighted')]
    [string]$MeasureFeel,
    [ValidateSet('Lateral','Recovery','Gym','Parkour','Neon','Settings','MenuResume')]
    [string]$ReviewRoute,
    [switch]$TraceOnly,
    [ValidateSet('Matched','FastSprint','Vanilla','Custom')]
    [string]$SpeedProfile,
    [ValidateRange(0.70,1.90)][double]$CustomWalkMps = 1.69,
    [ValidateRange(2.00,5.40)][double]$CustomJogMps = 3.83,
    [ValidateRange(5.75,10.00)][double]$CustomSprintMps = 5.98,
    [switch]$TravelSpeeds,
    [string]$FeelArchive,
    [switch]$Packed,
    [ValidateSet('Movement','Casting','Stacking','Impacts')][string]$Powers,
    [switch]$Combat,
    [switch]$Walk,
    [switch]$Idle,
    [switch]$Guns,
    [switch]$FreePlay,
    [ValidateRange(0,125)][int]$TurnLean = 100,
    [switch]$WithAnimation,
    [switch]$BundledFixtures,
    [switch]$MultiActor,
    [string]$PeerScript,
    [switch]$Workbench,
    [switch]$Stress,
    [switch]$AlignLane,
    [switch]$SprintCurves,
    [switch]$Wall,
    [ValidateSet('Standard','Visual','Precision')][string]$CaptureMode = 'Standard',
    [ValidatePattern('^[a-f0-9]{32}$')][string]$CaptureId,
    [string]$ReviewDll,
    [switch]$SkipBuild,
    [switch]$KeepGame,
    [switch]$AttachDevSession,
    [string]$DevQueueRoot = '',
    [string]$DevLeaseId = '',
    [string]$DevRunDir = '',
    [string]$HarnessRoot = (Join-Path $PSScriptRoot '..\..\OSF Test Harness')
)

$ErrorActionPreference = 'Stop'
if ($Handoffs -and (!$SkipBuild -or $Packed -or $Workbench -or $Stress -or $SprintCurves -or $Combat -or $Walk -or
    $Wall -or $AttachDevSession -or $KeepGame -or $WithAnimation -or $MeasureFeel -or $Powers)) {
    throw 'Use -Handoffs with -Interactive -SkipBuild alone for the deployed DLL and private step probe.'
}
if ($FreePlay -and (!$SkipBuild -or $Handoffs -or $Workbench -or $Stress -or $SprintCurves -or $Combat -or $Walk -or $Idle -or
    $Guns -or $Wall -or $AttachDevSession -or $KeepGame -or $WithAnimation -or $MeasureFeel -or $Powers -or $CaptureId)) {
    throw 'Use -FreePlay with -Interactive -SkipBuild, alone or with -Packed.'
}
if ($Powers -and (!$Packed -or $Workbench -or $Stress -or $Combat -or $Wall -or $SprintCurves -or $WithAnimation -or $MeasureFeel -or $FeelArchive)) {
    throw 'Use -Powers with the standalone packed release.'
}
if ($TraceOnly -and !$ReviewRoute) { throw 'Use -TraceOnly with a supplemental -ReviewRoute.' }
if ($AlignLane -and ((!$Stress -and !$MeasureFeel) -or $TravelSpeeds -or $ReviewRoute -or !$Packed -or $AttachDevSession -or $KeepGame)) {
    throw 'Use -AlignLane with a disposable packed stress or preset comparison and OSFFeelProbe.'
}
if ($BundledFixtures -and (!$Packed -or !$SkipBuild -or $KeepGame -or $AttachDevSession -or
    (!$WithAnimation -and $ReviewRoute -notin 'Gym','Parkour'))) {
    throw 'Bundled fixtures require a disposable packed integration run with -SkipBuild.'
}
if ($ReviewRoute -eq 'Settings') {
    if (!$CaptureId -or $CaptureMode -eq 'Standard' -or $TraceOnly -or $MeasureFeel -ne 'Natural' -or
        $Wall -or $Workbench -or $AttachDevSession -or $KeepGame) {
        throw 'Settings review requires a disposable Natural release with a capture ID and Visual or Precision video.'
    }
} elseif ($CaptureId) {
    if ($Packed -eq ($Idle -or $Guns) -or !$SkipBuild -or !($Wall -or $Combat -or $Walk -or $Idle -or $Guns) -or $WithAnimation -or $AttachDevSession -or $KeepGame -or $MeasureFeel) {
        throw 'Visual review requires -SkipBuild and either the installed mod with -Idle or -Guns, or the packed workbench with one of -Wall, -Combat or -Walk.'
    }
} elseif ($CaptureMode -ne 'Standard') { throw 'A visual test needs a unique capture ID.' }
if ($ReviewDll -and (!$CaptureId -or !($Combat -or $Walk -or $Guns))) { throw 'Use -ReviewDll with a filmed -Combat, -Walk or -Guns run.' }
if ($Walk) {
    if (!$CaptureId -or $CaptureMode -eq 'Standard' -or $Combat -or $Wall -or $Stress -or $SprintCurves) { throw 'Use -Walk alone, with -CaptureMode Visual and a capture ID.' }
    $Workbench = $true
} elseif ($PSBoundParameters.ContainsKey('TurnLean')) { throw 'Use -TurnLean with -Walk.' }
if ($Idle) {
    if (!$CaptureId -or $CaptureMode -eq 'Standard' -or $Walk -or $Combat -or $Wall -or $Stress -or $SprintCurves) { throw 'Use -Idle alone, with -CaptureMode Visual and a capture ID.' }
    $Workbench = $true
}
if ($Guns) {
    if (!$CaptureId -or $CaptureMode -eq 'Standard' -or $Idle -or $Walk -or $Combat -or $Wall -or $Stress -or $SprintCurves) { throw 'Use -Guns alone, with -CaptureMode Visual and a capture ID.' }
    $Workbench = $true
}
if ($Wall) {
    if ($Stress -or $SprintCurves -or $Combat) { throw 'Use -Wall as a separate workbench route.' }
    $Workbench = $true
}
if ($Combat) {
    if (-not $Packed -or $Stress -or $SprintCurves) { throw 'Use -Combat with -Packed by itself or with -WithAnimation.' }
    $Workbench = $true
}
if ($WithAnimation -and (-not $Packed -or (($Workbench -or $Stress -or $SprintCurves) -and -not $Combat))) {
    throw 'Use -WithAnimation with -Packed or -Packed -Combat.'
}
if ($Packed -and $KeepGame) { throw '[blocked] Packed gameplay tests must be disposable.' }
if ($Stress -and $SprintCurves) { throw 'Select either -Stress or -SprintCurves.' }
if ($Stress -or $SprintCurves) { $Workbench = $true }
if ($MultiActor -and (-not $Packed -or -not $WithAnimation -or $Workbench)) {
    throw 'Use -MultiActor with -Packed -WithAnimation on the release build.'
}
if (-not $Interactive) {
    throw '[blocked] Test-Locomotion.ps1 sends foreground keyboard/mouse input and requires explicit -Interactive.'
}
if ($AttachDevSession) {
    if ($Packed -or $MeasureFeel) {
        throw '[blocked] -Packed and -MeasureFeel require isolated sessions.'
    }
    if (-not $Workbench -and -not $Stress -and -not $SprintCurves -and -not $Wall) {
        $Workbench = $true
    }
}
$vanilla = $MeasureFeel -eq 'Vanilla'
if ($ReviewRoute -and ($MeasureFeel -notin 'Natural','Vanilla' -or $TravelSpeeds -or $SpeedProfile)) {
    throw 'Use -ReviewRoute with -MeasureFeel Natural or Vanilla and the default speed.'
}
if ($ReviewRoute -eq 'Parkour' -and $vanilla) { throw 'Parkour requires Locomotion.' }
if ($ReviewRoute -eq 'MenuResume' -and (!$TraceOnly -or $FeelArchive -or $KeepGame)) {
    throw 'MenuResume requires a disposable -TraceOnly run and the staged Locomotion schema.'
}
if ($SpeedProfile -ne 'Custom' -and ($PSBoundParameters.ContainsKey('CustomWalkMps') -or
    $PSBoundParameters.ContainsKey('CustomJogMps') -or $PSBoundParameters.ContainsKey('CustomSprintMps'))) {
    throw 'Individual gait speeds require -SpeedProfile Custom.'
}
if ($SpeedProfile -and -not ($Workbench -or ($MeasureFeel -and -not $vanilla))) {
    throw 'Use -SpeedProfile with a workbench route or a Locomotion feel preset.'
}
if ($TravelSpeeds -and -not $MeasureFeel) { throw 'Use -TravelSpeeds only with -MeasureFeel.' }
if ($FeelArchive -and -not ($MeasureFeel -or ($FreePlay -and $Packed))) { throw 'Use -FeelArchive only with -MeasureFeel or -FreePlay -Packed.' }
if ($MeasureFeel -and (-not $Packed -or -not $SkipBuild -or $Workbench -or $WithAnimation)) {
    throw 'Use -MeasureFeel with -Interactive -Packed -SkipBuild alone.'
}

$ProjectRoot = Split-Path $PSScriptRoot -Parent
$HarnessRoot = [IO.Path]::GetFullPath($HarnessRoot)
# Read configured roots before preflight. The harness scripts own process
# identity, fixture and temporary-directory checks for both test modes.
. (Join-Path $HarnessRoot 'scripts\Common.ps1')
. (Join-Path $HarnessRoot 'scripts\Environment.ps1')
. (Join-Path $HarnessRoot 'scripts\Reports.ps1')
. (Join-Path $PSScriptRoot 'workbench\RunResult.ps1')
# Signed relay jobs carry only the selected integration files in the project.
# Local runs continue to use the sibling builds and installed mods.
$integrationRoot = if ($BundledFixtures) { Join-Path $ProjectRoot 'build/integration' } else { Split-Path $ProjectRoot -Parent }
$integrationMods = if ($BundledFixtures) { Join-Path $integrationRoot 'mods' } else { $script:ModRoot }
$PayloadSource = Join-Path $script:ModRoot 'OSF Locomotion'
$scenarioName = if ($Workbench) { 'LocomotionWorkbench' } else { 'LocomotionTelemetry' }
if ($Packed) {
    $PayloadSource = Join-Path $ProjectRoot 'build\release\dist'
    $scenarioName = if ($Combat) { 'LocomotionPackedCombat' } elseif ($Walk) { 'LocomotionPackedWalk' } elseif ($Workbench) { 'LocomotionPackedWorkbench' } else { 'LocomotionRelease' }
    if ($WithAnimation) {
        $scenarioName += 'Animation'
        . (Join-Path $PSScriptRoot 'workbench\AnimationInterop.ps1')
        $composeProbe = Join-Path $integrationRoot 'OSF Animation\build\compose-probe\OSFComposeProbe.dll'
        $animationDll = Join-Path $integrationMods 'OSF Animation\SFSE\Plugins\OSF Animation.dll'
        $settingsDll = Join-Path $integrationMods 'OSF Settings\SFSE\Plugins\OSFSettings.dll'
        $pairProbe = $null
        if ($MultiActor) {
            $scenarioName += 'Pair'
            $pairProbe = Join-Path $ProjectRoot 'build\pair-probe\OSFPairProbe.dll'
            if (-not $PeerScript) {
                $PeerScript = Join-Path $integrationRoot 'OSF Animation\build\release-author-validation\Scripts\OSFAnimationSmoke.pex'
            }
            if ((Split-Path $PeerScript -Leaf) -ne 'OSFAnimationSmoke.pex' -or -not (Test-Path -LiteralPath $PeerScript -PathType Leaf)) {
                throw '[blocked] Supply -PeerScript with the Animation test fixture OSFAnimationSmoke.pex.'
            }
        }
        foreach ($file in $composeProbe, $animationDll, $settingsDll) {
            if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { throw "[blocked] Missing interop dependency $file" }
        }
    }
}
if ($Workbench) {
    if ($KeepGame) { throw '[blocked] Workbench gameplay must be disposable.' }
    $workbenchTarget = if ($Packed) { 'OSF Locomotion Packed Workbench' } else { 'OSF Locomotion Workbench' }
    $folder = if ($Packed) { 'packed-workbench' } else { 'workbench' }
    $workbenchSource = Join-Path $ProjectRoot "build\$folder\bin\OSF Locomotion.dll"
    if ($Idle -or $Guns) { $workbenchSource = Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll' }
    if ($ReviewDll) { $workbenchSource = (Resolve-Path -LiteralPath $ReviewDll).Path }
    Add-Type -Path (Join-Path $PSScriptRoot 'workbench\MovementInput.cs')
    . (Join-Path $PSScriptRoot 'workbench\RunLive.ps1')
}

function Drop-Marker {
    Send-Key 119 60  # VK_F8
    Start-Sleep -Milliseconds 150
}

if ($AttachDevSession) {
    if ([string]::IsNullOrWhiteSpace($DevQueueRoot) -or [string]::IsNullOrWhiteSpace($DevLeaseId)) {
        throw '[blocked] -AttachDevSession requires -DevQueueRoot and -DevLeaseId.'
    }
    . (Join-Path $HarnessRoot 'scripts\DevSession.ps1')
    $script:ArtifactRoot = if ($DevRunDir) { Split-Path $DevRunDir -Parent } else { Join-Path $ProjectRoot 'artifacts\game-tests' }
    [IO.Directory]::CreateDirectory($script:ArtifactRoot) | Out-Null
    $null = Start-RunArtifacts 'Locomotion-DevSession'
    $script:Run.sessionKind = 'shared-dev'
    $outcome = 'blocked'
    $message = 'Aborted before completion.'
    $exitCode = 2
    $attached = $false
    try {
        $devSession = Connect-DevSession -QueueRoot $DevQueueRoot -LeaseId $DevLeaseId -Interactive
        $attached = $true
        $locoMod = Assert-DevLoadedModule -DevSession $devSession -DllName 'OSF Locomotion.dll'
        $script:WorkbenchDll = [string]$locoMod.path
        Invoke-LocomotionWorkbench -AlignLane:$AlignLane -Stress:$Stress -Wall:$Wall -SprintCurves:$SprintCurves -Combat:$Combat -Walk:$Walk -WithAnimation:$WithAnimation
        $outcome = 'passed'
        $exitCode = 0
        $message = 'Shared-dev Locomotion workbench assertions passed.'
    } catch {
        $message = $_.Exception.Message
        if ($message.StartsWith('[failed]')) { $outcome = 'failed'; $exitCode = 1 }
        if ($attached) {
            try { $null = Save-Capture 'failure' } catch { Write-Warning $_ }
        }
    } finally {
        if ($attached) { Disconnect-DevSession }
        Finish-RunArtifacts $outcome $message
    }
    if ($DevRunDir) {
        Copy-Item -LiteralPath (Join-Path $script:Run.path 'result.json') -Destination (Join-Path $DevRunDir 'scenario-result.json') -Force
    }
    exit $exitCode
}

if ($MeasureFeel -or $Wall -or $AlignLane -or $CaptureId) {
    $observer = Join-Path $ProjectRoot 'build\bin\OSFFeelProbe.dll'
    if (-not (Test-Path -LiteralPath $observer)) { throw '[blocked] Build OSFFeelProbe first.' }
}
if ($MeasureFeel) {
    $null = Get-Command python -ErrorAction Stop
    $MeasureFeel = @('Vanilla','Natural','Snappy','Weighted') -eq $MeasureFeel | Select-Object -First 1
    $scenarioName = "LocomotionFeel$MeasureFeel"
    if ($ReviewRoute) { $scenarioName = "LocomotionReview$ReviewRoute$MeasureFeel" }
    if ($FeelArchive) { $FeelArchive = (Resolve-Path -LiteralPath $FeelArchive).Path }
    Add-Type -Path (Join-Path $PSScriptRoot 'workbench\MovementInput.cs')
    . (Join-Path $PSScriptRoot 'workbench\feel\Record.ps1')
    if ($ReviewRoute -eq 'MenuResume') {
        . (Join-Path $PSScriptRoot 'workbench\feel\MenuResume.ps1')
        $settingsStage = Join-Path $ProjectRoot 'build/integration/settings'
        $settingsDll = Join-Path $settingsStage 'SFSE/Plugins/OSFSettings.dll'
        $settingsSmoke = Join-Path $ProjectRoot 'build/integration/SettingsSmoke.ps1'
        if (!(Test-Path -LiteralPath $settingsSmoke) -or !(Test-Path -LiteralPath $settingsDll) -or
            ![Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($settingsDll)).Contains('OSFSettings_TestSnapshot')) {
            throw '[blocked] Stage the private Settings harness build and SettingsSmoke.ps1 first.'
        }
        if (!$vanilla) { $SpeedProfile = 'FastSprint' }
    }
}
if ($Handoffs) {
    $scenarioName = 'LocomotionHandoffs'
    $probe = Join-Path $ProjectRoot 'build/step-probe/ZLocomotionStepProbe.dll'
    if (!(Test-Path -LiteralPath $probe -PathType Leaf)) { throw '[blocked] Build ZLocomotionStepProbe first.' }
    Add-Type -Path (Join-Path $PSScriptRoot 'workbench\MovementInput.cs')
    . (Join-Path $PSScriptRoot 'workbench\Handoffs.ps1')
}
if ($FreePlay) {
    $scenarioName = 'LocomotionFreePlay'
    . (Join-Path $PSScriptRoot 'workbench\RunLive.ps1')
    . (Join-Path $PSScriptRoot 'workbench\FreePlay.ps1')
    if ($FeelArchive) { $FeelArchive = (Resolve-Path -LiteralPath $FeelArchive).Path }
}
if ($Powers) {
    $scenarioName = "LocomotionPowers$Powers"
    $probe = Join-Path $ProjectRoot 'build/power-probe/OSFPowerProbe.dll'
    Add-Type -Path (Join-Path $PSScriptRoot 'workbench\MovementInput.cs')
    . (Join-Path $PSScriptRoot 'workbench\Powers.ps1')
}
if (-not $SkipBuild) {
    Write-Host '[LocomotionTest] Building and unit-testing OSF Locomotion...'
    Push-Location $ProjectRoot
    try {
        if ($Powers) {
            & xmake build OSFPowerProbe
            if ($LASTEXITCODE -ne 0) { throw '[blocked] Power probe build failed.' }
            if ($Powers -eq 'Impacts') {
                & (Join-Path $PSScriptRoot 'workbench/BuildPowerFixture.ps1') -HarnessRoot $HarnessRoot
            }
        }
        if ($MultiActor) {
            & xmake build OSFPairProbe
            if ($LASTEXITCODE -ne 0) { throw '[blocked] Pair probe build failed.' }
        }
        if ($Packed) {
            & xmake release
            if ($LASTEXITCODE -ne 0) { throw '[blocked] Packed release build failed.' }
        }
        if ($Workbench) { & xmake build $workbenchTarget } elseif (-not $Packed) { & xmake }
        if ($LASTEXITCODE -ne 0) { throw "[blocked] xmake build failed (exit $LASTEXITCODE)" }
        & xmake test
        if ($LASTEXITCODE -ne 0) { throw "[blocked] xmake test failed (exit $LASTEXITCODE)" }
        if ($Workbench -or $Powers) {
            & python -m unittest discover -s tools/workbench
            if ($LASTEXITCODE -ne 0) { throw '[failed] Workbench analyzer tests failed.' }
        }
    } finally {
        Pop-Location
    }
}

foreach ($required in @(
    $(if ($FeelArchive) { $FeelArchive } else { Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll' }),
    (Join-Path $HarnessRoot 'build\bin\OSFTestHarness.dll'),
    (Join-Path $HarnessRoot 'build\bin\OSFTestInput.exe'),
    (Join-Path $HarnessRoot 'fixtures\fixture.json')
)) {
    if (-not (Test-Path -LiteralPath $required -PathType Leaf)) {
        throw "[blocked] Missing required binary or fixture: $required"
    }
}

if ($Powers) {
    $null = Get-Command python -ErrorAction Stop
    if (!(Test-Path -LiteralPath $probe -PathType Leaf)) { throw '[blocked] Build OSFPowerProbe before using -SkipBuild.' }
    if ($Powers -eq 'Impacts') {
        $fixture = Join-Path $ProjectRoot 'build/power-probe/OSFPowerFixture.pex'
        if (!(Test-Path -LiteralPath $fixture -PathType Leaf)) { throw '[blocked] Compile OSFPowerFixture before using -SkipBuild.' }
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

function Send-MouseOrbit([int]$StepDx, [int]$Steps, [int]$IntervalMs = 35) {
    for ($i = 0; $i -lt $Steps; $i++) {
        $null = Invoke-Input 'move' @('--dx', [string]$StepDx, '--dy', '0')
        Start-Sleep -Milliseconds $IntervalMs
    }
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
        '--timeout-ms', '20000'
    )
    return Start-Process -FilePath $helper -ArgumentList $argsList -WindowStyle Hidden -PassThru
}

function Wait-BurstCapture($Proc, [string]$Label) {
    if ($Proc) {
        $null = $Proc.WaitForExit(21000)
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

    if (@(Get-GameProcess).Count -or ($MeasureFeel -and (Get-Process -Name sfse_loader -ErrorAction SilentlyContinue))) {
        throw '[blocked] Starfield is already running. Close it before running automated tests.'
    }
    if (($TravelSpeeds -or $CaptureId) -and (Get-Process sfse_loader,ModOrganizer -ErrorAction SilentlyContinue)) {
        throw '[blocked] Another MO2 session is open.'
    }

    $null = Start-RunArtifacts $scenarioName
    if ($CaptureId -and $CaptureMode -ne 'Standard') {
        # Reserve a unique output directory and verify disk and codec availability
        # before staging a disposable profile or starting a game.
        # Relay jobs carry the recorder. Local runs assemble it from the harness.
        $media = Join-Path $ProjectRoot 'media'
        if (!(Test-Path -LiteralPath $media)) {
            $media = Join-Path $ProjectRoot 'build/media'
            [IO.Directory]::CreateDirectory($media) | Out-Null
            Copy-Item -Destination $media -LiteralPath (Join-Path $HarnessRoot 'tools/media/Capture.ps1'),
                (Join-Path $HarnessRoot 'tools/media/record.py'), (Join-Path $HarnessRoot 'build/bin/OSFTestInput.exe')
        }
        . (Join-Path $media 'Capture.ps1')
        $script:ReviewCapture = New-ReviewCapture $HarnessRoot $script:Run.path $CaptureId $CaptureMode
        $script:Run.captureId = $CaptureId
    }
    Write-Host "[LocomotionTest] Artifacts $($script:Run.path)"
    if ($FeelArchive) {
        $script:Run.archiveSha256 = (Get-FileHash -LiteralPath $FeelArchive).Hash
        if (-not $vanilla) {
            $PayloadSource = Join-Path $script:Run.path 'release'
            Expand-Archive -LiteralPath $FeelArchive -DestinationPath $PayloadSource
        }
    }
    if ($Workbench) {
        $sourceCopy = Join-Path $script:Run.path 'scenario-source\locomotion'
        [IO.Directory]::CreateDirectory($sourceCopy) | Out-Null
        Copy-Item -LiteralPath $PSCommandPath -Destination $sourceCopy
        Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'workbench') -File |
            Copy-Item -Destination $sourceCopy
        $profileDir = Join-Path $sourceCopy 'feel'
        [IO.Directory]::CreateDirectory($profileDir) | Out-Null
        Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'workbench\feel\speed_profile.py') -Destination $profileDir
        Push-Location $ProjectRoot
        try {
            $matrix = & 'build/windows/x64/releasedbg/osf-locomotion-workbench-test.exe'
            if ($LASTEXITCODE -ne 0) { throw '[failed] Offline input matrix failed.' }
            $expectedRows = foreach ($hz in 30,60,120,144) {
                foreach ($case in 'reversal','lock','jump','curves','stick','wall') { "$case,$hz,passed" }
            }
            if (-not $matrix -or (Compare-Object $expectedRows $matrix)) { throw '[failed] Offline input matrix incomplete.' }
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
    if (-not $vanilla) { Copy-Tree $PayloadSource (Join-Path $script:ModRoot $script:PayloadModName) }
    if ($Workbench) {
        $target = Join-Path $script:ModRoot ($script:PayloadModName + '\SFSE\Plugins')
        $script:WorkbenchDll = Join-Path $target 'OSF Locomotion.dll'
        Copy-Item -LiteralPath $workbenchSource, ([IO.Path]::ChangeExtension($workbenchSource,'pdb')) -Destination $target -Force
        Copy-Item -LiteralPath (Join-Path $ProjectRoot 'assets\dev\OSF Locomotion.ini') -Destination $target -Force
        $script:Run.workbenchSha256 = (Get-FileHash -LiteralPath $script:WorkbenchDll).Hash
        Assert-Test ($script:Run.workbenchSha256 -eq (Get-FileHash -LiteralPath $workbenchSource).Hash) 'Private workbench DLL hash matches build'
    }
    if ($Packed -and -not $vanilla) {
        $target = Join-Path $script:ModRoot ($script:PayloadModName + '\SFSE\Plugins')
        $motion = Join-Path $target 'OSF\Locomotion'
        $files = @(Get-ChildItem -LiteralPath $motion -Recurse -File -Force)
        if ($FeelArchive) {
            # The Nexus archive includes the readme and license notices beside the pack.
            $files = @($files | Where-Object { [IO.Path]::GetRelativePath($motion, $_.FullName) -notmatch '^Docs[\\/].+\.txt$' })
        }
        $stagedPack = Join-Path $motion 'Locomotion.ozzpack'
        $femalePack = Join-Path $motion 'Packs\OSF_Locomotion_Female.ozzpack'
        Assert-Test (-not (Compare-Object @($files.FullName) @($stagedPack, $femalePack))) 'Only the base and female packs supply motion assets'
        $script:Run.packSha256 = (Get-FileHash -LiteralPath $stagedPack).Hash
        $expected = Join-Path $PayloadSource 'SFSE\Plugins\OSF\Locomotion\Locomotion.ozzpack'
        Assert-Test ($script:Run.packSha256 -eq (Get-FileHash -LiteralPath $expected).Hash) 'Packed assets match release staging'
        $prefix = Get-Content -LiteralPath $stagedPack -AsByteStream -TotalCount 8
        $script:Run.packChecksum = [BitConverter]::ToUInt64([byte[]]$prefix, 0).ToString('x16')
        if (-not $Workbench) {
            $script:Run.releaseSha256 = (Get-FileHash -LiteralPath (Join-Path $target 'OSF Locomotion.dll')).Hash
            $releaseDll = Join-Path $ProjectRoot 'build\release\bin\OSF Locomotion.dll'
            if ($FeelArchive) { $releaseDll = Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll' }
            Assert-Test ($script:Run.releaseSha256 -eq (Get-FileHash -LiteralPath $releaseDll).Hash) 'Unmodified release DLL matches build'
        }
    }
    $harnessPluginDir = Join-Path $script:ModRoot ($script:HarnessModName + '\SFSE\Plugins')
    [IO.Directory]::CreateDirectory($harnessPluginDir) | Out-Null
    if ($MeasureFeel -or $Wall -or $AlignLane -or $CaptureId) { Copy-Item -LiteralPath $observer -Destination $harnessPluginDir }
    if ($ReviewRoute -eq 'MenuResume') {
        Install-MenuResumeFixture $settingsStage $PayloadSource
    }
    if ($Handoffs) {
        $script:Run.deployedSha256 = (Get-FileHash -LiteralPath (Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll')).Hash
    }
    if ($Powers -or $Handoffs) {
        Copy-Item -LiteralPath $probe -Destination $harnessPluginDir
        $script:Run.probeSha256 = (Get-FileHash -LiteralPath $probe).Hash
        if ($Powers -eq 'Impacts') {
            $scripts = Join-Path $script:ModRoot ($script:HarnessModName + '\Scripts')
            [IO.Directory]::CreateDirectory($scripts) | Out-Null
            Copy-Item -LiteralPath $fixture -Destination $scripts
            $script:Run.fixturePexSha256 = (Get-FileHash -LiteralPath $fixture).Hash
        }
    }
    if ($MeasureFeel) {
        $sources = Join-Path $script:Run.path 'scenario-source'
        Copy-Item -LiteralPath $PSCommandPath, (Join-Path $PSScriptRoot 'workbench\MovementInput.cs') -Destination $sources
        Get-ChildItem (Join-Path $PSScriptRoot 'workbench\feel') -File | Copy-Item -Destination $sources
    }
    if ($Workbench -or ($MeasureFeel -and -not $vanilla)) {
        $ini = Join-Path $target 'OSF Locomotion.ini'
        $presetText = [IO.File]::ReadAllText($ini)
        if ($MeasureFeel) {
            $presetText = $presetText -replace '(?m)^Preset\s*=\s*\w+', "Preset = $MeasureFeel"
        }
        if ($SpeedProfile) {
            $selectedProfile = @('Matched','FastSprint','Vanilla','Custom') -eq $SpeedProfile | Select-Object -First 1
            if ($presetText -notmatch '(?m)^SpeedProfile[ \t]*=') { throw '[blocked] Archive has no speed selector.' }
            $presetText = $presetText -replace '(?m)^SpeedProfile[ \t]*=[^\r\n]*', "SpeedProfile = $selectedProfile"
            if ($selectedProfile -eq 'Custom') {
                foreach ($key in 'CustomWalkMps','CustomJogMps','CustomSprintMps') {
                    $pattern = "(?m)^$key[ \t]*=[^\r\n]*"
                    if ($presetText -notmatch $pattern) { throw "[blocked] Archive is missing $key." }
                    $value = (Get-Variable -Name $key -ValueOnly).ToString('R', [Globalization.CultureInfo]::InvariantCulture)
                    $presetText = $presetText -replace $pattern, "$key = $value"
                }
            }
        }
        if ($Walk) {
            if ($presetText -notmatch '(?m)^TurnLeanPct[ \t]*=') { throw '[blocked] No turn lean setting in the INI.' }
            $presetText = $presetText -replace '(?m)^TurnLeanPct[ \t]*=[ \t]*\d+', "TurnLeanPct = $TurnLean"
        }
        if (($MeasureFeel -and !$ReviewRoute) -or $SpeedProfile -or $Walk) { [IO.File]::WriteAllText($ini, $presetText) }
        Copy-Item -LiteralPath $ini -Destination $script:Run.path
    }
    foreach ($f in @('OSFTestHarness.dll', 'OSFTestHarness.pdb')) {
        $src = Join-Path $script:HarnessRoot ('build\bin\' + $f)
        if (Test-Path -LiteralPath $src) {
            Copy-Item -LiteralPath $src -Destination $harnessPluginDir -Force
        }
    }
    if ($WithAnimation) {
        Copy-Item -LiteralPath $composeProbe,$settingsDll -Destination $harnessPluginDir
        if ($BundledFixtures) {
            Copy-Item -LiteralPath $animationDll -Destination $harnessPluginDir
            Copy-Tree (Join-Path $integrationMods 'OSF Animation\Scripts') (Join-Path $script:ModRoot ($script:HarnessModName + '\Scripts'))
        }
        if ($MultiActor) {
            Copy-Item -LiteralPath $pairProbe -Destination $harnessPluginDir
            $scripts = Join-Path $script:ModRoot ($script:HarnessModName + '\Scripts')
            [IO.Directory]::CreateDirectory($scripts) | Out-Null
            Copy-Item -LiteralPath $PeerScript -Destination $scripts
            $script:Run.peerScriptSha256 = (Get-FileHash -LiteralPath $PeerScript).Hash
            Copy-Item -LiteralPath $PSCommandPath, (Join-Path $PSScriptRoot 'workbench\PairProbe.cpp'),
                (Join-Path $PSScriptRoot 'workbench\AnimationInterop.ps1') -Destination (Join-Path $script:Run.path 'scenario-source')
        }
        Write-JsonFile (Join-Path $harnessPluginDir 'OSFSettingsTestHarness.json') @{
            valuesDir=(Join-Path $script:Run.path 'settings-values'); translationRegistration=$false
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
    if ($Combat -or $WithAnimation) {
        # Keep the control route independent of the source profile. The explicit
        # Animation activation below wins when the same entry is already present.
        $disableNames += 'OSF Animation','OSF Animation Profiling','OSF Animation Browser'
    }
    $enabledMods = $tempMods
    if ($WithAnimation -and !$BundledFixtures) { $enabledMods += 'OSF Animation' }
    $sourceLines = @(Get-Content -LiteralPath (Join-Path $sourceProfileDir 'modlist.txt'))
    $standalone = $Packed -and -not $WithAnimation
    $isolated = $standalone -or $BundledFixtures -or $Handoffs -or $Idle -or $Guns -or $FreePlay
    if ($isolated) {
        # MO2 folder names vary by archive version. Keep the enabled runtime provider.
        $libraries = @(foreach ($line in $sourceLines) {
            if (-not $line.StartsWith('+')) { continue }
            $name = $line.Substring(1)
            $library = Join-Path $script:ModRoot "$name\SFSE\Plugins\versionlib-1-16-244-0.bin"
            if (Test-Path -LiteralPath $library -PathType Leaf) { $name }
        })
        if ($libraries.Count -ne 1) { throw "[blocked] Expected one enabled Address Library for 1.16.244, found $($libraries.Count)." }
        $enabledMods += $libraries[0]
    }
    $filtered = foreach ($line in $sourceLines) {
        $trimmed = $line.TrimStart('+', '-')
        if ($trimmed -in $enabledMods) { continue }
        if ($line.StartsWith('+') -and ($isolated -or $trimmed -in $disableNames)) {
            '-' + $trimmed
        } else {
            $line
        }
    }
    $finalModlist = @($enabledMods | ForEach-Object { '+' + $_ }) + @($filtered)
    [IO.File]::WriteAllLines((Join-Path $script:ProfileRoot 'modlist.txt'), $finalModlist, [Text.UTF8Encoding]::new($false))
    if ($ReviewRoute -in 'Gym','Parkour') {
        $gym = Join-Path $integrationRoot 'OSF Parkour\assets\dev\OSFParkourGym.esm'
        $script:Run.gymSha256 = (Get-FileHash -LiteralPath $gym).Hash
        Copy-Item -LiteralPath $gym -Destination (Join-Path $script:ModRoot $script:HarnessModName)
        if ($ReviewRoute -eq 'Parkour') {
            $plugins = Join-Path $integrationMods 'OSF Parkour\SFSE\Plugins'
            $script:Run.parkourSha256 = (Get-FileHash -LiteralPath (Join-Path $plugins 'OSF Parkour.dll')).Hash
            Copy-Item -LiteralPath (Join-Path $plugins 'OSF Parkour.dll'), (Join-Path $plugins 'OSF Parkour.ini') -Destination $harnessPluginDir
            Copy-Tree (Join-Path $plugins 'OSF\Parkour') (Join-Path $harnessPluginDir 'OSF\Parkour')
        }
        foreach ($file in 'plugins.txt','loadorder.txt') {
            $list = Join-Path $script:ProfileRoot $file
            $lines = @(Get-Content -LiteralPath $list | Where-Object { $_.TrimStart('*') -ne 'OSFParkourGym.esm' })
            $lines += if ($file -eq 'plugins.txt') { '*OSFParkourGym.esm' } else { 'OSFParkourGym.esm' }
            [IO.File]::WriteAllLines($list, $lines, [Text.UTF8Encoding]::new($false))
        }
    }

    # Configure isolated saves + local INIs.
    $settingsIni = Join-Path $script:ProfileRoot 'settings.ini'
    Set-IniValue $settingsIni 'General' 'LocalSaves' 'false'
    Set-IniValue $settingsIni 'General' 'LocalSettings' 'true'
    Set-IniValue $settingsIni 'custom_overwrites' ($script:Config.Executable.Replace(' ', '%20')) $script:OutputModName

    $customIni = Join-Path $script:ProfileRoot 'StarfieldCustom.ini'
    Set-IniValue $customIni 'Archive' 'bInvalidateOlderFiles' '1'
    Set-IniValue $customIni 'Archive' 'sResourceDataDirsFinal' ''
    # Starfield otherwise starts circling a player who stands still.
    if ($Idle) { Set-IniValue $customIni 'Camera' 'bDisableAutoVanityMode' '1' }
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
    $launchTime = [DateTime]::UtcNow
    $state = Start-TestGame -RequiredTestMods @($script:HarnessModName, $script:AutoLoadModName, $script:PayloadModName) -RefocusAfterLoad
    Assert-Test ($state.loaded -and -not $state.snapshotStale) 'Loaded baseline gameplay in isolated profile' $state

    # Ensure full-body 3rd-person camera (scroll wheel down repeatedly to max zoom-out so feet & ground are visible).
    if ($CaptureId -and $Workbench) { Wait-QuietDesktop 15 }
    Write-Host '[LocomotionTest] Ensuring full-body 3rd-person camera...'
    if ($TravelSpeeds) { Start-Sleep -Milliseconds 1200 }
    $null = Invoke-Input 'focus'
    Start-Sleep -Milliseconds 250
    for ($i = 0; $i -lt 16; $i++) {
        $null = Invoke-Input 'wheel' @('--dy', '-120')
        Start-Sleep -Milliseconds 70
    }
    Start-Sleep -Milliseconds 400
    $null = Invoke-Input 'focus'
    Start-Sleep -Milliseconds 150

    if ($Packed -and -not $vanilla) {
        $log = Join-Path $script:Run.logs 'OSF Locomotion.log'
        $verified = "Verified Locomotion.ozzpack checksum=$($script:Run.packChecksum)"
        $null = Wait-Observed 'Fresh pack verification and player rig binding' {
            if ((Test-Path -LiteralPath $log) -and (Get-Item -LiteralPath $log).LastWriteTimeUtc -ge $launchTime) {
                $text = Get-Content -LiteralPath $log -Raw
                return ($text.Contains($verified) -and $text.Contains('Bound player rig'))
            }
            return $false
        } { param($ok) $ok } 12
        $text = Get-Content -LiteralPath $log -Raw
        Assert-Test (($text -match '\[DEV\] loading on Starfield') -eq [bool]$Workbench -and
            $text -notmatch '\[PROFILING\] loading on Starfield' -and $text.Contains('Gameplay ready.')) 'Expected build reached gameplay'
        $holsteredCount, $combatCount = 252, 316
        Assert-Test ($text -match "Loaded holstered bank .*Locomotion\.ozzpack.*\b$holsteredCount clips" -and
            $text -match "Loaded combat bank .*Locomotion\.ozzpack.*\b$combatCount clips" -and
            $text -match 'Loaded additive leans \(8 poses, 16/16' -and
            $text -match 'Loaded 2D AimOffset \(42 poses, 16/16') 'Both packed banks and additive tables loaded and bound'
        $timing = [regex]::Match($text, [regex]::Escape($verified) + ' load=(\d+\.\d+)ms')
        Assert-Test $timing.Success 'Runtime checksum matches the staged pack'
        $script:Run.packLoadMs = [double]::Parse($timing.Groups[1].Value, [Globalization.CultureInfo]::InvariantCulture)
    }

    if ($WithAnimation) {
        Test-AnimationModules (Get-OwnedGame) $target $animationDll $composeProbe $pairProbe
        if (-not $Workbench) { Invoke-AnimationHandoff }
        if ($MultiActor) { Invoke-PairHandoff }
    } elseif ($standalone -and -not $vanilla) {
        Assert-Test ($text.Contains('OSF Animation: ABSENT')) 'Control run uses standalone Locomotion'
    }
    if ($Workbench) {
        $log = Join-Path $script:Run.logs 'OSF Locomotion.log'
        if ((Get-Item -LiteralPath $log).LastWriteTimeUtc -lt $launchTime) {
            throw '[blocked] No fresh Locomotion configuration log.'
        }
        $banner = Join-Path $script:Run.path 'speed-profile.log'
        Get-Content -LiteralPath $log | Where-Object { $_ -match '\[Config\].*-> Preset=' } |
            Set-Content -LiteralPath $banner -Encoding utf8
        $selected = & python (Join-Path $profileDir 'speed_profile.py') (Join-Path $script:Run.path 'OSF Locomotion.ini') $banner Natural
        if ($LASTEXITCODE -ne 0 -or -not $selected -or ($SpeedProfile -and $selected -ne $SpeedProfile)) {
            throw '[blocked] Unexpected workbench preset, speed profile or movement settings.'
        }
        $script:Run.speedProfile = $selected
    }
    if ($MeasureFeel) {
        if (-not $vanilla) {
            $selected = & python (Join-Path $sources 'speed_profile.py') (Join-Path $script:Run.path 'OSF Locomotion.ini') $log $MeasureFeel
            if ($LASTEXITCODE -ne 0 -or -not $selected -or ($SpeedProfile -and $selected -ne $SpeedProfile)) {
                throw '[blocked] Preset, speed profile or movement settings mismatch.'
            }
            $script:Run.speedProfile = $selected
        }
        Invoke-FeelCapture $MeasureFeel $observer -Travel:$TravelSpeeds -Route $ReviewRoute
        $outcome = 'passed'
        $message = "Recorded $MeasureFeel. Run compare.py to validate trials and score the four captures."
        if ($TravelSpeeds) { $message = "Recorded $MeasureFeel. Run travel.py to score the travel course." }
        if ($ReviewRoute) {
            $script:Run.feel.traceOnly = [bool]$TraceOnly
            $message = "Recorded $ReviewRoute ($MeasureFeel). Inspect the trace separately."
            if ($TraceOnly) { $message += ' No images requested.' }
            else { $message += ' Visual review pending.' }
        }
    } elseif ($Handoffs) {
        Invoke-HandoffCourse
        $outcome = 'passed'
        $message = 'Deployed movement handoffs passed. See handoffs.json.'
    } elseif ($FreePlay) {
        $message = Invoke-FreePlay (Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll') -Release:$Packed
        $outcome = 'passed'
    } elseif ($Powers) {
        Invoke-PowerCourse
        $outcome = 'passed'
        $message = 'Starborn power checks passed.'
    } elseif ($Packed -and -not $Workbench) {
        # The shipping DLL has no hotkeys or CSV. Measure displacement through
        # the independent test harness on the disposable save.
        $positions = @((Get-GameState).position)
        foreach ($key in 87,83,68,65) {
            Send-Key $key 950
            Start-Sleep -Milliseconds 600
            $sample = Get-GameState
            Assert-Test ($sample.loaded -and $sample.foreground -and -not $sample.snapshotStale -and
                $sample.cellFormId -eq $state.cellFormId) 'Fresh gameplay sample in the fixture cell'
            $before = $positions[-1]
            $after = $sample.position
            $positions += $after
            $dx = $after.x - $before.x
            $dy = $after.y - $before.y
            $travel = [Math]::Sqrt($dx*$dx + $dy*$dy)
            Assert-Test ($travel -gt 0.5) "Release movement on $([char]$key)" @{ xy = $travel; position = $after }
        }
        foreach ($i in 0,2) {
            $a,$b,$c = $positions[$i..($i+2)]
            $dot = ($b.x-$a.x)*($c.x-$b.x) + ($b.y-$a.y)*($c.y-$b.y)
            Assert-Test ($dot -lt 0) 'Opposite movement keys reversed travel' $dot
        }
        $outcome = 'passed'
        $message = "Release pack loaded in $($script:Run.packLoadMs) ms. Both banks, rig and movement checks passed."
    } elseif ($Workbench) {
        Invoke-LocomotionWorkbench -AlignLane:$AlignLane -Stress:$Stress -Wall:$Wall -SprintCurves:$SprintCurves -Combat:$Combat -Walk:$Walk -Idle:$Idle -Guns:$Guns -WithAnimation:$WithAnimation
        $outcome = 'passed'
        $message = 'Input assertions passed. See workbench.md for coverage and observations.'
        if ($Walk) {
            $message = "Recorded the walks and the run with Turn lean at $TurnLean%. Visual review pending."
        } elseif ($Idle) {
            $message = 'Recorded the idle of the installed mod. Visual review pending.'
        } elseif ($Guns) {
            $message = 'Recorded the guns. Every route reached what it films. Visual review pending.'
        } elseif ($CaptureId -and $Combat) {
            $message = 'Recorded the armed routes. Arm ownership and speed passed. Visual review pending.'
        } else {
            $review = (Read-JsonFile (Join-Path $script:Run.path 'workbench.json')).checks
            foreach ($key in $review.Keys) {
                if ($review[$key][0] -eq 'review') { $message += " Review $key ($($review[$key][1]))." }
            }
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

    Write-Host '[LocomotionTest] Starting telemetry recording (F4)...'
    Send-Key 115 80  # VK_F4 start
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

    Write-Host '[LocomotionTest] Stopping telemetry recording (F4)...'
    Send-Key 115 80  # VK_F4 stop + flush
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
        throw '[blocked] Telemetry CSV was not written after F4 stop.'
    }

    $script:Run.telemetryScore = Get-LocomotionTelemetryScore $capturedCsv
    $outcome = $script:Run.telemetryScore.outcome
    $message = $script:Run.telemetryScore.message
    }
} catch {
    $errText = $_.Exception.Message
    if ($errText.StartsWith('[failed]')) { $outcome = 'failed' } else { $outcome = 'blocked' }
    $message = $errText
    Write-Warning $errText
} finally {
    try {
        $stopError = $null
        if ($lock -and $script:Run -and $script:Session -and -not $KeepGame) {
            try { Stop-TestGame } catch { $stopError = $_.Exception.Message }
        }
        $exitCode = Complete-LocomotionRun $outcome $message $stopError
    } finally {
        if ($lock) { $lock.Dispose() }
    }
}
exit $exitCode
