function Invoke-FeelCapture([string]$Preset, [string]$Probe, [switch]$Travel, [string]$Route) {
    $game = Get-OwnedGame
    $state = Get-GameState
    $window = Invoke-Input 'status'
    if (-not $game -or -not $state.loaded -or $state.snapshotStale -or -not $state.foreground -or
        -not $window.desktopUnlocked -or -not $window.foreground -or $window.minimized -or
        $window.pid -ne $game.Id -or $window.startFiletime -ne $game.StartTime.ToFileTimeUtc().ToString()) {
        throw '[blocked] Require fresh foreground gameplay in the owned session.'
    }
    $dir = $script:Run.path
    $driver = [MovementInput]::new($game.Id, [long]$window.startFiletime, [long]$window.hwnd)
    $modules = @($game.Modules)
    $modules.ModuleName | Sort-Object | Set-Content -LiteralPath (Join-Path $dir 'modules.txt')
    $expected = @{
        'OSFFeelProbe.dll' = (Get-FileHash -LiteralPath $Probe).Hash
        'OSFTestHarness.dll' = (Get-FileHash -LiteralPath (Join-Path $script:HarnessRoot 'build\bin\OSFTestHarness.dll')).Hash
    }
    if ($Preset -ne 'Vanilla') { $expected['OSF Locomotion.dll'] = $script:Run.releaseSha256 }
    if ($Route -eq 'Parkour') { $expected['OSF Parkour.dll'] = $script:Run.parkourSha256 }
    if ($Route -eq 'MenuResume') { $expected['OSFSettings.dll'] = (Get-FileHash -LiteralPath $settingsDll).Hash }
    foreach ($name in $expected.Keys) {
        $match = @($modules | Where-Object ModuleName -eq $name)
        Assert-Test ($match.Count -eq 1 -and (Get-FileHash -LiteralPath $match[0].FileName).Hash -eq $expected[$name]) "Loaded $name matches selected build"
    }
    $forbidden = @('DyMC.dll','OSF Animation.dll','GravDashMomentumFix.dll')
    if ($Route -ne 'MenuResume') { $forbidden += 'OSFSettings.dll' }
    if ($Route -ne 'Parkour') { $forbidden += 'OSF Parkour.dll' }
    if ($Preset -eq 'Vanilla') { $forbidden += 'OSF Locomotion.dll' }
    Assert-Test (@($modules.ModuleName | Where-Object { $_ -in $forbidden }).Count -eq 0) "No unexpected movement or settings DLLs in $Preset"
    $script:Run.feel = @{ preset=$Preset; modules=$expected; runtime=$game.MainModule.FileVersionInfo.FileVersion }
    if ($Route) {
        . (Join-Path $PSScriptRoot 'Review.ps1')
        $script:Run.feel.course = $Route
        $state = Initialize-Review $Route
    }
    $center = $AlignLane -and !$Travel -and !$Route -and $state.cellFormId -eq 2876329
    if (($Travel -or $center) -and $state.cellFormId -eq 2876329) {
        # In the pinned test cell Sarah follows the return legs and can stand
        # across the final W-to-D turn. Target her alone in this disposable game.
        $null = Invoke-ConsoleCommand '00005986.tai'
        $script:Run.feel.companionPauseRequested = 'Starfield.esm:00005986'
    }
    $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting("Local\OSFFeelProbe-$($game.Id)")
    try {
        $view = $map.CreateViewAccessor()
        try {
            if ($view.ReadInt64(8) -ne [Diagnostics.Stopwatch]::Frequency -or $view.ReadInt64(0) -ne 0) {
                throw '[blocked] Recorder clock or fresh process check failed.'
            }
            # Extension after the fixed actor and feet arrays. Older probes still
            # support all original courses and have no camera extension.
            $cameraHeader = 16 + 32768 * (32 + 48)
            $cameraOffset = $cameraHeader + 8
            $cameraTrace = $Route -eq 'Recovery' -and $view.Capacity -ge ($cameraOffset + 32768 * 32) -and
                $view.ReadUInt32($cameraHeader) -eq 1
            if ($cameraTrace) { $view.Write(($cameraHeader + 4), [int]1) }
            $view.Write(0, [int]1)
            try {
                Start-Sleep -Milliseconds 750
                Assert-Test ($view.ReadInt32(4) -gt 20) 'Live game-queue samples in third person'
                if ($Route -eq 'MenuResume') {
                    Invoke-MenuResume $view
                } elseif ($Route) {
                    Invoke-ReviewRoute $Route $driver $view
                    if ($cameraTrace) { Invoke-CameraReview }
                } elseif ($Travel) {
                    $script:Run.feel.course = 'travel'
                    Write-Host "[LocomotionTest] Starting $Preset travel course"
                    $driver.TravelCourse((Join-Path $dir 'inputs.csv'), $view)
                } else {
                    if ($AlignLane) { $driver.FaceLane($view) }
                    $script:Run.feel.aligned = [bool]$AlignLane
                    Write-Host "[LocomotionTest] Starting five $Preset trials"
                    $script:Run.feel.centered = [bool]$center
                    $driver.FeelCourse((Join-Path $dir 'inputs.csv'), ($center ? $view : $null))
                }
            } finally {
                $view.Write(0, [int]0)
                Start-Sleep -Milliseconds 80
                $count = $view.ReadInt32(4)
                if ($count -lt 0 -or $count -ge 32768) { throw '[blocked] Invalid or full capture buffer.' }
                $data = [byte[]]::new(16 + 32 * $count)
                $null = $view.ReadArray(0, $data, 0, $data.Length)
                [IO.File]::WriteAllBytes((Join-Path $dir 'actor.bin'), $data)
                if ($Travel -or $Route) {
                    $feet = [byte[]]::new(48 * $count)
                    $null = $view.ReadArray(16 + 32768 * 32, $feet, 0, $feet.Length)
                    [IO.File]::WriteAllBytes((Join-Path $dir 'feet.bin'), $feet)
                }
                if ($cameraTrace) {
                    $camera = [byte[]]::new(32 * $count)
                    $null = $view.ReadArray($cameraOffset, $camera, 0, $camera.Length)
                    [IO.File]::WriteAllBytes((Join-Path $dir 'camera.bin'), $camera)
                    $script:Run.feel.cameraVersion = 1
                }
                $script:Run.feel.samples = $count
            }
        } finally { $view.Dispose() }
    } finally { $map.Dispose() }
    $end = Get-GameState
    $minimum = if ($Route) { 200 } else { 2000 }
    Assert-Test ($end.loaded -and $end.foreground -and -not $end.snapshotStale -and
        $end.cellFormId -eq $state.cellFormId -and $count -gt $minimum) "Recorded $count actor samples in the fixture cell"
}
