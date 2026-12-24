# Test the installed DLL unchanged with an isolated movement provider.
function Invoke-HandoffCourse {
    $game = Get-OwnedGame
    $status = Invoke-Input 'status'
    if (!$game -or !$status.foreground -or !$status.desktopUnlocked -or $status.minimized -or
        $status.pid -ne $game.Id -or $status.startFiletime -ne $game.StartTime.ToFileTimeUtc().ToString()) {
        throw '[blocked] Need the handshaken foreground game.'
    }
    foreach ($name in 'OSF Locomotion.dll','ZLocomotionStepProbe.dll') {
        $loaded = @($game.Modules | Where-Object ModuleName -eq $name)
        $expected = if ($name -eq 'OSF Locomotion.dll') { $script:Run.deployedSha256 } else { $script:Run.probeSha256 }
        Assert-Test ($loaded.Count -eq 1 -and (Get-FileHash -LiteralPath $loaded[0].FileName).Hash -eq $expected) "Loaded $name matches source"
    }
    $driver = [MovementInput]::new($game.Id, [long]$status.startFiletime, [long]$status.hwnd)
    $dir = $script:Run.path
    $binary = Join-Path $dir 'handoffs.bin'
    $output = Join-Path $dir 'handoffs.json'
    $scorer = Join-Path $PSScriptRoot 'handoffs.py'
    Copy-Item -LiteralPath $scorer, $PSCommandPath, (Join-Path $PSScriptRoot 'StepProbe.cpp') -Destination $dir
    $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting("Local\OSFStepProbe-$($game.Id)")
    $view = $map.CreateViewAccessor()
    function Mark-Step([int]$Number, [string]$Name) {
        $state = Get-GameState
        if (!$state.foreground -or !$state.loaded -or $state.snapshotStale -or $state.cellFormId -ne 2876329) {
            throw "[blocked] Need fresh foreground gameplay in the pinned test cell before $Name"
        }
        Add-Evidence 'scenario' $Name $state
        Write-Host "[Handoffs] $Number $Name"
        $view.Write(0, $Number)
        Start-Sleep -Milliseconds 350
    }
    function Reset-Start {
        $view.Write(0, [int]0)
        $null = Invoke-ConsoleCommand 'player.setpos x -9'
        $null = Invoke-ConsoleCommand 'player.setpos y 6'
        Start-Sleep -Milliseconds 700
    }
    try {
        if ($view.ReadInt64(0) -ne 0 -or $view.ReadInt64(8) -ne [Diagnostics.Stopwatch]::Frequency) {
            throw '[blocked] Need a new movement recorder.'
        }
        Reset-Start
        Mark-Step 1 'Native control'
        Send-Key 87 500
        Start-Sleep -Milliseconds 500
        $view.Write(0, [int]0)
        for ($i = 0; $i -lt 18; $i++) { $null = Invoke-Input 'wheel' @('--dy','120') }
        Start-Sleep -Milliseconds 800
        Mark-Step 2 'First-person pose lease'
        Start-Sleep -Milliseconds 700
        Mark-Step 3 'Release lease during replay'
        Send-Key 27
        Start-Sleep -Milliseconds 1300
        Send-Key 27
        Start-Sleep -Milliseconds 1600
        Mark-Step 4 'Reacquire pose'
        Start-Sleep -Milliseconds 600
        Mark-Step 5 'Release on advancing frames'
        Start-Sleep -Milliseconds 600
        foreach ($trial in 11,12,13,43,42,41,52,53,51) {
            Reset-Start
            Mark-Step $trial "First-person braking $($trial % 10)"
            Send-Key 87 850
            Start-Sleep -Milliseconds 800
        }
        $null = Invoke-ConsoleCommand 'player.addperk 0025E18A'
        $null = Invoke-ConsoleCommand 'player.addspell 002C5A54'
        foreach ($moving in $false,$true) {
            Reset-Start
            $null = Invoke-ConsoleCommand 'player.restoreav starpower 100'
            $null = Invoke-ConsoleCommand 'player.equipspell 002C5A54 voice'
            Start-Sleep -Milliseconds 500
            Mark-Step (30 + [int]$moving) "First-person Sense Star Stuff moving=$moving"
            $driver.CastPower($moving, $false)
            Start-Sleep -Milliseconds 850
        }
        Reset-Start
        Mark-Step 20 'First-person AdditiveZ +3 m/s'
        Send-Key 87 480
        Start-Sleep -Milliseconds 450
        Mark-Step 21 'First-person AdditiveZ -3 m/s'
        Send-Key 83 480
        Start-Sleep -Milliseconds 450
        $view.Write(0, [int]0)
        for ($i = 0; $i -lt 18; $i++) { $null = Invoke-Input 'wheel' @('--dy','-120') }
        Reset-Start
        Mark-Step 25 'Native jump from rest'
        Send-Key 32 120
        Mark-Step 22 'Third-person AdditiveZ +3 m/s in air'
        Mark-Step 24 'Third-person AdditiveZ -3 m/s through touchdown and on ground'
        Start-Sleep -Milliseconds 2500
        Mark-Step 23 'Native recovery'
        Start-Sleep -Milliseconds 700
        Mark-Step 26 'Grounded downward pulses separated by native steps'
        Start-Sleep -Milliseconds 7500
        Mark-Step 27 'Grounded upward pulses separated by native steps'
        Start-Sleep -Milliseconds 8500
        Mark-Step 28 'Native recovery after pulses'
        Start-Sleep -Milliseconds 1400
    } finally {
        $view.Write(0, [int]0)
        Start-Sleep -Milliseconds 100
        $count = $view.ReadInt32(4)
        $bytes = [byte[]]::new(16 + 80 * $count)
        $null = $view.ReadArray(0, $bytes, 0, $bytes.Length)
        [IO.File]::WriteAllBytes($binary, $bytes)
        $view.Dispose()
        $map.Dispose()
    }
    $script:Run.handoffTraceSha256 = (Get-FileHash -LiteralPath $binary).Hash
    $PSNativeCommandUseErrorActionPreference = $false
    & python -B $scorer $binary $output
    $code = $LASTEXITCODE
    if (!(Test-Path -LiteralPath $output)) { throw '[blocked] No handoff score.' }
    $script:Run.handoffChecks = Get-Content -Raw -LiteralPath $output | ConvertFrom-Json
    if ($code -eq 1) { throw '[failed] Handoff assertions failed. See handoffs.json.' }
    if ($code) { throw '[blocked] Incomplete movement observations. See handoffs.json.' }
}
