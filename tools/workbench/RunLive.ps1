# Called only by Test-Locomotion.ps1 after the fixture and native handshake.
function Invoke-LocomotionWorkbench {
    $game = Get-OwnedGame
    $state = Get-GameState
    $status = Invoke-Input 'status'
    if (-not $game -or -not $state.loaded -or $state.snapshotStale -or -not $state.foreground -or
        $status.desktopUnlocked -ne $true -or -not $status.foreground -or $status.minimized -or
        $status.pid -ne $game.Id -or $status.startFiletime -ne $game.StartTime.ToFileTimeUtc().ToString() -or
        'console' -notin $state.capabilities) {
        throw '[blocked] Need an unlocked desktop and the handshaken game in the foreground.'
    }
    $driver = [MovementInput]::new($game.Id, [long]$status.startFiletime, [long]$status.hwnd)
    $dir = Join-Path $script:GameDocuments 'SFSE\Logs\OSF Locomotion'
    $seen = @(Get-ChildItem -LiteralPath $dir -Filter 'locomotion_*.csv' -File -ErrorAction SilentlyContinue | ForEach-Object Name)
    $started = [DateTime]::UtcNow
    Send-Key 118 80
    Start-Sleep -Milliseconds 400
    foreach ($name in 'Reversals','Jump','Curves','Stick','Lock','LockOff') {
        $state = Get-GameState
        if (-not $state.foreground -or -not $state.loaded -or $state.snapshotStale) {
            throw "[blocked] Lost gameplay before $name"
        }
        Add-Evidence 'scenario' $name $state
        Write-Host "[Workbench] $name"
        if ($name -eq 'LockOff') {
            Send-Key 117 80
            Start-Sleep -Milliseconds 500
        }
        Drop-Marker
        switch ($name) {
            Reversals { $driver.Reversals() }
            Jump { $driver.Jump() }
            Curves { $driver.Curves() }
            Stick { $driver.Stick() }
            { $_ -in 'Lock','LockOff' } {
                # SpeedMult is changed only on the disposable fixture. Both effects
                # must be observable in F7, regardless of the command receipts.
                $walk = $driver.LockWalk()
                try {
                    Start-Sleep -Milliseconds 950
                    if ($walk.IsCompleted) { throw '[blocked] Lost held input before scripted lock.' }
                    $null = Invoke-ConsoleCommand 'player.modav speedmult -100'
                    Start-Sleep -Milliseconds 470
                    $null = Invoke-ConsoleCommand 'player.modav speedmult 100'
                } finally {
                    $null = $walk.GetAwaiter().GetResult()
                }
            }
        }
        Start-Sleep -Milliseconds 650
    }
    Send-Key 118 80
    $csv = Wait-Observed 'new workbench CSV and profiler dump' {
        $files = @(Get-ChildItem -LiteralPath $dir -Filter 'locomotion_*.csv' -File |
            Where-Object { $_.Name -notin $seen -and $_.LastWriteTimeUtc -ge $started -and $_.Length -gt 0 })
        if ($files.Count -gt 1) { throw '[blocked] Multiple new captures, refusing ambiguous evidence.' }
        if ($files.Count -eq 1) {
            $perf = Join-Path $dir ($files[0].Name.Replace('locomotion_', 'perf_').Replace('.csv','.json'))
            if (Test-Path -LiteralPath $perf) { return $files[0].FullName }
        }
    } { param($path) [bool]$path } 12
    $perfPath = Join-Path $dir ([IO.Path]::GetFileName($csv).Replace('locomotion_', 'perf_').Replace('.csv','.json'))
    Copy-Item -LiteralPath $csv, $perfPath -Destination $script:Run.path
    $csvPath = Join-Path $script:Run.path ([IO.Path]::GetFileName($csv))
    & python (Join-Path $PSScriptRoot 'analyze.py') $csvPath --dll $script:WorkbenchDll | Out-Host
    if ($LASTEXITCODE -eq 2) { throw '[blocked] Live workbench coverage incomplete. See workbench.md.' }
    if ($LASTEXITCODE -ne 0) { throw '[failed] Live workbench did not pass. See workbench.md.' }
}
