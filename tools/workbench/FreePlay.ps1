# The player tests the installed mod or a release on the disposable save. Nothing here moves the player or takes the focus.

function Test-FreePlayRecording {
    $log = Get-Content -LiteralPath (Join-Path $script:Run.logs 'OSF Locomotion.log') -Raw
    $stopped = '[Telemetry] Recording SAVED', '[Telemetry] Recording stopped', '[Telemetry] Capture write failed' |
        ForEach-Object { $log.LastIndexOf($_) } | Measure-Object -Maximum
    return $log.LastIndexOf('RuntimePerfProfiler STARTED') -gt $stopped.Maximum
}

function Switch-FreePlayRecording {
    $before = Test-FreePlayRecording
    Send-Key 115 80
    # A long recording takes a moment to write. A second key press would undo the first.
    for ($i = 0; $i -lt 40 -and (Test-FreePlayRecording) -eq $before; $i++) { Start-Sleep -Milliseconds 250 }
}

# Quitting the game loses the running recording. Save it whenever the player opens a menu or comes back from another
# window, and start the next one at once, so that a weapon equipped in the menu is recorded too.
$script:FreePlaySaveDue = $false
$script:FreePlayInMenu = $false
function Sync-FreePlayRecording {
    $state = Get-GameState
    if (-not $state.foreground) { $script:FreePlaySaveDue = $true }
    if (-not $state.foreground -or -not $state.loaded) { return }
    $inMenu = 'PauseMenu' -in $state.menus -or 'DataMenu' -in $state.menus
    if ($inMenu -and -not $script:FreePlayInMenu) { $script:FreePlaySaveDue = $true }
    $script:FreePlayInMenu = $inMenu
    if ($script:FreePlaySaveDue -and (Test-FreePlayRecording)) {
        Switch-FreePlayRecording
        # The game missed the key. Try again next time.
        if (Test-FreePlayRecording) { return }
    }
    $script:FreePlaySaveDue = $false
    if (-not (Test-FreePlayRecording)) { Switch-FreePlayRecording }
}

function Invoke-FreePlay([string]$Dll, [switch]$Release) {
    $game = Get-OwnedGame
    $loaded = @($game.Modules | Where-Object ModuleName -eq 'OSF Locomotion.dll')
    $script:Run.deployedSha256 = (Get-FileHash -LiteralPath $Dll).Hash
    Assert-Test ($loaded.Count -eq 1 -and (Get-FileHash -LiteralPath $loaded[0].FileName).Hash -eq $script:Run.deployedSha256) 'The game runs the Locomotion under test'

    # The player may already be running, so where they end up is not checked.
    # The follower gets in the way. Grenades go in the pack, where the player can equip them.
    foreach ($command in 'player.setpos x -9', 'player.setpos y 8', '00005986.tai', 'player.additem 000115EF 20', "player.additem $($script:GunForms.Heavy) 1", "player.additem $($script:GunForms.Rifle) 1") {
        $null = Invoke-ConsoleCommand $command
    }
    Set-Weapon $script:GunForms.Pistol

    $dir = Join-Path $script:GameDocuments 'SFSE\Logs\OSF Locomotion'
    $started = [DateTime]::UtcNow
    Write-JsonFile (Join-Path $script:Run.path 'ready.json') (Get-ProcessIdentity $game)
    if ($Release) {
        Write-Host '[FreePlay] Ready. The release records nothing. Exit Starfield from the menu to finish.'
        $game.WaitForExit()
        return "Played the release for $([Math]::Round(([DateTime]::UtcNow - $started).TotalMinutes, 1)) minutes."
    }
    Write-Host '[FreePlay] Ready. F8 marks a moment. Exit Starfield from the menu to finish.'
    $warned = $false
    while (-not $game.WaitForExit(500)) {
        try { Sync-FreePlayRecording }
        catch {
            # The game may be closing or in the background. Try again.
            if (-not $warned -and -not $game.HasExited) { Write-Warning "[FreePlay] $($_.Exception.Message)" }
            $warned = $true
        }
    }
    $files = @(Get-ChildItem -LiteralPath $dir -File -ErrorAction SilentlyContinue | Where-Object LastWriteTimeUtc -ge $started)
    if ($files.Count) { Copy-Item -LiteralPath $files.FullName -Destination $script:Run.path }
    # The game leaves an autosave when it closes during a recording.
    $captures = @($files | Where-Object Name -match '^(locomotion_.*|autosave)\.csv$').Count
    if (-not $captures) { throw '[blocked] The game closed without a saved recording.' }
    return "Played $([Math]::Round(([DateTime]::UtcNow - $started).TotalMinutes, 1)) minutes with $captures saved recordings."
}
