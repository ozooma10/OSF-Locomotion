# The player tests the installed mod on the disposable save. Nothing here moves the player or takes the focus.

function Test-FreePlayRecording {
    $log = Get-Content -LiteralPath (Join-Path $script:Run.logs 'OSF Locomotion.log') -Raw
    return $log.LastIndexOf('RuntimePerfProfiler STARTED') -gt
        [Math]::Max($log.LastIndexOf('[Telemetry] Recording SAVED'), $log.LastIndexOf('[Telemetry] Recording stopped'))
}

# Opening the pause menu saves the recording, because quitting the game would lose it. Closing the menu starts the next one.
function Sync-FreePlayRecording {
    $state = Get-GameState
    if (-not $state.foreground -or -not $state.loaded) { return }
    $wanted = 'PauseMenu' -notin $state.menus
    if ((Test-FreePlayRecording) -eq $wanted) { return }
    Send-Key 115 80
    # A long recording takes a moment to write. A second key press would start another.
    for ($i = 0; $i -lt 40 -and (Test-FreePlayRecording) -ne $wanted; $i++) { Start-Sleep -Milliseconds 250 }
}

function Invoke-FreePlay([string]$InstalledDll) {
    $game = Get-OwnedGame
    $loaded = @($game.Modules | Where-Object ModuleName -eq 'OSF Locomotion.dll')
    $script:Run.deployedSha256 = (Get-FileHash -LiteralPath $InstalledDll).Hash
    Assert-Test ($loaded.Count -eq 1 -and (Get-FileHash -LiteralPath $loaded[0].FileName).Hash -eq $script:Run.deployedSha256) 'The game runs the installed Locomotion'

    # The follower gets in the way. Grenades go in the pack, where the player can equip them.
    foreach ($command in '00005986.tai', 'player.additem 000115EF 20', "player.additem $($script:GunForms.Heavy) 1", "player.additem $($script:GunForms.Rifle) 1") {
        $null = Invoke-ConsoleCommand $command
    }
    Set-Weapon $script:GunForms.Pistol
    Move-ToStart -9 8

    $dir = Join-Path $script:GameDocuments 'SFSE\Logs\OSF Locomotion'
    $started = [DateTime]::UtcNow
    Write-JsonFile (Join-Path $script:Run.path 'ready.json') (Get-ProcessIdentity $game)
    Write-Host '[FreePlay] Ready. F8 marks a moment. Exit Starfield to finish.'
    $warned = $false
    while (-not $game.WaitForExit(1000)) {
        try { Sync-FreePlayRecording }
        catch {
            # The game may be closing or in the background. Try again in a second.
            if (-not $warned -and -not $game.HasExited) { Write-Warning "[FreePlay] $($_.Exception.Message)" }
            $warned = $true
        }
    }
    $files = @(Get-ChildItem -LiteralPath $dir -File -ErrorAction SilentlyContinue | Where-Object LastWriteTimeUtc -ge $started)
    if ($files.Count) { Copy-Item -LiteralPath $files.FullName -Destination $script:Run.path }
    $captures = @($files | Where-Object Name -like 'locomotion_*.csv').Count
    if (-not $captures) { throw '[blocked] The game closed without a saved recording.' }
    return "Played $([Math]::Round(([DateTime]::UtcNow - $started).TotalMinutes, 1)) minutes with $captures saved recordings."
}
