# Use the real menu, its observed bindings and an isolated test store. The
# independent actor recorder stops sampling while the game is paused.
function Install-MenuResumeFixture([string]$Stage, [string]$Payload) {
    $mod = Join-Path $script:ModRoot $script:HarnessModName
    $plugins = Join-Path $mod 'SFSE/Plugins'
    $schema = 'SFSE/Plugins/OSF/Settings/schemas/osf.locomotion.json'
    $values = Join-Path $script:Run.path 'settings-values'
    Copy-Tree $Stage $mod
    if ($vanilla) { Copy-Item -LiteralPath (Join-Path $Payload $schema) -Destination (Join-Path $mod $schema) }
    $script:Run.schemaSha256 = (Get-FileHash -LiteralPath (Join-Path $Payload $schema)).Hash
    Write-JsonFile (Join-Path $plugins 'OSFSettingsTestHarness.json') @{ valuesDir=$values }
    Write-JsonFile (Join-Path $values 'internal.json') @{ lastPage=@{page='mod/osf.locomotion'; section=''}; recentLaunchers=@() }
    Write-JsonFile (Join-Path $values 'osfsettings.json') @{ formatVersion=1; values=@{ rememberLastPage=$true } }
    Write-JsonFile (Join-Path $values 'osf.locomotion.json') @{ formatVersion=1; values=@{ 'locomotion.speedProfile'='fastSprint' } }
}

function Set-ResumeOption([string]$Key, [string]$Action, $Expected) {
    $null = Select-SettingsRow 'osf.locomotion' $Key
    Send-SettingsAction $Action
    $path = Join-Path $script:Run.path 'settings-values/osf.locomotion.json'
    $null = Wait-Observed "$Key saved as $Expected" { Read-JsonFile $path } {
        param($saved) $saved -and $saved.values.Contains($Key) -and $saved.values[$Key] -eq $Expected
    } 5
    $null = Wait-SettingsReady
}

function Invoke-MenuResume($View) {
    . $settingsSmoke
    $TranslationRegistration = $false
    $settings = Get-SettingsState
    Assert-Test ($settings.ready -and $settings.openKeyCode -eq 121 -and
        $settings.valuesDirectory -eq (Join-Path $script:Run.path 'settings-values')) 'F10 and private settings storage verified'
    Start-Sleep -Seconds 4
    foreach ($trial in 'control','toggle-matched','fast-sprint','repeat-control') {
        $before = Get-ReviewState
        $timer = [Diagnostics.Stopwatch]::StartNew()
        $opened = Open-Settings
        Assert-Test ($opened.ui.mod -eq 'osf.locomotion') "Locomotion page opened for $trial" $opened.ui.mod
        if ($trial -eq 'toggle-matched') {
            Set-ResumeOption 'locomotion.enabled' Accept $false
            Set-ResumeOption 'locomotion.enabled' Accept $true
            Set-ResumeOption 'locomotion.speedProfile' Left 'matched'
        } elseif ($trial -eq 'fast-sprint') {
            Set-ResumeOption 'locomotion.speedProfile' Right 'fastSprint'
        }
        for ($i = 0; $i -lt 3; $i++) {
            $menu = Wait-SettingsReady
            if ($menu.ui.navigation.focused) { break }
            Send-SettingsAction Cancel
            Start-Sleep -Milliseconds 150
        }
        if (!$menu.ui.navigation.focused) { throw '[blocked] Sidebar focus missing before close.' }
        Start-Sleep -Milliseconds ([Math]::Max(0L, 8000L - $timer.ElapsedMilliseconds))
        $index = $View.ReadInt32(4)
        $closeTick = [Diagnostics.Stopwatch]::GetTimestamp()
        Send-SettingsAction Cancel
        $null = Wait-Observed 'F10 menu closed' { Get-SettingsState } { param($s) !$s.menuOpen } 5
        $null = Get-ReviewState
        Send-Key 87 450
        Start-Sleep -Milliseconds 3500
        $after = Get-ReviewState
        $distance = [Math]::Sqrt([Math]::Pow($after.position.x - $before.position.x, 2) +
            [Math]::Pow($after.position.y - $before.position.y, 2))
        [pscustomobject]@{ trial=$trial; resumeIndex=$index; closeTick=$closeTick
            endIndex=$View.ReadInt32(4); travel=$distance } |
            Export-Csv -LiteralPath (Join-Path $script:Run.path 'menu-resume.csv') -Append
        Assert-Test ($distance -gt 0.25) "Movement resumed after $trial" $distance
    }
    # Same dwell with the built-in menu. Keep the actor still for this last
    # observation so the fixture doesn't run out of travel lane.
    Send-Key 27
    $null = Wait-Observed 'Pause menu open' { Get-GameState } { param($s) 'PauseMenu' -in $s.menus } 8
    Start-Sleep -Seconds 8
    $index = $View.ReadInt32(4)
    $closeTick = [Diagnostics.Stopwatch]::GetTimestamp()
    Send-Key 27
    $null = Wait-Observed 'Pause menu closed' { Get-GameState } {
        param($s) 'PauseMenu' -notin $s.menus -and !$s.pauseRequestCount
    } 8
    Start-Sleep -Seconds 4
    $null = Get-ReviewState
    [pscustomobject]@{ trial='native-pause'; resumeIndex=$index; closeTick=$closeTick
        endIndex=$View.ReadInt32(4); travel=0 } |
        Export-Csv -LiteralPath (Join-Path $script:Run.path 'menu-resume.csv') -Append
}
