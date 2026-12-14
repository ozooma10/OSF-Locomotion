# Uses the sibling Animation project's ComposeProbe on a disposable fixture.
function Test-AnimationModules($Game, $PluginDirectory, $Animation, $Probe, $Pair = $null) {
    $expected = @{
        'OSF Animation.dll' = $Animation
        'OSF Locomotion.dll' = Join-Path $PluginDirectory 'OSF Locomotion.dll'
        'OSFComposeProbe.dll' = $Probe
    }
    if ($Pair) { $expected["OSFPairProbe.dll"] = $Pair }
    $modules = @($Game.Modules | Where-Object { $expected.ContainsKey($_.ModuleName) } | ForEach-Object {
        @{ name=$_.ModuleName; path=$_.FileName; sha256=(Get-FileHash -LiteralPath $_.FileName).Hash }
    })
    Write-JsonFile (Join-Path $script:Run.path 'loaded-modules.json') $modules
    foreach ($name in $expected.Keys) {
        $loaded = @($modules | Where-Object { $_.name -eq $name })
        Assert-Test ($loaded.Count -eq 1 -and $loaded[0].sha256 -eq (Get-FileHash -LiteralPath $expected[$name]).Hash) "Loaded $name matches the selected file" $loaded
    }
    $log = Get-Content -LiteralPath (Join-Path $script:Run.logs 'OSF Locomotion.log') -Raw
    Assert-Test ($log.Contains('OSF Animation: PRESENT (SceneAPI v2: CONNECTED, PlaybackFlagsV1: CONNECTED)') -and
        $log.Contains('BGSModelNode::Update owner: Animation (shared)')) 'Animation owns the shared hook and both API connections are live'
}

function Invoke-AnimationProbe([string]$Name) {
    $game = Get-OwnedGame
    if (-not $game) { throw '[blocked] Lost game before the Animation test.' }
    $token = [guid]::NewGuid().ToString('N')
    $marker = Join-Path ([IO.Path]::GetTempPath()) "$Name-$($game.Id).start"
    $log = Join-Path $script:Run.logs "$Name.log"
    if (Test-Path -LiteralPath $marker) { throw '[blocked] Probe request already exists for this process.' }
    try {
        [IO.File]::WriteAllText($marker, $token)
        $line = Wait-Observed "$Name playback and release" {
            if (-not (Get-OwnedGame)) { throw '[failed] Game exited during Animation test.' }
            Get-Content -LiteralPath $log -Tail 15 -ErrorAction SilentlyContinue |
                Where-Object { $_ -like "*token=$token done=1*" } | Select-Object -Last 1
        } { param($value) $null -ne $value } 40
        return $line
    } finally {
        if ((Test-Path -LiteralPath $marker) -and [IO.File]::ReadAllText($marker) -eq $token) {
            Remove-Item -LiteralPath $marker
        }
    }
}

function Invoke-AnimationHandoff {
    $line = Invoke-AnimationProbe 'OSFComposeProbe'
    $stats = @{}
    foreach ($m in [regex]::Matches($line, '\b(\w+)=(\d+)\b')) { $stats[$m.Groups[1].Value] = [int]$m.Groups[2].Value }
    $script:Run.compose = $stats
    Assert-Test ($stats.failures -eq 0 -and $stats.pre -ge 120 -and $stats.pre -eq $stats.post -and
        $stats.writes -eq $stats.pre -and $stats.stages -eq $stats.pre -and $stats.ContainsKey('errorUm') -and
        $stats.errorUm -le 100) 'Stage 200, pre, post and composed joint agree' $stats
    Assert-Test ($stats.idle -ge 40 -and $stats.clip -ge 40 -and $stats.fading -gt 0 -and
        $stats.released -ge 40 -and ($stats.idle + $stats.clip + $stats.fading + $stats.released) -eq $stats.pre) 'Verified callbacks before, during and after playback' $stats
    $state = Get-GameState
    Assert-Test ($state.loaded -and -not $state.snapshotStale -and $state.foreground) 'Gameplay responding after Animation playback'
}

function Invoke-PairHandoff {
    $line = Invoke-AnimationProbe 'OSFPairProbe'
    Assert-Test ($line -match 'rounds=2 retired=1 .*result=ok\s*$') 'Both cast orders released and the disposable actor retired' $line
    $token = [regex]::Match($line, 'token=([a-f0-9]{32})').Groups[1].Value
    $lines = Get-Content -LiteralPath (Join-Path $script:Run.logs 'OSFPairProbe.log') |
        Where-Object { $_ -like "*token=$token handle=*" }
    $script:Run.pairs = @(foreach ($entry in $lines) {
        if ($entry -match 'handle=(\d+) yielded=(\d+) paused=(\d+) resumed=(\d+) recovered=(\d+)') {
            @{ handle=[int]$Matches[1]; yielded=[int]$Matches[2]; paused=[int]$Matches[3]
               resumed=[int]$Matches[4]; recovered=[int]$Matches[5] }
        }
    })
    $pairs = $script:Run.pairs
    Assert-Test ($pairs.Count -eq 2 -and $pairs[0].handle -ne $pairs[1].handle) 'Two distinct paired scenes' $pairs
    foreach ($pair in $pairs) {
        Assert-Test ($pair.yielded -ge 60 -and $pair.paused -ge 24 -and $pair.resumed -ge 48 -and
            $pair.recovered -ge 40) "Shared clock, scene ownership and locomotion recovery on handle $($pair.handle)" $pair
    }
}
