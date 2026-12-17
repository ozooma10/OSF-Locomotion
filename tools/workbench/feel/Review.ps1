# Supplemental review routes for the independent external recorder. Capture
# completion does not score the rendered motion or establish input acceptance.
function Get-ReviewState {
    $sample = Get-GameState
    if (!$sample.loaded -or $sample.snapshotStale -or !$sample.foreground -or $sample.pauseRequestCount) {
        throw '[blocked] Review requires fresh foreground gameplay.'
    }
    return $sample
}

function Initialize-Review([string]$Route) {
    $start = Get-ReviewState
    if ($start.cellFormId -ne 2876329) { throw '[blocked] Unexpected review fixture.' }
    if ($Route -in 'Neon','Gym','Parkour') {
        $cell = if ($Route -eq 'Neon') { 'CityNeonCore' } else { 'OSFParkourGym' }
        $null = Invoke-ConsoleCommand "coc $cell"
        $null = Wait-Observed "Loaded $cell" { Get-GameState } {
            param($s)
            if (!$s.loaded -or $s.snapshotStale -or !$s.foreground -or $s.menus.Count) { return $false }
            if ($Route -eq 'Neon') { return $s.cellFormId -eq 0x71D5A }
            return ($s.cellFormId -band 0xFFFFFF) -eq 0x800 -and [Math]::Abs($s.position.y + 10) -lt .5
        } 60
        Start-Sleep -Seconds 3
        for ($i = 0; $i -lt 14; $i++) { $null = Invoke-Input 'wheel' @('--dy','-120') }
    } elseif ($Route -eq 'Lateral') {
        $null = Invoke-ConsoleCommand '00005986.tai'
        $script:Run.feel.companionPauseRequested = 'Starfield.esm:00005986'
    }
    return Get-ReviewState
}

function Write-ReviewMark([string]$Name) {
    $sample = Get-ReviewState
    $tick = [Diagnostics.Stopwatch]::GetTimestamp()
    Add-Evidence 'review' $Name @{ tick=$tick; position=$sample.position; cell=$sample.cellFormId }
}

function Start-ReviewBurst([string]$Name, [int]$Frames, [int]$Interval) {
    $null = Get-ReviewState
    $status = Invoke-Input 'status'
    if (!$status.desktopUnlocked -or !$status.foreground -or $status.minimized) { throw '[blocked] Cannot capture review.' }
    Start-BurstCapture $Name $Frames $Interval
}

function Complete-ReviewBurst($Capture, [string]$Name, [int]$Frames) {
    Wait-BurstCapture $Capture $Name
    $images = @(Get-ChildItem -LiteralPath $script:Run.path -Filter "$Name*.png")
    if ($Capture.ExitCode -ne 0 -or $images.Count -ne $Frames) { throw "[blocked] Incomplete burst $Name." }
}

function Invoke-LateralReview($Driver) {
    $path = Join-Path $script:Run.path 'lateral.csv'
    foreach ($sprint in $false,$true) {
        foreach ($gap in 0,24,48) {
            foreach ($first in 'A','D') {
                $name = "turn-$first-$gap-$sprint"
                Write-ReviewMark $name
                $capture = Start-ReviewBurst $name 30 50
                $ticks = $Driver.LateralTurn(($first -eq 'A'), $sprint, $gap)
                [pscustomobject]@{ first=$first; sprint=$sprint; gap=$gap; start=$ticks[0]
                    up=$ticks[1]; change=$ticks[2]; release=$ticks[3] } | Export-Csv -LiteralPath $path -Append
                Complete-ReviewBurst $capture $name 30
                Start-Sleep -Milliseconds 900
                Write-ReviewMark "$name-end"
            }
        }
    }
}

function Invoke-RecoveryReview {
    $root = Assert-ChildPath (Join-Path $script:GameDocuments $script:SavePrefix) $script:SaveRoot
    if ((Read-JsonFile (Join-Path $root '.osf-test-harness.json')).harnessRoot -ne $script:HarnessRoot) {
        throw '[blocked] Recovery needs a private save directory.'
    }
    $savedAt = (Get-ReviewState).position
    $requested = [DateTime]::UtcNow
    Send-Key 0x74
    $save = Wait-Observed 'F5 wrote a new private quicksave' {
        Get-ChildItem -LiteralPath $root -Filter 'Quicksave*.sfs' -File |
            Where-Object { $_.LastWriteTimeUtc -ge $requested -and $_.Length } |
            Select-Object -First 1 FullName,Length
    } { param($file) $null -ne $file } 20
    Start-Sleep -Seconds 2
    Assert-Test ((Get-Item -LiteralPath $save.FullName).Length -eq $save.Length) 'Quicksave size stable' (Get-FileHash -LiteralPath $save.FullName)
    Send-Key 87 950
    Start-Sleep -Seconds 1
    $moved = Get-ReviewState
    Assert-Test ([Math]::Abs($moved.position.y - $savedAt.y) -gt 1) 'Moved away from quicksave' $moved.position
    Send-Key 0x78
    $restored = Wait-Observed 'F9 restored the saved location' { Get-GameState } {
        param($s)
        $s.loaded -and $s.foreground -and !$s.snapshotStale -and !$s.menus.Count -and
            $s.cellFormId -eq $moved.cellFormId -and [Math]::Abs($s.position.y - $savedAt.y) -lt .1 -and
            [Math]::Abs($s.position.x - $savedAt.x) -lt .1
    } 45
    Start-Sleep -Seconds 5
    $null = Save-Capture 'after-load'
    Send-Key 87 950
    Start-Sleep -Seconds 1
    $after = Get-ReviewState
    Assert-Test ([Math]::Abs($after.position.y - $restored.position.y) -gt 1) 'First forward press after quickload moved the player' $after.position
    # The pinned save can be unarmed. Equip the Starfield.esm Eon and
    # supply 7.77 mm ammunition after loading, only in this session.
    foreach ($cmd in 'player.additem 476C4 1','player.additem 4AD3E 100','player.equipitem 476C4') {
        $null = Invoke-ConsoleCommand $cmd
        Start-Sleep -Milliseconds 550
    }
    for ($i = 0; $i -lt 18; $i++) { $null = Invoke-Input 'wheel' @('--dy','120') }
    Start-Sleep -Milliseconds 700
    $null = Save-Capture 'first-person'
    Send-Key 82
    Start-Sleep -Seconds 2
    $null = Save-Capture 'first-drawn'
    for ($i = 0; $i -lt 18; $i++) { $null = Invoke-Input 'wheel' @('--dy','-120') }
    Start-Sleep -Seconds 1
    $null = Save-Capture 'third-drawn'
    $aim = Start-ReviewBurst 'aim' 5 175
    $null = Invoke-Input 'click' @('--at-cursor','--button','right','--hold-ms','950')
    Complete-ReviewBurst $aim 'aim' 5
    $null = Get-ReviewState
    $null = Invoke-Input 'click' @('--at-cursor','--button','left','--hold-ms','80')
    Start-Sleep -Milliseconds 650
    $null = Save-Capture 'after-shot'
    $reload = Start-ReviewBurst 'magazine' 6 330
    Send-Key 82
    Start-Sleep -Seconds 2
    Complete-ReviewBurst $reload 'magazine' 6
    $null = Save-Capture 'reload-request'
    Send-Key 82 900
    Start-Sleep -Seconds 2
    $null = Save-Capture 'sheathed'
    Send-Key 70
    Start-Sleep -Seconds 1
    $null = Save-Capture 'scanner-open'
    Send-Key 70
    Start-Sleep -Seconds 1
    $null = Save-Capture 'scanner-closed'
    $before = Get-ReviewState
    Send-Key 83 950
    Start-Sleep -Seconds 1
    $end = Get-ReviewState
    Assert-Test ([Math]::Abs($end.position.y - $before.position.y) -gt 1) 'Movement after view and weapon changes' $end.position
}

function Invoke-GymReview($Driver, $View) {
    foreach ($trial in @(
        @('stairs',6.8,7), @('ramp',6.8,13), @('knee',9,-6.5),
        @('rail',0,-6.5), @('corner',-4.2,4.2), @('mantle',-10,-8.45), @('stack',0,14.65)
    )) {
        $name,$x,$y = $trial
        $null = Get-ReviewState
        foreach ($cmd in 'player.setpos z 5',"player.setpos x $x","player.setpos y $y",'player.setpos z 0.08','player.setangle z 0') {
            $null = Invoke-ConsoleCommand $cmd
        }
        Start-Sleep -Milliseconds 900
        $p = (Get-ReviewState).position
        # Landing from the previous fixture can carry the capsule sideways.
        # Correct once on the floor, then check the full position again.
        if ([Math]::Abs($p.x-$x) -gt .1 -or [Math]::Abs($p.y-$y) -gt .1) {
            Add-Evidence 'retry-placement' $name $p
            $null = Invoke-ConsoleCommand "player.setpos x $x"
            $null = Invoke-ConsoleCommand "player.setpos y $y"
            Start-Sleep -Milliseconds 700
            $p = (Get-ReviewState).position
        }
        if ([Math]::Abs($p.x-$x) -gt .1 -or [Math]::Abs($p.y-$y) -gt .1 -or [Math]::Abs($p.z) -gt .1) {
            throw "[blocked] Wrong start at $name."
        }
        $Driver.FaceLane($View)
        Write-ReviewMark $name
        $burst = Start-ReviewBurst $name 12 220
        $climb = $name -in 'stairs','ramp'  # Both ascend along +X.
        $Driver.GymApproach(($name -in 'mantle','stack'),($name -eq 'corner'),$climb)
        Complete-ReviewBurst $burst $name 12
        Write-ReviewMark "$name-end"
        if ($climb) { Send-Key 65 1000 } else { Send-Key 83 850 }
        Start-Sleep -Milliseconds 950
        Write-ReviewMark "$name-retreat"
    }
}

function Invoke-NeonReview {
    Start-Sleep -Seconds 12
    $null = Save-Capture 'neon-before'
    Start-Sleep -Seconds 3
    $origin = (Get-ReviewState).position.y
    Write-ReviewMark 'start'
    foreach ($leg in 1..4) {
        # Vanilla backs up slower than it moves forward. Equal holds drift
        # into a different crowd. Aim for the same 3.3 m mark each time.
        $hold = 950
        if ($script:Run.feel.preset -eq 'Vanilla') {
            $offset = (Get-ReviewState).position.y - $origin
            $hold = [Math]::Clamp([int](610 - 180 * $offset), 350, 800)
        }
        Send-Key 87 $hold
        Start-Sleep -Milliseconds (1900 - $hold)
        Write-ReviewMark "out-$leg"
        Send-Key 83 950
        Start-Sleep -Milliseconds 950
        Write-ReviewMark "back-$leg"
    }
    Write-ReviewMark 'end'
    $null = Save-Capture 'neon-after'
}

function Invoke-ReviewRoute([string]$Route, $Driver, $View) {
    $Driver.FaceLane($View)
    switch ($Route) {
        Lateral  { Invoke-LateralReview $Driver }
        Recovery { Invoke-RecoveryReview }
        { $_ -in 'Gym','Parkour' } { Invoke-GymReview $Driver $View }
        Neon     { Invoke-NeonReview }
        default  { throw '[blocked] Unknown review route.' }
    }
}
