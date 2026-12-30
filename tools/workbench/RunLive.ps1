# At the final boundary all keys are up. A brief focus change here used to
# discard the whole capture. Never replay input or refocus during a sequence.
function Wait-WorkbenchCaptureFocus {
    $timer = [Diagnostics.Stopwatch]::StartNew()
    do {
        $window = Invoke-Input 'status'
        if ($window.desktopUnlocked -and $window.foreground -and -not $window.minimized) {
            $gameState = Get-GameState
            if ($gameState.loaded -and $gameState.foreground -and -not $gameState.snapshotStale) {
                return
            }
        }
        Start-Sleep -Milliseconds 400
    } while ($timer.Elapsed.TotalSeconds -lt 30)
    throw '[blocked] Lost foreground gameplay before the final F4 capture.'
}

# Starfield opens its menu when another window takes the focus. Only between routes, with all keys up.
function Close-InterruptionMenu {
    for ($i = 0; $i -lt 3 -and @((Get-GameState).menus).Count; $i++) {
        $null = Send-Key 27 80
        Start-Sleep -Milliseconds 900
    }
    if (@((Get-GameState).menus).Count) { throw '[blocked] A menu stays open over the game.' }
}

# A scheduled task flashes a console window even with a hidden style, and closing it can bring any other window to the
# front. Let one that is due start and finish before filming.
$script:DesktopTasks = $null
function Wait-QuietDesktop([int]$Seconds) {
    $script:DesktopTasks ??= @(Get-ScheduledTask | Where-Object {
        $_.State -ne 'Disabled' -and "$($_.Principal.LogonType)" -like 'Interactive*' -and $_.TaskPath -notlike '\Microsoft\*'
    })
    while ($due = $script:DesktopTasks | Get-ScheduledTaskInfo | Where-Object {
            $_.NextRunTime -and $_.NextRunTime -gt (Get-Date).AddSeconds(-3) -and $_.NextRunTime -lt (Get-Date).AddSeconds($Seconds) } |
            Sort-Object NextRunTime | Select-Object -Last 1) {
        Write-Host "[Workbench] Waiting for $($due.TaskName) at $($due.NextRunTime.ToString('HH:mm:ss'))"
        Start-Sleep -Milliseconds ([Math]::Max(500, ($due.NextRunTime.AddSeconds(4) - (Get-Date)).TotalMilliseconds))
        for ($i = 0; $i -lt 60 -and ($script:DesktopTasks | Get-ScheduledTask | Where-Object State -eq 'Running'); $i++) {
            Start-Sleep -Milliseconds 500
        }
        Start-Sleep -Milliseconds 1500
    }
    Wait-WorkbenchCaptureFocus
    Close-InterruptionMenu
}

# Fists come first because the pinned save starts with an empty weapon slot.
# Weapons and their shared ammunition are added only to the disposable save.
$script:ArmedRoutes = [ordered]@{
    FistsDraw = ''; FistsFight = ''
    PistolDraw = '000476C4'; PistolFight = '000476C4'
    RifleDraw = '00028A02'; RifleFight = '00028A02'
    KnifeDraw = '00035A48'; KnifeFight = '00035A48'
}

# The gun, then the route in MovementInput.GunReview. Marker order.
$script:GunForms = @{ Pistol = '000476C4'; Rifle = '00028A02'; Heavy = '000546CD' }
$script:GunRoutes = @(
    foreach ($gun in 'Pistol','Heavy','Rifle') {
        foreach ($route in 'Lowered','Raised','Reload','Wall','View','Holster') { "$gun $route" }
    }
)

# Start of each filmed walk and the run, clear of the west wall and the cargo.
$script:WalkRoutes = [ordered]@{ WalkArms = -9,14; WalkCurves = -6,8; WalkTurns = -6,8; RunArms = -9,8 }

# What he wears and the way he faces, in degrees from the camera's view. Starfield's own idle comes last, with Locomotion off.
$script:IdleOutfits = @{ Clothes = , '002456F4'; Suit = '001E2B18', '001E2B19' }
$script:IdleRoutes = [ordered]@{
    ClothesFront = 'Clothes', 180; ClothesAngle = 'Clothes', 225; ClothesSide = 'Clothes', 90; ClothesStops = 'Clothes', 180
    SuitFront = 'Suit', 180; SuitAngle = 'Suit', 135; Starfield = 'Clothes', 180
}

function Move-ToStart([double]$X, [double]$Y) {
    foreach ($command in "player.setpos x $X", "player.setpos y $Y") { $null = Invoke-ConsoleCommand $command }
    Start-Sleep -Milliseconds 900
    $position = (Get-GameState).position
    if ([Math]::Abs($position.x - $X) -gt .5 -or [Math]::Abs($position.y - $Y) -gt .5) {
        throw "[blocked] Could not start the route at $X, $Y."
    }
}

function Set-Weapon([string]$Weapon) {
    foreach ($command in "player.additem $Weapon 1", 'player.additem 0004AD3E 1000', "player.equipitem $Weapon") {
        $null = Invoke-ConsoleCommand $command
        Start-Sleep -Milliseconds 550
    }
}

function Initialize-ArmedRoute([string]$Name, [string]$Equipped) {
    $weapon = $script:ArmedRoutes[$Name]
    if ($weapon -ne $Equipped) {
        $null = Send-Key 82 850  # Holster.
        Start-Sleep -Milliseconds 1300
        Set-Weapon $weapon
    }
    Move-ToStart -9 8
    return $weapon
}

function Initialize-GunRoute([string]$Gun, [string]$Equipped) {
    if ($Gun -ne $Equipped) { Set-Weapon $script:GunForms[$Gun] }
    Move-ToStart -9 8
    return $Gun
}

function Initialize-IdleRoute([string]$Name, [string]$Worn) {
    $outfit, $heading = $script:IdleRoutes[$Name]
    if ($outfit -ne $Worn) {
        $null = Invoke-ConsoleCommand 'player.unequipall'
        foreach ($item in $script:IdleOutfits[$outfit]) {
            foreach ($command in "player.additem $item 1", "player.equipitem $item") { $null = Invoke-ConsoleCommand $command }
        }
    }
    Move-ToStart -6 8
    $null = Invoke-ConsoleCommand "player.setangle z $heading"
    Start-Sleep -Milliseconds 2500
    # Last, because these frames still count toward the previous marker.
    if ($Name -eq 'Starfield') { Send-Key 117 80 }
    return $outfit
}

# Called only by Test-Locomotion.ps1 after the fixture and native handshake.
function Invoke-LocomotionWorkbench {
    param([switch]$Stress, [switch]$AlignLane, [switch]$Wall, [switch]$SprintCurves, [switch]$Combat, [switch]$Walk, [switch]$Idle, [switch]$Guns, [switch]$WithAnimation)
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
    if ($Wall -or $AlignLane -or $CaptureId) {
        $probe = @($game.Modules | Where-Object ModuleName -eq 'OSFFeelProbe.dll')
        Assert-Test ($probe.Count -eq 1 -and (Get-FileHash -LiteralPath $probe[0].FileName).Hash -eq
            (Get-FileHash -LiteralPath $observer).Hash) 'Camera observer matches selected build'
        if ($CaptureId) { Wait-QuietDesktop 12 }
        $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting("Local\OSFFeelProbe-$($game.Id)")
        try {
            $view = $map.CreateViewAccessor()
            try {
                if ($view.ReadInt64(0) -ne 0 -or $view.ReadInt64(8) -ne [Diagnostics.Stopwatch]::Frequency) {
                    throw '[blocked] Camera observer not fresh.'
                }
                $view.Write(0, [int]1)
                Start-Sleep -Milliseconds 500
                $driver.FaceLane($view)
            } finally { $view.Write(0, [int]0); $view.Dispose() }
        } finally { $map.Dispose() }
    }
    $dir = Join-Path $script:GameDocuments 'SFSE\Logs\OSF Locomotion'
    $seen = @(Get-ChildItem -LiteralPath $dir -Filter 'locomotion_*.csv' -File -ErrorAction SilentlyContinue | ForEach-Object Name)
    $started = [DateTime]::UtcNow
    Send-Key 115 80
    Start-Sleep -Milliseconds 400
    $scenarios = 'Reversals','Jump','Curves','Stick','Lock','LockOff'
    if ($Stress) {
        $scenarios += 'Opposites','Taps','Compass','Gaits','AirTurns','Flicks','Slalom','SlalomOff','ToggleMoving'
    }
    if ($Wall) { $scenarios = 'Wall','WallSlide','Obstacle' }
    if ($SprintCurves) { $scenarios = @() }
    if ($Stress -or $SprintCurves) { $scenarios += 'Sprint100','Sprint150','Sprint225' }
    if ($Combat) {
        $scenarios = 'Holstered','DrawStrafe','Relax','Sheathe'
        if ($WithAnimation) { $scenarios += 'Playback' }
    }
    if ($CaptureId) {
        $scenarios = if ($Combat) { @($script:ArmedRoutes.Keys) } elseif ($Walk) { @($script:WalkRoutes.Keys) } elseif ($Idle) { @($script:IdleRoutes.Keys) } elseif ($Guns) { $script:GunRoutes } else { 'AD','DA','JumpLeft','JumpRight','WallStop' }
        $marker = 0
        $equipped = ''
        # The follower otherwise walks through the picture.
        if ($Combat -or $Walk -or $Idle -or $Guns) { $null = Invoke-ConsoleCommand '00005986.tai' }
        if ($Idle) { $null = Invoke-ConsoleCommand 'fov 70 70' }
    }
    $captureError = $null
    foreach ($name in $scenarios) {
        if ($CaptureId) { Wait-QuietDesktop 27 }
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
        try {
            if ($CaptureId -and $Combat) { $equipped = Initialize-ArmedRoute $name $equipped }
            if ($Idle) { $equipped = Initialize-IdleRoute $name $equipped }
            if ($Guns) {
                $gun, $route = $name -split ' '
                $equipped = Initialize-GunRoute $gun $equipped
            }
            if ($Walk) {
                $x, $y = $script:WalkRoutes[$name]
                Move-ToStart $x $y
            }
        } catch {
            $captureError = $_
            break
        }
        Drop-Marker
        if ($CaptureId) {
            $marker++
            $action = if ($Combat) { { $driver.ArmedReview(($name -creplace '^.*(?=Draw|Fight)')) } }
                elseif ($Walk) { { $driver.WalkReview($name) } } elseif ($Idle) { { $driver.IdleReview($name -eq 'ClothesStops') } }
                elseif ($Guns) { { $driver.GunReview($route, $gun -eq 'Heavy') } } else { { $driver.ReviewAction($name) } }
            if ($CaptureMode -eq 'Standard') {
                Start-Sleep -Milliseconds 1800
                $null = & $action
                Start-Sleep -Milliseconds 700
            } else {
                try { Invoke-ReviewClip $script:ReviewCapture $name $marker $action }
                catch {
                    # Keep prior markers and the failing window. Never resume a failed action.
                    $captureError = $_
                    break
                }
            }
            Start-Sleep -Milliseconds 650
            continue
        }
        if ($name -in 'Opposites','SlalomOff') {
            # Change ownership after the marker to preserve the preceding comparison.
            Send-Key 117 80
            Start-Sleep -Milliseconds 500
        }
        switch ($name) {
            Holstered { Send-Key 87 900 }
            DrawStrafe {
                Send-Key 82 80
                Start-Sleep -Milliseconds 1800
                $driver.CombatStrafe()
            }
            Relax {
                Start-Sleep -Milliseconds 7000
                Send-Key 68 900
                Start-Sleep -Milliseconds 400
                Send-Key 65 900
            }
            Sheathe {
                Send-Key 82 850
                Start-Sleep -Milliseconds 1300
                Send-Key 83 900
            }
            Playback {
                Invoke-AnimationHandoff
                Send-Key 87 900
            }
            Reversals { $driver.Reversals() }
            Jump { $driver.Jump() }
            Curves { $driver.Curves() }
            Stick { $driver.Stick() }
            Wall {
                $burst = Start-BurstCapture 'wall' 8 470
                try { $driver.Wall() } finally { Wait-BurstCapture $burst 'wall' }
            }
            WallSlide { $driver.WallSlide() }
            Obstacle {
                # Keep the crossover out of the burst. The capture timeout
                # includes encoding every full-resolution frame to PNG.
                $driver.LineUpWithCargo()
                $burst = Start-BurstCapture 'obstacle' 11 1000
                try { $driver.Obstacle() } finally { Wait-BurstCapture $burst 'obstacle' }
            }
            Opposites { $driver.Opposites() }
            Taps { $driver.Taps() }
            Compass { $driver.Compass() }
            Gaits { $driver.Gaits() }
            AirTurns { $driver.AirTurns() }
            Flicks { $driver.Flicks() }
            { $_ -in 'Slalom','SlalomOff' } { $driver.Slalom() }
            ToggleMoving { $driver.ToggleMoving() }
            { $_ -in 'Sprint100','Sprint150','Sprint225' } {
                $bonus = @{ Sprint100 = 0; Sprint150 = 50; Sprint225 = 125 }[$name]
                if ($bonus) { $null = Invoke-ConsoleCommand "player.modav speedmult $bonus" }
                try {
                    Start-Sleep -Milliseconds 350
                    # A fresh fixture starts further south than the extended route.
                    $backwards = if ($SprintCurves) { $name -eq 'Sprint150' } else { $name -ne 'Sprint150' }
                    $driver.SprintCircle($backwards)
                    Start-Sleep -Milliseconds 1300
                } finally {
                    if ($bonus) { $null = Invoke-ConsoleCommand "player.modav speedmult -$bonus" }
                }
            }
            { $_ -in 'Lock','LockOff' } {
                # SpeedMult is changed only on the disposable fixture. Both effects
                # must be observable in the capture, regardless of the command receipts.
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
    try {
        Wait-WorkbenchCaptureFocus
        if ($captureError) { Close-InterruptionMenu }
        Send-Key 115 80
        $csv = Wait-Observed 'new workbench CSV and profiler dump' {
            $files = @(Get-ChildItem -LiteralPath $dir -Filter 'locomotion_*.csv' -File |
                Where-Object { $_.Name -notin $seen -and $_.LastWriteTimeUtc -ge $started -and $_.Length -gt 0 })
            if ($files.Count -gt 1) { throw '[blocked] Multiple new captures, refusing ambiguous evidence.' }
            if ($files.Count -eq 1) {
                $perf = Join-Path $dir ($files[0].Name.Replace('locomotion_', 'perf_').Replace('.csv','.json'))
                if (Test-Path -LiteralPath $perf) { return $files[0].FullName }
            }
        } { param($path) [bool]$path } 12
    } catch {
        # The interruption explains a capture that never came.
        if ($captureError) { throw $captureError }
        throw
    }
    $perfPath = Join-Path $dir ([IO.Path]::GetFileName($csv).Replace('locomotion_', 'perf_').Replace('.csv','.json'))
    Copy-Item -LiteralPath $csv, $perfPath -Destination $script:Run.path
    $csvPath = Join-Path $script:Run.path ([IO.Path]::GetFileName($csv))
    if ($captureError) { throw $captureError }
    $analysisArgs = @($csvPath, '--dll', $script:WorkbenchDll)
    if ($Stress) { $analysisArgs += '--stress' }
    if ($Wall) { $analysisArgs += '--wall' }
    if ($SprintCurves) { $analysisArgs += '--sprint-curves' }
    if ($Combat) { $analysisArgs += $(if ($CaptureId) { '--armed' } elseif ($WithAnimation) { '--combat-animation' } else { '--combat' }) }
    if ($Walk) { $analysisArgs += '--walk' }
    if ($Idle) { $analysisArgs += '--idle' }
    if ($Guns) { $analysisArgs += '--guns' }
    if ($CaptureId -and -not ($Combat -or $Walk -or $Idle -or $Guns)) {
        & python -B (Join-Path $PSScriptRoot 'review_motion.py') $csvPath $script:WorkbenchDll $CaptureMode | Out-Host
    } else {
        & python (Join-Path $PSScriptRoot 'analyze.py') @analysisArgs | Out-Host
    }
    if ($LASTEXITCODE -eq 2) { throw '[blocked] Live workbench coverage incomplete. See workbench.md.' }
    if ($LASTEXITCODE -ne 0) { throw '[failed] Live workbench did not pass. See workbench.md.' }
}
