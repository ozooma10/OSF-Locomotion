function Invoke-PowerCourse {
    $game = Get-OwnedGame
    $status = Invoke-Input 'status'
    if (!$game -or !$status.foreground -or !$status.desktopUnlocked -or $status.minimized -or
        $status.pid -ne $game.Id -or $status.startFiletime -ne $game.StartTime.ToFileTimeUtc().ToString()) {
        throw '[blocked] Need the handshaken foreground game.'
    }
    foreach ($name in 'OSF Locomotion.dll','OSFPowerProbe.dll') {
        $loaded = @($game.Modules | Where-Object ModuleName -eq $name)
        $expected = if ($name -eq 'OSFPowerProbe.dll') { $script:Run.probeSha256 } else { $script:Run.releaseSha256 }
        Assert-Test ($loaded.Count -eq 1 -and (Get-FileHash -LiteralPath $loaded[0].FileName).Hash -eq $expected) "Loaded $name matches staging"
    }
    $unexpected = 'OSF Animation.dll','OSF Parkour.dll','OSFSettings.dll','DyMC.dll','GravDashMomentumFix.dll'
    Assert-Test (@($game.Modules.ModuleName | Where-Object { $_ -in $unexpected }).Count -eq 0) 'Standalone movement and dash control'
    $driver = [MovementInput]::new($game.Id, [long]$status.startFiletime, [long]$status.hwnd)
    $dir = $script:Run.path
    $script:Run.powerSuite = $Powers
    $script:Run.powerMarkers = [ordered]@{}
    $script:Run.runtime = $game.MainModule.FileVersionInfo.FileVersion
    $scorer = Join-Path $PSScriptRoot 'powers.py'
    $script:Run.powerScorerSha256 = (Get-FileHash -LiteralPath $scorer).Hash
    $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting("Local\OSFPowerProbe-$($game.Id)")
    $view = $map.CreateViewAccessor()
    function Mark-Power([int]$Number, [string]$Name) {
        $state = Get-GameState
        if (!$state.foreground -or !$state.loaded -or $state.snapshotStale) { throw "[blocked] Lost gameplay before $Name" }
        if ($state.cellFormId -ne 2876329) { throw '[blocked] Power course needs the pinned test cell.' }
        Add-Evidence 'scenario' $Name $state
        $script:Run.powerMarkers["$Number"] = $Name
        Write-Host "[Powers] $Number $Name"
        $view.Write(0, $Number)
    }
    function Select-Power([string]$Spell) {
        $null = Invoke-ConsoleCommand "player.restoreav starpower 100"
        $null = Invoke-ConsoleCommand "player.equipspell $Spell voice"
        Start-Sleep -Milliseconds 400
    }
    function Invoke-MovingCast([int]$Number, [string]$Name, [string]$Spell) {
        Select-Power $Spell
        Mark-Power $Number $Name
        $driver.CastPower($true,$false)
        Send-Key 83 950
        Send-Key 83 950
        Start-Sleep -Milliseconds 600
    }
    function Reset-Lane([int]$Y = 3) {
        $null = Invoke-ConsoleCommand 'player.setpos x -9'
        $null = Invoke-ConsoleCommand "player.setpos y $Y"
        Start-Sleep -Milliseconds 600
    }
    function Add-Ranks([string]$Spell, [int]$Count) {
        for ($i = 0; $i -lt $Count; ++$i) {
            $null = Invoke-ConsoleCommand "player.addperk $($catalog[$Spell].perk)"
        }
    }
    try {
        if ($view.ReadInt64(0) -ne 0 -or $view.ReadInt64(8) -ne [Diagnostics.Stopwatch]::Frequency) {
            throw '[blocked] Power observer is stale or missing subscriptions.'
        }
        $catalog = [ordered]@{}
        $batch = Get-Content -Raw (Join-Path $ProjectRoot 'assets/dev/osf_powers.txt')
        foreach ($entry in [regex]::Matches($batch, '(?m)^; ([^\r\n]+)\r?\nplayer\.addspell ([0-9A-F]{8})\r?\nplayer\.addperk ([0-9A-F]{8})\r?$')) {
            $catalog[$entry.Groups[2].Value] = @{ name = $entry.Groups[1].Value; perk = $entry.Groups[3].Value }
        }
        if ($catalog.Count -ne 24) { throw '[blocked] Expected the 24 vanilla spell and perk pairs.' }
        $movement = '002C538C','002C5A63','002C5A4E','002BACB5','002C5389','002BACBA','002C5A62','002BACB7','002C5388'
        $spells = if ($Powers -eq 'Movement') { $movement } elseif ($Powers -eq 'Stacking') {
            $movement[0..4]
        } elseif ($Powers -eq 'Casting') {
            $catalog.Keys | Where-Object { $_ -notin $movement }
        }
        foreach ($spell in $spells) {
            Add-Ranks $spell 1
            $null = Invoke-ConsoleCommand "player.addspell $spell"
        }
        Mark-Power 1 'Baseline'
        Reset-Lane
        $driver.FaceLane($view,$true)
        Send-Key 87 660
        Start-Sleep -Milliseconds 650
        if ($Powers -eq 'Casting') {
            $marker = 1
            foreach ($spell in $spells) {
                Invoke-MovingCast (++$marker) $catalog[$spell].name $spell
            }
        } elseif ($Powers -in 'Movement','Stacking') {
            $stacking = $Powers -eq 'Stacking'
            if ($stacking) {
                Add-Ranks '002C538C' 4
                Add-Ranks '002C5A63' 9
            }
            Select-Power '002C538C'
            Mark-Power 2 'Grav Dash'
            $driver.CastPower($false,$false)
            Reset-Lane
            Select-Power '002C5A63'
            Mark-Power 3 'Phased Time'
            $driver.CastPower($false,$false)
            Select-Power '002C538C'
            Mark-Power 4 'Phased Time + Grav Dash'
            $driver.CastPower($true,$false)
            Start-Sleep -Milliseconds 1800
            Send-Key 83 950
            if (!$stacking) { Start-Sleep -Milliseconds 6000 }
            Mark-Power 5 'Movement after dash'
            Send-Key 83 950
            Start-Sleep -Milliseconds 650
            Select-Power '002C5A4E'
            Mark-Power 6 'Moon Form'
            $driver.CastPower($false,$false)
            Send-Key 87 950
            Send-Key 32 100
            if ($stacking) { Start-Sleep -Milliseconds 22000 }
            else { Start-Sleep -Milliseconds 8500 }
            Mark-Power 7 'Moon Form recovery'
            Send-Key 83 800
            Start-Sleep -Milliseconds 700
            $null = Invoke-ConsoleCommand 'setgravityscale 0.25'
            Start-Sleep -Milliseconds 800
            if ($stacking) {
                Reset-Lane
                Select-Power '002BACB5'
                Mark-Power 8 'Earthbound'
                $driver.CastPower($false,$false)
                Select-Power '002C5389'
                Mark-Power 9 'Personal Atmosphere during Earthbound'
                $driver.CastPower($false,$false)
                Select-Power '002C538C'
                Mark-Power 10 'Grav Dash during Earthbound and Personal Atmosphere'
                $driver.CastPower($true,$false)
                Start-Sleep -Milliseconds 12500
                Mark-Power 11 'Recovery in low gravity'
                Send-Key 83 950
                Start-Sleep -Milliseconds 800
                $null = Invoke-ConsoleCommand 'setgravityscale 1'
            } else {
                foreach ($trial in @(
                    @(8,'Earthbound','002BACB5'),@(9,'Personal Atmosphere','002C5389'),
                    @(10,'Anti-Gravity Field','002BACBA'),@(11,'Gravity Wave','002C5A62'),
                    @(12,'Gravity Well','002BACB7'),@(13,'Sunless Space','002C5388'))) {
                    Invoke-MovingCast $trial[0] $trial[1] $trial[2]
                    if ($trial[0] -eq 8) {
                        Send-Key 32 100
                        Start-Sleep -Milliseconds 2600
                    }
                    if ($trial[0] -eq 9) { $null = Invoke-ConsoleCommand 'setgravityscale 1' }
                }
                foreach ($trial in @(@(14,'Air dash',0),@(15,'Rank V dash',4),@(16,'Rank X dash',5))) {
                    Reset-Lane
                    Add-Ranks '002C538C' $trial[2]
                    Select-Power '002C538C'
                    Mark-Power $trial[0] $trial[1]
                    $driver.CastPower($true, ($trial[0] -eq 14))
                    Start-Sleep -Milliseconds 950
                }
                Reset-Lane
                $null = Invoke-ConsoleCommand 'setgravityscale 0'
                Mark-Power 17 'Earthbound from zero G'
                Start-Sleep -Milliseconds 2200
                Select-Power '002BACB5'
                $driver.CastPower($false,$false)
                Send-Key 87 950
                Start-Sleep -Milliseconds 9500
                $null = Invoke-ConsoleCommand 'setgravityscale 1'
                Start-Sleep -Milliseconds 1500
                Reset-Lane
                $driver.FaceLane($view,$true)
                Select-Power '002C5A63'
                Mark-Power 18 'Phased Time before air dash'
                $driver.CastPower($false,$false)
                Start-Sleep -Milliseconds 350
                Select-Power '002C538C'
                Mark-Power 19 'Phased Time + long airborne Grav Dash'
                $driver.CastPower($true,$true)
                Start-Sleep -Milliseconds 1400
                Select-Power '002C5A62'
                Mark-Power 20 'Phased Time + aimed Gravity Wave'
                $driver.CastPower($true,$false,$true)
                Start-Sleep -Milliseconds 3500
                Mark-Power 21 'Final recovery'
                Send-Key 83 950
                Start-Sleep -Milliseconds 750
            }
        } else {
            $null = Invoke-ConsoleCommand 'player.modav health 5000'
            # Use the NPC spells. The player Gravity Wave has a different push and a ten-second slow.
            foreach ($trial in @(@(2,'AI Sunless Space',0x23AF04,0x23AF01),
                @(3,'AI Gravity Wave',0x23AF0C,0x22AC1B),@(4,'Create Vacuum hazard spell',0x4329A,0x32340E),
                @(5,'AI Supernova',0x23AF03,0x22AC0F))) {
                Reset-Lane 18
                Mark-Power $trial[0] $trial[1]
                $null = Invoke-ConsoleCommand ('cgf "OSFPowerFixture.Hit" {0} {1}' -f $trial[2],$trial[3])
                Start-Sleep -Milliseconds 1600
                Send-Key 87 900
                Start-Sleep -Milliseconds 15000
                Send-Key 83 900
                Start-Sleep -Milliseconds 650
            }
        }
    } finally {
        $view.Write(0, [int]0)
        $count = $view.ReadInt32(4)
        $bytes = [byte[]]::new(16 + 128 * $count)
        $null = $view.ReadArray(0, $bytes, 0, $bytes.Length)
        [IO.File]::WriteAllBytes((Join-Path $dir 'powers.bin'),$bytes)
        $view.Dispose()
        $map.Dispose()
    }
    $binary = Join-Path $dir 'powers.bin'
    $output = Join-Path $dir 'powers.json'
    $script:Run.powerTraceSha256 = (Get-FileHash -LiteralPath $binary).Hash
    $PSNativeCommandUseErrorActionPreference = $false
    & python $scorer $binary --suite $Powers --output $output
    $code = $LASTEXITCODE
    if (!(Test-Path -LiteralPath $output)) { throw '[blocked] Power scoring did not complete.' }
    $script:Run.powerChecks = Get-Content -LiteralPath $output -Raw | ConvertFrom-Json
    if ($code -eq 1) { throw '[failed] Starborn movement checks failed. See powers.json.' }
    if ($code -ne 0 -or !$script:Run.powerChecks) { throw '[blocked] Incomplete Starborn coverage. See powers.json.' }
}
