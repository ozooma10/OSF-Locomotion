#requires -Version 7.2
# Default to the installed clips. -Live is a local game-queue scenario using
# native combat commands in the disposable Blades profile, without desktop input.
[CmdletBinding(DefaultParameterSetName='Clips')]
param(
    [Parameter(ParameterSetName='Game',Mandatory)][switch]$Live,
    [Parameter(ParameterSetName='Replay',Mandatory)][string]$Rescore,
    [string]$Mods = 'C:\Star Wars Genesis\Game\mods'
)
$ErrorActionPreference = 'Stop'
$locomotionRoot = Split-Path $PSScriptRoot -Parent
$scorer = Join-Path $PSScriptRoot 'workbench\saber_timing.py'
if ($Rescore) {
    python $scorer --run $Rescore
    exit $LASTEXITCODE
}
$moves = "$Mods\Star Wars Genesis - Lightsaber Moveset\Meshes"
if (!$Live) {
    python $scorer --meshes $moves
    exit $LASTEXITCODE
}

. "$locomotionRoot\..\OSF Blades\tools\SaberGame.ps1"
$script:swingDll = "$locomotionRoot\build\swing-probe\OSFSwingProbe.dll"
$script:genesisMods = $Mods
$release = "$($script:ModRoot)\OSF Locomotion Release\SFSE\Plugins"
if (!(Test-Path -LiteralPath $script:swingDll)) { throw '[blocked] Build OSFSwingProbe first.' }
if (Test-Path -LiteralPath "$($script:Config.Game)\Data\SFSE\Plugins\OSF Locomotion.dll") {
    throw '[blocked] Locomotion is also installed in the game directory.'
}

$addMoves = {
    param([string]$Folder)
    # The same third-person animation layers as Test-BladeDraw -Genesis.
    foreach ($layer in 'SW SFBM - Starfield Battle Moves (Vanilla Blocking)', 'Star Wars Genesis - Blaster Bolt Deflection (Mojo)',
        'Star Wars Genesis - Dodge Overhaul', 'Star Wars Genesis - Lightsaber Moveset', 'Star Wars Genesis - Lightsaber Twirl') {
        Copy-Tree "$script:genesisMods\$layer\Meshes" "$Folder\Meshes"
    }
    $plugins = "$Folder\SFSE\Plugins"
    Copy-Tree "$release\OSF\Locomotion" "$plugins\OSF\Locomotion"
    Copy-Item -LiteralPath "$release\OSF Locomotion.dll", "$release\OSF Locomotion.ini", $script:swingDll -Destination $plugins
    $script:Run.swingHashes = @{}
    Copy-Item -LiteralPath $scorer -Destination $script:Run.path
    foreach ($name in 'OSF Locomotion.dll', 'OSFSwingProbe.dll') {
        $script:Run.swingHashes[$name] = (Get-FileHash -LiteralPath "$plugins\$name").Hash
    }
    python $scorer --meshes "$Folder\Meshes" --out "$($script:Run.path)\clips.json" | Out-Host
    if ($LASTEXITCODE) { throw '[blocked] Cannot identify the staged moves.' }
    $saberPlugin
}

$play = {
    $game = Get-OwnedGame
    if (!$game) { throw '[blocked] No owned Starfield session.' }
    foreach ($name in $script:Run.swingHashes.Keys) {
        $loaded = @($game.Modules | Where-Object ModuleName -eq $name)
        if ($loaded.Count -ne 1 -or (Get-FileHash -LiteralPath $loaded[0].FileName).Hash -ne $script:Run.swingHashes[$name]) {
            throw "[blocked] Cannot verify the loaded $name."
        }
    }
    $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting("Local\OSFSwingProbe-$($game.Id)")
    $view = $map.CreateViewAccessor()
    function Get-AttackPress([int]$Gap) {
        "act $player 0"; 'wait 150'; "act $player 1"; "wait $Gap"
    }
    try {
        if ($view.ReadInt32(0) -ne 1) { throw '[blocked] Swing observer did not subscribe.' }
        $saber = "$($script:saberIndex)000831"
        $null = Send-Script @(
            'console tcai'; 'console tgm'; 'person third'; 'console player.setangle x 0'
            "console player.additem $saber 1"; "console player.equipitem $saber"; 'wait 800'
            'trial draw'; "draw $player"; 'wait 2200'; 'trial end'
            'trial idle'; 'wait 1500'; 'trial end'
        )
        foreach ($number in 1..8) {
            $null = Send-Script @("trial light/$number"; Get-AttackPress 2200; 'trial end')
        }
        foreach ($number in 1..3) {
            $null = Send-Script @(
                "trial combo/$number"
                foreach ($gap in 550,490,390,470,2200) { Get-AttackPress $gap }
                'trial end'
                "trial rapid/$number"; Get-AttackPress 60; Get-AttackPress 60; Get-AttackPress 2200; 'trial end'
            )
        }
        foreach ($number in 1..4) {
            $null = Send-Script @("trial power/$number"; 'console player.pa 00004A59'; 'wait 2600'; 'trial end')
        }
        $null = Send-Script @(
            "sheathe $player"; 'wait 1200'; 'console player.additem 00028A02 1'; 'console player.additem 0004AD3E 100'
            'console player.equipitem 00028A02'; 'wait 600'; "draw $player"; 'wait 2000'
            'trial gun'; Get-AttackPress 850; Get-AttackPress 850; Get-AttackPress 1300; 'trial end'; 'wait 400'
        )
    } finally {
        try {
            $count = $view.ReadInt32(4)
            if ($count -lt 1 -or $count -gt 65536) { throw '[blocked] Invalid swing recording.' }
            # Only copy complete, immutable rows. The writer may still append.
            $data = [byte[]]::new(16 + 128 * $count)
            $null = $view.ReadArray(0, $data, 0, $data.Length)
            [BitConverter]::GetBytes($count).CopyTo($data, 4)
            [IO.File]::WriteAllBytes("$($script:Run.path)\swings.bin", $data)
        } finally {
            $view.Dispose()
            $map.Dispose()
        }
    }
}
$judge = {
    param([string]$Folder)
    if (Test-Path -LiteralPath "$Folder\swings.bin") {
        python $scorer --run $Folder --out "$Folder\timing.json" | Out-Host
        if ($LASTEXITCODE) { 'Incomplete swing timing capture. Check timing.json and the probe logs.' }
    } else { 'Missing swing recording.' }
}
exit (Invoke-SaberGame -Name 'GenesisSwingTiming' -Artifacts 'saber-timing' -Sabers "$Mods\All Trilogy Lightsabers" -AddMods $addMoves -Play $play -Judge $judge | Select-Object -Last 1)
