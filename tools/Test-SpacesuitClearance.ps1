#requires -Version 7.2
<#
.SYNOPSIS
    Background live audit of OSF Locomotion idle pose hand clearance across all unique playable spacesuits.
.DESCRIPTION
    Launches Starfield in a disposable OSF Locomotion Testing profile (background mode, bAlwaysActive=1,
    zero keyboard/mouse input injection), equips every unique playable spacesuit mesh set one by one
    (without helmet or boostpack), checks that ProbeVisibleSpacesuit detects each suit, and captures a
    front-facing WGC screenshot of each suit in M_Relaxed_Stand_Idle_Loop.
#>
[CmdletBinding()]
param(
    [int]$SettleMs = 750,
    [double]$FrontAngleDeg = 180,
    [int]$Limit = 0,
    [switch]$DlcOnly,
    [switch]$Female,
    [string]$HarnessRoot = (Join-Path $PSScriptRoot '..\..\OSF Test Harness')
)

$ErrorActionPreference = 'Stop'

$ProjectRoot = Split-Path $PSScriptRoot -Parent
$HarnessRoot = [IO.Path]::GetFullPath($HarnessRoot)

. (Join-Path $HarnessRoot 'scripts\Common.ps1')
. (Join-Path $HarnessRoot 'scripts\Environment.ps1')
. (Join-Path $HarnessRoot 'scripts\Reports.ps1')

$PayloadSource = Join-Path $script:ModRoot 'OSF Locomotion'
foreach ($required in @(
    (Join-Path $PayloadSource 'SFSE\Plugins\OSF Locomotion.dll'),
    (Join-Path $HarnessRoot 'build\bin\OSFTestHarness.dll'),
    (Join-Path $HarnessRoot 'build\bin\OSFTestInput.exe'),
    (Join-Path $HarnessRoot 'fixtures\fixture.json')
)) {
    if (-not (Test-Path -LiteralPath $required -PathType Leaf)) {
        throw "[blocked] Missing required binary or fixture: $required"
    }
}

$script:AllowInteractive = $false
$script:Config.TestProfile = 'OSF Locomotion Testing'
$script:ProfileRoot = Join-Path $script:Config.MO2 ('profiles\' + $script:Config.TestProfile)
$script:HarnessModName = 'OSF Locomotion Testing - Harness'
$script:AutoLoadModName = 'OSF Locomotion Testing - Auto Load'
$script:PayloadModName = 'OSF Locomotion Testing - Payload'
$script:OutputModName = 'OSF Locomotion Testing Output'
$script:StateRoot = Join-Path $script:HarnessRoot 'state\locomotion'
$script:SavePrefix = 'OSFLocomotionTestingFixture'
$script:ArtifactRoot = Join-Path $ProjectRoot 'artifacts\game-tests'

[IO.Directory]::CreateDirectory((Join-Path $script:HarnessRoot 'state')) | Out-Null
[IO.Directory]::CreateDirectory($script:StateRoot) | Out-Null
[IO.Directory]::CreateDirectory($script:ArtifactRoot) | Out-Null

function Read-LiveLines([string]$File) {
    if (-not (Test-Path -LiteralPath $File -PathType Leaf)) { return ,[string[]]@() }
    $stream = [IO.FileStream]::new($File, [IO.FileMode]::Open, [IO.FileAccess]::Read,
        [IO.FileShare]::ReadWrite -bor [IO.FileShare]::Delete)
    try {
        $text = ([IO.StreamReader]::new($stream)).ReadToEnd()
    } finally {
        $stream.Dispose()
    }
    if (-not $text) { return ,[string[]]@() }
    return ,[string[]]($text -replace '\r?\n\z', '' -split '\r?\n')
}

function Get-SpacesuitCatalog([string]$ProfileDir, [string]$GameDataDir) {
    $py = @'
import sys, pathlib, struct, zlib, json
sys.path.insert(0, r"C:\Modding\Starfield\Suit Protocol\authoring")
from installed_helmet_assets import DataFiles, read_ini, enabled_plugins, load_plugins

data_dir = pathlib.Path(sys.argv[1])
profile = pathlib.Path(sys.argv[2])
files = DataFiles([data_dir])
cfg = read_ini([profile / "Starfield.ini", profile / "StarfieldCustom.ini"])
names = enabled_plugins(files, profile / "plugins.txt", cfg)
# Starfield implicitly loads BlueprintShips-Starfield.esm as a full master right after OldMars.esm.
if files.find("BlueprintShips-Starfield.esm") and "blueprintships-starfield.esm" not in [n.lower() for n in names]:
    insert_at = next((i + 1 for i, n in enumerate(names) if n.lower() == "oldmars.esm"), 1)
    names.insert(insert_at, "blueprintships-starfield.esm")
ordered, pmap = load_plugins(files, names)

slot_map = {}
fi = mi = si = 0
for p in ordered:
    if p.scale == "full":
        slot_map[p.name] = ("full", fi); fi += 1
    elif p.scale == "medium":
        slot_map[p.name] = ("medium", mi); mi += 1
    else:
        slot_map[p.name] = ("small", si); si += 1

def to_runtime_fid(plugin, raw_fid):
    owner, local = plugin.resolve(raw_fid, pmap)
    if owner not in slot_map:
        return None
    scale, idx = slot_map[owner]
    if scale == "full":
        return (idx << 24) | (local & 0xFFFFFF)
    elif scale == "medium":
        return 0xFD000000 | ((idx & 0xFF) << 16) | (local & 0xFFFF)
    return 0xFE000000 | ((idx & 0xFFF) << 12) | (local & 0xFFF)

def scan_plugin(plugin):
    data = plugin.path.read_bytes()
    tes4_sz = struct.unpack_from("<I", data, 4)[0]
    armos, armas = [], {}
    def walk(start, end):
        p = start
        while p + 24 <= end:
            sig = data[p:p+4]
            size = struct.unpack_from("<I", data, p+4)[0]
            if sig == b"GRUP":
                glabel = data[p+8:p+12]
                gtype = struct.unpack_from("<I", data, p+12)[0]
                if gtype == 0 and glabel in (b"ARMO", b"ARMA"):
                    walk(p+24, p+size)
                p += size
            else:
                flags, fid = struct.unpack_from("<II", data, p+8)
                rec_end = p + 24 + size
                if sig in (b"ARMO", b"ARMA"):
                    body = data[p+24:rec_end]
                    if flags & 0x40000:
                        body = zlib.decompress(body[4:])
                    sp = 0; edid = ""; kw = []; refs = []; mod2 = ""
                    while sp + 6 <= len(body):
                        ssig = body[sp:sp+4]
                        slen = struct.unpack_from("<H", body, sp+4)[0]
                        if ssig == b"XXXX":
                            slen = struct.unpack_from("<I", body, sp+6)[0]
                            sp += 10; ssig = body[sp:sp+4]; sp += 6
                            sdata = body[sp:sp+slen]; sp += slen
                        else:
                            sdata = body[sp+6:sp+6+slen]; sp += 6 + slen
                        if ssig == b"EDID":
                            edid = sdata.rstrip(b"\x00").decode("utf-8", "ignore")
                        elif ssig == b"KWDA":
                            for i in range(0, len(sdata), 4):
                                kw.append(struct.unpack_from("<I", sdata, i)[0])
                        elif ssig == b"MODL" and sig == b"ARMO" and len(sdata) >= 4:
                            refs.append(struct.unpack_from("<I", sdata, 0)[0])
                        elif ssig == b"MOD2":
                            mod2 = sdata.rstrip(b"\x00").decode("utf-8", "ignore")
                    rfid = to_runtime_fid(plugin, fid)
                    if rfid is not None:
                        rrefs = [to_runtime_fid(plugin, r) for r in refs]
                        rkw = [to_runtime_fid(plugin, k) for k in kw]
                        if sig == b"ARMA":
                            armas[rfid] = (edid, mod2)
                        elif sig == b"ARMO":
                            armos.append((plugin.name, rfid, edid, rkw, rrefs, flags))
                p = rec_end
    walk(24 + tes4_sz, len(data))
    return armos, armas

all_armas = {}
all_armos = []
for p in ordered:
    if p.name not in ("starfield.esm", "shatteredspace.esm", "sfbgs003.esm", "sfbgs050.esm"):
        continue
    ar, aa = scan_plugin(p)
    all_armas.update(aa)
    all_armos.extend(ar)

# Deduplicate by unique male mesh geometry set, always preferring starfield.esm first.
prio = {"starfield.esm": 0, "shatteredspace.esm": 1, "sfbgs003.esm": 2, "sfbgs050.esm": 3}
by_mesh = {}
for pl, rfid, edid, rkw, rrefs, flags in sorted(all_armos, key=lambda x: (prio.get(x[0], 9), x[2])):
    if 0x0023C7C0 not in rkw:
        continue
    if "NOTPLAYABLE" in edid.upper() or (flags & 4):
        continue
    meshes = sorted(set(pathlib.PureWindowsPath(all_armas[r][1]).stem for r in rrefs if r in all_armas and all_armas[r][1]))
    if not meshes:
        continue
    key = tuple(meshes)
    if key not in by_mesh:
        by_mesh[key] = {"plugin": pl, "formId": f"{rfid:08X}", "editorId": edid, "meshes": list(meshes)}

items = sorted(by_mesh.values(), key=lambda x: (prio.get(x["plugin"], 9), x["editorId"]))
print(json.dumps(items))
'@
    $json = & python -c $py $GameDataDir $ProfileDir
    if ($LASTEXITCODE -ne 0 -or -not $json) {
        throw '[blocked] Failed to enumerate spacesuits from installed plugins.'
    }
    return @($json | ConvertFrom-Json -AsHashtable)
}

$lock = $null
$outcome = 'blocked'
$message = 'Aborted before completion.'

try {
    try {
        $lock = [IO.File]::Open(
            (Join-Path $script:HarnessRoot 'state\runner.lock'),
            [IO.FileMode]::OpenOrCreate,
            [IO.FileAccess]::ReadWrite,
            [IO.FileShare]::None)
    } catch {
        throw '[blocked] Another OSF Test Harness runner is currently holding runner.lock.'
    }

    if (@(Get-GameProcess).Count) {
        throw '[blocked] Starfield is already running. Close it before running automated tests.'
    }

    $scenarioLabel = if ($Female) { 'SpacesuitIdleClearanceFemale' } else { 'SpacesuitIdleClearance' }
    $null = Start-RunArtifacts $scenarioLabel
    Write-Host "[SpacesuitAudit] Artifacts $($script:Run.path)"

    $script:SaveRoot = Assert-ChildPath (Join-Path $script:GameDocuments $script:SavePrefix) (Join-Path $script:GameDocuments ($script:SavePrefix + '\' + $script:Run.id))
    $script:Run.saveDirectory = $script:SaveRoot

    # Prepare disposable MO2 profile and staged mod directories (auto-cleaned by Finish-RunArtifacts).
    $sourceProfileDir = Join-Path $script:Config.MO2 ('profiles\' + $script:Config.SourceProfile)
    if (-not (Test-Path -LiteralPath (Join-Path $sourceProfileDir 'modlist.txt'))) {
        throw "[blocked] Source profile missing: $sourceProfileDir"
    }

    Assert-TemporaryMO2Reuse $script:ProfileRoot
    New-TemporaryMO2Directory profiles $script:ProfileRoot
    foreach ($file in Get-ChildItem -LiteralPath $sourceProfileDir -File) {
        Copy-Item -LiteralPath $file.FullName -Destination $script:ProfileRoot -Force
    }
    Write-JsonFile (Join-Path $script:ProfileRoot '.osf-test-harness.json') @{
        harnessRoot   = $script:HarnessRoot
        scenario      = 'SpacesuitIdleClearance'
        sourceProfile = $script:Config.SourceProfile
        createdAt     = [DateTimeOffset]::UtcNow.ToString('o')
    }

    $tempMods = @($script:OutputModName, $script:PayloadModName, $script:HarnessModName, $script:AutoLoadModName)
    foreach ($mod in $tempMods) {
        $dest = Assert-ChildPath $script:ModRoot (Join-Path $script:ModRoot $mod)
        Assert-TemporaryMO2Reuse $dest
        New-TemporaryMO2Directory mods $dest
    }

    Copy-Tree $PayloadSource (Join-Path $script:ModRoot $script:PayloadModName)
    $stagedDll = Join-Path $script:ModRoot ($script:PayloadModName + '\SFSE\Plugins\OSF Locomotion.dll')
    $script:Run.payloadSha256 = (Get-FileHash -LiteralPath $stagedDll -Algorithm SHA256).Hash
    # Keep character locked in canonical M_Relaxed_Stand_Idle_Loop across all suits (disposable mod dir only).
    [IO.File]::WriteAllText((Join-Path $script:ModRoot ($script:PayloadModName + '\SFSE\Plugins\.no-idle-breaks')), "1`n")

    $harnessPluginDir = Join-Path $script:ModRoot ($script:HarnessModName + '\SFSE\Plugins')
    [IO.Directory]::CreateDirectory($harnessPluginDir) | Out-Null
    foreach ($f in @('OSFTestHarness.dll', 'OSFTestHarness.pdb')) {
        $src = Join-Path $script:HarnessRoot ('build\bin\' + $f)
        if (Test-Path -LiteralPath $src) {
            Copy-Item -LiteralPath $src -Destination $harnessPluginDir -Force
        }
    }

    $autoLoadSrc = Join-Path $script:ModRoot 'Auto Load'
    if (-not (Test-Path -LiteralPath $autoLoadSrc)) {
        $autoLoadSrc = Join-Path $script:ModRoot 'OSF Testing - Auto Load'
    }
    Copy-Tree $autoLoadSrc (Join-Path $script:ModRoot $script:AutoLoadModName)

    $disableNames = @(
        'Stride - Dynamic Movement and Camera',
        'OSF Locomotion',
        'OSF Locomotion Release',
        'OSF Locomotion Profiling',
        'OSF RE',
        'Auto Load',
        'OSF Test Harness',
        'OSF Testing - Auto Load',
        'OSF Testing - Settings',
        'OSF Testing - Character Studio',
        'OSF Testing Output',
        'OSF Settings',
        'OSF Settings Slim',
        'CharacterStudio',
        'CK Output'
    )
    $sourceLines = @(Get-Content -LiteralPath (Join-Path $sourceProfileDir 'modlist.txt'))
    $filtered = foreach ($line in $sourceLines) {
        $trimmed = $line.TrimStart('+', '-')
        if ($trimmed -in $tempMods) { continue }
        if ($line.StartsWith('+') -and $trimmed -in $disableNames) { '-' + $trimmed } else { $line }
    }
    $finalModlist = @($tempMods | ForEach-Object { '+' + $_ }) + @($filtered)
    [IO.File]::WriteAllLines((Join-Path $script:ProfileRoot 'modlist.txt'), $finalModlist, [Text.UTF8Encoding]::new($false))

    $settingsIni = Join-Path $script:ProfileRoot 'settings.ini'
    Set-IniValue $settingsIni 'General' 'LocalSaves' 'false'
    Set-IniValue $settingsIni 'General' 'LocalSettings' 'true'
    Set-IniValue $settingsIni 'custom_overwrites' ($script:Config.Executable.Replace(' ', '%20')) $script:OutputModName

    $customIni = Join-Path $script:ProfileRoot 'StarfieldCustom.ini'
    Set-IniValue $customIni 'Archive' 'bInvalidateOlderFiles' '1'
    Set-IniValue $customIni 'Archive' 'sResourceDataDirsFinal' ''
    # Center full-body third-person framing for idle hand-clearance inspection (disposable profile only).
    Set-IniValue $customIni 'Camera' 'bDisableAutoVanityMode' '1'
    Set-IniValue $customIni 'Camera' 'fOverShoulderPosX' '0.0'
    Set-IniValue $customIni 'Camera' 'fOverShoulderPosZ' '-0.35'
    Set-IniValue $customIni 'Camera' 'fVanityModeMinDist' '2.3'
    Set-IniValue $customIni 'Camera' 'fVanityModeMaxDist' '2.8'
    $saveRel = [IO.Path]::GetRelativePath($script:GameDocuments, $script:SaveRoot) + '\'
    Set-IniValue $customIni 'General' 'sLocalSavePath' $saveRel
    Set-IniValue (Join-Path $script:ProfileRoot 'Starfield.ini') 'General' 'sLocalSavePath' $saveRel
    foreach ($k in @('bSaveOnPause', 'bSaveOnTravel', 'bSaveOnWait', 'bSaveOnRest')) {
        Set-IniValue (Join-Path $script:ProfileRoot 'StarfieldPrefs.ini') 'GamePlay' $k '0'
    }

    $saveDir = Assert-ChildPath $script:GameDocuments $script:SaveRoot
    [IO.Directory]::CreateDirectory($saveDir) | Out-Null
    Write-JsonFile (Join-Path $saveDir '.osf-test-harness.json') @{ harnessRoot = $script:HarnessRoot }

    $suits = @(Get-SpacesuitCatalog $script:ProfileRoot (Join-Path $script:Config.Game 'Data'))
    if ($DlcOnly) {
        $suits = @($suits | Where-Object { $_.plugin -in @('shatteredspace.esm', 'sfbgs050.esm') })
    }
    if ($Limit -gt 0 -and $suits.Count -gt $Limit) {
        $suits = @($suits[0..($Limit - 1)])
    }
    Write-Host "[SpacesuitAudit] Resolved $($suits.Count) unique playable spacesuits."

    $launchTime = [DateTime]::UtcNow
    $state = Start-TestGame -RequiredTestMods @($script:HarnessModName, $script:AutoLoadModName, $script:PayloadModName)
    Assert-Test ($state.loaded -and -not $state.snapshotStale) 'Loaded baseline gameplay in background mode' $state

    $locoLog = Join-Path $script:Run.logs 'OSF Locomotion.log'
    $null = Wait-Observed 'OSF Locomotion bound player rig' {
        if ((Test-Path -LiteralPath $locoLog) -and (Get-Item -LiteralPath $locoLog).LastWriteTimeUtc -ge $launchTime) {
            $lines = Read-LiveLines $locoLog
            return [bool]($lines | Where-Object { $_ -match 'Bound player rig' })
        }
        return $false
    } { param($ok) $ok } 15

    # Turn player to face camera and let any 180-deg turn / OffsetRoot settle completely.
    Write-Host "[SpacesuitAudit] Orienting player toward camera (Z=$FrontAngleDeg, sex=$(if($Female){'female'}else{'male'})) and capturing civilian baseline..."
    $null = Invoke-ConsoleCommand 'fov 92 92'
    $null = Invoke-ConsoleCommand 'player.unequipall'
    if ($Female) {
        $null = Invoke-ConsoleCommand 'player.SexChange'
        Start-Sleep -Milliseconds 1500
        $null = Invoke-ConsoleCommand 'player.unequipall'
    }
    $null = Invoke-ConsoleCommand ("player.setangle z $FrontAngleDeg")
    Start-Sleep -Milliseconds 1800

    $baselineLines = Read-LiveLines $locoLog
    $lastOutfitLine = @($baselineLines | Where-Object { $_ -match '\[Outfit\] Visible spacesuit=' })[-1]
    $civilianShot = Save-Capture '00_civilian_baseline'
    Write-Host "[SpacesuitAudit] Baseline: $lastOutfitLine -> $(Split-Path $civilianShot -Leaf)"
    Assert-Test ($lastOutfitLine -match 'Visible spacesuit=NO') 'Unequipped baseline reports Visible spacesuit=NO' $lastOutfitLine

    $records = [Collections.Generic.List[hashtable]]::new()
    $currentDetected = ($lastOutfitLine -match 'Visible spacesuit=YES')
    $missedCount = 0
    $idx = 0

    # Auto-resolve live full-master runtime prefixes for DLC plugins (ShatteredSpace.esm, SFBGS050.esm)
    # so BlueprintShips / OldMars load-order shifts never produce stale FormIDs.
    $resolvedPrefix = @{}
    foreach ($dlc in @(
        @{ plugin = 'shatteredspace.esm'; sampleLocal = '11BB9A' },
        @{ plugin = 'sfbgs050.esm';       sampleLocal = '08151D' }
    )) {
        if (-not ($suits | Where-Object { $_.plugin -eq $dlc.plugin })) { continue }
        $found = $null
        foreach ($pfx in @('01','02','03','04','05','06','07','08','09')) {
            $probeFid = $pfx + $dlc.sampleLocal
            $pMark = (Read-LiveLines $locoLog).Length
            $null = Invoke-ConsoleCommand 'player.unequipall'
            $null = Invoke-ConsoleCommand "player.additem $probeFid 1"
            $null = Invoke-ConsoleCommand "player.equipitem $probeFid"
            Start-Sleep -Milliseconds 600
            $pLines = Read-LiveLines $locoLog
            if ($pLines.Length -gt $pMark) {
                foreach ($ln in @($pLines[$pMark..($pLines.Length - 1)] | Where-Object { $_ -match '\[Outfit\] Visible spacesuit=' })) {
                    if ($ln -match 'Visible spacesuit=YES') { $currentDetected = $true }
                    elseif ($ln -match 'Visible spacesuit=NO') { $currentDetected = $false }
                }
            }
            if ($currentDetected) {
                $found = $pfx
                Write-Host "[SpacesuitAudit] Resolved live prefix for $($dlc.plugin) -> $pfx (probe $probeFid)"
                break
            }
        }
        if ($found) {
            $resolvedPrefix[$dlc.plugin] = $found
            $null = Invoke-ConsoleCommand 'player.unequipall'
            Start-Sleep -Milliseconds 600
            $currentDetected = $false
        } else {
            Write-Host "[SpacesuitAudit] Plugin $($dlc.plugin) is not loaded in this test profile; skipping its suits."
            $suits = @($suits | Where-Object { $_.plugin -ne $dlc.plugin })
        }
    }

    foreach ($suit in $suits) {
        $idx++
        $fid = [string]$suit.formId
        if ($resolvedPrefix.ContainsKey($suit.plugin)) {
            $fid = $resolvedPrefix[$suit.plugin] + $fid.Substring(2)
        }
        $edid = [string]$suit.editorId
        $safeEdid = ($edid -replace '[^a-zA-Z0-9_]', '_')
        $capName = ('{0:D2}_{1}' -f $idx, $safeEdid)
        if ($capName.Length -gt 58) { $capName = $capName.Substring(0, 58) }

        $markBefore = (Read-LiveLines $locoLog).Length
        $null = Invoke-ConsoleCommand 'player.unequipall'
        $null = Invoke-ConsoleCommand "player.additem $fid 1"
        $null = Invoke-ConsoleCommand "player.equipitem $fid"
        $null = Invoke-ConsoleCommand ("player.setangle z $FrontAngleDeg")
        Start-Sleep -Milliseconds $SettleMs

        $allLines = Read-LiveLines $locoLog
        $newOutfit = @()
        if ($allLines.Length -gt $markBefore) {
            $newOutfit = @($allLines[$markBefore..($allLines.Length - 1)] | Where-Object { $_ -match '\[Outfit\] Visible spacesuit=' })
        }
        foreach ($ln in $newOutfit) {
            if ($ln -match 'Visible spacesuit=YES') { $currentDetected = $true }
            elseif ($ln -match 'Visible spacesuit=NO') { $currentDetected = $false }
        }
        $latestLine = if ($newOutfit.Count -gt 0) { $newOutfit[-1] } else { '' }
        if (-not $currentDetected) { $missedCount++ }

        $shotPath = Save-Capture $capName
        $records.Add(@{
            index       = $idx
            plugin      = $suit.plugin
            formId      = $fid
            editorId    = $edid
            meshes      = $suit.meshes
            detected    = $currentDetected
            outfitLog   = $latestLine
            screenshot  = (Split-Path $shotPath -Leaf)
        })
        $tag = if ($currentDetected) { 'YES' } else { 'NO!' }
        Write-Host ("  [{0:D2}/{1:D2}] det={2} {3} {4}" -f $idx, $suits.Count, $tag, $fid, $edid)

        if ($edid -eq 'SpaceSuit_Starborn_Avitus_PlayerOrFollower') {
            # Regression check: unequipping Starborn cape armor must drop back to Visible spacesuit=NO
            # (never stay stuck on lingering 'Starborn_Cape_Cloth' container NiNode).
            $unMark = (Read-LiveLines $locoLog).Length
            $null = Invoke-ConsoleCommand 'player.unequipall'
            Start-Sleep -Milliseconds 700
            $unLines = Read-LiveLines $locoLog
            $unOutfit = @()
            if ($unLines.Length -gt $unMark) {
                $unOutfit = @($unLines[$unMark..($unLines.Length - 1)] | Where-Object { $_ -match '\[Outfit\] Visible spacesuit=' })
            }
            foreach ($ln in $unOutfit) {
                if ($ln -match 'Visible spacesuit=YES') { $currentDetected = $true }
                elseif ($ln -match 'Visible spacesuit=NO') { $currentDetected = $false }
            }
            Assert-Test (-not $currentDetected) 'Unequipping Starborn cape armor cleanly returns to Visible spacesuit=NO' ($unOutfit -join '; ')
        }
    }

    $summary = @{
        sex            = if ($Female) { 'female' } else { 'male' }
        totalSuits     = $suits.Count
        detectedCount  = ($suits.Count - $missedCount)
        missedCount    = $missedCount
        frontAngleDeg  = $FrontAngleDeg
        settleMs       = $SettleMs
        baselineLog    = $lastOutfitLine
        baselineShot   = (Split-Path $civilianShot -Leaf)
        payloadSha256  = $script:Run.payloadSha256
        records        = $records
    }
    Write-JsonFile (Join-Path $script:Run.path 'spacesuit-summary.json') $summary

    Assert-Test ($missedCount -eq 0) "All $($suits.Count) spacesuits detected as Visible spacesuit=YES" @{ missed = $missedCount }

    $outcome = if ($missedCount -eq 0) { 'passed' } else { 'failed' }
    $message = "Captured $($suits.Count) unique spacesuits ($($suits.Count - $missedCount)/$($suits.Count) detected). Artifacts: $($script:Run.path)"
    Write-Host "[SpacesuitAudit] $message"
} catch {
    $outcome = if ($_.Exception.Message -match '^\[failed\]') { 'failed' } else { 'blocked' }
    $message = $_.Exception.Message
    Write-Error "[SpacesuitAudit] $message"
} finally {
    try { Stop-TestGame } catch { Write-Warning "Stop-TestGame: $_" }
    if ($script:Run) {
        try { $null = Finish-RunArtifacts $outcome $message } catch { Write-Warning "Finish-RunArtifacts: $_" }
    }
    if ($lock) { $lock.Dispose() }
}

if ($outcome -ne 'passed') { exit 1 }
exit 0
