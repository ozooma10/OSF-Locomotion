#requires -Version 7.2
<#
.SYNOPSIS
  Control OSF Locomotion's live in-game RuntimeProfiler inside Starfield via atomic IPC.
.DESCRIPTION
  Writes command.json into <Documents>\My Games\Starfield\SFSE\Logs\OSF Locomotion\profiles\
  and waits for status.json acknowledgement. Works with both the clean "OSF Locomotion Profiling"
  override mod AND the regular dev build.
.EXAMPLE
  pwsh tools/profiling/Invoke-Profiler.ps1 -Command start -Mode trace -Label new-atlantis -Focus
.EXAMPLE
  pwsh tools/profiling/Invoke-Profiler.ps1 -Command mark -Label 180-turn
.EXAMPLE
  pwsh tools/profiling/Invoke-Profiler.ps1 -Command dump -Label new-atlantis -Stop -Show -OpenHtml -SaveBaseline live-before
.EXAMPLE
  pwsh tools/profiling/Invoke-Profiler.ps1 -Command dump -Label new-atlantis -Stop -Show -Compare live-before -OpenHtml
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('start', 'stop', 'dump', 'mark', 'reset', 'status')][string] $Command,
    [ValidateSet('stats', 'trace')][string] $Mode,
    [string] $Label,
    [ValidateSet('on', 'off')][string] $AutoDump,
    [ValidateRange(1024, 4194304)][int] $RingEvents,
    [switch] $Reset,
    [switch] $Stop,
    [switch] $Dump,
    [switch] $Focus,
    [switch] $Show,
    [switch] $OpenHtml,
    [string] $SaveBaseline,
    [string] $Compare,
    [double] $BudgetUs = 300.0,
    [ValidateRange(1, 300)][int] $TimeoutSec = 45,
    [string] $Directory = (Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'My Games\Starfield\SFSE\Logs\OSF Locomotion\profiles')
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$game = @(Get-Process -Name Starfield -ErrorAction SilentlyContinue)
if ($game.Count -ne 1) {
    throw "Expected exactly one running Starfield process; found $($game.Count)."
}
if (-not (Test-Path -LiteralPath $Directory -PathType Container)) {
    throw "Profiler IPC directory not found at '$Directory'. Ensure Starfield is running with OSF Locomotion Dev or Profiling Override."
}

$statusPath = Join-Path $Directory 'status.json'
function Read-Status {
    for ($attempt = 0; $attempt -lt 6; $attempt++) {
        try {
            if (-not (Test-Path -LiteralPath $statusPath)) { return $null }
            $stream = [IO.File]::Open($statusPath, [IO.FileMode]::Open, [IO.FileAccess]::Read,
                [IO.FileShare]::ReadWrite -bor [IO.FileShare]::Delete)
            try {
                $reader = [IO.StreamReader]::new($stream)
                try { return $reader.ReadToEnd() | ConvertFrom-Json -AsHashtable }
                finally { $reader.Dispose() }
            } finally { $stream.Dispose() }
        } catch { Start-Sleep -Milliseconds 50 }
    }
    return $null
}

$before = Read-Status
$prevSeq = if ($before) { [int64]$before.sequence } else { -1 }
$prevCmdAt = if ($before -and $before.lastCommand) { $before.lastCommand.at } else { $null }
$prevDumpAt = if ($before -and $before.lastDump) { $before.lastDump.at } else { $null }

$request = [ordered]@{ command = $Command }
if ($Mode) { $request.mode = $Mode }
if ($Label) { $request.label = $Label }
if ($AutoDump) { $request.autoDump = ($AutoDump -eq 'on') }
if ($RingEvents) { $request.ringEvents = $RingEvents }
if ($Reset) { $request.reset = $true }
if ($Stop) { $request.stop = $true }
if ($Dump) { $request.dump = $true }

$commandPath = Join-Path $Directory 'command.json'
if (Test-Path -LiteralPath $commandPath) {
    throw "A previous command is still pending at '$commandPath'. Focus Starfield or delete the stale file."
}
$temp = "$commandPath.$([guid]::NewGuid()).tmp"
try {
    $request | ConvertTo-Json -Compress | Set-Content -LiteralPath $temp -Encoding utf8NoBOM
    [IO.File]::Move($temp, $commandPath)
} finally {
    if (Test-Path -LiteralPath $temp) { [IO.File]::Delete($temp) }
}

if ($Focus) {
    $null = (New-Object -ComObject WScript.Shell).AppActivate($game[0].Id)
} else {
    Write-Host 'Waiting for Starfield to acknowledge command.json (focus the game or pass -Focus)...' -ForegroundColor DarkGray
}

$deadline = [DateTime]::UtcNow.AddSeconds($TimeoutSec)
$status = $null
do {
    Start-Sleep -Milliseconds 200
    if (-not (Get-Process -Id $game[0].Id -ErrorAction SilentlyContinue)) {
        throw 'Starfield exited before acknowledging the profiler command.'
    }
    $cur = Read-Status
    if ($cur -and [int64]$cur.sequence -gt $prevSeq -and $cur.lastCommand -and
        $cur.lastCommand.at -ne $prevCmdAt -and $cur.lastCommand.command -eq $Command) {
        $status = $cur
    }
} while (-not $status -and [DateTime]::UtcNow -lt $deadline)

if (-not $status) {
    throw "No acknowledgement within $TimeoutSec s. Ensure Starfield is focused and in gameplay."
}

$expectDump = ($Command -eq 'dump') -or ($Command -eq 'stop' -and $Dump)
if ($expectDump) {
    while ([DateTime]::UtcNow -lt $deadline) {
        if (-not $status.busy -and $status.lastDump -and $status.lastDump.at -ne $prevDumpAt) {
            break
        }
        Start-Sleep -Milliseconds 200
        $cur = Read-Status
        if ($cur) { $status = $cur }
    }
}

Write-Host ("[PerfHost] {0} -> ok={1} | mode={2} | label={3} | allocHooks={4}" -f `
    $Command, $status.lastCommand.ok, $status.mode, $status.label, $status.allocHooks) -ForegroundColor Cyan
if ($status.lastCommand.message) {
    Write-Host ("  Message : {0}" -f $status.lastCommand.message) -ForegroundColor DarkGray
}

if ($expectDump -and $status.lastDump) {
    $statsPath = $status.lastDump.stats
    $tracePath = $status.lastDump.trace
    if ($statsPath) { Write-Host "  Stats   : $statsPath" -ForegroundColor Green }
    if ($tracePath) { Write-Host "  Trace   : $tracePath  (open at https://ui.perfetto.dev)" -ForegroundColor Green }
    if ($status.lastDump.error) { Write-Warning "Dump error: $($status.lastDump.error)" }

    if ($statsPath -and (Test-Path -LiteralPath $statsPath)) {
        $repo = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
        $baselinesDir = Join-Path $repo 'build\profiles\live-baselines'
        if ($SaveBaseline) {
            New-Item -ItemType Directory -Force $baselinesDir | Out-Null
            $dstBase = Join-Path $baselinesDir "$SaveBaseline.json"
            Copy-Item -LiteralPath $statsPath -Destination $dstBase -Force
            Write-Host "[Baseline] Saved live baseline '$SaveBaseline' -> $dstBase" -ForegroundColor Green
        }
        if ($Show -or $OpenHtml -or $Compare) {
            $showScript = Join-Path $PSScriptRoot 'Show-ProfileStats.ps1'
            $showArgs = @{ Path = $statsPath; BudgetUs = $BudgetUs }
            if ($Compare) { $showArgs.Compare = $Compare }
            if ($OpenHtml) { $showArgs.OpenHtml = $true }
            & $showScript @showArgs
        }
    }
}
