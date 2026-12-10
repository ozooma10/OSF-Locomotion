#requires -Version 7.2
<#
.SYNOPSIS
  Capture a Windows Performance Recorder (WPR) CPU sampling trace of Starfield with OSF Locomotion PDB symbols.
.DESCRIPTION
  Requires an elevated PowerShell session and Windows Performance Toolkit (wpr.exe / wpa.exe).
  Saves a compressed ETL under build/profiles/etw/ and launches WPA with local OSF Locomotion PDB
  directories ahead of the Microsoft symbol server so function/line sampling inside OSF Locomotion.dll
  resolves cleanly against Starfield + Havok + worker threads.
#>
[CmdletBinding()]
param(
    [string] $Label = 'cpu',
    [string] $Profile = 'CPU',
    [switch] $NoOpen
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$wpr = Get-Command wpr.exe -ErrorAction SilentlyContinue
if (-not $wpr) {
    throw 'wpr.exe not found. Install the Windows Performance Toolkit (Windows ADK).'
}
if (-not (Get-Process -Name Starfield -ErrorAction SilentlyContinue)) {
    throw 'Starfield is not running. Start the game and load your test scenario first.'
}

$repo = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
$safeLabel = ($Label -replace '[^A-Za-z0-9_-]', '-')
$outDir = Join-Path $repo 'build\profiles\etw'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$etlPath = Join-Path $outDir "$stamp-$safeLabel.etl"
$instance = 'OSFLocomotionCpu'

Write-Host "Starting WPR ($Profile) -> $etlPath" -ForegroundColor Cyan
& $wpr.Source -start $Profile -filemode -instancename $instance
if ($LASTEXITCODE -ne 0) {
    throw "wpr -start failed (exit $LASTEXITCODE). Run PowerShell as Administrator."
}

try {
    Read-Host 'Reproduce your locomotion scenario in Starfield, then press Enter to stop recording'
    & $wpr.Source -stop $etlPath -instancename $instance
    if ($LASTEXITCODE -ne 0) {
        throw "wpr -stop failed (exit $LASTEXITCODE)."
    }
} catch {
    & $wpr.Source -cancel -instancename $instance 2>$null | Out-Null
    throw
}

Write-Host "Saved ETW trace -> $etlPath" -ForegroundColor Green

$pdbDirs = @(
    (Join-Path $repo 'build\profiling\bin'),
    (Join-Path $repo 'build\windows\x64\releasedbg'),
    (Join-Path $repo 'build\release\symbols')
) | Where-Object { Test-Path -LiteralPath $_ }

$symPath = (($pdbDirs) -join ';') + ';srv*C:\Symbols*https://msdl.microsoft.com/download/symbols'
Write-Host "Configured _NT_SYMBOL_PATH: $symPath" -ForegroundColor DarkGray

if (-not $NoOpen) {
    $wpa = Get-Command wpa.exe -ErrorAction SilentlyContinue
    if ($wpa) {
        $env:_NT_SYMBOL_PATH = $symPath
        Start-Process -FilePath $wpa.Source -ArgumentList @($etlPath)
    } else {
        Write-Warning 'wpa.exe not found; open the ETL manually in Windows Performance Analyzer.'
    }
}
