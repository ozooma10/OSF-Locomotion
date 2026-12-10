#requires -Version 7.2
<#
.SYNOPSIS
  Build the clean release-speed OSF Locomotion Profiling Override DLL (zero CSV telemetry,
  full RuntimeProfiler + Perfetto trace ring + per-stage heap allocation hooks + IPC)
  and deploy it to MO2\mods\OSF Locomotion Profiling.
.DESCRIPTION
  Enable "OSF Locomotion Profiling" above "OSF Locomotion" in MO2 while profiling live gameplay,
  then disable it when finished. Your normal dev/release mods are never modified.
#>
[CmdletBinding()]
param(
    [switch] $NoDeploy
)

$ErrorActionPreference = 'Stop'
if (-not $NoDeploy -and -not $env:XSE_SF_MODS_PATH) {
    throw 'XSE_SF_MODS_PATH is not set; set it or pass -NoDeploy.'
}
if (-not $NoDeploy -and (Get-Process -Name Starfield -ErrorAction SilentlyContinue)) {
    throw 'Close Starfield before replacing the profiling override DLL.'
}

$repo = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
Push-Location $repo
try {
    $argsList = @('profiling')
    if (-not $NoDeploy) { $argsList += '--deploy' }
    & xmake @argsList
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
} finally {
    Pop-Location
}
