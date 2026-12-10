#requires -Version 7.2
<#
.SYNOPSIS
  Analyze the newest live OSF Locomotion in-game profile (or a specific file), optionally
  saving a named live baseline, running an A/B comparison, and opening an HTML dashboard.
.EXAMPLE
  pwsh tools/profiling/Show-ProfileStats.ps1
.EXAMPLE
  pwsh tools/profiling/Show-ProfileStats.ps1 -SaveBaseline live-before -OpenHtml
.EXAMPLE
  pwsh tools/profiling/Show-ProfileStats.ps1 -Compare live-before -OpenHtml
.EXAMPLE
  pwsh tools/profiling/Show-ProfileStats.ps1 -OnlyAllocating
#>
[CmdletBinding()]
param(
    [string] $Path,
    [string] $SaveBaseline,
    [string] $Compare,
    [double] $BudgetUs = 300.0,
    [double] $Threshold = 5.0,
    [switch] $OnlyAllocating,
    [switch] $OnlyChanged,
    [switch] $FailOnRegression,
    [string] $HtmlOut,
    [switch] $OpenHtml
)

$ErrorActionPreference = 'Stop'
$repo = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$docsLogRoot = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'My Games\Starfield\SFSE\Logs\OSF Locomotion'
$profilesDir = Join-Path $docsLogRoot 'profiles'
$baselinesDir = Join-Path $repo 'build\profiles\live-baselines'

function Find-NewestPerfJson([string]$Dir) {
    if (-not (Test-Path -LiteralPath $Dir -PathType Container)) { return $null }
    return Get-ChildItem -LiteralPath $Dir -Filter 'perf_*.json' -File -ErrorAction SilentlyContinue |
        Where-Object { -not $_.Name.EndsWith('.trace.json') } |
        Sort-Object LastWriteTimeUtc -Descending |
        Select-Object -First 1
}

if (-not $Path) {
    $newest = Find-NewestPerfJson $profilesDir
    if (-not $newest) { $newest = Find-NewestPerfJson $docsLogRoot }
    if (-not $newest) {
        throw "No live perf_*.json captures found in '$profilesDir' or '$docsLogRoot'."
    }
    $resolvedPath = $newest.FullName
} elseif (Test-Path -LiteralPath $Path -PathType Container) {
    $newest = Find-NewestPerfJson $Path
    if (-not $newest) { throw "No perf_*.json captures found in '$Path'." }
    $resolvedPath = $newest.FullName
} elseif (Test-Path -LiteralPath $Path -PathType Leaf) {
    $resolvedPath = (Resolve-Path -LiteralPath $Path).Path
} else {
    $named = Join-Path $baselinesDir "$Path.json"
    if (Test-Path -LiteralPath $named -PathType Leaf) {
        $resolvedPath = $named
    } else {
        throw "Live profile '$Path' not found."
    }
}

if ($SaveBaseline) {
    New-Item -ItemType Directory -Force $baselinesDir | Out-Null
    $dstBase = Join-Path $baselinesDir "$SaveBaseline.json"
    Copy-Item -LiteralPath $resolvedPath -Destination $dstBase -Force
    Write-Host "[Baseline] Saved live baseline '$SaveBaseline' -> $dstBase" -ForegroundColor Green
}

$comparePath = $null
if ($Compare) {
    if (Test-Path -LiteralPath $Compare -PathType Leaf) {
        $comparePath = (Resolve-Path -LiteralPath $Compare).Path
    } else {
        $cand = Join-Path $baselinesDir "$Compare.json"
        if (-not (Test-Path -LiteralPath $cand -PathType Leaf)) {
            throw "Live baseline '$Compare' not found (checked '$Compare' and '$cand')."
        }
        $comparePath = $cand
    }
}

if ($OpenHtml -and -not $HtmlOut) {
    $htmlDir = Join-Path $repo 'build\profiles\live-html'
    New-Item -ItemType Directory -Force $htmlDir | Out-Null
    $stem = [IO.Path]::GetFileNameWithoutExtension($resolvedPath)
    $HtmlOut = Join-Path $htmlDir ($comparePath ? "$stem-diff.html" : "$stem.html")
}

$analyzer = Join-Path $repo 'tools\analyze_perf_bench.py'
$pyArgs = @($analyzer, 'ingame', $resolvedPath, "--budget-us=$BudgetUs", "--threshold=$Threshold")
if ($comparePath) { $pyArgs += "--compare=$comparePath" }
if ($OnlyAllocating) { $pyArgs += '--only-allocating' }
if ($OnlyChanged) { $pyArgs += '--only-changed' }
if ($FailOnRegression) { $pyArgs += '--fail-on-regression' }
if ($HtmlOut) { $pyArgs += "--html=$HtmlOut" }

& python @pyArgs
$code = $LASTEXITCODE
if ($OpenHtml -and $HtmlOut -and (Test-Path -LiteralPath $HtmlOut)) {
    Start-Process (Resolve-Path -LiteralPath $HtmlOut).Path
}
exit $code
