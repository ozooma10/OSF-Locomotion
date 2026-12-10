#requires -Version 7.2
<#
.SYNOPSIS
  Run the OSF Locomotion offline performance bench, manage named baselines, diff A/B results,
  and generate a self-contained interactive HTML dashboard under build/profiles/.
.EXAMPLE
  pwsh tools/profiling/Run-AuditBench.ps1 -SaveBaseline before
.EXAMPLE
  pwsh tools/profiling/Run-AuditBench.ps1 -Compare before -OpenHtml
.EXAMPLE
  pwsh tools/profiling/Run-AuditBench.ps1 -Quick -Suite matching,pipeline_e2e -Compare before -FailOnRegression
#>
[CmdletBinding()]
param(
    [string] $Suite,
    [string] $Filter,
    [string] $Label,
    [string] $SaveBaseline,
    [string] $Compare,
    [double] $BudgetUs = 300.0,
    [double] $Threshold = 5.0,
    [switch] $Quick,
    [switch] $Full,
    [switch] $IncludeStartup,
    [switch] $OnlyAllocating,
    [switch] $OnlyChanged,
    [switch] $FailOnRegression,
    [switch] $OpenHtml
)

$ErrorActionPreference = 'Stop'
$repo = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
Push-Location $repo
try {
    $baselinesDir = Join-Path $repo 'build\profiles\baselines'
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
    $outDir = Join-Path $repo "build\profiles\$stamp"
    New-Item -ItemType Directory -Force $outDir, $baselinesDir | Out-Null

    $jsonPath = Join-Path $outDir 'bench.json'
    $csvPath = Join-Path $outDir 'bench.csv'
    $htmlPath = Join-Path $outDir 'audit-dashboard.html'

    $baselinePath = $null
    if ($Compare) {
        if (Test-Path -LiteralPath $Compare -PathType Leaf) {
            $baselinePath = (Resolve-Path -LiteralPath $Compare).Path
        } else {
            $candidate = Join-Path $baselinesDir "$Compare.json"
            if (-not (Test-Path -LiteralPath $candidate -PathType Leaf)) {
                throw "Baseline '$Compare' not found (checked '$Compare' and '$candidate')."
            }
            $baselinePath = $candidate
        }
    }

    $xmakeArgs = @(
        'bench',
        "--budget-us=$BudgetUs",
        "--threshold=$Threshold",
        "--json=$jsonPath",
        "--csv=$csvPath"
    )
    if ($Suite) { $xmakeArgs += "--suite=$Suite" }
    if ($Filter) { $xmakeArgs += "--filter=$Filter" }
    if ($Label) { $xmakeArgs += "--label=$Label" }
    elseif ($SaveBaseline) { $xmakeArgs += "--label=$SaveBaseline" }
    if ($Quick) { $xmakeArgs += '--quick' }
    if ($Full) { $xmakeArgs += '--full' }
    if ($IncludeStartup) { $xmakeArgs += '--include-startup' }
    if ($baselinePath) { $xmakeArgs += "--baseline=$baselinePath" }
    if ($FailOnRegression) { $xmakeArgs += '--fail-on-regression' }

    & xmake @xmakeArgs
    $benchExit = $LASTEXITCODE
    if (-not (Test-Path -LiteralPath $jsonPath -PathType Leaf)) {
        throw "Benchmark did not produce JSON output at $jsonPath (exit=$benchExit)."
    }

    if ($SaveBaseline) {
        $dstBase = Join-Path $baselinesDir "$SaveBaseline.json"
        Copy-Item -LiteralPath $jsonPath -Destination $dstBase -Force
        Write-Host "[Baseline] Saved offline baseline '$SaveBaseline' -> $dstBase" -ForegroundColor Green
    }

    $analyzer = Join-Path $repo 'tools\analyze_perf_bench.py'
    if ($baselinePath) {
        $pyArgs = @($analyzer, 'diff', $baselinePath, $jsonPath, "--threshold=$Threshold", "--budget-us=$BudgetUs", "--html=$htmlPath")
        if ($OnlyChanged) { $pyArgs += '--only-changed' }
        if ($FailOnRegression) { $pyArgs += '--fail-on-regression' }
        & python @pyArgs
        $analyzeExit = $LASTEXITCODE
    } else {
        $pyArgs = @($analyzer, 'report', $jsonPath, "--budget-us=$BudgetUs", "--html=$htmlPath")
        if ($OnlyAllocating) { $pyArgs += '--only-allocating' }
        if ($Suite) { $pyArgs += "--suite=$Suite" }
        & python @pyArgs
        $analyzeExit = $LASTEXITCODE
    }

    if ($OpenHtml -and (Test-Path -LiteralPath $htmlPath)) {
        Start-Process (Resolve-Path -LiteralPath $htmlPath).Path
    }

    if ($benchExit -ne 0) { exit $benchExit }
    exit $analyzeExit
} finally {
    Pop-Location
}
