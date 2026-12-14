# Offline scoring and finalization shared by the live runner and its regression tests.
function Get-LocomotionTelemetryScore([string]$Csv) {
    $PSNativeCommandUseErrorActionPreference = $false
    $analyzer = Join-Path $PSScriptRoot '..\analyze_locomotion_run.py'
    $lines = @(& python $analyzer $Csv 2>&1 | ForEach-Object { "$_" })
    $code = $LASTEXITCODE
    $log = 'telemetry-analysis.log'
    [IO.File]::WriteAllLines((Join-Path (Split-Path $Csv -Parent) $log), [string[]]$lines)
    $lines | Out-Host

    # A Python exception can also return 1. Require an explicit measurement verdict.
    $summary = $lines | Where-Object { $_ -like 'OVERALL: *' } | Select-Object -Last 1
    if ($code -eq 0 -and $summary -like 'OVERALL: PASS *') {
        $status = 'passed'
        $detail = 'All seven telemetry markers passed.'
    } elseif ($code -eq 1 -and $summary -like 'OVERALL: FAIL *') {
        $status = 'failed'
        $detail = $summary -replace '^OVERALL: FAIL', 'Telemetry failed'
    } else {
        $status = 'blocked'
        $detail = if ($summary -like 'OVERALL: BLOCKED *') {
            $summary -replace '^OVERALL: BLOCKED', 'Telemetry incomplete'
        } else {
            "Analyzer returned $code without a valid score. See $log."
        }
    }
    return @{ outcome = $status; message = $detail; exitCode = $code; log = $log }
}

function Complete-LocomotionRun([string]$Outcome, [string]$Message, [string]$StopError) {
    $run = $script:Run
    $issues = @()
    if ($StopError) { $issues += "Game shutdown failed. $StopError" }
    if ($run) {
        # The shared harness writes reports before attempting directory cleanup.
        # Keep an interrupted pass provisional until both steps have completed.
        $pending = if ($Outcome -eq 'passed') { 'blocked' } else { $Outcome }
        $detail = if ($Outcome -eq 'passed') { 'Finalizing run and cleanup.' } else { $Message }
        try {
            Finish-RunArtifacts $pending $detail 6>&1 | Where-Object { "$_" -notlike 'Result: *' } | Out-Host
        } catch {
            $issues += "Artifact collection failed. $($_.Exception.Message)"
        }
        if ($run.ContainsKey('temporaryMO2Journal')) {
            if (-not $run['temporaryCleanup']) {
                $run.temporaryCleanup = @{status='blocked'; reason='Cleanup was not confirmed.'}
            }
            if ($run.temporaryCleanup.status -ne 'removed') {
                $issues += "Temporary MO2 cleanup pending. $($run.temporaryCleanup.reason)"
            }
        }
    }

    if ($issues.Count) {
        if ($Outcome -eq 'passed') {
            $Outcome = 'blocked'
            $Message = ($issues -join ' ') + ' ' + $Message
        } else {
            $Message += ' ' + ($issues -join ' ')
        }
    }
    $code = @{passed=0; failed=1; blocked=2}[$Outcome]
    if ($run) {
        $run.outcome = $Outcome
        $run.message = $Message
        $run.exitCode = $code
        $report = Join-Path $run.path 'report.md'
        $summary = "**$Outcome** — $Message"
        if (Test-Path -LiteralPath $report) {
            $body = [IO.File]::ReadAllText($report)
            $body = $body -replace '(?m)^\*\*(passed|failed|blocked)\*\* [^\r\n]*', { $summary }
        } else {
            $body = "# $($run.scenario)`n`n$summary`n"
        }
        [IO.File]::WriteAllText($report, $body)
        Write-JsonFile (Join-Path $run.path 'result.json') $run
    }
    Write-Host "Result: $Outcome — $Message"
    return $code
}
