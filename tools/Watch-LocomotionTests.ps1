#requires -Version 7.2
<#
.SYNOPSIS
    User-owned desktop watcher for OSF Locomotion automated game tests.
.DESCRIPTION
    Run once in a normal (non-admin) PowerShell 7 window outside Antigravity so
    MO2/USVFS runs outside Antigravity's Windows job object. Whenever a test
    request JSON is queued under artifacts\queue\request.json, this watcher
    invokes the fixed sibling Test-Locomotion.ps1 -Interactive script, records
    the console log and exit code under artifacts\queue\result-<id>.json, and
    returns to idle. Never executes arbitrary commands. Press Ctrl+C to stop.
#>
[CmdletBinding()]
param(
    [int]$PollIntervalMs = 500
)

$ErrorActionPreference = 'Stop'
$ProjectRoot = Split-Path $PSScriptRoot -Parent
$TestScript = Join-Path $PSScriptRoot 'Test-Locomotion.ps1'
$QueueDir = Join-Path $ProjectRoot 'artifacts\queue'
$RunsDir = Join-Path $ProjectRoot 'artifacts\game-tests'
$RequestPath = Join-Path $QueueDir 'request.json'
$StatusPath = Join-Path $QueueDir 'watcher-status.json'

[IO.Directory]::CreateDirectory($QueueDir) | Out-Null
[IO.Directory]::CreateDirectory($RunsDir) | Out-Null

function Write-Status([string]$State, [string]$ActiveId = '', [string]$LastId = '') {
    $payload = @{
        pid       = $PID
        state     = $State
        activeId  = $ActiveId
        lastId    = $LastId
        updatedAt = [DateTimeOffset]::UtcNow.ToString('o')
    } | ConvertTo-Json -Depth 5
    [IO.File]::WriteAllText($StatusPath, $payload, [Text.UTF8Encoding]::new($false))
}

$lastId = ''
Write-Status 'idle' '' ''
Write-Host "[LocomotionWatcher] Listening in PID $PID for requests at:"
Write-Host "  $RequestPath"
Write-Host "[LocomotionWatcher] Keep this window open (Ctrl+C to stop). Leave mouse/keyboard idle during runs."

try {
    while ($true) {
        if (Test-Path -LiteralPath $RequestPath -PathType Leaf) {
            Start-Sleep -Milliseconds 100
            $reqRaw = $null
            try {
                $reqRaw = [IO.File]::ReadAllText($RequestPath)
                Remove-Item -LiteralPath $RequestPath -Force
            } catch {
                Write-Warning "[LocomotionWatcher] Could not consume request: $_"
                Start-Sleep -Milliseconds $PollIntervalMs
                continue
            }

            $req = $null
            try {
                $req = $reqRaw | ConvertFrom-Json -AsHashtable
            } catch {
                Write-Warning "[LocomotionWatcher] Malformed request JSON; ignored."
                continue
            }

            $runId = if ($req.ContainsKey('id') -and $req.id) { [string]$req.id } else { [DateTime]::UtcNow.ToString('yyyyMMdd-HHmmss') }
            $skipBuild = $req.ContainsKey('skipBuild') -and [bool]$req.skipBuild
            $logPath = Join-Path $QueueDir "result-$runId.log"
            $resultPath = Join-Path $QueueDir "result-$runId.json"

            Write-Host ""
            Write-Host "[LocomotionWatcher] Running queued test id=$runId (skipBuild=$skipBuild)..."
            Write-Status 'running' $runId $lastId

            $startedUtc = [DateTime]::UtcNow
            $testArgs = @('-NoProfile', '-File', $TestScript, '-Interactive')
            if ($skipBuild) { $testArgs += '-SkipBuild' }

            $exitCode = 2
            try {
                & pwsh @testArgs 2>&1 | Tee-Object -FilePath $logPath
                $exitCode = $LASTEXITCODE
            } catch {
                $_ | Out-File -FilePath $logPath -Append -Encoding utf8
                $exitCode = 2
            }

            $latestRun = Get-ChildItem -LiteralPath $RunsDir -Directory -ErrorAction SilentlyContinue |
                Where-Object { $_.LastWriteTimeUtc -ge $startedUtc.AddSeconds(-2) } |
                Sort-Object LastWriteTimeUtc -Descending |
                Select-Object -First 1

            $summary = @{
                id           = $runId
                exitCode     = $exitCode
                startedAt    = $startedUtc.ToString('o')
                finishedAt   = [DateTimeOffset]::UtcNow.ToString('o')
                logPath      = $logPath
                latestRunDir = if ($latestRun) { $latestRun.FullName } else { '' }
            } | ConvertTo-Json -Depth 5
            [IO.File]::WriteAllText($resultPath, $summary, [Text.UTF8Encoding]::new($false))

            $lastId = $runId
            Write-Status 'idle' '' $lastId
            Write-Host "[LocomotionWatcher] Finished id=$runId exit=$exitCode"
        } else {
            Start-Sleep -Milliseconds $PollIntervalMs
        }
    }
} finally {
    Write-Status 'stopped' '' $lastId
    Write-Host '[LocomotionWatcher] Stopped.'
}
