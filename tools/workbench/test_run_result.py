"""Exercise the actual scorer and report writer without a game or MO2 profile."""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


# Model the shared harness's ordering: it saves the report, then attempts cleanup.
RUNNER = r"""
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
. (Join-Path $PWD 'RunResult.ps1')
function Write-JsonFile($Path, $Value) {
    [IO.File]::WriteAllText($Path, ($Value | ConvertTo-Json -Depth 10))
}
function Finish-RunArtifacts($Outcome, $Message) {
    $run = $script:Run
    $run.scoreAtFinish = $run.telemetryScore.outcome
    $run.outcome = $Outcome
    Write-JsonFile (Join-Path $run.path 'result.json') $run
    if ($env:TEST_CLEANUP -eq 'throw') { throw 'Could not save logs.' }
    [IO.File]::WriteAllLines((Join-Path $run.path 'report.md'),
        @('# Test', '', "**$Outcome** - $Message", '', '## Evidence', 'events.jsonl'))
    $run.temporaryCleanup = @{ status=$env:TEST_CLEANUP; reason='Fixture in use.' }
    Write-Host "Result: $Outcome - $Message"
}
$script:Run = @{path=$env:TEST_DIR; scenario='Test'; temporaryMO2Journal='mock'}
$script:Run.telemetryScore = Get-LocomotionTelemetryScore (Join-Path $env:TEST_DIR 'sample.csv')
$score = $script:Run.telemetryScore
exit (Complete-LocomotionRun $score.outcome $score.message $env:TEST_STOP_ERROR)
"""


def capture(path, *, omit=None, orbit=True):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow("frame time_s dt marker move_x move_y cam_state cam_yaw weapon_state "
                        "heading cap_x cap_y vel_x vel_y speed_xy gv_dir mm_active mm_clip".split())
        frame = 0
        # Orbit, W/D/S/A, W -> S pivot, then draw and holster.
        for marker, heading in [(1, None), (2, 0), (3, math.pi/2), (4, math.pi), (5, -math.pi/2),
                                (6, 0), (6, math.pi), (7, None)]:
            if marker == omit:
                continue
            x, y = (0, 0) if heading is None else (math.sin(heading), math.cos(heading))
            for i in range(16):
                yaw = i * 0.08 if marker == 7 or (marker == 1 and orbit) else 0
                weapon = 2 if marker == 7 and i < 8 else 0
                writer.writerow([frame, frame / 10, 0.1, marker, x, y, 20, yaw, weapon, heading or 0,
                                 i*x/5, i*y/5, 2*x, 2*y, 2 if heading is not None else 0, 0, 1, "Test"])
                frame += 1


class RunResultTests(unittest.TestCase):
    def check_run(self, score, outcome, reason, *, cleanup="removed", stop="", **options):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            capture(folder / "sample.csv", **options)
            run = subprocess.run(
                ["pwsh", "-NoProfile", "-NonInteractive", "-Command", RUNNER],
                env=dict(os.environ, TEST_DIR=tmp, TEST_CLEANUP=cleanup, TEST_STOP_ERROR=stop),
                cwd=Path(__file__).parent, capture_output=True, text=True, encoding="utf-8", timeout=30)
            code = {"passed": 0, "failed": 1, "blocked": 2}[outcome]
            self.assertEqual(run.returncode, code, run.stderr + run.stdout)
            result = json.loads((folder / "result.json").read_text(encoding="utf-8"))
            report = (folder / "report.md").read_text(encoding="utf-8")
            self.assertEqual(result["scoreAtFinish"], score)
            self.assertEqual(result["telemetryScore"]["outcome"], score)
            self.assertEqual(result["exitCode"], code)
            self.assertEqual(result["outcome"], outcome)
            self.assertIn(reason, result["message"])
            self.assertIn(result["telemetryScore"]["message"], result["message"])
            self.assertIn(result["message"], report)
            self.assertIn(f"**{outcome}**", report)
            self.assertIn(f"Result: {outcome}", run.stdout)
            self.assertIn("OVERALL:", (folder / result["telemetryScore"]["log"]).read_text(encoding="utf-8"))
            if cleanup != "throw":
                self.assertIn("events.jsonl", report)
                self.assertEqual(result["temporaryCleanup"]["status"], cleanup)
            if cleanup == "deferred":
                self.assertIn("Fixture in use.", result["message"])

    def test_all_markers_pass(self):
        self.check_run("passed", "passed", "All seven telemetry markers passed.")

    def test_missing_marker_blocks(self):
        self.check_run("blocked", "blocked", "missing markers: M4", omit=4)

    def test_measured_failure(self):
        self.check_run("failed", "failed", "M1 camera orbits freely", orbit=False)

    def test_deferred_cleanup_blocks_pass(self):
        self.check_run("passed", "blocked", "Fixture in use.", cleanup="deferred")

    def test_failed_assertion_survives_cleanup_failure(self):
        self.check_run("failed", "failed", "M1 camera orbits freely", orbit=False, cleanup="deferred")

    def test_report_exception_blocks_pass(self):
        self.check_run("passed", "blocked", "Could not save logs.", cleanup="throw")

    def test_shutdown_failure_blocks_pass(self):
        self.check_run("passed", "blocked", "Game still running.", stop="Game still running.")
