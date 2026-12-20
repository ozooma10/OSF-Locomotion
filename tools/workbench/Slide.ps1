# Live Combat Slide showcase & visual verification route.
# Called only by Test-Locomotion.ps1 after the fixture, pack verification and native handshake.

if (-not ('SlideInput' -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

public sealed class SlideInput
{
    [StructLayout(LayoutKind.Explicit, Size = 40)]
    struct Input
    {
        [FieldOffset(0)] public uint type;
        [FieldOffset(8)] public int dx;
        [FieldOffset(20)] public uint mouseFlags;
        [FieldOffset(10)] public ushort scan;
        [FieldOffset(12)] public uint keyFlags;
    }

    [DllImport("user32.dll")] static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] static extern uint GetWindowThreadProcessId(IntPtr hwnd, out int pid);
    [DllImport("user32.dll")] static extern bool IsIconic(IntPtr hwnd);
    [DllImport("user32.dll")] static extern short GetAsyncKeyState(int key);
    [DllImport("user32.dll")] static extern IntPtr GetKeyboardLayout(uint thread);
    [DllImport("user32.dll")] static extern uint MapVirtualKeyExW(uint key, uint type, IntPtr layout);
    [DllImport("user32.dll")] static extern uint SendInput(uint count, ref Input input, int size);

    const int Shift = 0xA0;
    const int Ctrl  = 0xA2;
    readonly Process game;
    readonly IntPtr window;
    readonly IntPtr layout;
    readonly Dictionary<int, Input> held = new Dictionary<int, Input>();

    public SlideInput(int pid, long created, long hwnd)
    {
        game = Process.GetProcessById(pid);
        window = new IntPtr(hwnd);
        if (IntPtr.Size != 8 || game.StartTime.ToFileTimeUtc() != created ||
            !String.Equals(game.ProcessName, "Starfield", StringComparison.OrdinalIgnoreCase))
            throw new InvalidOperationException("Wrong game identity");
        Ready();
        layout = GetKeyboardLayout(GetWindowThreadProcessId(window, out _));
    }

    static bool Down(int key) => (GetAsyncKeyState(key) & 0x8000) != 0;

    void Ready()
    {
        if (game.HasExited || window == IntPtr.Zero || window != GetForegroundWindow() ||
            IsIconic(window) || GetWindowThreadProcessId(window, out int pid) == 0 || pid != game.Id)
            throw new InvalidOperationException("Lost owned game window");
        if ((Down(0x11) && !held.ContainsKey(Ctrl)) || Down(0x12) || Down(0x5B) || Down(0x5C) ||
            (Down(0x10) && !held.ContainsKey(Shift)))
            throw new InvalidOperationException("Unowned modifier held");
    }

    static void Emit(Input input)
    {
        if (SendInput(1, ref input, Marshal.SizeOf<Input>()) != 1)
            throw new InvalidOperationException("Input was rejected");
    }

    void Press(int key)
    {
        Ready();
        if (held.ContainsKey(key) || Down(key)) throw new InvalidOperationException("Key already down");
        uint code = MapVirtualKeyExW((uint)key, 4, layout);
        if (code == 0 || code > 255) throw new InvalidOperationException("Unexpected scan code");
        var input = new Input { type = 1, scan = (ushort)code, keyFlags = 8 };
        Emit(input);
        held.Add(key, input);
    }

    void Release(int key)
    {
        var input = held[key];
        input.keyFlags |= 2;
        Emit(input);
        held.Remove(key);
    }

    void Wait(int ms)
    {
        var watch = Stopwatch.StartNew();
        do {
            Ready();
            if (ms - watch.ElapsedMilliseconds > 2) Thread.Sleep(1);
            else Thread.SpinWait(100);
        } while (watch.Elapsed.TotalMilliseconds < ms);
    }

    void Owned(Action run)
    {
        Ready();
        foreach (int key in new[] { 87, 83, 65, 68, 32 })
            if (Down(key)) throw new InvalidOperationException("Movement key already held");
        try { run(); }
        finally {
            bool failed = false;
            foreach (int key in new List<int>(held.Keys)) {
                try { Release(key); } catch { failed = true; }
            }
            if (failed) throw new InvalidOperationException("Input release failed");
        }
        Ready();
    }

    public void Orbit(int stepDx, int steps, int intervalMs) => Owned(() => {
        for (int i = 0; i < steps; ++i) {
            Ready();
            Emit(new Input { dx = stepDx, mouseFlags = 1 });
            Wait(intervalMs);
        }
    });

    public long SlideManeuver(char moveKey, int sprintMs, int holdAfterSlideMs, int waitEndMs, bool jumpCancel, int jumpDelayMs)
    {
        long trigger = 0;
        Owned(() => {
            // Engage movement before Sprint so Starfield's sprint key-down edge
            // reliably exits crouch (if sneaking from a prior slide) and starts sprinting.
            Press(moveKey);
            Wait(140);
            Press(Shift);
            Wait(sprintMs);
            Press(Ctrl);
            trigger = Stopwatch.GetTimestamp();
            Wait(80);
            Release(Ctrl);
            if (jumpCancel) {
                Wait(jumpDelayMs);
                Release(Shift);
                Press(32);
                Wait(90);
                Release(32);
                if (waitEndMs > 0) Wait(waitEndMs);
            } else {
                Wait(100);
                Release(Shift);
                if (holdAfterSlideMs > 0) {
                    Wait(holdAfterSlideMs);
                }
                Release(moveKey);
                if (waitEndMs > 0) Wait(waitEndMs);
            }
        });
        return trigger;
    }

    public long SidePairShowcase()
    {
        // Slide 1: +Y down clear lane with moving crouch exit
        long t1 = SlideManeuver('D', 1020, 1250, 450, false, 0);
        // Slide 2: -Y back across screen (offset sprint phase to exercise opposite lead foot) + idle crouch exit
        SlideManeuver('A', 1290, 0, 1450, false, 0);
        return t1;
    }

    public long RearAndJumpCancelShowcase()
    {
        // Slide 1: rear 3rd-person moving crouch exit
        long t1 = SlideManeuver('W', 1020, 1200, 450, false, 0);
        // Slide 2: rear 3rd-person with opposite lead-foot timing -> idle crouch exit
        SlideManeuver('W', 1290, 0, 1450, false, 0);
        return t1;
    }

    public long CombatSideShowcase()
    {
        // Side-profile weapon-drawn KneesOut slides (+Y moving crouch exit, -Y idle crouch exit)
        long t1 = SlideManeuver('D', 1020, 1250, 450, false, 0);
        SlideManeuver('A', 1290, 0, 1450, false, 0);
        return t1;
    }

    public long CombatDrawnShowcase()
    {
        // Slide 1: weapon-drawn lower-body FootOut slide -> moving crouch exit
        long t1 = SlideManeuver('W', 1080, 1200, 450, false, 0);
        // Slide 2: weapon-drawn lower-body FootOut slide -> raise into ADS combat crouch aim on exit
        Owned(() => {
            if (Down(2)) throw new InvalidOperationException("Unowned right mouse button");
            Press('W');
            Wait(140);
            Press(Shift);
            Wait(1280);
            Press(Ctrl);
            Wait(80);
            Release(Ctrl);
            Wait(100);
            Release(Shift);
            Release('W');
            Wait(450);
            Emit(new Input { mouseFlags = 0x08 }); // Right-button down (ADS right into slide exit!)
            try {
                Wait(1150);
            } finally {
                Emit(new Input { mouseFlags = 0x10 }); // Right-button up
            }
            Wait(250);
        });
        return t1;
    }

    public long VanillaSlideShowcase()
    {
        return SlideManeuver('W', 1150, 0, 1500, false, 0);
    }
}
'@
}

function Invoke-SlideShowcase {
    $game = Get-OwnedGame
    $state = Get-GameState
    $status = Invoke-Input 'status'
    if (-not $game -or -not $state.loaded -or $state.snapshotStale -or -not $state.foreground -or
        $status.desktopUnlocked -ne $true -or -not $status.foreground -or $status.minimized -or
        $status.pid -ne $game.Id -or $status.startFiletime -ne $game.StartTime.ToFileTimeUtc().ToString() -or
        'console' -notin $state.capabilities) {
        throw '[blocked] Slide showcase needs an unlocked desktop and the handshaken game in the foreground.'
    }
    if ($state.cellFormId -ne 2876329) {
        throw "[blocked] Slide showcase expects the pinned test cell (2876329), got $($state.cellFormId)."
    }

    $probe = @($game.Modules | Where-Object ModuleName -eq 'OSFFeelProbe.dll')
    Assert-Test ($probe.Count -eq 1 -and (Get-FileHash -LiteralPath $probe[0].FileName).Hash -eq
        (Get-FileHash -LiteralPath $observer).Hash) 'Camera observer matches selected build'

    $faceDriver = [MovementInput]::new($game.Id, [long]$status.startFiletime, [long]$status.hwnd)
    $slideDriver = [SlideInput]::new($game.Id, [long]$status.startFiletime, [long]$status.hwnd)

    # Pause Sarah so she stays out of the lane, unlock Gymnastics Rank 1 (Combat Slide) and Fitness Ranks 1-4 (O2).
    Write-Host '[Slide] Preparing disposable character (pause companion, unlock Gymnastics + Fitness)...'
    $null = Invoke-ConsoleCommand '00005986.tai'
    $null = Invoke-ConsoleCommand 'player.addperk 0028AE29'
    for ($i = 0; $i -lt 4; $i++) {
        $null = Invoke-ConsoleCommand 'player.addperk 002CE2DD'
    }
    Start-Sleep -Milliseconds 500

    $map = [IO.MemoryMappedFiles.MemoryMappedFile]::OpenExisting("Local\OSFFeelProbe-$($game.Id)")
    $view = $map.CreateViewAccessor()
    $f6Disabled = $false
    $captureError = $null

    function Reset-SlideLane([double]$X = -9.0, [double]$Y = 3.0) {
        $null = Invoke-ConsoleCommand "player.setpos x $X"
        $null = Invoke-ConsoleCommand "player.setpos y $Y"
        Start-Sleep -Milliseconds 550
        $faceDriver.FaceLane($view)
        Start-Sleep -Milliseconds 250
    }

    function Run-SlideClip([string]$Name, [int]$Marker, [scriptblock]$Action) {
        $s = Get-GameState
        if (-not $s.foreground -or -not $s.loaded -or $s.snapshotStale) {
            throw "[blocked] Lost gameplay before $Name"
        }
        Add-Evidence 'scenario' $Name $s
        Write-Host "[Slide] Clip $Marker ($Name)..."
        Drop-Marker
        if ($CaptureId -and $CaptureMode -ne 'Standard') {
            Invoke-ReviewClip $script:ReviewCapture $Name $Marker $Action
        } else {
            Start-Sleep -Milliseconds 400
            $null = & $Action
            Start-Sleep -Milliseconds 500
        }
        Start-Sleep -Milliseconds 500
    }

    $dir = Join-Path $script:GameDocuments 'SFSE\Logs\OSF Locomotion'
    $seen = @(Get-ChildItem -LiteralPath $dir -Filter 'locomotion_*.csv' -File -ErrorAction SilentlyContinue | ForEach-Object Name)
    $started = [DateTime]::UtcNow

    try {
        if ($view.ReadInt64(0) -ne 0 -or $view.ReadInt64(8) -ne [Diagnostics.Stopwatch]::Frequency) {
            throw '[blocked] Camera observer not fresh.'
        }
        $view.Write(0, [int]1)
        Start-Sleep -Milliseconds 500

        # Start F7 telemetry recording across all 4 showcase clips.
        Send-Key 118 80
        Start-Sleep -Milliseconds 400

        try {
            # Clip 1: Holstered full-body FootOut slide in crisp side-on profile (both directions + moving/idle exits).
            Reset-SlideLane -X -9.0 -Y 4.0
            $slideDriver.Orbit(-76, 10, 30)  # ~83 deg left -> camera sits in open +X looking West across clear lane
            Start-Sleep -Milliseconds 350
            Run-SlideClip 'HolsteredSide' 1 { $slideDriver.SidePairShowcase() }

            # Clip 2: Weapon-drawn KneesOut tactical knee-slide in side-on profile (both directions!).
            Reset-SlideLane -X -9.0 -Y 4.0
            foreach ($cmd in 'player.additem 476C4 1','player.additem 4AD3E 100','player.equipitem 476C4') {
                $null = Invoke-ConsoleCommand $cmd
                Start-Sleep -Milliseconds 550
            }
            Send-Key 82 80  # Tap R to draw Eon pistol
            Start-Sleep -Milliseconds 7000  # Wait for LoweredWeapon360 relax so 360° side-profile sprint works cleanly
            $slideDriver.Orbit(-76, 10, 30)
            Start-Sleep -Milliseconds 350
            Run-SlideClip 'CombatKneesOutSide' 2 { $slideDriver.CombatSideShowcase() }

            # Clip 3: Weapon-drawn KneesOut rear 3rd-person slide + ADS crouch aim on exit.
            Reset-SlideLane -X -9.0 -Y 3.0
            Run-SlideClip 'CombatKneesOutRearADS' 3 { $slideDriver.CombatDrawnShowcase() }

            # Clip 4: Vanilla Starfield Combat Slide comparison (F6 OFF).
            Send-Key 82 850  # Hold R to sheathe weapon
            Start-Sleep -Milliseconds 1300
            Reset-SlideLane -X -9.0 -Y 3.0
            Send-Key 117 80  # VK_F6 OFF -> vanilla Starfield
            $f6Disabled = $true
            Start-Sleep -Milliseconds 500
            Run-SlideClip 'VanillaCompare' 4 { $slideDriver.VanillaSlideShowcase() }
        } catch {
            $captureError = $_
        } finally {
            if ($f6Disabled) {
                try {
                    Send-Key 117 80  # Restore F6 ON
                    Start-Sleep -Milliseconds 400
                } catch {}
            }
        }
    } finally {
        try { $view.Write(0, [int]0) } catch {}
        $view.Dispose()
        $map.Dispose()
    }

    Wait-WorkbenchCaptureFocus
    Send-Key 118 80  # Stop F7 telemetry
    $csv = Wait-Observed 'new slide telemetry CSV and profiler dump' {
        $files = @(Get-ChildItem -LiteralPath $dir -Filter 'locomotion_*.csv' -File |
            Where-Object { $_.Name -notin $seen -and $_.LastWriteTimeUtc -ge $started -and $_.Length -gt 0 })
        if ($files.Count -gt 1) { throw '[blocked] Multiple new captures, refusing ambiguous evidence.' }
        if ($files.Count -eq 1) {
            $perf = Join-Path $dir ($files[0].Name.Replace('locomotion_', 'perf_').Replace('.csv','.json'))
            if (Test-Path -LiteralPath $perf) { return $files[0].FullName }
        }
    } { param($path) [bool]$path } 12

    $perfPath = Join-Path $dir ([IO.Path]::GetFileName($csv).Replace('locomotion_', 'perf_').Replace('.csv','.json'))
    Copy-Item -LiteralPath $csv, $perfPath -Destination $script:Run.path
    if ($captureError) { throw $captureError }

    # Verify FootOut slide transitions in OSF Locomotion.log.
    $logPath = Join-Path $script:Run.logs 'OSF Locomotion.log'
    $slideLines = @(Get-Content -LiteralPath $logPath | Where-Object { $_ -match '\[Slide\]' })
    $slideLines | Set-Content -LiteralPath (Join-Path $script:Run.path 'slide-events.log') -Encoding utf8

    $intoCount = @($slideLines | Where-Object { $_ -match '\[Slide\] SLIDE_INTO' }).Count
    $loopCount = @($slideLines | Where-Object { $_ -match '\[Slide\] SLIDE_LOOP' }).Count
    $exitCount = @($slideLines | Where-Object { $_ -match '\[Slide\] SLIDE_EXIT' }).Count
    $cancelCount = @($slideLines | Where-Object { $_ -match '\[Slide\] SLIDE_CANCEL' }).Count
    $holsteredSlides = @($slideLines | Where-Object { $_ -match 'M_Relaxed_Slide_FootOut_' }).Count
    $combatSlides = @($slideLines | Where-Object { $_ -match 'M_Neutral_Slide_KneesOut_' }).Count

    $summary = [ordered]@{
        intoCount       = $intoCount
        loopCount       = $loopCount
        exitCount       = $exitCount
        cancelCount     = $cancelCount
        holsteredEvents = $holsteredSlides
        combatEvents    = $combatSlides
        totalEvents     = $slideLines.Count
        csv             = [IO.Path]::GetFileName($csv)
    }
    Write-JsonFile (Join-Path $script:Run.path 'slide-summary.json') $summary
    $script:Run.slideSummary = $summary

    Assert-Test ($intoCount -ge 4) "Observed Slide SLIDE_INTO transitions ($intoCount)" $summary
    Assert-Test ($exitCount -ge 4) "Observed Slide SLIDE_EXIT transitions ($exitCount)" $summary
    Assert-Test ($holsteredSlides -ge 4) "Observed holstered FootOut slide transitions ($holsteredSlides)" $summary
    Assert-Test ($combatSlides -ge 4) "Observed weapon-drawn KneesOut slide transitions ($combatSlides)" $summary

    $script:Run.slideMessage = "Slide showcase passed: $intoCount SLIDE_INTO, $loopCount SLIDE_LOOP, $exitCount SLIDE_EXIT, $cancelCount SLIDE_CANCEL (holstered FootOut=$holsteredSlides, combat KneesOut=$combatSlides)."
}
