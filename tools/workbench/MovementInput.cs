// Win64. Only fixed scenarios are exposed. Each action owns its
// complete press lifetime, even if foreground ownership is lost while waiting.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

public sealed class MovementInput
{
    [StructLayout(LayoutKind.Explicit, Size = 40)]
    struct Input
    {
        [FieldOffset(0)] public uint type;
        [FieldOffset(8)] public int dx;
        [FieldOffset(16)] public int wheel;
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
    readonly Process game;
    readonly IntPtr window;
    readonly IntPtr layout;
    readonly Dictionary<int, Input> held = new Dictionary<int, Input>();

    public MovementInput(int pid, long created, long hwnd)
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
        if (Down(0x11) || Down(0x12) || Down(0x5B) || Down(0x5C) ||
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

    void Leg(int key, int ms) { Press(key); Wait(ms); Release(key); }

    void Hold(uint down, uint up, int ms)
    {
        Ready();
        Emit(new Input { mouseFlags = down });
        try { Wait(ms); } finally { Emit(new Input { mouseFlags = up }); }
    }

    void Attack() => Hold(0x02, 0x04, 80);

    void Sweep(int counts, int ms)
    {
        // Absolute deadlines keep the turn rate steady. One count turns the camera about 0.0019 rad.
        var timer = Stopwatch.StartNew();
        for (int sent = 0; sent < counts * Math.Sign(counts);) {
            Wait(8);
            int due = (int)Math.Min(Math.Abs(counts), Math.Abs(counts) * timer.Elapsed.TotalMilliseconds / ms);
            if (due == sent) continue;
            Emit(new Input { dx = (due - sent) * Math.Sign(counts), mouseFlags = 1 });
            sent = due;
        }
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

    private static double PositionInLane(System.IO.MemoryMappedFiles.MemoryMappedViewAccessor view, int axis)
    {
        int n = view.ReadInt32(4);
        if (n <= 0 || n >= 32768) throw new InvalidOperationException("Missing actor samples");
        long offset = 16 + 32 * (n - 1);
        if (Stopwatch.GetTimestamp() - view.ReadInt64(offset) > Stopwatch.Frequency / 5)
            throw new InvalidOperationException("Stale actor samples");
        double position = view.ReadSingle(offset + 8 + 4 * axis);
        if (!double.IsFinite(position)) throw new InvalidOperationException("Invalid actor position");
        return position;
    }

    private void EnterLane(System.IO.MemoryMappedFiles.MemoryMappedViewAccessor view)
    {
        // The cargo near (-3, 26) obstructs a straight sprint from spawn.
        // Line up on the clear strip between the cargo and the west wall.
        Owned(() => {
            var timer = Stopwatch.StartNew();
            Press('A');
            while (PositionInLane(view, 0) > -7.5) {
                if (timer.ElapsedMilliseconds > 3500)
                    throw new InvalidOperationException("Could not reach the clear lane");
                Wait(10);
            }
            Release('A'); Wait(1100);
            if (PositionInLane(view, 0) < -11 || PositionInLane(view, 0) > -7)
                throw new InvalidOperationException("Outside the clear lane");
        });
    }

    // Repeating the same timed reset drifts into cargo on the pinned save.
    // Recenter only between trials, before the unscored return and alignment.
    private void CenterTrial(System.IO.MemoryMappedFiles.MemoryMappedViewAccessor view) => Owned(() => {
        void Center(int axis, double target, char negative, char positive)
        {
            double Error() => PositionInLane(view, axis) - target;
            if (Math.Abs(Error()) <= 1.2) return;
            int sign = Math.Sign(Error());
            int key = sign > 0 ? negative : positive;
            var timer = Stopwatch.StartNew();
            Press(key);
            while (sign * Error() > 0.85) {
                if (timer.ElapsedMilliseconds > 4500) throw new InvalidOperationException("Failed to center feel trial");
                Wait(10);
            }
            Release(key); Wait(1100);
        }
        Center(0, -9, 'A', 'D');
        Center(1, 12.0, 'S', 'W');
        if (Math.Abs(PositionInLane(view, 0) + 9) > 1.6 || Math.Abs(PositionInLane(view, 1) - 12) > 1.6)
            throw new InvalidOperationException("Feel trial outside clear lane");
    });

    // Fixed third-person jog course. QPC timestamps share the recorder's
    // clock. Return legs keep every trial on the flat part of the fixture.
    public void FeelCourse(string path, System.IO.MemoryMappedFiles.MemoryMappedViewAccessor lane = null)
    {
        if (lane != null) EnterLane(lane);
        using var log = new System.IO.StreamWriter(path);
        log.WriteLine("trial,action,start,change,release");
        void Leg(int trial, string action, string keys, int first, int second = 0)
        {
            long start = 0, change = 0, release = 0;
            Owned(() => {
                Press(keys[0]); start = Stopwatch.GetTimestamp();
                Wait(first); Release(keys[0]);
                if (second > 0) {
                    Press(keys[1]); change = Stopwatch.GetTimestamp();
                    Wait(second); Release(keys[1]);
                }
                release = Stopwatch.GetTimestamp();
                Wait(950);
            });
            log.WriteLine($"{trial},{action},{start},{change},{release}");
            log.Flush();
        }
        Leg(0, "lead", "W", 2400);
        for (int trial = 1; trial <= 5; trial++) {
            if (lane != null) CenterTrial(lane);
            Leg(trial, "return", "S", 1950);
            Leg(trial, "align", "W", 700);
            Leg(trial, "jog", "W", 1400);
            Leg(trial, "reverse", "WS", 1400, 1620);
            Leg(trial, "right", "WD", 1400, 1250);
            Leg(trial, "reset", "AS", 1250, 1400);
        }
    }

    // Saves may load facing any direction. Use fresh third-person camera
    // samples from the independent recorder to face the +Y travel lane.
    public void FaceLane(System.IO.MemoryMappedFiles.MemoryMappedViewAccessor view, bool powers = false) => Owned(() => {
        double Yaw()
        {
            int n = view.ReadInt32(4);
            if (n <= 0 || n >= (powers ? 65536 : 32768)) throw new InvalidOperationException("No camera samples");
            long offset = 16 + (powers ? 128 : 32) * (n - 1);
            while (powers && offset >= 16 && view.ReadInt32(offset + 12) != 0) offset -= 128;
            if (offset < 16) throw new InvalidOperationException("Missing camera frame");
            double yaw = view.ReadSingle(offset + (powers ? 104 : 24));
            if (!double.IsFinite(yaw) || Stopwatch.GetTimestamp() - view.ReadInt64(offset) > Stopwatch.Frequency / 5)
                throw new InvalidOperationException("Missing fresh camera yaw");
            return powers ? Math.IEEERemainder(yaw, 2 * Math.PI) : yaw;
        }
        double yaw = Yaw(), gain = 0.0019;
        double initial = yaw;
        for (int i = 0; i < 24; ++i) {
            if (Math.Abs(yaw) <= 0.01) {
                Wait(200);
                yaw = Yaw();
                if (Math.Abs(yaw) <= 0.01) {
                    Console.WriteLine($"[Workbench] Lane heading {initial:F4} -> {yaw:F4} rad");
                    return;
                }
            }
            int dx = Math.Clamp((int)Math.Round(-yaw / gain), -150, 150);
            Ready();
            Emit(new Input { dx = dx, mouseFlags = 1 });
            Wait(180);
            double next = Yaw();
            double measured = Math.IEEERemainder(next - yaw, 2 * Math.PI) / dx;
            if (Math.Abs(measured) >= .0005 && Math.Abs(measured) <= .008) gain = measured;
            yaw = next;
        }
        throw new InvalidOperationException($"Could not align camera to +Y ({initial:F4} -> {yaw:F4})");
    });

    // On the pinned save the clear lane runs along +Y. Backtrack by measured
    // position because vanilla backs up more slowly than the 360-degree presets.
    public void TravelCourse(string path, System.IO.MemoryMappedFiles.MemoryMappedViewAccessor view)
    {
        FaceLane(view);
        using var log = new System.IO.StreamWriter(path);
        log.WriteLine("trial,action,start,change,release");
        double PositionY() => PositionInLane(view, 1);
        const int WalkToggle = 0x14;
        void Leg(int trial, string action, int duration, int turn = 0)
        {
            long start = 0, change = 0, release = 0;
            Owned(() => {
                bool toggled = false;
                void Toggle()
                {
                    Press(WalkToggle);
                    toggled = !toggled;
                    Wait(85); Release(WalkToggle); Wait(200);
                }
                try {
                    if (action == "walk") Toggle();
                    Press('W'); start = Stopwatch.GetTimestamp();
                    if (action == "sprint") {
                        Wait(250); Press(Shift); change = Stopwatch.GetTimestamp();
                    }
                    Wait(duration); Release('W');
                    if (turn != 0) {
                        Press(turn); change = Stopwatch.GetTimestamp();
                        Wait(1350); Release(turn);
                    }
                    release = Stopwatch.GetTimestamp();
                    if (action == "sprint") Release(Shift);
                    Wait(1100);
                } finally {
                    if (toggled && !held.ContainsKey(WalkToggle)) Toggle();
                }
            });
            log.WriteLine($"{trial},{action},{start},{change},{release}");
            log.Flush();
        }
        EnterLane(view);
        double origin = PositionY();
        void Return()
        {
            Owned(() => {
                var timer = Stopwatch.StartNew();
                Press('S');
                while (PositionY() > origin + 1.5) {
                    if (timer.ElapsedMilliseconds > 10500)
                        throw new InvalidOperationException("Could not return to the clear lane");
                    Wait(10);
                }
                Release('S'); Wait(1050);
                Press('W'); Wait(820); Release('W'); Wait(1050);
            });
        }
        Leg(0, "lead", 1150);
        for (int trial = 1; trial <= 3; ++trial) {
            Leg(trial, "walk", 3400);
            Leg(trial, "jog", 3400);
            Return();
            Leg(trial, "sprint", 3650);
            Return();
        }
        Leg(1, "reverse", 1500, 'S');
        Leg(1, "right", 1500, 'D');
    }

    // Review uses the independent recorder's clock, including on the shipping DLL.
    public long[] LateralTurn(bool leftFirst, bool sprint, int gap)
    {
        if (gap != 0 && gap != 24 && gap != 48) throw new ArgumentOutOfRangeException(nameof(gap));
        long[] ticks = new long[4];
        string keys = leftFirst ? "AD" : "DA";
        Owned(() => {
            if (sprint) Press(Shift);
            Press(keys[0]); ticks[0] = Stopwatch.GetTimestamp();
            Wait(920); Release(keys[0]); ticks[1] = Stopwatch.GetTimestamp();
            if (gap > 0) {
                // A 1 ms sleep can consume a full scheduler quantum. Keep
                // the final 16 ms on QPC for these short review gaps.
                long deadline = ticks[1] + Stopwatch.Frequency * gap / 1000;
                while (Stopwatch.GetTimestamp() < deadline) {
                    Ready();
                    if (deadline - Stopwatch.GetTimestamp() > Stopwatch.Frequency * 16 / 1000)
                        Thread.Sleep(1);
                    else Thread.SpinWait(100);
                }
            }
            Press(keys[1]); ticks[2] = Stopwatch.GetTimestamp();
            Wait(1250); Release(keys[1]); ticks[3] = Stopwatch.GetTimestamp();
        });
        return ticks;
    }

    public long ReviewAction(string name)
    {
        if (name == "AD" || name == "DA") return LateralTurn(name == "AD", true, 0)[2];
        if (name != "JumpLeft" && name != "JumpRight" && name != "WallStop")
            throw new ArgumentException("Unknown review trial", nameof(name));
        long trigger = 0;
        Owned(() => {
            if (name == "WallStop") {
                Press(Shift);
                Press('A');
                trigger = Stopwatch.GetTimestamp();
                Wait(4000);
            } else {
                int side = name == "JumpLeft" ? 'A' : 'D';
                Press('W');
                Wait(630);
                Release('W');
                Press(side);
                Wait(18);
                Press(32);
                trigger = Stopwatch.GetTimestamp();
                Wait(90);
                Release(32);
                Wait(745);
                Release(side);
                Press(side == 'A' ? 'D' : 'A');
                Wait(580);
            }
        });
        return trigger;
    }

    public void GymApproach(bool jump, bool corner, bool climb) => Owned(() => {
        if (climb) { Press('D'); Wait(1430); return; }
        Press('W');
        if (corner) Press('A');
        if (jump) {
            Wait(700); Press(32); Wait(300); Release(32); Wait(900);
        } else Wait(corner ? 1750 : 1300);
    });

    public void Reversals()
    {
        // Alternating starting directions limit excursion in the fixture cell.
        foreach (int gap in new[] { 10, 24, 48 }) {
            foreach (string pair in new[] { "WS", "SW", "DA", "AD" }) {
                Owned(() => {
                    if (pair[0] == 'D' || pair[0] == 'A') Press(Shift);
                    Press(pair[0]); Wait(920); Release(pair[0]);
                    Wait(gap);
                    Press(pair[1]); Wait(1250);
                });
                Wait(480);
            }
        }
    }

    public void Jump()
    {
        Owned(() => {
            Press(Shift); Press('W'); Wait(850);
            Press(32); Wait(105); Release(32); Wait(1190);
            Release('W'); Wait(20); Press('S'); Wait(2450);
        });
    }

    public void Curves()
    {
        Owned(() => {
            Press('W'); Wait(620);
            // About one revolution per sweep at the pinned fixture sensitivity.
            foreach (int direction in new[] { 1, -1 }) {
                for (int i = 0; i < 100; ++i) {
                    Ready();
                    Emit(new Input { dx = 33 * direction, mouseFlags = 1 });
                    Wait(22);
                }
            }
            Wait(350);
        });
    }

    // From the pinned spawn, sprint left to the long wall, then back
    // away and return three times at normal running speed.
    public void Wall()
    {
        Owned(() => { Press(Shift); Press('A'); Wait(3600); });
        Wait(360);
        for (int i = 0; i < 3; ++i) {
            Owned(() => { Press('D'); Wait(830); });
            Wait(350);
            // Keep contact long enough to score the settled gait after impact.
            Owned(() => { Press('A'); Wait(1600); });
            Wait(350);
        }
    }

    public void WallSlide()
    {
        Owned(() => { Press('A'); Press('W'); Wait(1600); });
        Wait(700);
        Owned(() => { Press('A'); Press('S'); Wait(1600); });
        Wait(700);
    }

    public void LineUpWithCargo()
    {
        // Move back to the row of free-standing cargo in the test cell.
        Owned(() => { Press('D'); Wait(3050); });
        Wait(950);
    }

    public void Obstacle()
    {
        Owned(() => { Press('W'); Wait(9400); });
        Wait(500);
        Owned(() => { Press('S'); Wait(1100); });
    }

    public void CastPower(bool moving, bool jumping, bool strafe = false) => Owned(() => {
        if (moving) { Press(strafe ? 'A' : 'W'); Wait(350); }
        if (jumping) { Press(32); Wait(90); Release(32); Wait(180); }
        Press('Z'); Wait(120); Release('Z');
        Wait(1650);
    });

    public void Stick() => Owned(() => { Press('W'); Wait(3000); });

    public void Opposites()
    {
        foreach (int overlap in new[] { 0, 24, 80 })
            foreach (string pair in new[] { "WS", "SW", "AD", "DA" }) {
                Owned(() => {
                    Press(pair[0]); Wait(790);
                    Press(pair[1]);
                    if (overlap > 0) Wait(overlap);
                    Release(pair[0]); Wait(1020);
                });
                Wait(530);
            }
    }

    // Vary the number of keys released on the same tick. Include enough
    // neutral time to measure whether each tap actually comes to rest.
    public void Taps()
    {
        foreach (int duration in new[] { 45, 110, 240, 660 })
            foreach (string chord in new[] { "W", "S", "WA", "SD", "WD", "SA" }) {
                Owned(() => {
                    foreach (char key in chord) Press(key);
                    Wait(duration);
                });
                Wait(620);
            }
    }

    public void Compass() => Owned(() => {
        Press('W');
        foreach (string circuit in new[] { "WDSAW", "WASDW" }) {
            for (int i = 1; i < circuit.Length; ++i) {
                Wait(430); Press(circuit[i]); Wait(430); Release(circuit[i-1]);
            }
        }
        Wait(430);
    });

    public void Gaits()
    {
        // Return toward the fixture centre first. The earlier scripted locks
        // moved us forward and a long W sprint would reach the far wall.
        foreach (char key in "SW") {
            Owned(() => {
                Press(key); Wait(750);
                foreach (int duration in new[] { 190, 600, 1150 }) {
                    Press(Shift); Wait(duration); Release(Shift); Wait(790);
                }
            });
            Wait(700);
        }
    }

    public void AirTurns()
    {
        foreach (string pair in new[] { "WS", "SW", "AD", "DA" }) {
            Owned(() => {
                Press(pair[0]); Wait(800);
                Press(32); Wait(85); Release(32); Wait(240);
                Release(pair[0]); Press(pair[1]); Wait(1600);
            });
            Wait(700);
        }
    }

    public void Flicks() => Owned(() => {
        Press('W'); Wait(850);
        // About 90 and 180 degrees at the pinned fixture sensitivity.
        foreach (int dx in new[] { 83, -83, 165, -165, -83, 83, -165, 165 }) {
            for (int i = 0; i < 10; ++i) {
                Ready();
                Emit(new Input { dx = dx, mouseFlags = 1 });
                Wait(10);
            }
            Wait(930);
        }
    });

    public void Slalom()
    {
        foreach (char key in "SW") {
            Owned(() => {
                Press(key); Wait(680);
                foreach (char side in "ADADADADADAD") {
                    Press(side); Wait(260); Release(side); Wait(115);
                }
            });
            Wait(750);
        }
    }

    // Hold the game's raised stance while sampling both strafe directions.
    public void CombatStrafe() => Owned(() => {
        if (Down(2)) throw new InvalidOperationException("Unowned right mouse button");
        Emit(new Input { mouseFlags = 0x08 });
        try {
            Wait(650);
            Press('A'); Wait(900); Release('A'); Wait(300);
            Press('D'); Wait(900); Release('D'); Wait(300);
        } finally {
            Emit(new Input { mouseFlags = 0x10 });
        }
    });

    // Fists, guns and melee weapons. Each route fits one 18 second recording.
    // A trip goes right before left because the west wall is close to the lane.
    // Weapons drop to the lowered pose about a second after the draw, so only
    // the attacks in Fight keep them raised.
    public long ArmedReview(string name)
    {
        if (name != "Draw" && name != "Fight")
            throw new ArgumentException("Unknown armed route", nameof(name));
        long trigger = 0;
        void Block(int ms) => Hold(0x08, 0x10, ms);
        Owned(() => {
            if (Down(1) || Down(2)) throw new InvalidOperationException("Unowned mouse button");
            trigger = Stopwatch.GetTimestamp();
            if (name == "Draw") {
                Leg('R', 80); Wait(1600);
                Leg('W', 2800); Leg('S', 2200);
                Leg('D', 2000); Leg('A', 2000); Wait(700);
                Press(Shift); Leg('W', 1600); Release(Shift); Wait(900);
            } else {
                Press('W'); Wait(800); Attack(); Wait(1900); Release('W');
                Press('D'); Wait(500); Attack(); Wait(1200); Release('D');
                Press('A'); Wait(400); Block(1000); Wait(1000); Release('A');
                Wait(900); Attack(); Wait(1100);
                Leg('S', 1700); Wait(700);
            }
        });
        return trigger;
    }

    // Guns lowered and raised. A recording has room for about 14 seconds of
    // input. Lowered starts holstered, Holster ends that way and the others keep the gun drawn.
    public long GunReview(string name, bool heavy)
    {
        long trigger = 0;
        void Aim(Action run)
        {
            Ready();
            Emit(new Input { mouseFlags = 0x08 });
            try { run(); } finally { Emit(new Input { mouseFlags = 0x10 }); }
        }
        void Shoot(int ms)
        {
            // Shots half a second apart keep the gun raised. The heavy one has to spin up.
            var timer = Stopwatch.StartNew();
            int Left(int most) => (int)Math.Clamp(ms - timer.ElapsedMilliseconds, 0, most);
            while (timer.ElapsedMilliseconds < ms) {
                Hold(0x02, 0x04, Left(heavy ? 300 : 80));
                Wait(Left(420));
            }
        }
        void ShootLeg(int key, int ms) { Press(key); Shoot(ms); Release(key); }
        void Zoom(int direction)
        {
            for (int i = 0; i < 18; i++) {
                Ready();
                Emit(new Input { wheel = 120 * direction, mouseFlags = 0x800 });
                Wait(35);
            }
        }
        Owned(() => {
            if (Down(1) || Down(2)) throw new InvalidOperationException("Unowned mouse button");
            trigger = Stopwatch.GetTimestamp();
            switch (name) {
            case "Lowered":
                // A raised gun takes several seconds to drop, so it does that on the move.
                Leg('R', 80); Wait(1200);
                Leg('W', 1600); Leg('S', 1600); Leg('D', 1000);
                Aim(() => Wait(500));
                Leg('W', 2400); Leg('S', 2400); Leg('D', 1100); Leg('A', 1100);
                Wait(200); Shoot(500); Wait(700);  // It has to come up again.
                break;
            case "Raised":
                Shoot(500); ShootLeg('W', 1100); Shoot(500);
                ShootLeg('D', 1000); ShootLeg('A', 1200); Shoot(500);
                ShootLeg('S', 900); Shoot(400);
                Aim(() => {
                    Wait(500); Leg('W', 900); Wait(400);
                    Leg('D', 900); Leg('A', 900); Wait(400);
                    Leg('S', 800); Wait(400);
                });
                Wait(1500);
                break;
            case "Reload": {
                int reload = heavy ? 4600 : 2800;
                Shoot(700); Leg('R', 80); Wait(reload);
                Press('W'); Shoot(600); Leg('R', 80); Wait(1200); Release('W');
                Leg('D', (reload - 1200) / 2); Leg('A', (reload - 1200) / 2); Wait(400);
                ShootLeg('S', 1500);
                break;
            }
            case "Wall":
                // The wall is on the left of the lane. Aim into it, meet it lowered, then shoot along it.
                Sweep(-825, 600);
                Aim(() => { Wait(400); Leg('W', 2000); Wait(300); });
                Leg('S', 700); Wait(1300);
                Leg('W', 1300); Wait(300); Shoot(900);
                ShootLeg('D', 800); ShootLeg('A', 800); Leg('S', 700);
                Sweep(825, 600);
                break;
            case "View":
                Press('W'); Wait(900); Zoom(1); Wait(900); Shoot(900); Release('W'); Wait(500);
                Press('D'); Shoot(700); Zoom(-1); Shoot(700); Release('D'); Shoot(400);
                Leg('A', 1200); Wait(1300);
                Zoom(1); Wait(800); Zoom(-1);
                break;
            case "Holster":
                Press('W'); Wait(600); Leg('R', 850); Wait(1000); Leg('R', 80); Wait(1400); Release('W'); Wait(500);
                Leg('R', 850); Wait(1200); Leg('R', 80); Wait(1300);
                Press('S'); Wait(500); Leg('R', 850); Wait(700); Release('S');
                break;
            default:
                throw new ArgumentException("Unknown gun route", nameof(name));
            }
            Wait(700);
        });
        return trigger;
    }

    // Holstered walks for judging arms and lean, then a jog and a sprint. The
    // walks stay within about 6 m of their start and the run within about 11 m.
    public long WalkReview(string name)
    {
        if (name != "WalkArms" && name != "WalkCurves" && name != "WalkTurns" && name != "RunArms")
            throw new ArgumentException("Unknown walking route", nameof(name));
        const int WalkToggle = 0x14;
        bool walk = name != "RunArms";
        long trigger = 0;
        Owned(() => {
            if (walk) { Leg(WalkToggle, 85); Wait(200); }
            try {
                trigger = Stopwatch.GetTimestamp();
                if (name == "WalkArms") {
                    Leg('S', 3200); Wait(800);  // toward the camera
                    Leg('D', 3500); Leg('A', 3500);
                } else if (name == "WalkCurves") {
                    // One circle each way at about 90 degrees per second.
                    Press('W'); Wait(1500);
                    Sweep(3300, 4000); Wait(1200);
                    Sweep(-3300, 4000); Wait(700);
                    Release('W');
                } else if (name == "RunArms") {
                    // Jog away, toward the camera and side-on. Sprint away and back.
                    Leg('W', 2000); Leg('S', 2000); Leg('D', 2000); Leg('A', 2000); Wait(500);
                    foreach (char key in "WS") {
                        Press(Shift); Leg(key, 1800); Release(Shift); Wait(400);
                    }
                } else {
                    Leg('W', 1800); Leg('D', 1600); Leg('W', 1600);
                    Leg('S', 1800); Leg('W', 1800);
                }
                Wait(700);
            } finally {
                foreach (int key in new List<int>(held.Keys)) Release(key);
                if (walk) Leg(WalkToggle, 85);
            }
        });
        return trigger;
    }

    public long IdleReview(bool stops)
    {
        const int WalkToggle = 0x14;
        long trigger = 0;
        void Leg(int key, int ms, int rest) { Press(key); Wait(ms); Release(key); Wait(rest); }
        Owned(() => {
            trigger = Stopwatch.GetTimestamp();
            if (!stops) { Wait(14000); return; }
            // Walk toward the camera, then jog across it and toward it.
            Leg(WalkToggle, 85, 200); Leg('S', 1500, 2700); Leg(WalkToggle, 85, 100);
            Leg('D', 1200, 2700); Leg('S', 1100, 2900);
        });
        return trigger;
    }

    public void ToggleMoving() => Owned(() => {
        Press('S'); Wait(900);
        const int f6 = 117;
        for (int i = 0; i < 3; ++i) {
            Press(f6); Wait(80); Release(f6); Wait(1030);
        }
    });

    public void SprintCircle(bool backwards) => Owned(() => {
        Press(Shift); Press(backwards ? 'S' : 'W'); Wait(2200);
        // Absolute deadlines keep OS sleep rounding from slowing the sweep.
        // Turn toward negative X on both routes, away from the east wall.
        var sweep = Stopwatch.StartNew();
        for (int i = 0; i < 195; ++i) {
            Ready();
            Emit(new Input { dx = backwards ? 17 : -17, mouseFlags = 1 });
            int remaining = (int)Math.Round((i + 1) * 21.5 - sweep.Elapsed.TotalMilliseconds);
            if (remaining > 0) Wait(remaining);
        }
    });

    // Native console dispatch runs on the PowerShell thread. The bounded
    // worker owns W and always releases it, including on an IPC timeout.
    public System.Threading.Tasks.Task LockWalk() =>
        System.Threading.Tasks.Task.Run(() => Owned(() => { Press('W'); Wait(3500); }));
}
