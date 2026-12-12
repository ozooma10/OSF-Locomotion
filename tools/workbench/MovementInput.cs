// Win64. Only the five fixed scenarios are exposed. Each action owns its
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

    public void Stick() => Owned(() => { Press('W'); Wait(3000); });

    // Native console dispatch runs on the PowerShell thread. The bounded
    // worker owns W and always releases it, including on an IPC timeout.
    public System.Threading.Tasks.Task LockWalk() =>
        System.Threading.Tasks.Task.Run(() => Owned(() => { Press('W'); Wait(3500); }));
}
