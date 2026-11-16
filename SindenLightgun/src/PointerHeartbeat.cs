using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

namespace SindenLightgun
{
    internal static class PointerHeartbeat
    {
        [StructLayout(LayoutKind.Sequential)]
        private struct Point { internal int X, Y; }
        [DllImport("user32.dll")]
        private static extern IntPtr GetForegroundWindow();
        [DllImport("user32.dll")]
        private static extern uint GetWindowThreadProcessId(IntPtr window, out uint process);
        [DllImport("user32.dll")]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool GetCursorPos(out Point point);
        [DllImport("user32.dll")]
        private static extern int GetSystemMetrics(int index);
        [DllImport("user32.dll")] private static extern IntPtr GetAncestor(IntPtr window,uint flags);
        [DllImport("user32.dll")] private static extern bool IsWindowVisible(IntPtr window);
        private static readonly uint Process = (uint)System.Diagnostics.Process.GetCurrentProcess().Id;
        private static volatile uint gameProcess;
        private static long gameViewport;
        private static volatile bool requireViewport;
        internal static bool HasGameViewport => requireViewport;
        internal static void SetGameViewport(IntPtr window){Interlocked.Exchange(ref gameViewport,window.ToInt64());requireViewport=true;}

        internal static void AllowGameProcess(uint processId) { gameProcess = processId; }
        internal static bool IsGameForeground(uint processId)
        {
            uint foreground;
            IntPtr window=GetForegroundWindow();
            GetWindowThreadProcessId(window, out foreground);
            if(processId==0 || foreground!=processId)return false;
            if(!requireViewport)return true;
            IntPtr viewport=new IntPtr(Interlocked.Read(ref gameViewport));
            // A controller/graphics dialog is the same process,
            // but must not receive or forward gameplay input.
            return viewport!=IntPtr.Zero && IsWindowVisible(viewport) && GetAncestor(viewport,2)==window;
        }
        internal static bool IsForeground(uint processId)
        {
            uint foreground;
            GetWindowThreadProcessId(GetForegroundWindow(), out foreground);
            return foreground == Process || (processId != 0 && foreground == processId);
        }

        // FW1.9 scans buttons while receiving coordinate packets.
        // Return the current cursor position during setup; pause transmission when another application is foreground.
        // Verify input independently of aim without rewriting the device's saved settings.
        internal static bool Current(out int x, out int y)
        {
            x = y = 0;
            if (!IsForeground(gameProcess)) return false;
            Point cursor;
            if (!GetCursorPos(out cursor)) return false;
            int width = GetSystemMetrics(0), height = GetSystemMetrics(1);
            if (width <= 0 || height <= 0 || cursor.X < 0 || cursor.Y < 0 || cursor.X >= width || cursor.Y >= height) return false;
            x = Axis(cursor.X, width); y = Axis(cursor.Y, height);
            return true;
        }

        internal static int Axis(int pixel, int extent)
        {
            if (extent <= 0 || pixel < 0 || pixel >= extent) throw new ArgumentOutOfRangeException("pixel");
            // Quantize to pixel centers so repeated transmission does not accumulate rounding error.
            return Math.Min(32767, (int)Math.Round((pixel + 0.5) * 32768.0 / extent));
        }
    }
}
