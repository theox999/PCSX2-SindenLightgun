using System;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Runtime.InteropServices;
using System.Threading;

namespace SindenLightgun
{
    internal readonly record struct ShotAim(PointF Position, bool Tracked);

    // Match the PCSX2 LightgunBridgePacket.h layout. This publishes input without modifying game RAM.
    internal sealed class BridgePublisher : IDisposable
    {
        internal const uint ButtonsMask = 0xffff003fu;
        internal static string MappingName(uint processId, uint player) =>
            FormattableString.Invariant($"Local\\LightgunBridge.Input.v1.{processId}.Port{player + 1}");
        internal const uint ShotSignature = 0x31424800u;
        private readonly Mutex owner;
        private readonly MemoryMappedFile mapping;
        private readonly MemoryMappedViewAccessor view;
        private readonly object sync = new object();
        private int sequence;
        private uint previousButtons, shotSequence, shotFlags;
        private float shotX, shotY;
        private ulong shotTicks;
        private bool disposed;

        [DllImport("kernel32.dll")] internal static extern ulong GetTickCount64();

        internal BridgePublisher(string name)
        {
            owner = new Mutex(false, name + ".Writer");
            bool acquired;
            try { acquired = owner.WaitOne(0); }
            catch (AbandonedMutexException) { acquired = true; }
            if (!acquired) { owner.Dispose(); throw new IOException("Another LightgunBridge instance is already publishing input."); }
            try
            {
                mapping = MemoryMappedFile.CreateOrOpen(name, 64, MemoryMappedFileAccess.ReadWrite);
                view = mapping.CreateViewAccessor(0, 64, MemoryMappedFileAccess.ReadWrite);
                view.Write(8, 1);
                view.Write(0, 0x3142474cU);
                view.Write(4, 1U);
                view.Write(36, (uint)Process.GetCurrentProcess().Id);
                view.WriteArray(40, new byte[24], 0, 24);
                Publish(false, false, 0, 0, 0);
            }
            catch
            {
                if (view != null) view.Dispose();
                if (mapping != null) mapping.Dispose();
                owner.ReleaseMutex(); owner.Dispose(); throw;
            }
        }

        internal void Publish(bool connected, bool tracked, float x, float y, uint buttons, ShotAim? shot = null)
        {
            if (float.IsNaN(x) || float.IsNaN(y) || x < 0 || x > 1 || y < 0 || y > 1 || (buttons & ~ButtonsMask) != 0)
                throw new ArgumentException("Invalid aim or button input.");
            lock (sync)
            {
                if (disposed) throw new ObjectDisposedException("BridgePublisher");
                ulong ticks = GetTickCount64();
                // Save the aim point on the first published trigger press; later camera frames do not overwrite that shot snapshot.
                // Use reserved bytes in the existing 64-byte packet without moving live aim or button fields.
                if (!connected) { shotFlags = 0; shotTicks = 0; }
                else if ((buttons & 1) != 0 && (previousButtons & 1) == 0)
                {
                    ShotAim fired = shot ?? new ShotAim(new PointF(x, y), tracked);
                    shotSequence = unchecked(shotSequence + 1); if (shotSequence == 0) shotSequence = 1;
                    shotX = fired.Tracked ? fired.Position.X : .5f;
                    shotY = fired.Tracked ? fired.Position.Y : .5f;
                    shotTicks = ticks;
                    shotFlags = ShotSignature | (fired.Tracked ? 1u : 0u);
                }
                previousButtons = connected ? buttons : 0;
                view.Write(8, sequence | 1);
                Thread.MemoryBarrier();
                view.Write(12, connected ? (tracked ? 3U : 1U) : 0U);
                view.Write(16, ticks);
                view.Write(24, x); view.Write(28, y);
                view.Write(32, connected ? buttons : 0U);
                view.Write(40, shotSequence); view.Write(44, shotX); view.Write(48, shotY);
                view.Write(52, shotFlags); view.Write(56, shotTicks);
                Thread.MemoryBarrier();
                sequence = unchecked(sequence + 2);
                view.Write(8, sequence);
            }
        }

        public void Dispose()
        {
            lock (sync)
            {
                if (disposed) return;
                Publish(false, false, 0, 0, 0);
                disposed = true;
                view.Dispose(); mapping.Dispose(); owner.ReleaseMutex(); owner.Dispose();
            }
        }
    }
}
