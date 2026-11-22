using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.IO;
using System.IO.Ports;
using System.Security.Cryptography;
using System.Text;
using System.Threading;

namespace SindenLightgun
{
    internal sealed class GunButtons
    {
        internal byte First, Second;
        internal long ReceivedTicks;
        internal string Source;
        internal bool Trigger { get { return (First & 1) != 0; } }
    }

    // Port the public MIT-licensed sindenrs protocol; see SindenLightgun/THIRD-PARTY-NOTICES.md.
    internal static class GunWire
    {
        internal static byte[] Frame(byte command) { return new byte[] { 0xaa, command, 0, 0, 0, 0, 0xbb }; }
        internal static byte[] Position(int x, int y)
        {
            if (x < 0 || x > 32767 || y < 0 || y > 32767) throw new ArgumentOutOfRangeException("x", "Coordinates must be between 0 and 32767.");
            return new byte[] { 0xaa, 40, (byte)(x >> 8), (byte)x, (byte)(y >> 8), (byte)y, 0xbb };
        }
        internal static byte[] Response(byte[] challenge, bool host)
        {
            if (challenge == null || challenge.Length != 32) throw new ArgumentException("A 32-byte challenge is required.");
            byte[] suffix = Encoding.ASCII.GetBytes(host ? "60341663085532170074617363215964" : "SindenLightgun364294735243894HaveANiceDay");
            byte[] input = new byte[challenge.Length + suffix.Length];
            Buffer.BlockCopy(challenge, 0, input, 0, challenge.Length);
            Buffer.BlockCopy(suffix, 0, input, challenge.Length, suffix.Length);
            using (SHA256 hash = SHA256.Create()) return hash.ComputeHash(input);
        }
    }

    internal sealed class GunEventParser
    {
        private readonly byte[] pending = new byte[3];
        private int length = -1;
        internal GunButtons Feed(byte value)
        {
            if (length < 0)
            {
                if (value == 0xfe) length = 0;
                return null;
            }
            pending[length++] = value;
            if (length != 3) return null;
            length = -1;
            // Accept the terminator observed in the public implementation; unknown reports are not trigger events.
            if (pending[2] != 0x96)
            {
                if (value == 0xfe) length = 0;
                return null;
            }
            return new GunButtons { First = pending[0], Second = pending[1], ReceivedTicks = Stopwatch.GetTimestamp(), Source = "serial" };
        }
    }

    internal sealed class GunInput
    {
        private readonly ConcurrentQueue<GunButtons> events = new ConcurrentQueue<GunButtons>();
        private readonly object sync = new object();
        private Thread worker;
        private volatile bool stopping;
        private string status = "Sinden Lightgun buttons are disconnected";
        private bool ready;
        private GunButtons latest;
        private bool rawReady;
        private int rawButton, presses, serialReports, rawReports, serialBytes, positions;
        private readonly ManualResetEventSlim stopSignal = new ManualResetEventSlim(false);
        internal string Status { get { lock (sync) return rawReady && serialReports == 0 ? "Receiving Sinden Lightgun HID input" : status; } }
        internal bool Ready { get { lock (sync) return ready || rawReady; } }
        internal bool ControlReady { get { lock (sync) return ready; } }
        internal int Presses { get { lock (sync) return presses; } }
        internal string Diagnostics { get { lock (sync) return "positions=" + positions + " / serial bytes=" + serialBytes + " reports=" + serialReports + " / HID reports=" + rawReports; } }
        internal GunButtons Latest { get { lock (sync) return latest; } }
        internal bool TryTake(out GunButtons buttons) { return events.TryDequeue(out buttons); }
        internal event Action Changed;

        private void NotifyChanged()
        {
            Action changed = Changed;
            if (changed != null) changed();
        }

        internal void Start(string name)
        {
            if (worker != null && worker.IsAlive) throw new InvalidOperationException("Sinden Lightgun button capture is already running.");
            stopping = false;
            stopSignal.Reset();
            GunButtons ignored;
            while (events.TryDequeue(out ignored)) { }
            lock (sync) { ready = false; rawReady = false; latest = null; rawButton = 0; presses = serialReports = rawReports = serialBytes = positions = 0; status = "Connecting to Sinden Lightgun buttons…"; }
            worker = new Thread(() => Run(name));
            worker.IsBackground = true;
            worker.Start();
        }

        private void Run(string name)
        {
            int failures = 0;
            while (!stopping)
            {
                try { RunOnce(name); return; }
                catch (Exception error)
                {
                    if (stopping) return;
                    MarkDisconnected("Reconnecting to Sinden Lightgun: " + error.Message);
                    LocalDiagnostics.Write("gun", error.GetType().Name + ": " + error.Message);
                    if (!(error is IOException) && !(error is TimeoutException) && !(error is UnauthorizedAccessException)) return;
                    if (stopSignal.Wait(Math.Min(10000, 1500 * (1 << Math.Min(failures++, 3))))) return;
                }
            }
        }

        private void RunOnce(string name)
        {
            bool reporting = false;
            var ports = SindenDevices.SerialPorts();
            if (string.IsNullOrEmpty(name) && ports.Count == 1) name = ports[0];
            if (!ports.Contains(name)) throw new IOException("Check the selected Sinden Lightgun connection.");
            using (SerialPort port = new SerialPort(name, 115200, Parity.None, 8, StopBits.One))
            {
                    port.Handshake = Handshake.None; port.DtrEnable = true; port.RtsEnable = true;
                    port.ReadTimeout = 10; port.WriteTimeout = 500;
                    port.Open();
                    try
                    {
                        Write(port, GunWire.Frame(51)); Thread.Sleep(20);
                        Authenticate(port);
                        // Receive physical buttons without changing coordinate output, button mappings, or recoil settings.
                        Write(port, GunWire.Frame(50)); reporting = true;
                        Thread.Sleep(20);
                        Write(port, GunWire.Frame(121)); Thread.Sleep(150); Write(port, GunWire.Frame(121));
                        Thread.Sleep(20); Write(port, GunWire.Frame(50));
                        if (stopping) return;
                        lock (sync) { ready = true; status = "Sinden Lightgun connected"; }
                        NotifyChanged();
                        LocalDiagnostics.Write("gun", "connected; button reports enabled before stream start");
                        GunEventParser parser = new GunEventParser();
                        byte[] bytes = new byte[64];
                        Stopwatch sendClock = Stopwatch.StartNew();
                        long lastPosition = -20;
                        while (!stopping)
                        {
                            if (sendClock.ElapsedMilliseconds - lastPosition >= 17)
                            {
                                int x, y;
                                if (PointerHeartbeat.Current(out x, out y))
                                {
                                    Write(port, GunWire.Position(x, y));
                                    bool first;
                                    lock (sync) { first = positions++ == 0; }
                                    if (first) LocalDiagnostics.Write("gun", "position polling started while setup is foreground");
                                }
                                lastPosition = sendClock.ElapsedMilliseconds;
                            }
                            int read;
                            try { read = port.Read(bytes, 0, bytes.Length); }
                            catch (TimeoutException) { continue; }
                            if (read == 0) throw new EndOfStreamException("The Sinden Lightgun connection was lost.");
                            lock (sync) serialBytes += read;
                            if (LocalDiagnostics.TraceInput) LocalDiagnostics.Write("gun-rx", BitConverter.ToString(bytes, 0, read));
                            for (int i = 0; i < read; i++)
                            {
                                GunButtons buttons = parser.Feed(bytes[i]);
                                if (buttons == null) continue;
                                lock (sync) { serialReports++; status = "Sinden Lightgun connected"; }
                                Accept(buttons);
                            }
                        }
                    }
                    finally
                    {
                        if (reporting && port.IsOpen)
                            try { Write(port, GunWire.Frame(51)); } catch (IOException) { } catch (TimeoutException) { }
                    }
                lock (sync) { ready = false; status = "Sinden Lightgun button capture has stopped"; }
            }
        }

        internal void RawTrigger(int control, bool down)
        {
            lock (sync)
            {
                if (stopping) return;
                rawReports++;
                if (serialReports > 0) return;
                if (rawButton == 0 && down) rawButton = control;
                if (rawButton == 0 || control != rawButton) return;
                rawReady = true;
            }
            if (LocalDiagnostics.TraceInput) LocalDiagnostics.Write("gun-hid", "button=" + control + " down=" + down);
            Accept(new GunButtons { First = down ? (byte)1 : (byte)0, ReceivedTicks = Stopwatch.GetTimestamp(), Source = "hid" });
        }

        private void Accept(GunButtons buttons)
        {
            lock (sync)
            {
                if (buttons.Trigger && (latest == null || !latest.Trigger)) presses++;
                latest = buttons;
                GunButtons ignored;
                if (events.Count >= 128) events.TryDequeue(out ignored);
                events.Enqueue(buttons);
            }
            NotifyChanged();
        }

        // Clear confirmed HID state and held buttons when the serial connection disappears.
        internal void MarkDisconnected(string message)
        {
            lock (sync)
            {
                ready = rawReady = false; serialReports = 0; rawButton = 0;
                status = message;
            }
            Accept(new GunButtons { First = 0, ReceivedTicks = Stopwatch.GetTimestamp(), Source = "disconnected" });
        }

        private static void Authenticate(SerialPort port)
        {
            byte[] nonce = new byte[32];
            using (RandomNumberGenerator random = RandomNumberGenerator.Create()) random.GetBytes(nonce);
            byte[] message = new byte[39];
            Buffer.BlockCopy(GunWire.Frame(110), 0, message, 0, 7);
            Buffer.BlockCopy(nonce, 0, message, 7, nonce.Length);
            port.DiscardInBuffer();
            // Send the authentication command and payload together so the device is not left waiting for input.
            Write(port, message);
            byte[] reply = ReadExactly(port, 32);
            byte[] expected = GunWire.Response(nonce, false);
            int difference = 0;
            for (int i = 0; i < reply.Length; i++) difference |= reply[i] ^ expected[i];
            if (difference != 0) throw new IOException("The Sinden Lightgun authentication response does not match.");
            Thread.Sleep(20);
            Write(port, GunWire.Frame(109));
            byte[] challenge;
            try { challenge = ReadExactly(port, 32); }
            catch
            {
                // Command 109 expects a 32-byte response; complete that read even on failure.
                try { Write(port, new byte[32]); } catch (IOException) { } catch (TimeoutException) { }
                throw;
            }
            Write(port, GunWire.Response(challenge, true));
            string verdict = Encoding.ASCII.GetString(ReadExactly(port, 5)).Trim();
            if (verdict != "true") throw new IOException("Sinden Lightgun rejected the connection.");
        }

        private static void Write(SerialPort port, byte[] bytes) { port.Write(bytes, 0, bytes.Length); }
        private static byte[] ReadExactly(SerialPort port, int count)
        {
            byte[] result = new byte[count];
            int received = 0;
            Stopwatch time = Stopwatch.StartNew();
            while (received < count)
            {
                if (time.ElapsedMilliseconds >= 2000) throw new TimeoutException("The Sinden Lightgun handshake timed out.");
                try { received += port.Read(result, received, count - received); }
                catch (TimeoutException) { }
            }
            return result;
        }

        internal void RequestStop()
        {
            stopping = true;
            stopSignal.Set();
            MarkDisconnected("The Sinden Lightgun connection was closed.");
        }

        internal bool Stop()
        {
            RequestStop();
            return worker == null || worker.Join(3000);
        }
    }
}
