using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Ports;

namespace SindenLightgun
{
    internal sealed class HardwareReport
    {
        internal readonly List<string> Ports = new List<string>();
        internal readonly List<SindenControlDevice> ControlDevices = new List<SindenControlDevice>();
        internal readonly List<CameraDevice> Cameras = new List<CameraDevice>();
    }

    internal static class SindenHardware
    {
        internal static bool IsSerialId(string value)
        {
            return Has(value, "VID_16C0&PID_0F01") || Has(value, "VID_16C0&PID_0F02") ||
                Has(value, "VID_16C0&PID_0F38") || Has(value, "VID_16C0&PID_0F39");
        }

        private static bool Has(string value, string part)
        {
            return value != null && value.IndexOf(part, StringComparison.OrdinalIgnoreCase) >= 0;
        }

        internal static HardwareReport Inspect()
        {
            HardwareReport report = new HardwareReport();
            report.Cameras.AddRange(SindenDevices.Cameras());
            report.ControlDevices.AddRange(SindenDevices.ControlDevices());
            foreach (var device in report.ControlDevices) report.Ports.Add(device.Port);
            return report;
        }
    }

    // Query devices read-only without changing calibration, mappings, or firmware.
    internal sealed class SindenQuery : IDisposable
    {
        private readonly SerialPort port;
        private readonly Stopwatch clock = Stopwatch.StartNew();
        private long lastCommand = -100;
        internal SindenQuery(string name)
        {
            if (!SindenDevices.SerialPorts().Contains(name)) throw new IOException("Select a control port identified as a Sinden Lightgun.");
            port = new SerialPort(name, 115200, Parity.None, 8, StopBits.One);
            port.Handshake = Handshake.None;
            port.DtrEnable = true;
            port.RtsEnable = true;
            port.ReadTimeout = 50;
            port.WriteTimeout = 500;
            try { port.Open(); }
            catch { port.Dispose(); throw; }
        }

        internal byte[] Read(byte command, int count)
        {
            if (!((command == 101 && count == 2) || (command == 102 && count == 15)))
                throw new ArgumentException("This connection only supports reading device information.");
            int wait = (int)(20 - (clock.ElapsedMilliseconds - lastCommand));
            if (wait > 0) System.Threading.Thread.Sleep(wait);
            port.DiscardInBuffer();
            byte[] frame = { 0xaa, command, 0, 0, 0, 0, 0xbb };
            port.Write(frame, 0, frame.Length);
            lastCommand = clock.ElapsedMilliseconds;
            byte[] reply = new byte[count];
            int received = 0;
            long deadline = clock.ElapsedMilliseconds + 1000;
            while (received < reply.Length)
            {
                if (clock.ElapsedMilliseconds >= deadline) throw new TimeoutException("Timed out while querying Sinden Lightgun information.");
                try { received += port.Read(reply, received, reply.Length - received); }
                catch (TimeoutException) { }
            }
            return reply;
        }
        public void Dispose() { port.Dispose(); }
    }
}
