using System;
using System.Diagnostics;
using System.IO;
using System.IO.Pipes;
using System.Runtime.ExceptionServices;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace SindenLightgun
{
    // Isolate capture so a stuck driver Open/Stop cannot block the settings UI or retries.
    internal sealed partial class WorkerCameraCapture : ICameraCapture, ICameraFrameClock
    {
        private readonly NamedPipeServerStream pipe;
        private readonly EventWaitHandle stop;
        private readonly object frameSync = new object();
        private Process process;
        private volatile bool cancelled;
        private bool disposed;
        private readonly int readTimeout;
        private byte[] latestPixels;
        private long latestTimestamp, latestReceivedTicks;
        private bool frameAvailable;
        private Exception receiveFailure;
        public int Width { get; private set; }
        public int Height { get; private set; }
        public long FrameReceivedTicks { get; private set; }

        internal WorkerCameraCapture(CameraDevice device)
        {
            readTimeout = 7000;
            string name = "LightgunBridge.Camera." + Guid.NewGuid().ToString("N");
            pipe = new NamedPipeServerStream(name, PipeDirection.In, 1, PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
            stop = new EventWaitHandle(false, EventResetMode.ManualReset, name + ".Stop");
            try
            {
                string encoded = Convert.ToBase64String(Encoding.UTF8.GetBytes(device.Path));
                ProcessStartInfo start = new ProcessStartInfo(Process.GetCurrentProcess().MainModule.FileName,
                    "camera-worker " + name + " " + encoded + " " + Process.GetCurrentProcess().Id);
                start.UseShellExecute = false; start.CreateNoWindow = true; start.WindowStyle = ProcessWindowStyle.Hidden;
                process = Process.Start(start);
                LocalDiagnostics.Write("camera-worker", "start pid=" + process.Id);
                Task pending = pipe.WaitForConnectionAsync();
                if (!pending.Wait(10000)) throw Timeout();
                byte[] header = ReadExactly(16, 12000);
                if (BitConverter.ToInt32(header, 0) != CameraWorker.Magic) throw new IOException("Invalid response from the camera capture process.");
                CameraNative.Check(BitConverter.ToInt32(header, 4));
                Width = BitConverter.ToInt32(header, 8); Height = BitConverter.ToInt32(header, 12);
                if (Width <= 0 || Height <= 0 || Width > 1280 || Height > 720) throw new IOException("Invalid camera capture size.");
                latestPixels = new byte[Width * Height * 4];
                new Thread(ReceiveFrames) { IsBackground = true, Name = "LightgunBridge.CameraReceiver" }.Start();
            }
            catch { Dispose(); throw; }
        }

        private static CameraFailure Timeout() { return new CameraFailure(unchecked((int)0x800705b4)); }

        private byte[] ReadExactly(int count, int timeout)
        {
            byte[] value = new byte[count];
            ReadInto(value, timeout);
            return value;
        }

        private void ReadInto(byte[] value, int timeout)
        {
            int offset = 0;
            try
            {
                while (offset < value.Length)
                {
                    if (cancelled) throw new OperationCanceledException();
                    Task<int> pending = pipe.ReadAsync(value, offset, value.Length - offset);
                    if (!pending.Wait(timeout)) throw Timeout();
                    int read = pending.GetAwaiter().GetResult();
                    if (read == 0) throw Timeout();
                    offset += read;
                }
            }
            catch (IOException) { if (cancelled) throw new OperationCanceledException(); throw new CameraFailure(unchecked((int)0x8007048f)); }
            catch (AggregateException) { if (cancelled) throw new OperationCanceledException(); throw new CameraFailure(unchecked((int)0x8007048f)); }
        }

        public void Read(byte[] pixels, out long timestamp)
        {
            if (pixels.Length != Width * Height * 4) throw new ArgumentException("The camera buffer size does not match.");
            lock (frameSync)
            {
                while (!frameAvailable && receiveFailure == null && !cancelled) Monitor.Wait(frameSync);
                if (cancelled) throw new OperationCanceledException();
                if (receiveFailure != null) ExceptionDispatchInfo.Throw(receiveFailure);
                Buffer.BlockCopy(latestPixels, 0, pixels, 0, pixels.Length);
                timestamp = latestTimestamp;
                FrameReceivedTicks = latestReceivedTicks;
                frameAvailable = false;
            }
        }

        // Drain the worker independently of border detection so a slow search cannot queue old frames in the pipe.
        private void ReceiveFrames()
        {
            try
            {
                byte[] header = new byte[24];
                byte[] incoming = new byte[Width * Height * 4];
                while (!cancelled)
                {
                    ReadInto(header, readTimeout);
                    if (BitConverter.ToInt32(header, 0) != incoming.Length) throw new IOException("Invalid camera frame length.");
                    CameraNative.Check(BitConverter.ToInt32(header, 4));
                    ReadInto(incoming, 3000);
                    lock (frameSync)
                    {
                        if (cancelled) return;
                        (latestPixels, incoming) = (incoming, latestPixels);
                        latestTimestamp = BitConverter.ToInt64(header, 8);
                        latestReceivedTicks = BitConverter.ToInt64(header, 16);
                        frameAvailable = true;
                        Monitor.Pulse(frameSync);
                    }
                }
            }
            catch (Exception error)
            {
                lock (frameSync) { receiveFailure = error; Monitor.Pulse(frameSync); }
            }
        }

        public bool SetExposure(int value) { return value == -7; }
        public void Cancel()
        {
            lock (frameSync) { cancelled = true; Monitor.PulseAll(frameSync); }
            try { stop.Set(); } catch (ObjectDisposedException) { }
            try { pipe.Dispose(); } catch (IOException) { }
        }

        public void Dispose()
        {
            if (disposed) return;
            disposed = true; Cancel();
            if (process != null)
            {
                try
                {
                    if (!process.WaitForExit(750))
                    {
                        LocalDiagnostics.Write("camera-worker", "stop timeout; terminating own worker pid=" + process.Id);
                        process.Kill(); process.WaitForExit(750);
                    }
                }
                catch (InvalidOperationException) { }
                finally { process.Dispose(); process = null; }
            }
            stop.Dispose();
        }
    }

    internal static partial class CameraWorker
    {
        internal const int Magic = 0x32434c42;

        internal static int Run(string name, string encoded, string parentId)
        {
            if (!name.StartsWith("LightgunBridge.Camera.", StringComparison.Ordinal)) return 2;
            // Release camera ownership if the parent application exits unexpectedly.
            Process parent;
            try { parent = Process.GetProcessById(int.Parse(parentId)); }
            catch (ArgumentException) { return 2; }
            Thread lifetime = new Thread(() => {
                try { parent.WaitForExit(); } catch (InvalidOperationException) { }
                Process.GetCurrentProcess().Kill();
            });
            lifetime.IsBackground = true; lifetime.Start();
            return Task.Run(() => Capture(name, encoded)).GetAwaiter().GetResult();
        }

        private static int Capture(string name, string encoded)
        {
            using (NamedPipeClientStream pipe = new NamedPipeClientStream(".", name, PipeDirection.Out))
            using (EventWaitHandle stop = EventWaitHandle.OpenExisting(name + ".Stop"))
            {
                pipe.Connect(5000);
                BinaryWriter output = new BinaryWriter(pipe);
                CameraCapture camera = null;
                try
                {
                    string path = Encoding.UTF8.GetString(Convert.FromBase64String(encoded));
                    CameraDevice selected = new CameraDevice();
                    foreach (CameraDevice candidate in SindenDevices.Cameras())
                        if (candidate.Path == path) selected = candidate;
                    if (!selected.IsSinden) throw new CameraFailure(unchecked((int)0x80070490));
                    camera = new CameraCapture(selected);
                    camera.SetExposure(-7);
                    output.Write(Magic); output.Write(0); output.Write(camera.Width); output.Write(camera.Height); output.Flush();
                    byte[] pixels = new byte[camera.Width * camera.Height * 4];
                    while (!stop.WaitOne(0))
                    {
                        long timestamp;
                        camera.Read(pixels, out timestamp);
                        output.Write(pixels.Length); output.Write(0); output.Write(timestamp); output.Write(camera.FrameReceivedTicks);
                        output.Write(pixels); output.Flush();
                    }
                    return 0;
                }
                catch (CameraFailure error)
                {
                    try
                    {
                        if (camera == null) { output.Write(Magic); output.Write(error.NativeCode); output.Write(0); output.Write(0); }
                        else { output.Write(camera.Width * camera.Height * 4); output.Write(error.NativeCode); output.Write(0L); output.Write(0L); }
                        output.Flush();
                    }
                    catch (IOException) { }
                    return 1;
                }
                catch (IOException) { return 1; }
                finally { if (camera != null) camera.Dispose(); }
            }
        }
    }
}
