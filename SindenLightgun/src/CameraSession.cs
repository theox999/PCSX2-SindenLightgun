using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Threading;

namespace SindenLightgun
{
    internal sealed class CameraSnapshot
    {
        internal Bitmap Image;
        internal BorderObservation Border;
        internal int Width, Height;
        internal int TrackingFrames;
        internal bool TrackingConfirmed;
        internal bool CalibrationTarget;
        internal long Generation;
        internal double Fps;
        internal DateTime Received;
        internal long ReceivedTicks;
        internal long ProcessedTicks;
        internal string Error;
        internal string Status;
        internal bool Reconnecting;
        internal GameBorderHint GameBorder;
        internal string TrackingReason;
        internal bool IsFresh(int milliseconds)
        {
            long now = Stopwatch.GetTimestamp();
            return ReceivedTicks > 0 && now >= ReceivedTicks && (now - ReceivedTicks) * 1000.0 / Stopwatch.Frequency < milliseconds;
        }
    }

    // Initial acquisition needs three frames. After that, a current plane verified
    // by independently coded sides can reacquire immediately, without stale aim.
    internal sealed class TrackingConfirmation
    {
        internal static readonly long ReacquisitionGap = Stopwatch.Frequency * 80 / 1000;
        private long lastSeen, lastObservation;
        private bool confirmed, established;
        internal int Consecutive { get; private set; }
        internal bool Ready { get; private set; }
        internal void Reset()
        { lastSeen = lastObservation = 0; confirmed = established = Ready = false; Consecutive = 0; }
        internal void Observe(bool visible, long ticks, bool verifiedPattern = false)
        {
            if (ticks <= 0 || (lastObservation != 0 && ticks <= lastObservation)) { Reset(); return; }
            lastObservation = ticks;
            if (lastSeen != 0 && ticks - lastSeen > ReacquisitionGap)
            { confirmed = false; Consecutive = 0; }
            Consecutive = visible ? Math.Min(1000, Consecutive + 1) : 0;
            if (visible)
            {
                lastSeen = ticks;
                if (Consecutive >= 3) confirmed = established = true;
                else if (established && verifiedPattern) confirmed = true;
            }
            Ready = visible && confirmed;
        }
    }

    internal sealed partial class CameraSession
    {
        private readonly object sync = new object();
        private Thread worker;
        private ICameraCapture active;
        private readonly Func<CameraDevice, ICameraCapture> openCamera;
        private readonly int retryBaseMilliseconds;
        private readonly ManualResetEventSlim stopSignal = new ManualResetEventSlim(false);
        private volatile bool stopping;
        private byte[] published;
        private CameraSnapshot latest = new CameraSnapshot();
        private readonly CameraSnapshot[] history = new CameraSnapshot[32];
        private int historyIndex;
        private long generation;
        private volatile ReferenceLandmark referenceLandmark;
        private volatile GameBorderHint gameBorder;
        internal event Action FrameAvailable;

        private void NotifyFrame()
        {
            Action available = FrameAvailable;
            if (available != null) available();
        }

        internal void SetGameBorder(GameBorderHint hint) { gameBorder = hint; }
        internal GameBorderHint CurrentGameBorder { get { return gameBorder; } }
        internal ReferenceLandmark CurrentReferenceLandmark { get { return referenceLandmark; } }

        internal void SetReferenceLandmark(ReferenceLandmark reference)
        {
            referenceLandmark = reference;
            LocalDiagnostics.Write("reference-mode", reference == null ? "disabled" :
                "enabled u=" + reference.Position.X + " v=" + reference.Position.Y + " screen=" + reference.Screen.Width + "x" + reference.Screen.Height);
        }

        internal CameraSession() : this(device => new WorkerCameraCapture(device), 1500) { }
        internal CameraSession(Func<CameraDevice, ICameraCapture> openCamera, int retryBaseMilliseconds)
        {
            this.openCamera = openCamera;
            this.retryBaseMilliseconds = retryBaseMilliseconds;
        }

        internal void Start(CameraDevice device)
        {
            if (worker != null && worker.IsAlive) throw new InvalidOperationException("Camera capture is already running.");
            stopping = false;
            stopSignal.Reset();
            lock (sync) { published = null; latest = new CameraSnapshot { Status = "Opening the camera…" }; Array.Clear(history, 0, history.Length); historyIndex = 0; }
            worker = new Thread(() => Capture(device));
            worker.IsBackground = true;
            worker.SetApartmentState(ApartmentState.MTA);
            worker.Start();
        }

        private void Capture(CameraDevice device)
        {
            int failures = 0;
            while (!stopping)
            {
                ICameraCapture camera = null;
                Exception failure = null;
                try
                {
                    LocalDiagnostics.Write("camera", "open");
                    camera = openCamera(device);
                    lock (sync) active = camera;
                    camera.SetExposure(-7);
                    lock (sync) latest.Status = "Waiting for camera frames…";
                    byte[] reading = new byte[camera.Width * camera.Height * 4];
                    lock (sync) published = new byte[reading.Length];
                    BorderTracking tracker = new BorderTracking();
                    GameBorderHint activeGame = null;
                    Stopwatch clock = Stopwatch.StartNew();
                    int frames = 0;
                    int calibrationFrames = 0;
                    TrackingConfirmation confirmation = new TrackingConfirmation();
                    TrackingFrameTrace trackingTrace = new TrackingFrameTrace();
                    while (!stopping)
                    {
                        long timestamp;
                        camera.Read(reading, out timestamp);
                        long arrived = Stopwatch.GetTimestamp();
                        ICameraFrameClock frameClock = camera as ICameraFrameClock;
                        long receivedTicks = frameClock == null ? arrived : frameClock.FrameReceivedTicks;
                        if (receivedTicks <= 0 || receivedTicks > arrived) throw new System.IO.InvalidDataException("Invalid camera frame arrival timestamp.");
                        GameBorderHint hint = gameBorder;
                        if (!ReferenceEquals(activeGame, hint)) { activeGame = hint; tracker = new BorderTracking(); confirmation.Reset(); calibrationFrames = 0; }
                        BorderObservation observation = tracker.Detect(reading, camera.Width, camera.Height, receivedTicks, referenceLandmark, hint);
                        trackingTrace.Observe(reading, camera.Width, camera.Height, receivedTicks, observation, hint, tracker.Reason, tracker.WhitePieceState);
                        confirmation.Observe(observation != null, receivedTicks, observation != null && observation.VerifiedPattern);
                        GameDisplay calibration = hint?.CalibrationDisplay;
                        if (calibration != null && confirmation.Ready && !observation.Partial &&
                            GameCalibrationTarget.IsPresent(reading, camera.Width, camera.Height, observation, calibration))
                            calibrationFrames = Math.Min(3, calibrationFrames + 1);
                        else
                            calibrationFrames = 0;
                        frames++;
                        lock (sync)
                        {
                            byte[] previous = published; published = reading; reading = previous;
                            latest = new CameraSnapshot {
                                Border = observation, Width = camera.Width, Height = camera.Height,
                                TrackingFrames = confirmation.Consecutive, TrackingConfirmed = confirmation.Ready,
                                CalibrationTarget = calibrationFrames >= 3,
                                Generation = ++generation, Fps = frames / Math.Max(0.001, clock.Elapsed.TotalSeconds), Received = DateTime.UtcNow,
                                ReceivedTicks = receivedTicks, ProcessedTicks = Stopwatch.GetTimestamp(), Status = "Capturing camera frames", TrackingReason = tracker.Reason, GameBorder = hint
                            };
                            history[historyIndex] = latest;
                            historyIndex = (historyIndex + 1) % history.Length;
                        }
                        NotifyFrame();
                        failures = 0;
                    }
                }
                catch (Exception error)
                {
                    failure = error;
                    if (!stopping) PublishFailure(error, 0);
                }
                finally
                {
                    lock (sync) active = null;
                    if (camera != null)
                        try { camera.Dispose(); }
                        catch (Exception error) { if (failure == null) failure = error; }
                }
                if (stopping) return;
                CameraFailure cameraFailure = failure as CameraFailure;
                if (cameraFailure == null || !cameraFailure.Retryable)
                {
                    PublishFailure(failure ?? new InvalidOperationException("Camera capture has stopped."), 0);
                    return;
                }
                int delay = Math.Min(10000, retryBaseMilliseconds * (1 << Math.Min(failures++, 3)));
                PublishFailure(cameraFailure, delay);
                if (stopSignal.Wait(delay)) return;
            }
        }

        private void PublishFailure(Exception error, int delay)
        {
            CameraFailure native = error as CameraFailure;
            bool retrying = native != null && native.Retryable;
            string status = retrying ? (native.PermissionDenied ? "Waiting for camera access permission. Reconnection will start automatically after access is granted." :
                "Reconnecting to the camera. Check any permission prompts.") : error.Message;
            if (delay > 0) status += " (retrying in " + (delay / 1000.0).ToString("0.#") + " seconds)";
            LocalDiagnostics.Write("camera", error.Message + " retry=" + delay);
            lock (sync)
            {
                Array.Clear(history, 0, history.Length);
                published = null;
                latest = new CameraSnapshot { Generation = ++generation, Reconnecting = retrying,
                    Status = status, Error = retrying ? null : error.Message };
            }
            NotifyFrame();
        }

        internal CameraSnapshot Snapshot(bool includeImage)
        {
            lock (sync)
            {
                return new CameraSnapshot {
                    Image = includeImage && published != null && latest.Width > 0 ? CameraImage.ToBitmap(published, latest.Width, latest.Height) : null,
                    Border = latest.Border, Width = latest.Width, Height = latest.Height, Fps = latest.Fps,
                    TrackingFrames = latest.TrackingFrames,
                    TrackingConfirmed = latest.TrackingConfirmed,
                    Generation = latest.Generation, Received = latest.Received, ReceivedTicks = latest.ReceivedTicks, Error = latest.Error, Status = latest.Status,
                    ProcessedTicks = latest.ProcessedTicks,
                    Reconnecting = latest.Reconnecting, TrackingReason = latest.TrackingReason, GameBorder = latest.GameBorder
                };
            }
        }

        internal CameraSnapshot FrameAt(long ticks)
        {
            lock (sync)
            {
                CameraSnapshot result = null;
                foreach (CameraSnapshot sample in history)
                    if (sample != null && sample.ReceivedTicks <= ticks && (result == null || sample.ReceivedTicks > result.ReceivedTicks))
                        result = sample;
                return result;
            }
        }

        internal CameraSnapshot[] FramesSince(long afterGeneration, long throughGeneration)
        {
            lock (sync)
            {
                List<CameraSnapshot> frames = new List<CameraSnapshot>();
                foreach (CameraSnapshot sample in history)
                    if (sample != null && sample.Generation > afterGeneration && sample.Generation <= throughGeneration) frames.Add(sample);
                frames.Sort((a, b) => a.Generation.CompareTo(b.Generation));
                return frames.ToArray();
            }
        }

        internal void RequestStop()
        {
            stopping = true;
            stopSignal.Set();
            ICameraCapture camera;
            lock (sync) camera = active;
            if (camera != null) camera.Cancel();
        }

        internal bool Stop()
        {
            RequestStop();
            return worker == null || worker.Join(2000);
        }
    }
}
