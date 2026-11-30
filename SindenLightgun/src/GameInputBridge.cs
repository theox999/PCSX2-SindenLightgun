using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Text;
using System.Threading;

namespace SindenLightgun
{
    // Own the bridge on the UI thread and publish physical input on a dedicated thread without editing game RAM.
    internal sealed class GameInputBridge : IDisposable
    {
        private readonly BridgePublisher publisher;
        private readonly GunInput input;
        private readonly object sync = new object();
        private readonly InputUpdateQueue updates;
        private uint processId;
        private readonly CameraSession session;
        private readonly AimProfile profile;
        private CameraOptics optics;
        private GameDisplayReader displayReader;
        private bool inputSuspended;
        private ButtonBindingState buttonState;
        private readonly GameAimProcessing gameAim;
        private bool triggerDown;
        private readonly AimLatencyTrace latencyTrace = AimLatencyTrace.Create();
        private GameBorderHint borderHint;
        private AimReading aim;
        private bool tracked;
        private uint lastButtons = uint.MaxValue;
        private bool disposed;
        private bool? lastGameTracking;
        private long gameModeStarted, diagnosticTicks;
        private int diagnosticCount;
        private int shotDiagnosticCount;
        private long shotDiagnosticTicks;

        internal GameInputBridge(GunInput input, uint processId, CameraSession session, AimProfile profile, string mappingName)
        {
            // PCSX2 supplies the current assignments via SetBindings.
            buttonState = new ButtonBindingState(ButtonBindings.Defaults());
            publisher = new BridgePublisher(mappingName);
            this.input = input;
            this.session = session; this.profile = profile;
            gameAim = new GameAimProcessing();
            triggerDown = input.Latest?.Trigger == true;
            optics=CameraOptics.Load(profile);
            updates = new InputUpdateQueue(Publish, error => {
                lock (sync) { if (!disposed) publisher.Publish(false, false, .5f, .5f, 0); }
            });
            session.FrameAvailable += updates.Request;
            input.Changed += updates.Request;
            if (processId != 0) Attach(processId);
        }

        internal void Attach(uint target)
        {
            lock (sync)
            {
                if (target == 0) throw new ArgumentOutOfRangeException("target");
                ResetTarget(target);
                PublishLocked();
                LocalDiagnostics.Write("bridge", "connected to PCSX2 pid=" + processId);
            }
        }

        private void ResetTarget(uint target)
        {
            if (displayReader != null) displayReader.Dispose();
            processId = target;
            displayReader = target == 0 ? null : new GameDisplayReader(target);
            PointerHeartbeat.AllowGameProcess(target);
            session.SetGameBorder(null); borderHint = null; gameAim.Reset();
            aim = null; tracked = false; lastGameTracking = null; diagnosticCount = shotDiagnosticCount = 0; shotDiagnosticTicks = 0;
        }

        internal void SetBindings(ButtonBindings profile)
        { lock (sync) buttonState.Configure(profile, input.Latest); updates.Request(); }

        internal GameDisplay ReadDisplay()
        { lock (sync) return displayReader == null ? null : displayReader.Read(); }

        internal void SetInputSuspended(bool value)
        {
            lock (sync)
            {
                // A viewport/language update is not an input reset.
                if (inputSuspended == value) return;
                inputSuspended = value;
                if (!value) ClearButtonHistory();
                else buttonState.Reset(input.Latest);
                if (value)
                {
                    publisher.Publish(false, false, .5f, .5f, 0);
                    session.SetGameBorder(null); borderHint = null; gameAim.Reset(); aim = null; tracked = false;
                }
            }
            updates.Request();
        }

        private void ClearButtonHistory()
        {
            GunButtons ignored; while (input.TryTake(out ignored)) { }
            GunButtons state = input.Latest;
            buttonState.Reset(state);
            triggerDown = state?.Trigger == true;
        }

        private void Publish()
        {
            lock (sync) PublishLocked();
        }

        private void CameraCalibrated(PlaneGeometry.Camera geometry, double distortion)
        {
            CameraOptics model=CameraOptics.Create(profile,geometry,distortion);
            lock(sync){if(disposed || optics!=null)return;optics=model;}
            ThreadPool.QueueUserWorkItem(_=>{
                try {CameraOptics.Save(profile,model);LocalDiagnostics.Write("camera-optics","saved fx="+model.Fx+" fy="+model.Fy);}
                catch(Exception error){LocalDiagnostics.Write("camera-optics",error.Message);}
            });
        }

        private void PublishLocked()
        {
            if (disposed) return;
            if (inputSuspended) return;
            bool foreground = PointerHeartbeat.IsForeground(processId) &&
                (!PointerHeartbeat.HasGameViewport || PointerHeartbeat.IsGameForeground(processId));
            bool connected = input.Ready && foreground;
            GameDisplay display = displayReader == null ? null : displayReader.Read();
            bool gameSurface = display != null && PointerHeartbeat.IsGameForeground(processId);
            CameraSnapshot snapshot = null;
            if (gameSurface)
            {
                gameAim.SetOffset(profile.Offset);
                if (gameAim.Configure(display, optics, CameraCalibrated, !profile.HasOffset))
                { borderHint = gameAim.Hint; session.SetGameBorder(borderHint); gameModeStarted = Stopwatch.GetTimestamp(); lastGameTracking = null; }
                snapshot = session.Snapshot(false);
                gameAim.Update(session, snapshot);
                aim = gameAim.Latest;
                tracked = gameAim.IsTracked(Stopwatch.GetTimestamp());
            }
            else if (borderHint != null)
            { session.SetGameBorder(null); borderHint = null; gameAim.Reset(); aim = null; tracked = false; }
            GunButtons state = input.Latest;
            GunButtons registrationPress = null;
            GunButtons pending;
            while (input.TryTake(out pending))
            {
                state = pending;
                if (!profile.HasOffset && pending.Trigger && !triggerDown)
                    registrationPress = pending;
                triggerDown = pending.Trigger;
                if (connected && foreground) buttonState.Observe(pending);
                else buttonState.Reset(pending);
            }
            long now = Stopwatch.GetTimestamp();
            uint buttons = buttonState.Read(state, now, connected && foreground, out long fireTicks);
            PointF position = new PointF(.5f, .5f);
            bool valid = connected && (gameSurface ? gameAim.TryPosition(now, out position) :
                GameAimProcessing.TryFramePosition(aim, tracked, now, out position));
            if (!valid) position = new PointF(.5f, .5f);
            ShotAim? shot = null;
            if (gameSurface && connected && fireTicks > 0 && (buttons & ButtonActions.Fire) != 0)
            {
                bool shotTracked = gameAim.TryShotPosition(fireTicks, out PointF shotPosition);
                shot = new ShotAim(shotPosition, shotTracked);
            }
            if (registrationPress != null && (buttons & 1) != 0 && gameSurface && connected && input.ControlReady)
            {
                CameraSnapshot frame = session.FrameAt(registrationPress.ReceivedTicks);
                if (frame?.CalibrationTarget == true &&
                    gameAim.TryRegister(frame, registrationPress.ReceivedTicks, out AimOffset offset, out PointF corrected) &&
                    profile.Register(offset))
                {
                    gameAim.SetOffset(offset, frame);
                    position = corrected;
                    valid = true;
                    shot = new ShotAim(corrected, true);
                }
            }
            publisher.Publish(connected, valid, position.X, position.Y, buttons, shot);
            latencyTrace?.Record(snapshot, aim, display, position, valid, Stopwatch.GetTimestamp());
            if (LocalDiagnostics.TraceTracking && gameSurface && lastGameTracking != valid)
            {
                lastGameTracking = valid;
                LocalDiagnostics.Write("game-tracking", "tracked=" + valid + " frame=" + display.Width + "x" + display.Height +
                    " game=" + display.Left + "," + display.Top + "," + display.Right + "," + display.Bottom);
            }
            if (LocalDiagnostics.TraceTracking && gameSurface && !valid && now - gameModeStarted > Stopwatch.Frequency &&
                now - diagnosticTicks > Stopwatch.Frequency * 2 && diagnosticCount < 3)
            { diagnosticTicks = now; SaveGameDiagnostic(display); }
            if (buttons != lastButtons)
            {
                if (LocalDiagnostics.TraceShots && gameSurface && (buttons & 1) != 0 && (lastButtons & 1) == 0)
                {
                    bool saveShot = LocalDiagnostics.TraceShots && shotDiagnosticCount < 24 && now - shotDiagnosticTicks > Stopwatch.Frequency / 4;
                    CameraSnapshot shotFrame = session.Snapshot(saveShot);
                    string shotInfo = "tracked=" + valid + " position=" + position.X.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                        "," + position.Y.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                        " trackingFrames=" + shotFrame.TrackingFrames + " trackingConfirmed=" + shotFrame.TrackingConfirmed + " cameraGeneration=" + shotFrame.Generation +
                        " cameraAgeMs=" + AgeMilliseconds(now, shotFrame.ReceivedTicks) +
                        " aimAgeMs=" + AgeMilliseconds(now, aim == null ? 0 : aim.Ticks) +
                        " aimAfterTriggerMs=" + (aim == null || state == null || state.ReceivedTicks <= 0 ? "unknown" :
                            ((aim.Ticks - state.ReceivedTicks) * 1000.0 / Stopwatch.Frequency).ToString("F1", System.Globalization.CultureInfo.InvariantCulture)) +
                        " reason=" + shotFrame.TrackingReason;
                    LocalDiagnostics.Write("game-shot", shotInfo);
                    // Reserve diagnostics for up to 24 actual shots instead of exhausting them on dark startup frames.
                    if (saveShot)
                    {
                        shotDiagnosticTicks = now; shotDiagnosticCount++;
                        SaveGameDiagnostic(display, "game-shot-" + DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fff"), shotInfo, shotFrame);
                    }
                }
                lastButtons = buttons;
                if (LocalDiagnostics.TraceInput) LocalDiagnostics.Write("bridge-buttons", "buttons=" + buttons + " tracked=" + valid);
            }
        }

        private static string AgeMilliseconds(long now, long ticks)
        { return ticks <= 0 ? "unknown" : ((now - ticks) * 1000.0 / Stopwatch.Frequency).ToString("F1", System.Globalization.CultureInfo.InvariantCulture); }

        private void SaveGameDiagnostic(GameDisplay display, string name = null, string shotInfo = null, CameraSnapshot snapshot = null)
        {
            if (snapshot == null) snapshot = session.Snapshot(true);
            string fileName = name ?? "game-" + diagnosticCount++;
            // Do not make aim or trigger publication wait for PNG compression or file writes.
            ThreadPool.QueueUserWorkItem(_ => {
                try
                {
                    string directory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "data", "diagnostics");
                    Directory.CreateDirectory(directory);
                    string path = Path.Combine(directory, fileName);
                    if (snapshot.Image != null) snapshot.Image.Save(path + ".png", ImageFormat.Png);
                    StringBuilder text = new StringBuilder();
                    if (shotInfo != null) text.AppendLine(shotInfo);
                    text.AppendLine("reason=" + snapshot.TrackingReason);
                    text.AppendLine("camera=" + snapshot.Width + "x" + snapshot.Height + " trackingFrames=" + snapshot.TrackingFrames);
                    text.AppendLine("frame=" + display.Width + "x" + display.Height + " band=" + display.Band + " gap=" + display.Gap);
                    text.AppendLine("game=" + display.Left + "," + display.Top + "," + display.Right + "," + display.Bottom);
                    text.AppendLine("gameMode=" + (snapshot.GameBorder != null));
                    if (snapshot.Border != null)
                    {
                        text.AppendLine("aim=" + ScreenCoordinates.Aim(snapshot, profile.Offset));
                        text.AppendLine("lens=" + snapshot.Border.Distortion);
                        text.AppendLine("trackingMode=" + (snapshot.Border.TwoEdgeAssisted ? "two-edge" : snapshot.Border.Partial ? "three-edge" : "full"));
                        foreach (PointF corner in snapshot.Border.Corners) text.AppendLine("corner=" + corner);
                    }
                    File.WriteAllText(path + ".txt", text.ToString());
                }
                catch (IOException error) { LocalDiagnostics.Write("game-diagnostic", error.Message); }
                catch (UnauthorizedAccessException error) { LocalDiagnostics.Write("game-diagnostic", error.Message); }
                catch (System.Runtime.InteropServices.ExternalException error) { LocalDiagnostics.Write("game-diagnostic", error.Message); }
                finally { if (snapshot.Image != null) snapshot.Image.Dispose(); }
            });
        }

        public void Dispose()
        {
            lock (sync) { if (disposed) return; disposed = true; }
            session.FrameAvailable -= updates.Request;
            input.Changed -= updates.Request;
            // Join outside the state lock; release the mapping-owner mutex on its creating UI thread.
            updates.Dispose();
            latencyTrace?.Dispose();
            publisher.Dispose();
            if (displayReader != null) displayReader.Dispose(); session.SetGameBorder(null);
            PointerHeartbeat.AllowGameProcess(0);
            LocalDiagnostics.Write("bridge", "disconnected; all buttons released");
        }
    }
}
