using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Threading;
using System.Threading.Tasks;

namespace SindenLightgun
{
    internal sealed class CameraCheckSnapshot
    {
        internal CameraSnapshot Frame;
        internal bool Tracked, OnScreen, ShotAccepted;
        internal PointF Position, Shot;
        internal long ShotTicks;
        internal int Shots, AcceptedShots;
        internal int CalibrationStep;
        internal bool CalibrationRejected, CalibrationComplete;
    }

    // Share the game's camera/input notification path so preview repaint timing cannot delay aim or shots.
    internal sealed class CameraCheckSession : IDisposable
    {
        private readonly object sync = new object();
        private readonly CameraSession camera;
        private readonly GunInput input;
        private readonly AimProfile profile;
        private readonly GameDisplay display;
        private readonly GameAimProcessing processing;
        private readonly InputUpdateQueue updates;
        private readonly GameBorderHint previousBorder;
        private readonly ReferenceLandmark previousReference;
        private readonly long opened = Stopwatch.GetTimestamp();
        private CameraSnapshot frame;
        private AimReading lastReading;
        private bool triggerHeld, disposed, shotAccepted;
        private int shots, acceptedShots;
        private long shotTicks;
        private PointF shot;
        private AimCalibration calibration;
        private int failureTraces;
        private readonly bool traceShots = Environment.GetEnvironmentVariable("LIGHTGUN_TRACE_TRACKING") == "1";

        internal CameraCheckSession(CameraSession camera, GunInput input, AimProfile profile, GameDisplay display, CameraOptics optics = null)
        {
            this.camera = camera; this.input = input;
            this.profile = profile; this.display = display;
            processing = new GameAimProcessing();
            processing.SetOffset(profile.Offset);
            processing.Configure(display, optics ?? CameraOptics.Load(profile));
            previousBorder = camera.CurrentGameBorder; previousReference = camera.CurrentReferenceLandmark;
            GunButtons held = input.Latest; triggerHeld = held != null && held.Trigger;
            camera.SetReferenceLandmark(null); camera.SetGameBorder(processing.Hint);
            updates = new InputUpdateQueue(Update);
            camera.FrameAvailable += updates.Request; input.Changed += updates.Request; updates.Request();
        }

        internal void BeginCalibration()
        {
            lock (sync)
            {
                calibration = new AimCalibration();
                processing.SetOffset(profile.Offset);
                lastReading = null;
            }
        }

        internal async Task<bool> SaveCalibrationAsync()
        {
            AimCalibration current;
            lock (sync) current = calibration;
            if (current?.Complete != true || !await profile.SaveCalibrationAsync(current.Candidate)) return false;
            lock (sync) if (calibration == current) calibration = null;
            return true;
        }

        private void Update()
        {
            lock (sync)
            {
                if (disposed) return;
                frame = camera.Snapshot(false); processing.Update(camera, frame);
                if (processing.Latest != null) lastReading = processing.Latest;
                GunButtons buttons;
                while (input.TryTake(out buttons))
                {
                    if (buttons.ReceivedTicks < opened) continue;
                    if (buttons.Trigger && !triggerHeld)
                    {
                        long now = Stopwatch.GetTimestamp(); shots++; shotTicks = buttons.ReceivedTicks;
                        PointF position;
                        shotAccepted = input.Ready && processing.TryPosition(now, out position);
                        shot = processing.Map(processing.Latest);
                        if (shotAccepted) acceptedShots++;
                        if (calibration != null && !calibration.Complete && input.Ready)
                        {
                            int step = calibration.Step;
                            calibration.Capture(camera, display, processing.Hint, buttons.ReceivedTicks);
                            if (calibration.Step != step && (step == 0 || calibration.Complete))
                            {
                                processing.SetOffset(calibration.Candidate);
                                lastReading = null;
                            }
                        }
                        string mode = frame.Border == null ? "lost" : frame.Border.WhiteSegments ? "white-piece-" + frame.Border.CodedEdges + "-edge" : frame.Border.CodedEdges > 0 ? "coded-" + frame.Border.CodedEdges + "-edge" : frame.Border.TwoEdgeAssisted ? "two-edge" : frame.Border.Partial ? "three-edge" : "full";
                        string result=shotAccepted?"on-screen":!input.Ready?"device-not-ready":
                            processing.Latest==null || !processing.IsTracked(now)?"tracking-unavailable":
                            processing.Latest.Ticks>now || (now-processing.Latest.Ticks)*1000.0/Stopwatch.Frequency>100?"stale-reading":"outside-screen";
                        string details="accepted=" + shotAccepted + " position=" + shot + " mode=" + mode +
                            " result="+result+" triggerTicks="+buttons.ReceivedTicks+" cameraTicks="+frame.ReceivedTicks+
                            " generation="+frame.Generation+" trackingConfirmed="+frame.TrackingConfirmed+" trackingFrames="+frame.TrackingFrames+
                            " verifiedPattern="+(frame.Border!=null && frame.Border.VerifiedPattern)+" reason="+frame.TrackingReason;
                        LocalDiagnostics.Write("camera-check-shot",details);
                        if(!shotAccepted && traceShots && failureTraces<16)TraceFailure(frame,details);
                    }
                    triggerHeld = buttons.Trigger;
                }
            }
        }

        private void TraceFailure(CameraSnapshot used,string details)
        {
            int number=++failureTraces;
            CameraSnapshot captured=camera.Snapshot(true);
            // A camera frame can arrive between processing and this diagnostic copy.
            // Label that explicitly instead of treating a later picture as the shot.
            details+="\r\nimageGeneration="+captured.Generation+" exactUsedFrame="+(captured.Generation==used.Generation);
            string name="camera-check-shot-"+DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fff",CultureInfo.InvariantCulture)+"-"+number;
            ThreadPool.QueueUserWorkItem(_=>{
                try
                {
                    string directory=Path.Combine(AppDomain.CurrentDomain.BaseDirectory,"data","diagnostics");
                    Directory.CreateDirectory(directory);string path=Path.Combine(directory,name);
                    if(captured.Image!=null)captured.Image.Save(path+".png",ImageFormat.Png);
                    File.WriteAllText(path+".txt",details);
                }
                catch(IOException error){LocalDiagnostics.Write("camera-check-diagnostic",error.Message);}
                catch(UnauthorizedAccessException error){LocalDiagnostics.Write("camera-check-diagnostic",error.Message);}
                catch(System.Runtime.InteropServices.ExternalException error){LocalDiagnostics.Write("camera-check-diagnostic",error.Message);}
                finally{if(captured.Image!=null)captured.Image.Dispose();}
            });
        }

        internal CameraCheckSnapshot Read()
        {
            lock (sync)
            {
                long now = Stopwatch.GetTimestamp(); PointF ignored;
                return new CameraCheckSnapshot { Frame = frame, Tracked = input.Ready && processing.IsTracked(now),
                    OnScreen = input.Ready && processing.TryPosition(now, out ignored), Position = processing.Map(processing.Latest ?? lastReading),
                    Shots = shots, AcceptedShots = acceptedShots, Shot = shot, ShotTicks = shotTicks, ShotAccepted = shotAccepted,
                    CalibrationStep = calibration?.Step ?? -1, CalibrationRejected = calibration?.Rejected == true,
                    CalibrationComplete = calibration?.Complete == true };
            }
        }

        public void Dispose()
        {
            lock (sync) { if (disposed) return; disposed = true; }
            camera.FrameAvailable -= updates.Request; input.Changed -= updates.Request; updates.Dispose();
            if (ReferenceEquals(camera.CurrentGameBorder, processing.Hint)) camera.SetGameBorder(previousBorder);
            camera.SetReferenceLandmark(previousReference);
        }
    }
}
