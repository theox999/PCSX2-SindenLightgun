using System;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    // Share border recognition, calibration, smoothing, freshness, and game-area mapping between gameplay and preview.
    internal sealed class GameAimProcessing
    {
        private readonly record struct TimedAim(long Ticks, AimReading Reading, bool Tracked);
        private readonly AimTracking tracking = new AimTracking();
        private readonly TimedAim[] history = new TimedAim[32];
        private int historyIndex;
        private GameDisplay display;
        private CameraSnapshot current;
        private AimOffset offset = AimOffset.Center;
        internal GameBorderHint Hint { get; private set; }
        internal AimReading Latest { get { return tracking.Latest; } }

        internal bool Configure(GameDisplay surface, CameraOptics optics, Action<PlaneGeometry.Camera, double> calibrated = null, bool findCalibrationTarget = false)
        {
            display = surface ?? throw new ArgumentNullException("surface");
            if (Hint != null && Hint.Same(surface) && ReferenceEquals(Hint.Optics, optics))
            {
                Hint.CalibrationDisplay = findCalibrationTarget ? surface : null;
                return false;
            }
            Hint = surface.Hint(optics, calibrated);
            Hint.Offset = offset;
            Hint.CalibrationDisplay = findCalibrationTarget ? surface : null;
            ClearAim(); current = null; return true;
        }

        internal void Reset() { Hint = null; display = null; current = null; ClearAim(); }

        private void ClearAim()
        {
            tracking.Reset();
            Array.Clear(history);
            historyIndex = 0;
        }

        internal void Update(CameraSession session, CameraSnapshot snapshot)
        {
            foreach (CameraSnapshot sample in session.FramesSince(tracking.Generation, snapshot.Generation)) Observe(sample);
            current = snapshot;
        }

        internal void Observe(CameraSnapshot sample)
        {
            current = sample;
            if (sample == null || Hint == null || !ReferenceEquals(sample.GameBorder, Hint) || sample.Generation <= tracking.Generation) return;
            tracking.Update(sample, new Size((int)display.Width, (int)display.Height), offset);
            history[historyIndex] = new TimedAim(sample.ReceivedTicks, tracking.Latest, IsTracked(sample.ReceivedTicks));
            historyIndex = (historyIndex + 1) % history.Length;
        }

        internal void SetOffset(AimOffset value, CameraSnapshot frame = null)
        {
            if (offset == value) return;
            offset = value;
            if (Hint != null) Hint.Offset = value;
            ClearAim();
            if (frame != null) Observe(frame);
        }

        internal bool TryRegister(CameraSnapshot frame, long triggerTicks, out AimOffset registered, out PointF position)
        {
            registered = null;
            position = PointF.Empty;
            if (display == null || frame?.Border == null || frame.Border.Partial || !frame.TrackingConfirmed ||
                !ReferenceEquals(frame.GameBorder, Hint) || frame.Width <= 0 || frame.Height <= 0 ||
                frame.ReceivedTicks <= 0 || frame.ReceivedTicks > triggerTicks || triggerTicks - frame.ReceivedTicks > Stopwatch.Frequency / 10)
                return false;

            var target = new PointF((display.Left + display.Right) * .5f, (display.Top + display.Bottom) * .5f);
            registered = AimOffset.FromTarget(frame, target);
            return registered != null && display.Map(ScreenCoordinates.Aim(frame, registered), out position) &&
                Math.Abs(position.X - .5f) <= .005f && Math.Abs(position.Y - .5f) <= .005f;
        }

        internal bool IsTracked(long now)
        {
            return current != null && Hint != null && ReferenceEquals(current.GameBorder, Hint) &&
                current.Border != null && current.TrackingConfirmed && !current.Reconnecting && current.Error == null &&
                current.ReceivedTicks > 0 && current.ReceivedTicks <= now &&
                (now - current.ReceivedTicks) * 1000.0 / Stopwatch.Frequency < 150;
        }

        internal static bool TryFramePosition(AimReading reading, bool tracked, long now, out PointF position)
        {
            position = reading == null ? new PointF(.5f, .5f) : reading.Position;
            return IsFresh(reading, tracked, now) &&
                position.X >= 0 && position.X <= 1 && position.Y >= 0 && position.Y <= 1;
        }

        private static bool IsFresh(AimReading reading, bool tracked, long now)
            => tracked && reading != null && reading.Ticks <= now &&
                (now - reading.Ticks) * 1000.0 / Stopwatch.Frequency <= 100;

        internal bool TryPosition(long now, out PointF position)
            => TryMappedPosition(Latest, IsTracked(now), now, out position);

        internal bool TryShotPosition(long triggerTicks, out PointF position)
        {
            if (current != null && !current.Reconnecting && current.Error == null)
            {
                for (int i = 0; i < history.Length; i++)
                {
                    TimedAim sample = history[(historyIndex - i - 1 + history.Length) % history.Length];
                    if (sample.Ticks <= 0) break;
                    if (sample.Ticks <= triggerTicks)
                        return TryMappedPosition(sample.Reading, sample.Tracked, triggerTicks, out position);
                }
            }
            position = new PointF(.5f, .5f);
            return false;
        }

        private bool TryMappedPosition(AimReading reading, bool tracked, long ticks, out PointF position)
        {
            position = new PointF(.5f, .5f);
            if (display == null || !IsFresh(reading, tracked, ticks)) return false;
            position = Map(reading);
            return position.X >= 0 && position.X <= 1 && position.Y >= 0 && position.Y <= 1;
        }

        internal PointF Map(AimReading reading)
        {
            PointF mapped;
            if (reading == null || display == null) return new PointF(float.NaN, float.NaN);
            display.Map(reading.Position, out mapped);
            return offset.CorrectEdges(mapped);
        }
    }
}
