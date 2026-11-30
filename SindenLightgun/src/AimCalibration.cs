using System;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    internal sealed class AimCalibration
    {
        private const int SampleCount = 3;
        private static readonly PointF[] targets = {
            new PointF(.5f, .5f), new PointF(.05f, .05f), new PointF(.95f, .05f),
            new PointF(.05f, .95f), new PointF(.95f, .95f)
        };
        internal static ReadOnlySpan<PointF> Targets => targets;
        private readonly PointF[] samples = new PointF[targets.Length];
        private AimOffset centre;
        private long stepStarted;
        internal int Step { get; private set; }
        internal string Rejection { get; private set; }
        internal bool Complete => Step == targets.Length;
        internal AimOffset Candidate { get; private set; }

        internal AimCalibration(long startedTicks) { stepStarted = startedTicks; }

        internal void Capture(CameraSession camera, GameDisplay display, GameBorderHint border, long triggerTicks)
        {
            if (Complete) return;
            Rejection = "insufficient-recent-border-samples";
            CameraSnapshot[] frames = ReadSamples(camera, border, triggerTicks);
            if (frames == null) return;

            PointF target = targets[Step];
            if (Step == 0)
            {
                var frameTarget = new PointF((display.Left + display.Right) * .5f, (display.Top + display.Bottom) * .5f);
                AimOffset a = AimOffset.FromTarget(frames[0], frameTarget);
                AimOffset b = AimOffset.FromTarget(frames[1], frameTarget);
                AimOffset c = AimOffset.FromTarget(frames[2], frameTarget);
                if (a == null || b == null || c == null) { Rejection = "invalid-centre-offset"; return; }
                if (Span(a.X, b.X, c.X) > 80 || Span(a.Y, b.Y, c.Y) > 80) { Rejection = "aim-moved"; return; }
                Candidate = centre = new AimOffset((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3);
            }
            else
            {
                display.Map(ScreenCoordinates.Aim(frames[0], centre), out PointF a);
                display.Map(ScreenCoordinates.Aim(frames[1], centre), out PointF b);
                display.Map(ScreenCoordinates.Aim(frames[2], centre), out PointF c);
                if (!Near(a, target) || !Near(b, target) || !Near(c, target)) { Rejection = "outside-target"; return; }
                if (Span(a.X, b.X, c.X) > .008f || Span(a.Y, b.Y, c.Y) > .008f) { Rejection = "aim-moved"; return; }
                samples[Step] = new PointF((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3);
            }

            Rejection = null;
            stepStarted = triggerTicks;
            Step++;
            if (Complete)
                Candidate = centre with { EdgeCorrectionX = FitSide(1, 3), RightEdgeCorrectionX = FitSide(2, 4) };
        }

        private CameraSnapshot[] ReadSamples(CameraSession camera, GameBorderHint border, long triggerTicks)
        {
            CameraSnapshot latest = camera.FrameAt(triggerTicks);
            if (latest == null) return null;
            CameraSnapshot[] history = camera.FramesSince(0, latest.Generation);
            CameraSnapshot[] result = new CameraSnapshot[SampleCount];
            int count = 0;
            long window = Stopwatch.Frequency * 160 / 1000;
            long freshness = Stopwatch.Frequency / 10;
            int requiredEdges = Step == 0 ? 3 : 2;
            for (int i = history.Length - 1; i >= 0; i--)
            {
                CameraSnapshot frame = history[i];
                long age = triggerTicks - frame.ReceivedTicks;
                // Stay on the current target and tolerate brief recognition losses while the gun is held steady.
                if (frame.ReceivedTicks <= stepStarted || age > window || (count == 0 && age > freshness) ||
                    !ReferenceEquals(frame.GameBorder, border)) break;
                if (age < 0 || !frame.TrackingConfirmed || frame.Width <= 0 || frame.Height <= 0 || frame.Border == null)
                    continue;
                if (frame.Border.Partial && (!frame.Border.VerifiedPattern || frame.Border.CodedEdges < requiredEdges ||
                    (Step == 0 && frame.Border.TwoEdgeAssisted)))
                    continue;
                result[count++] = frame;
                if (count == result.Length) return result;
            }
            return null;
        }

        private static float Span(float a, float b, float c)
            => Math.Max(a, Math.Max(b, c)) - Math.Min(a, Math.Min(b, c));

        private static bool Near(PointF point, PointF target)
            => Math.Abs(point.X - target.X) <= .07f && Math.Abs(point.Y - target.Y) <= .07f;

        private int FitSide(int upper, int lower)
        {
            float a = targets[upper].X - samples[upper].X, b = targets[lower].X - samples[lower].X;
            // One horizontal correction applies at all heights. Suppress it
            // when the upper and lower measurements disagree.
            if (a * b <= 0 || Math.Abs(a - b) > .006f) return 0;
            float wa = AimOffset.EdgeWeight(samples[upper].X), wb = AimOffset.EdgeWeight(samples[lower].X);
            return AimOffset.EdgeUnits((wa * a + wb * b) / (wa * wa + wb * wb));
        }
    }
}
