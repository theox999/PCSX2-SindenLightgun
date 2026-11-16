using System;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    internal sealed class AimReading
    {
        internal PointF Position;
        internal PointF RawPosition, SmoothedPosition;
        internal long Ticks;
        internal bool Partial;
    }

    // Apply the 1 Euro Filter without position deadbands or extrapolation.
    internal sealed class AimTracking
    {
        private PointF raw, filtered, derivative;
        private long lastTicks;
        private long lastGeneration = -1;
        private readonly PointF[] recent = new PointF[3];
        private int recentCount, recentIndex;
        private readonly PointF[] motionPoints = new PointF[64];
        private readonly long[] motionTicks = new long[64];
        private int motionCount, motionIndex;
        internal long Generation { get { return lastGeneration; } }
        internal AimReading Latest { get; private set; }

        internal void Reset()
        {
            lastTicks = 0; lastGeneration = -1; Latest = null;
            recentCount = recentIndex = 0;
            motionCount = motionIndex = 0;
        }

        private static double Alpha(double cutoff, double seconds)
        { return 1.0 / (1.0 + 1.0 / (2 * Math.PI * cutoff * seconds)); }

        private static PointF Blend(PointF old, PointF value, double alpha)
        { return new PointF((float)(old.X + alpha * (value.X - old.X)), (float)(old.Y + alpha * (value.Y - old.Y))); }

        private static float Median(float a, float b, float c)
        { return Math.Max(Math.Min(a, b), Math.Min(Math.Max(a, b), c)); }

        // Fit a line to the last 0.5 seconds to separate sustained motion from residual noise.
        // Use the trend only to adjust smoothing strength, never as the aim position.
        private double MotionStrength(PointF position, long ticks, Size viewport)
        {
            motionPoints[motionIndex] = position; motionTicks[motionIndex] = ticks;
            motionIndex = (motionIndex + 1) % motionPoints.Length;
            motionCount = Math.Min(motionPoints.Length, motionCount + 1);
            double tSum = 0, tt = 0, xSum = 0, ySum = 0, tx = 0, ty = 0, total = 0;
            int count = 0;
            for (int i = 0; i < motionCount; i++)
            {
                double t = (motionTicks[i] - ticks) / (double)Stopwatch.Frequency;
                if (t < -.5 || t > 0) continue;
                double x = (motionPoints[i].X - position.X) * viewport.Width, y = (motionPoints[i].Y - position.Y) * viewport.Height;
                count++; tSum += t; tt += t * t; xSum += x; ySum += y; tx += t * x; ty += t * y; total += x * x + y * y;
            }
            if (count < 4) return 0;
            double spread = tt - tSum * tSum / count;
            if (spread <= 1e-12) return 0;
            tx -= tSum * xSum / count; ty -= tSum * ySum / count;
            total -= (xSum * xSum + ySum * ySum) / count;
            double trend = (tx * tx + ty * ty) / spread;
            double residual = Math.Max(0, total - trend);
            double strength = trend * (count - 2) / (residual + .01);
            return Math.Max(0, Math.Min(1, (strength - 3) / 9));
        }

        internal void Update(CameraSnapshot frame, Size viewport, AimOffset offset)
        {
            if (frame == null) { Latest = null; return; }
            if (frame.Generation <= lastGeneration) return;
            lastGeneration = frame.Generation;
            if (frame.Border == null) { Latest = null; return; }
            PointF position = ScreenCoordinates.Aim(frame, offset);
            Push(position, frame.ReceivedTicks, viewport, frame.Border.Partial);
        }

        internal void Push(PointF position, long ticks, Size viewport, bool partial)
        {
            if (float.IsNaN(position.X) || float.IsNaN(position.Y) || float.IsInfinity(position.X) || float.IsInfinity(position.Y))
            { Latest = null; return; }
            if (lastTicks != 0 && ticks <= lastTicks) return;
            double seconds = (ticks - lastTicks) / (double)Stopwatch.Frequency;
            PointF original = position;
            if (lastTicks == 0 || seconds > 0.12) { recentCount = recentIndex = 0; motionCount = motionIndex = 0; }
            double movement = MotionStrength(position, ticks, viewport);
            recent[recentIndex] = position; recentIndex = (recentIndex + 1) % recent.Length;
            recentCount = Math.Min(recent.Length, recentCount + 1);
            if (recentCount == 3)
            {
                double minX = position.X, maxX = position.X, minY = position.Y, maxY = position.Y;
                foreach (PointF p in recent) { minX = Math.Min(minX, p.X); maxX = Math.Max(maxX, p.X); minY = Math.Min(minY, p.Y); maxY = Math.Max(maxY, p.Y); }
                double spanX = (maxX - minX) * viewport.Width, spanY = (maxY - minY) * viewport.Height;
                PointF a = recent[recentIndex], b = recent[(recentIndex + 1) % 3], c = recent[(recentIndex + 2) % 3];
                double ax = (b.X - a.X) * viewport.Width, ay = (b.Y - a.Y) * viewport.Height;
                double bx = (c.X - b.X) * viewport.Width, by = (c.Y - b.Y) * viewport.Height;
                double first = ax * ax + ay * ay, second = bx * bx + by * by;
                // Avoid an extra median-filter frame for motion continuing in the same direction.
                // Confirm isolated jumps from rest and direction reversals with the next observation.
                bool continuous = movement >= .5 && ax * bx + ay * by >= 0.25 * Math.Sqrt(first * second) && first * 16 >= second;
                if (!continuous && spanX * spanX + spanY * spanY < 256)
                    position = new PointF(Median(recent[0].X, recent[1].X, recent[2].X), Median(recent[0].Y, recent[1].Y, recent[2].Y));
            }
            if (lastTicks == 0 || seconds > 0.12)
            {
                raw = filtered = position; derivative = new PointF();
            }
            else
            {
                PointF velocity = new PointF((float)((position.X - raw.X) / seconds), (float)((position.Y - raw.Y) / seconds));
                derivative = Blend(derivative, velocity, Alpha(1.0, seconds));
                double speed = Math.Sqrt(derivative.X * derivative.X + derivative.Y * derivative.Y);
                // Do not widen the bandwidth for stationary noise; follow sustained small movements faster.
                // Accelerate only strong motion components without reducing responsiveness at motion onset.
                double committed = movement * movement * movement * movement;
                double cutoff = Math.Max(.75 + 3.25 * movement + (20 + 100 * movement) * speed,
                    .75 + 9.25 * committed + (20 + 200 * committed) * speed);
                filtered = Blend(filtered, position, Alpha(cutoff, seconds));
                raw = position;
            }
            lastTicks = ticks;
            Latest = new AimReading { Position = filtered, RawPosition = original, SmoothedPosition = filtered, Ticks = ticks, Partial = partial };
        }

    }
}
