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

    // Smooth stationary aim and follow current camera samples during confirmed movement.
    internal sealed class AimTracking
    {
        private PointF raw, filtered, derivative;
        private long lastTicks;
        private long lastGeneration = -1;
        private readonly PointF[] recent = new PointF[4];
        private int recentCount, recentIndex;
        private PointF pendingJump;
        private long pendingTicks, previousInterval;
        private double directWeight;
        private readonly PointF[] motionPoints = new PointF[64];
        private readonly long[] motionTicks = new long[64];
        private int motionCount, motionIndex;
        internal long Generation { get { return lastGeneration; } }
        internal AimReading Latest { get; private set; }

        internal void Reset()
        {
            lastTicks = 0; lastGeneration = -1; Latest = null;
            recentCount = recentIndex = 0; directWeight = 0;
            pendingTicks = previousInterval = 0;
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
        private double MotionStrength(PointF position, long ticks, Size viewport, out double noisePower)
        {
            noisePower = 0;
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
            noisePower = residual / (count - 2);
            double strength = trend * (count - 2) / (residual + .01);
            return Math.Max(0, Math.Min(1, (strength - 3) / 9));
        }

        internal void Update(CameraSnapshot frame, Size viewport, AimOffset offset)
        {
            if (frame == null) { Latest = null; pendingTicks = 0; return; }
            if (frame.Generation <= lastGeneration) return;
            lastGeneration = frame.Generation;
            if (frame.Border == null) { Latest = null; pendingTicks = 0; return; }
            // A newly verified screen mapping must not blend with the rejected one.
            if (frame.Border.ReacquiredOrientation) lastTicks = 0;
            PointF position = ScreenCoordinates.Aim(frame, offset);
            Push(position, frame.ReceivedTicks, viewport, frame.Border.Partial, frame.Border.VerifiedMotion);
        }

        // Exclude an isolated discontinuity before it can change the velocity or
        // smoothing history. Two measurements supporting the displacement establish
        // the new position, including a flick that has already stopped.
        private bool ConfirmJump(PointF position, long ticks, Size viewport, out bool relocated)
        {
            relocated = false;
            PointF last = recent[(recentIndex + recent.Length - 1) % recent.Length];
            double xScale = 1080.0 * viewport.Width / Math.Max(1, viewport.Height);
            double dx = (position.X - last.X) * xScale, dy = (position.Y - last.Y) * 1080;
            double distance = dx * dx + dy * dy;
            if (pendingTicks != 0)
            {
                double px = (pendingJump.X - last.X) * xScale, py = (pendingJump.Y - last.Y) * 1080;
                double pendingDistance = px * px + py * py;
                double dot = dx * px + dy * py;
                if (dot >= .65 * pendingDistance && dot >= .9 * Math.Sqrt(distance * pendingDistance)
                    && distance <= 9 * pendingDistance)
                {
                    relocated = true;
                    return true;
                }
            }
            PointF before = recent[(recentIndex + recent.Length - 2) % recent.Length];
            double vx = (last.X - before.X) * xScale, vy = (last.Y - before.Y) * 1080;
            double elapsed = (ticks - lastTicks) / (double)previousInterval;
            // Allow an ordinary fast sweep to start immediately, including at low camera FPS.
            double onset = Math.Max(16, 1200.0 * (ticks - lastTicks) / Stopwatch.Frequency);
            if (distance <= Math.Max(onset * onset, 9 * elapsed * elapsed * (vx * vx + vy * vy)))
                return true;
            pendingJump = position;
            pendingTicks = ticks;
            return false;
        }

        internal void Push(PointF position, long ticks, Size viewport, bool partial, bool verifiedMotion = false)
        {
            if (float.IsNaN(position.X) || float.IsNaN(position.Y) || float.IsInfinity(position.X) || float.IsInfinity(position.Y))
            { Latest = null; pendingTicks = 0; return; }
            if (ticks <= Math.Max(lastTicks, pendingTicks)) return;
            double seconds = (ticks - lastTicks) / (double)Stopwatch.Frequency;
            PointF original = position;
            if (!verifiedMotion && lastTicks != 0 && seconds <= .12 && recentCount >= 2 && previousInterval > 0)
            {
                if (!ConfirmJump(position, ticks, viewport, out bool relocated)) return;
                if (relocated) lastTicks = 0;
            }
            pendingTicks = 0;
            previousInterval = ticks - lastTicks;
            if (lastTicks == 0 || seconds > 0.12)
            {
                recentCount = recentIndex = 0; directWeight = 0;
                motionCount = motionIndex = 0;
            }
            double movement = MotionStrength(position, ticks, viewport, out double noisePower);
            recent[recentIndex] = position; recentIndex = (recentIndex + 1) % recent.Length;
            recentCount = Math.Min(recent.Length, recentCount + 1);
            double followWeight = 0;
            if (recentCount >= 3)
            {
                PointF a = recent[(recentIndex + 1) % recent.Length], b = recent[(recentIndex + 2) % recent.Length], c = position;
                double spanX = ((double)Math.Max(a.X, Math.Max(b.X, c.X)) - Math.Min(a.X, Math.Min(b.X, c.X))) * viewport.Width;
                double spanY = ((double)Math.Max(a.Y, Math.Max(b.Y, c.Y)) - Math.Min(a.Y, Math.Min(b.Y, c.Y))) * viewport.Height;
                double ax = (b.X - a.X) * viewport.Width, ay = (b.Y - a.Y) * viewport.Height;
                double bx = (c.X - b.X) * viewport.Width, by = (c.Y - b.Y) * viewport.Height;
                double first = ax * ax + ay * ay, second = bx * bx + by * by;
                double alignment = ax * bx + ay * by;
                double stepProduct = Math.Sqrt(first * second);
                double smallerStep = Math.Min(first, second);
                double referenceScale = 1080.0 / Math.Max(1, viewport.Height);
                double referenceStep = Math.Sqrt(smallerStep) * referenceScale;
                bool aligned = smallerStep > 0 && alignment >= .85 * stepProduct;
                bool aboveNoise = smallerStep > 2.5 * noisePower;
                // Two comparable steps in the same direction can confirm movement
                // before the longer trend catches up. Require steps above the recent
                // noise and enough net travel at a 1080p reference height.
                if (aligned && aboveNoise && smallerStep * 4 >= Math.Max(first, second))
                {
                    double travelSquared = (first + second + 2 * alignment) * referenceScale * referenceScale;
                    if (travelSquared >= 7.5 * 7.5)
                    {
                        double localMovement = Math.Clamp((referenceStep - 2.5) / 1.5, 0, 1);
                        movement = Math.Max(movement, localMovement);
                    }
                }
                double previousWeight = directWeight;
                directWeight = 0;
                if (aligned && smallerStep * 9 >= Math.Max(first, second))
                {
                    // Follow the newest measurement after two clear steps. For
                    // small moves, require an additional step to reject hand jitter.
                    if (referenceStep >= 4 && (aboveNoise || movement >= .85))
                        directWeight = Math.Clamp((referenceStep - 3) / 2, 0, 1);
                    if (recentCount == 4 && (aboveNoise || movement >= .85))
                    {
                        PointF older = recent[recentIndex];
                        double dx = (a.X - older.X) * viewport.Width, dy = (a.Y - older.Y) * viewport.Height;
                        double third = dx * dx + dy * dy;
                        if (third >= smallerStep * .25 && dx * ax + dy * ay >= .85 * Math.Sqrt(third * first))
                            directWeight = Math.Max(directWeight, Math.Clamp((referenceStep - 1.25) / 1.25, 0, 1));
                    }
                }
                // When a sweep stops, accept the first nearby sample without
                // blending the endpoint with the older points in the median.
                double stopWeight = second <= first * .0625 ? previousWeight : 0;
                followWeight = Math.Max(directWeight, stopWeight);
                // Avoid an extra median-filter frame for motion continuing in the same direction.
                // Confirm isolated jumps from rest and direction reversals with the next observation.
                bool continuous = movement >= .5 && alignment >= 0.25 * stepProduct && first * 16 >= second;
                if (!verifiedMotion && followWeight < 1 && !continuous && spanX * spanX + spanY * spanY < 256)
                    position = new PointF(Median(a.X, b.X, c.X), Median(a.Y, b.Y, c.Y));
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
                filtered = verifiedMotion ? original : Blend(filtered, original, followWeight);
                raw = position;
            }
            lastTicks = ticks;
            Latest = new AimReading { Position = filtered, RawPosition = original, SmoothedPosition = filtered, Ticks = ticks, Partial = partial };
        }

    }
}
