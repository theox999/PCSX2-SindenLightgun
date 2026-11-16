using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    // Predict three rotation and three plane-center components, then correct from current lines and inner band edges.
    // Do not reduce uncertainty in components unobservable from two sides; accept using propagated aim error.
    internal sealed class PlaneMotionTracking
    {
        internal sealed class Measurement
        {
            internal PointF Position;
            internal PlaneGeometry.Line Line;
            internal double Sigma;
            internal bool Inner;
        }
        internal sealed class Estimate
        {
            internal PlaneGeometry.Pose Pose;
            internal double[,] Covariance;
            internal double AimUncertainty, Residual, Cost;
            internal long Ticks;
        }
        private PlaneGeometry.Pose pose, lastMeasured;
        private double[,] covariance;
        private readonly double[] velocity = new double[6];
        private long ticks, measuredTicks;
        private PointF aimPixel;
        internal string Diagnostic { get; private set; }
        internal PlaneGeometry.Pose Pose { get { return pose; } }
        internal void SetAimPoint(PointF point) { aimPixel = point; }
        internal void Reset() { pose = lastMeasured = null; covariance = null; ticks = measuredTicks = 0; Array.Clear(velocity, 0, 6); }

        internal void Observe(PlaneGeometry.Pose measured, long time)
        {
            double dt = (time - measuredTicks) / (double)Stopwatch.Frequency;
            if (lastMeasured != null && dt > .003 && dt < .2)
            {
                double[] motion = Difference(lastMeasured, measured);
                double gain = 1 - Math.Exp(-dt / .08);
                for (int i = 0; i < 6; i++) velocity[i] += gain * (Math.Max(-3, Math.Min(3, motion[i] / dt)) - velocity[i]);
            }
            else Array.Clear(velocity, 0, 6);
            pose = lastMeasured = measured; ticks = measuredTicks = time;
            covariance = new double[6, 6];
            for (int i = 0; i < 6; i++) covariance[i, i] = i < 3 ? .003 * .003 : .006 * .006;
        }

        internal PlaneGeometry.Pose Predict(long time)
        {
            if (pose == null || time <= ticks || (time - ticks) / (double)Stopwatch.Frequency > .25) return null;
            double dt = (time - ticks) / (double)Stopwatch.Frequency; double[] change = new double[6];
            for (int i = 0; i < 6; i++) change[i] = velocity[i] * dt;
            return Apply(pose, change);
        }

        internal Estimate Fit(long time, IList<Measurement> measured)
        {
            PlaneGeometry.Pose predicted = Predict(time);
            Diagnostic = "no prediction";
            if (predicted == null || measured.Count < 4) return null;
            double dt = (time - ticks) / (double)Stopwatch.Frequency;
            // Correct stops/reversals immediately from current edge motion; do not extrapolate velocity in unobserved directions.
            double numerator = 0, denominator = 0;
            foreach (Measurement measurement in measured)
            {
                if (measurement.Inner) continue;
                double old = measurement.Line.At(pose.Project(measurement.Position));
                double change = measurement.Line.At(predicted.Project(measurement.Position)) - old;
                numerator -= old * change; denominator += change * change;
            }
            if (denominator > .25)
            {
                double factor = Math.Max(-1, Math.Min(1.5, numerator / denominator));
                double[] shift = new double[6]; for (int i = 0; i < 6; i++) shift[i] = velocity[i] * dt * factor;
                predicted = Apply(pose, shift);
            }
            double[,] prior = (double[,])covariance.Clone();
            for (int i = 0; i < 6; i++) prior[i, i] += (i < 3 ? .025 * .025 : .025 * .025) * dt;
            double[,] precision = Inverse(prior); if (precision == null) return null;
            double[] x = new double[6]; double[,] information = null;
            for (int iteration = 0; iteration < 8; iteration++)
            {
                PlaneGeometry.Pose candidate = Apply(predicted, x); double[] residual = Residual(candidate, measured);
                if (residual == null) { Diagnostic = "projection behind camera"; return null; }
                double[,] jacobian = Jacobian(predicted, x, measured, residual);
                if (jacobian == null) return null;
                information = (double[,])precision.Clone(); double[] gradient = new double[6];
                for (int i = 0; i < 6; i++) for (int j = 0; j < 6; j++) gradient[i] += precision[i, j] * x[j];
                for (int row = 0; row < measured.Count; row++)
                {
                    double sigma = measured[row].Sigma, weight = Math.Min(1, 2 / Math.Max(2, Math.Abs(residual[row]))) / (sigma * sigma);
                    for (int i = 0; i < 6; i++)
                    {
                        gradient[i] += jacobian[row, i] * residual[row] * weight;
                        for (int j = 0; j < 6; j++) information[i, j] += jacobian[row, i] * jacobian[row, j] * weight;
                    }
                }
                double[] step = Solve(information, gradient); if (step == null) return null;
                double magnitude = 0;
                for (int i = 0; i < 6; i++) { double change = Math.Max(-.06, Math.Min(.06, -step[i])); x[i] += change; magnitude += change * change; }
                if (magnitude < 1e-12) break;
            }
            double rotation = 0, translation = 0;
            for (int i = 0; i < 3; i++) { rotation += x[i] * x[i]; translation += x[i + 3] * x[i + 3]; }
            if (rotation > .2 * .2 || translation > .2 * .2) { Diagnostic = "large correction " + Math.Sqrt(rotation) + "," + Math.Sqrt(translation); return null; }
            PlaneGeometry.Pose result = Apply(predicted, x); double[] final = Residual(result, measured);
            if (final == null) return null;
            double rms = 0, cost = 0;
            for (int i = 0; i < final.Length; i++) { rms += final[i] * final[i]; cost += final[i] * final[i] / (measured[i].Sigma * measured[i].Sigma); }
            rms = Math.Sqrt(rms / final.Length); if (rms > 2) { Diagnostic = "rms=" + rms; return null; }
            double[,] posterior = Inverse(information); if (posterior == null) return null;
            double uncertainty = AimUncertainty(result, posterior);
            if (!double.IsFinite(uncertainty) || uncertainty > .025) { Diagnostic = "uncertainty=" + uncertainty; return null; }
            Diagnostic = "ok";
            return new Estimate { Pose = result, Covariance = posterior, AimUncertainty = uncertainty, Residual = rms, Cost = cost, Ticks = time };
        }

        internal Estimate Rotation(long time, PlaneGeometry.Pose measured)
        {
            if (pose == null || time <= ticks) return null;
            double dt = (time - ticks) / (double)Stopwatch.Frequency;
            double[,] posterior = (double[,])covariance.Clone();
            for (int i = 0; i < 6; i++)
            {
                posterior[i, i] += (i < 3 ? .002 * .002 : .003 * .003) * dt;
                if (i < 3 && posterior[i, i] > .004 * .004)
                {
                    double scale = Math.Sqrt(.004 * .004 / posterior[i, i]);
                    for (int j = 0; j < 6; j++) { posterior[i, j] *= scale; posterior[j, i] *= scale; }
                }
            }
            double uncertainty = AimUncertainty(measured, posterior);
            if (!double.IsFinite(uncertainty) || uncertainty > .025) return null;
            return new Estimate { Pose = measured, Covariance = posterior, AimUncertainty = uncertainty, Ticks = time };
        }

        internal void Commit(Estimate estimate)
        {
            double dt = (estimate.Ticks - ticks) / (double)Stopwatch.Frequency;
            double[] observed = Difference(pose, estimate.Pose);
            double gain = 1 - Math.Exp(-dt / .12), decay = Math.Exp(-dt / .8);
            for (int i = 0; i < 6; i++) velocity[i] = (velocity[i] + gain * (Math.Max(-3, Math.Min(3, observed[i] / dt)) - velocity[i])) * decay;
            pose = estimate.Pose; covariance = estimate.Covariance; ticks = estimate.Ticks;
        }

        private double AimUncertainty(PlaneGeometry.Pose pose, double[,] covariance)
        {
            PointF aim = pose.Aim(aimPixel);
            double[,] j = new double[2, 6];
            for (int i = 0; i < 6; i++)
            {
                double[] change = new double[6]; change[i] = .0001;
                PointF moved = Apply(pose, change).Aim(aimPixel);
                j[0, i] = (moved.X - aim.X) / .0001; j[1, i] = (moved.Y - aim.Y) / .0001;
            }
            double xx = 0, xy = 0, yy = 0;
            for (int i = 0; i < 6; i++) for (int k = 0; k < 6; k++)
            { xx += j[0, i] * covariance[i, k] * j[0, k]; xy += j[0, i] * covariance[i, k] * j[1, k]; yy += j[1, i] * covariance[i, k] * j[1, k]; }
            return .002 + 2 * Math.Sqrt(Math.Max(0, (xx + yy + Math.Sqrt((xx - yy) * (xx - yy) + 4 * xy * xy)) / 2));
        }

        private static double[] Residual(PlaneGeometry.Pose pose, IList<Measurement> measured)
        {
            double[] residual = new double[measured.Count];
            for (int i = 0; i < residual.Length; i++)
            {
                PointF p = pose.Project(measured[i].Position);
                if (!float.IsFinite(p.X) || !float.IsFinite(p.Y)) return null;
                residual[i] = measured[i].Line.At(p);
            }
            return residual;
        }

        private static double[,] Jacobian(PlaneGeometry.Pose pose, double[] x, IList<Measurement> measured, double[] residual)
        {
            double[,] j = new double[measured.Count, 6];
            for (int column = 0; column < 6; column++)
            {
                double[] shifted = (double[])x.Clone(); shifted[column] += .0001;
                double[] sample = Residual(Apply(pose, shifted), measured); if (sample == null) return null;
                for (int row = 0; row < sample.Length; row++) j[row, column] = (sample[row] - residual[row]) / .0001;
            }
            return j;
        }

        private static PlaneGeometry.Pose Apply(PlaneGeometry.Pose source, double[] x)
        {
            PlaneGeometry.V3 rotation = new PlaneGeometry.V3(x[0], x[1], x[2]);
            return new PlaneGeometry.Pose(Rotate(source.Right, rotation), Rotate(source.Down, rotation),
                source.Center + new PlaneGeometry.V3(x[3], x[4], x[5]) * source.Center.Norm, source.Camera, source.Aspect, source.Conditioning);
        }
        private static PlaneGeometry.V3 Rotate(PlaneGeometry.V3 v, PlaneGeometry.V3 rotation)
        {
            double angle = rotation.Norm; if (angle < 1e-12) return v;
            PlaneGeometry.V3 axis = rotation * (1 / angle);
            return v * Math.Cos(angle) + PlaneGeometry.V3.Cross(axis, v) * Math.Sin(angle) + axis * (PlaneGeometry.V3.Dot(axis, v) * (1 - Math.Cos(angle)));
        }
        private static double[] Difference(PlaneGeometry.Pose a, PlaneGeometry.Pose b)
        {
            PlaneGeometry.V3 vector = (PlaneGeometry.V3.Cross(a.Right, b.Right) + PlaneGeometry.V3.Cross(a.Down, b.Down) + PlaneGeometry.V3.Cross(a.Normal, b.Normal)) * .5;
            PlaneGeometry.V3 translation = (b.Center - a.Center) * (1 / a.Center.Norm);
            return new[] { vector.X, vector.Y, vector.Z, translation.X, translation.Y, translation.Z };
        }
        private static double[] Solve(double[,] a, double[] b)
        {
            double[,] rows = new double[6, 7];
            for (int i = 0; i < 6; i++) { for (int j = 0; j < 6; j++) rows[i, j] = a[i, j]; rows[i, 6] = b[i]; }
            return PlaneGeometry.Solve(rows);
        }
        private static double[,] Inverse(double[,] a)
        {
            double[,] result = new double[6, 6];
            for (int column = 0; column < 6; column++)
            {
                double[] unit = new double[6]; unit[column] = 1; double[] solved = Solve(a, unit); if (solved == null) return null;
                for (int row = 0; row < 6; row++) result[row, column] = solved[row];
            }
            return result;
        }
    }
}
