using System;
using System.Drawing;

namespace SindenLightgun
{
    // Recover planar projection and pose from three sides, keeping measurements separate from estimates.
    internal static class PlaneGeometry
    {
        internal sealed class Line
        {
            internal readonly double X, Y, C, Rms, Span;
            internal readonly int Support;
            internal readonly PointF Center;
            internal Line(double x, double y, double c, int support = 0, double rms = 0, double span = 0, PointF center = default(PointF))
            {
                double norm = Math.Sqrt(x * x + y * y);
                if (!(norm > 1e-12) || double.IsInfinity(norm) || double.IsNaN(c) || double.IsInfinity(c)) throw new ArgumentException("Invalid line coefficients.");
                X = x / norm; Y = y / norm; C = c / norm; Support = support; Rms = rms; Span = span; Center = center;
            }
            internal double At(PointF p) { return X * p.X + Y * p.Y + C; }
        }

        internal struct V3
        {
            internal readonly double X, Y, Z;
            internal V3(double x, double y, double z) { X = x; Y = y; Z = z; }
            internal double Norm { get { return Math.Sqrt(Dot(this, this)); } }
            internal V3 Unit() { return this * (1 / Norm); }
            internal static double Dot(V3 a, V3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
            internal static V3 Cross(V3 a, V3 b) { return new V3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X); }
            public static V3 operator +(V3 a, V3 b) { return new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
            public static V3 operator -(V3 a, V3 b) { return new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
            public static V3 operator *(V3 a, double s) { return new V3(a.X * s, a.Y * s, a.Z * s); }
        }

        internal sealed class Camera
        {
            internal readonly double Fx, Fy, Cx, Cy;
            internal Camera(double fx, double fy, double cx, double cy)
            {
                if (!(fx > 0) || !(fy > 0) || double.IsInfinity(fx) || double.IsInfinity(fy) || double.IsNaN(cx) || double.IsNaN(cy) || double.IsInfinity(cx) || double.IsInfinity(cy))
                    throw new ArgumentException("Invalid camera intrinsics.");
                Fx = fx; Fy = fy; Cx = cx; Cy = cy;
            }
            internal V3 Ray(PointF p) { return new V3((p.X - Cx) / Fx, (p.Y - Cy) / Fy, 1); }
            internal V3 Ray(V3 p) { return new V3((p.X - Cx * p.Z) / Fx, (p.Y - Cy * p.Z) / Fy, p.Z); }
            internal PointF Project(V3 p) { return p.Z <= 0 ? new PointF(float.NaN, float.NaN) : new PointF((float)(Cx + Fx * p.X / p.Z), (float)(Cy + Fy * p.Y / p.Z)); }
        }

        internal sealed class Pose
        {
            internal readonly V3 Right, Down, Normal, Center;
            internal readonly Camera Camera;
            internal readonly double Aspect, Conditioning;
            internal Pose(V3 right, V3 down, V3 center, Camera camera, double aspect, double conditioning)
            { Right = right; Down = down; Normal = V3.Cross(right, down); Center = center; Camera = camera; Aspect = aspect; Conditioning = conditioning; }
            internal double Distance { get { return Math.Abs(V3.Dot(Normal, Center)); } }
            internal V3 Position(PointF uv) { return Center + Right * (Aspect * (uv.X - 0.5)) + Down * (uv.Y - 0.5); }
            internal PointF Project(PointF uv) { return Camera.Project(Position(uv)); }
            internal PointF Aim(PointF pixel)
            {
                V3 ray = Camera.Ray(pixel);
                double denominator = V3.Dot(Normal, ray);
                if (Math.Abs(denominator) < 1e-9) return new PointF(float.NaN, float.NaN);
                double depth = V3.Dot(Normal, Center) / denominator;
                if (depth <= 0) return new PointF(float.NaN, float.NaN);
                V3 p = ray * depth - Center;
                return new PointF((float)(V3.Dot(Right, p) / Aspect + 0.5), (float)(V3.Dot(Down, p) + 0.5));
            }
        }

        internal static PointF? Intersection(Line a, Line b)
        {
            double determinant = a.X * b.Y - a.Y * b.X;
            if (Math.Abs(determinant) < 1e-9) return null;
            return new PointF((float)((a.Y * b.C - b.Y * a.C) / determinant), (float)((b.X * a.C - a.X * b.C) / determinant));
        }

        // Solve eight unknowns from three selected top/right/bottom/left lines and a known screen point/image observation.
        internal static double[] Fit(Line[] lines, int omitted, PointF known, PointF observed, Size camera)
        {
            if (lines == null || lines.Length != 4 || omitted < 0 || omitted > 3 || camera.Width <= 0 || camera.Height <= 0) return null;
            double scale = Math.Max(camera.Width, camera.Height) / 2.0, cx = camera.Width / 2.0, cy = camera.Height / 2.0;
            double[,] rows = new double[8, 9];
            int row = 0;
            for (int edge = 0; edge < 4; edge++)
            {
                if (edge == omitted) continue;
                Line line = lines[edge];
                if (line == null) return null;
                double nx = line.X * scale, ny = line.Y * scale, c = line.C + line.X * cx + line.Y * cy;
                for (int end = 0; end < 2; end++)
                {
                    PointF p = ScreenCoordinates.UnitCorners[(edge + end) % 4];
                    double[] equation = { nx * p.X, nx * p.Y, nx, ny * p.X, ny * p.Y, ny, c * p.X, c * p.Y, -c };
                    for (int i = 0; i < 9; i++) rows[row, i] = equation[i];
                    row++;
                }
            }
            double x = (observed.X - cx) / scale, y = (observed.Y - cy) / scale;
            double[] horizontal = { known.X, known.Y, 1, 0, 0, 0, -x * known.X, -x * known.Y, x };
            double[] vertical = { 0, 0, 0, known.X, known.Y, 1, -y * known.X, -y * known.Y, y };
            for (int i = 0; i < 9; i++) { rows[6, i] = horizontal[i]; rows[7, i] = vertical[i]; }
            double[] h = Solve(rows);
            if (h == null) return null;
            return new[] { scale * h[0] + cx * h[6], scale * h[1] + cx * h[7], scale * h[2] + cx,
                scale * h[3] + cy * h[6], scale * h[4] + cy * h[7], scale * h[5] + cy, h[6], h[7] };
        }

        internal static double[] Solve(double[,] rows)
        {
            int count = rows.GetLength(0);
            for (int row = 0; row < count; row++)
            {
                double norm = 0;
                for (int i = 0; i < count; i++) norm += rows[row, i] * rows[row, i];
                if (norm < 1e-20) return null;
                norm = Math.Sqrt(norm);
                for (int i = 0; i <= count; i++) rows[row, i] /= norm;
            }
            for (int column = 0; column < count; column++)
            {
                int pivot = column;
                for (int row = column + 1; row < count; row++) if (Math.Abs(rows[row, column]) > Math.Abs(rows[pivot, column])) pivot = row;
                if (Math.Abs(rows[pivot, column]) < 1e-9) return null;
                for (int i = column; i <= count; i++) { double value = rows[column, i]; rows[column, i] = rows[pivot, i]; rows[pivot, i] = value; }
                double divisor = rows[column, column];
                for (int i = column; i <= count; i++) rows[column, i] /= divisor;
                for (int row = 0; row < count; row++)
                {
                    if (row == column) continue;
                    double factor = rows[row, column];
                    for (int i = column; i <= count; i++) rows[row, i] -= factor * rows[column, i];
                }
            }
            double[] result = new double[count];
            for (int i = 0; i < count; i++) { result[i] = rows[i, count]; if (double.IsNaN(result[i]) || double.IsInfinity(result[i])) return null; }
            return result;
        }

        internal static Pose FromThreeLines(Line[] lines, Camera camera, double aspect)
        { return FromThreeLinesOriented(lines, camera, aspect, false); }

        internal static Pose FromThreeLinesOriented(Line[] lines, Camera camera, double aspect, bool reverse)
        {
            if (lines == null || lines.Length != 4 || camera == null || !(aspect > 0)) return null;
            bool horizontal = lines[0] != null && lines[2] != null;
            int side = horizontal ? (lines[3] != null ? 3 : 1) : (lines[0] != null ? 0 : 2);
            Line a = horizontal ? lines[0] : lines[3], b = horizontal ? lines[2] : lines[1];
            if (a == null || b == null || lines[side] == null) return null;
            PointF? first = Intersection(lines[side], a), second = Intersection(lines[side], b);
            if (!first.HasValue || !second.HasValue) return null;
            V3 vanishing = V3.Cross(new V3(a.X, a.Y, a.C), new V3(b.X, b.Y, b.C));
            V3 direction = camera.Ray(vanishing);
            if (direction.Norm < 1e-10) return null;
            direction = direction.Unit();
            if ((horizontal ? direction.X : direction.Y) < 0) direction = direction * -1;
            if (reverse) direction = direction * -1;
            V3 u = camera.Ray(first.Value), v = camera.Ray(second.Value);
            double denominator = V3.Dot(direction, v);
            if (Math.Abs(denominator) < 1e-6) return null;
            double q = V3.Dot(direction, u) / denominator;
            if (q <= 0) return null;
            V3 difference = v * q - u;
            if (difference.Norm < 1e-9) return null;
            double depth = (horizontal ? 1 : aspect) / difference.Norm;
            V3 other = difference.Unit();
            V3 right = horizontal ? direction : other, down = horizontal ? other : direction;
            V3 center = u * depth + right * (aspect / 2 * (horizontal && side == 1 ? -1 : 1)) + down * (0.5 * (!horizontal && side == 2 ? -1 : 1));
            Pose pose = new Pose(right, down, center, camera, aspect, Math.Abs(denominator));
            foreach (PointF uv in ScreenCoordinates.UnitCorners) if (pose.Position(uv).Z <= 0) return null;
            return pose;
        }

        // This candidate assumes a known principal point and zero skew; one image is not a complete calibration.
        internal static bool IsAdmissible(double[] h, double aspect, Size size)
        {
            if (h == null || h.Length != 8) return false;
            double min = double.MaxValue, max = double.MinValue;
            foreach (PointF uv in ScreenCoordinates.UnitCorners)
            {
                double depth = h[6] * uv.X + h[7] * uv.Y + 1;
                if (!(depth > 0)) return false;
                min = Math.Min(min, depth); max = Math.Max(max, depth);
            }
            // Limit calibration/tracking poses; reject solutions putting a plane edge near the imaging plane.
            if (max / min > 8) return false;
            Camera camera = InferCamera(h, aspect, size);
            if (camera != null) return camera.Fx / camera.Fy >= 0.5 && camera.Fx / camera.Fy <= 2;
            // Near-frontal degeneracy cannot determine focal length, but an affine image without shear remains valid.
            if (Math.Abs(h[6]) + Math.Abs(h[7]) > 0.02) return false;
            double ax = h[0] / aspect, ay = h[3] / aspect, bx = h[1], by = h[4];
            double a = Math.Sqrt(ax * ax + ay * ay), b = Math.Sqrt(bx * bx + by * by);
            return a > 0 && b > 0 && Math.Abs(ax * bx + ay * by) / (a * b) < 0.03 && a / b >= 0.5 && a / b <= 2;
        }

        internal static Camera InferCamera(double[] h, double aspect, Size size)
        {
            if (h == null || h.Length != 8 || !(aspect > 0) || size.Width <= 0 || size.Height <= 0) return null;
            double cx = size.Width / 2.0, cy = size.Height / 2.0;
            V3 a = new V3((h[0] - cx * h[6]) / aspect, (h[3] - cy * h[6]) / aspect, h[6] / aspect);
            V3 b = new V3(h[1] - cx * h[7], h[4] - cy * h[7], h[7]);
            double x1 = a.X * b.X, y1 = a.Y * b.Y, z1 = -a.Z * b.Z;
            double x2 = a.X * a.X - b.X * b.X, y2 = a.Y * a.Y - b.Y * b.Y, z2 = -(a.Z * a.Z - b.Z * b.Z);
            double det = x1 * y2 - y1 * x2;
            if (Math.Abs(det) < 1e-9 * Math.Sqrt((x1 * x1 + y1 * y1) * (x2 * x2 + y2 * y2))) return null;
            double qx = (z1 * y2 - y1 * z2) / det, qy = (x1 * z2 - z1 * x2) / det;
            if (!(qx > 0) || !(qy > 0)) return null;
            double fx = 1 / Math.Sqrt(qx), fy = 1 / Math.Sqrt(qy);
            if (fx < size.Width * 0.2 || fy < size.Height * 0.2 || fx > size.Width * 5 || fy > size.Height * 5) return null;
            return new Camera(fx, fy, cx, cy);
        }
    }
}
