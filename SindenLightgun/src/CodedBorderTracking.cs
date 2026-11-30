using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    // Current-frame, labelled spatial measurements. The one/two-edge model holds only
    // normal distance; it does not hold image size, image position, or old aim coordinates.
    internal sealed class CodedBorderTracking
    {
        private PlaneGeometry.Pose pose;
        private double[] correction;
        private LensProjection lens;
        private GameBorderHint hint;
        private int width, height;
        private double distortion;
        private long lastTicks;
        internal string Diagnostic { get; private set; }
        internal readonly string[] EdgeDiagnostics = new string[4];
        internal int MeasuredEdges { get; private set; }
        internal double MeasurementError { get; private set; }
        internal string ResidualDiagnostic { get; private set; }
        private sealed class Match { internal PointF Uv, Pixel, Axis; internal int Edge, Marker = -1; }
        private sealed class Pair { internal PointF White, Black; internal int Marker; internal double Fraction, Polarity, WhiteAt, BlackAt, EdgeAt; }
        private sealed class Profile
        {
            internal double Start, Offset;
            internal double[] Values;
            internal double Read(double at)
            {
                double position = (at - Start) * 2; int index = (int)Math.Floor(position);
                if (index < 0 || index + 1 >= Values.Length) return double.NaN;
                return Values[index] + (Values[index + 1] - Values[index]) * (position - index);
            }
        }

        internal void Reset() { pose = null; correction = null; lastTicks = 0; }

        internal bool Anchor(BorderObservation observation, GameBorderHint game, int w, int h, byte[] pixels, long ticks, PlaneGeometry.Camera calibrated = null)
        {
            PlaneGeometry.Camera camera = game.Optics == null ? calibrated : game.Optics.Geometry();
            if (camera == null) { Diagnostic = "Checking camera geometry"; return false; }
            PlaneGeometry.Pose candidate = TwoEdgeTracking.PoseFromCorners(observation.Corners, camera, game.Width / (double)game.Height, 8);
            if (candidate == null) { Diagnostic = "The screen plane could not be determined"; return false; }
            hint = game; width = w; height = h; distortion = observation.Distortion; lens = new LensProjection(w, h, distortion);
            PointF[] metric = Corners(candidate, null);
            double[] measured = Projection.Fit(ScreenCoordinates.UnitCorners, observation.Corners), inverse = Projection.Fit(metric, ScreenCoordinates.UnitCorners);
            if (measured == null || inverse == null) return false;
            var corrected = new PointF[4];
            for (int i = 0; i < 4; i++) corrected[i] = Projection.Apply(inverse, Projection.Apply(measured, ScreenCoordinates.UnitCorners[i]));
            double[] candidateCorrection = Projection.Fit(ScreenCoordinates.UnitCorners, corrected);
            if (candidateCorrection == null) return false;
            pose = candidate; correction = candidateCorrection;
            // The caller already measured three or four white edges. Markers never gate that plane.
            // Re-running the local search here used to discard that valid anchor at image edges.
            lastTicks = ticks; return true;
        }

        internal BorderObservation Detect(byte[] pixels, int w, int h, GameBorderHint game, long ticks)
        {
            if (game.PatternVersion < 2 || pose == null || game != hint || w != width || h != height) return null;
            if (ticks <= lastTicks || (ticks - lastTicks) / (double)Stopwatch.Frequency > .25) { Reset(); return null; }
            var matches = new List<Match>(); int edges = Measure(pixels, matches);
            if (edges == 0) { Diagnostic = "The coded border could not be read"; return null; }
            PlaneGeometry.Pose fitted = Fit(pose, correction, matches, edges >= 3 ? 6 : 5, edges == 1 ? 300 : 10);
            if (fitted == null) { Diagnostic = "The coded border positions do not match"; return null; }
            // Broad notches can have a blurred shoulder in one scan row. Reject inconsistent
            // measurements, rather than rejecting the whole plane or relaxing its error limit.
            var inliers = new List<Match>(); int supported = 0;
            for (int edge = 0; edge < 4; edge++)
            {
                var markers = new HashSet<int>(); int total = 0, retained = 0;
                foreach (Match m in matches)
                {
                    if (m.Edge != edge || m.Marker < 0) continue;
                    total++; PointF p = Project(fitted, correction, m.Uv);
                    if (Math.Abs((p.X-m.Pixel.X)*m.Axis.X+(p.Y-m.Pixel.Y)*m.Axis.Y) <= 2.5) { retained++; markers.Add(m.Marker); }
                }
                if (markers.Count < 2 || retained < Math.Max(2, total * .5)) continue;
                supported++;
                foreach (Match m in matches)
                {
                    if (m.Edge != edge) continue; PointF p = Project(fitted, correction, m.Uv);
                    if (Math.Abs((p.X-m.Pixel.X)*m.Axis.X+(p.Y-m.Pixel.Y)*m.Axis.Y) <= 2.5) inliers.Add(m);
                }
            }
            if (supported == 0) { Diagnostic = "The coded border boundary could not be detected"; return null; }
            if (inliers.Count != matches.Count)
            {
                fitted = Fit(pose, correction, inliers, supported >= 3 ? 6 : 5, supported == 1 ? 300 : 10);
                if (fitted == null) return null;
            }
            matches = inliers; edges = supported;
            double error = 0;
            foreach (Match m in matches) { PointF p = Project(fitted, correction, m.Uv); error += Square((p.X - m.Pixel.X) * m.Axis.X + (p.Y - m.Pixel.Y) * m.Axis.Y); }
            error = Math.Sqrt(error / matches.Count); MeasurementError = error;
            if (error > 1.3)
            {
                var details = new System.Text.StringBuilder();
                foreach (Match m in matches) { PointF p = Project(fitted, correction, m.Uv); details.AppendFormat(" {0:F2}", (p.X-m.Pixel.X)*m.Axis.X+(p.Y-m.Pixel.Y)*m.Axis.Y); }
                ResidualDiagnostic = details.ToString();
            }
            if (!double.IsFinite(error) || error > 1.3) { Diagnostic = "Rechecking the coded border due to excessive fitting error"; return null; }
            PointF[] corners = Corners(fitted, correction), raw = new PointF[4];
            for (int i = 0; i < 4; i++) { raw[i] = lens.Distort(corners[i]); if (!float.IsFinite(raw[i].X)) return null; }
            double[] inverse = Projection.Fit(corners, ScreenCoordinates.UnitCorners);
            if (inverse == null) return null;
            if (edges <= 2 && !BorderTracker.PartialBandsMatch(pixels, w, h, corners, distortion, game, 130))
            { Diagnostic = "The reconstructed border does not match the current white border"; return null; }
            pose = fitted; lastTicks = ticks; Diagnostic = null;
            return new BorderObservation { Corners = corners, ImageCorners = raw, Distortion = distortion,
                Aim = Projection.Apply(inverse, new PointF(w / 2f, h / 2f)), Confidence = Math.Max(.6, 1 - error * .15),
                Partial = edges < 4, TwoEdgeAssisted = edges <= 2, CodedEdges = edges };
        }

        private int Measure(byte[] pixels, List<Match> matches)
        {
            int edges = 0;
            for (int edge = 0; edge < 4; edge++) if (MeasureEdge(pixels, edge, matches)) edges++;
            MeasuredEdges = edges;
            return edges;
        }

        private bool MeasureEdge(byte[] pixels, int edge, List<Match> matches)
        {
            const int count = 1;
            PointF a = Project(pose, correction, CodedBorderPattern.Point(edge, 0, 0, hint));
            PointF b = Project(pose, correction, CodedBorderPattern.Point(edge, count, 0, hint));
            double length = Math.Sqrt(Square(b.X - a.X) + Square(b.Y - a.Y));
            EdgeDiagnostics[edge] = "length";
            if (!(length > 20)) return false;
            PointF tangent = new PointF((float)((b.X - a.X) / length), (float)((b.Y - a.Y) / length));
            PointF inside = Project(pose, correction, CodedBorderPattern.Point(edge, count * .5, .2, hint));
            PointF normal = new PointF(-tangent.Y, tangent.X);
            if ((inside.X - a.X) * normal.X + (inside.Y - a.Y) * normal.Y < 0) normal = new PointF(-normal.X, -normal.Y);
            var outer = new List<PointF>();
            for (int sample = 0; sample < 40; sample++)
            {
                PointF predicted = Project(pose, correction, CodedBorderPattern.Point(edge, count * (sample + .5) / 40, 0, hint));
                if (!Visible(lens.Distort(predicted), 2)) continue;
                double best = 32, offset = double.NaN;
                for (int d = -24; d <= 24; d++)
                {
                    double light = Sample(pixels, Add(predicted, normal, d + 1.3)), dark = Sample(pixels, Add(predicted, normal, d - 1.3));
                    double score = light - dark - Math.Abs(d) * .45;
                    if (score > best) { best = score; offset = d; }
                }
                if (double.IsFinite(offset)) outer.Add(Add(predicted, normal, offset));
            }
            PlaneGeometry.Line line = FitLine(outer);
            EdgeDiagnostics[edge] = "outer=" + outer.Count + " rms=" + line?.Rms.ToString("F2");
            if (line == null || line.Span < 60 || line.Rms > 1.5) return false;
            tangent = new PointF((float)(line.Y * Math.Sign(line.Y * tangent.X - line.X * tangent.Y)), (float)(-line.X * Math.Sign(line.Y * tangent.X - line.X * tangent.Y)));
            var pairs = new List<Pair>();
            for (int gap = 0; gap < 3; gap++) for (int boundaryEnd = 0; boundaryEnd < 2; boundaryEnd++)
            {
                double left = CodedBorderPatternData.Gaps[edge][gap * 2], right = CodedBorderPatternData.Gaps[edge][gap * 2 + 1];
                double span = right - left, fraction = boundaryEnd == 0 ? left : right, polarity = boundaryEnd == 0 ? -1 : 1;
                double whiteAt = fraction + polarity * span * .25, blackAt = fraction - polarity * span * .25;
                PointF white = OnLine(Project(pose, correction, CodedBorderPattern.Point(edge, whiteAt, .8, hint)), Project(pose, correction, CodedBorderPattern.Point(edge, whiteAt, 0, hint)), line);
                PointF black = OnLine(Project(pose, correction, CodedBorderPattern.Point(edge, blackAt, .8, hint)), Project(pose, correction, CodedBorderPattern.Point(edge, blackAt, 0, hint)), line);
                if (Visible(lens.Distort(white), 2) && Visible(lens.Distort(black), 2))
                    pairs.Add(new Pair { Marker = gap * 2 + boundaryEnd, Fraction = fraction, Polarity = polarity, White = white, Black = black });
            }
            EdgeDiagnostics[edge] = "pairs=" + pairs.Count;
            if (pairs.Count < 2) return false;
            PointF center = pairs[pairs.Count / 2].White;
            double minimum = 0, maximum = 0;
            foreach (Pair pair in pairs)
            {
                pair.WhiteAt = (pair.White.X - center.X) * tangent.X + (pair.White.Y - center.Y) * tangent.Y;
                pair.BlackAt = (pair.Black.X - center.X) * tangent.X + (pair.Black.Y - center.Y) * tangent.Y;
                PointF boundary = OnLine(Project(pose, correction, CodedBorderPattern.Point(edge, pair.Fraction, .8, hint)), Project(pose, correction, CodedBorderPattern.Point(edge, pair.Fraction, 0, hint)), line);
                pair.EdgeAt = (boundary.X - center.X) * tangent.X + (boundary.Y - center.Y) * tangent.Y;
                minimum = Math.Min(minimum, Math.Min(pair.WhiteAt, pair.BlackAt)); maximum = Math.Max(maximum, Math.Max(pair.WhiteAt, pair.BlackAt));
            }
            PointF profileNormal = new PointF((float)line.X, (float)line.Y);
            Pair first = pairs[0], last = pairs[pairs.Count - 1];
            double slope = ((last.White.X - first.White.X) * line.X + (last.White.Y - first.White.Y) * line.Y) / (last.WhiteAt - first.WhiteAt);
            double start = Math.Floor(minimum - 48 - Math.Max(-minimum, maximum) * .08), end = Math.Ceiling(maximum + 48 + Math.Max(-minimum, maximum) * .08);
            var profiles = new List<Profile>();
            // Sample the actual edge once. Searching code phase then uses cheap 1-D interpolation,
            // including subpixel radial registration for thin, blurred camera images.
            foreach (double offset in new[] { -1.5, -.75, 0, .75, 1.5 })
            {
                var profile = new Profile { Start = start, Offset = offset, Values = new double[(int)((end - start) * 2) + 1] };
                for (int i = 0; i < profile.Values.Length; i++)
                { double at = start + i * .5; profile.Values[i] = Sample(pixels, Add(Add(center, tangent, at), profileNormal, at * slope + offset)); }
                profiles.Add(profile);
            }
            double bestScore = double.NegativeInfinity, bestShift = 0, bestScale = 1, bestOffset = 0;
            var candidates = new List<(double Score, double Shift, double Scale)>();
            foreach (Profile profile in profiles) for (int scaleStep = -4; scaleStep <= 4; scaleStep++) for (int shift = -40; shift <= 40; shift++)
            {
                double scale = 1 + scaleStep * .02;
                double sum = 0; int correct = 0, visible = 0;
                foreach (Pair pair in pairs)
                {
                    double contrast = profile.Read(pair.WhiteAt * scale + shift) - profile.Read(pair.BlackAt * scale + shift);
                    if (!double.IsFinite(contrast)) continue;
                    double at = pair.EdgeAt * scale + shift;
                    double gradient = double.NegativeInfinity;
                    // Pixel quantisation must not require every widely spaced boundary to
                    // land on the same one-pixel grid phase before geometric refinement.
                    for (int offset = -1; offset <= 1; offset++)
                        gradient = Math.Max(gradient, pair.Polarity * (profile.Read(at + offset + .9) - profile.Read(at + offset - .9)));
                    if (!double.IsFinite(gradient)) continue;
                    visible++;
                    sum += .4 * Math.Clamp(contrast, -180, 180) + .6 * Math.Clamp(gradient, -180, 180);
                    if (contrast > 35 && gradient > 18) correct++;
                }
                double score = sum / Math.Max(1, visible);
                if (visible < Math.Max(2, pairs.Count * .7) || correct < Math.Max(2, visible * .8)) continue;
                candidates.Add((score, shift, scale));
                if (score > bestScore) { bestScore = score; bestShift = shift; bestScale = scale; bestOffset = profile.Offset; }
            }
            EdgeDiagnostics[edge] = "score=" + bestScore.ToString("F1") + " shift=" + bestShift + " scale=" + bestScale;
            if (bestScore < 70) return false;
            double pitch = Math.Abs(pairs[0].WhiteAt - pairs[0].BlackAt) * 2;
            foreach (var other in candidates)
                if (Math.Abs(other.Shift - bestShift) > Math.Max(3, pitch * .65) && other.Score > bestScore - 22)
                { EdgeDiagnostics[edge] += " ambiguous"; return false; }
            int before = matches.Count;
            foreach (Pair pair in pairs) foreach (double row in new[] { .73, .88 })
            {
                PointF uv = CodedBorderPattern.Point(edge, pair.Fraction, row, hint);
                PointF p = Project(pose, correction, uv), boundary = Project(pose, correction, CodedBorderPattern.Point(edge, pair.Fraction, 0, hint));
                p = Add(Adjust(OnLine(p, boundary, line), center, tangent, bestShift, bestScale), profileNormal, bestOffset);
                double polarity = pair.Polarity;
                double peak = 25, chosen = double.NaN;
                double radius = Math.Clamp(pitch * .3, 2, 12);
                for (double d = -radius; d <= radius; d += .25)
                {
                    double gradient = polarity * (Sample(pixels, Add(p, tangent, d + .65)) - Sample(pixels, Add(p, tangent, d - .65)));
                    if (gradient > peak) { peak = gradient; chosen = d; }
                }
                // A transition measures displacement along the edge. The scan-row height
                // is not an observed feature and must not become a false 2-D point constraint.
                if (double.IsFinite(chosen)) matches.Add(new Match { Uv = uv, Pixel = Add(p, tangent, chosen), Axis = tangent, Edge = edge, Marker = pair.Marker });
            }
            EdgeDiagnostics[edge] = "matches=" + (matches.Count - before);
            if (matches.Count - before >= 4)
            {
                for (int sample = 0; sample < 12; sample++)
                {
                    Pair pair = pairs[sample * (pairs.Count - 1) / 11];
                    PointF uv = CodedBorderPattern.Point(edge, pair.Fraction, 0, hint), point = Project(pose, correction, uv);
                    matches.Add(new Match { Uv = uv, Pixel = OnLine(point, point, line), Axis = new PointF((float)line.X, (float)line.Y), Edge = edge });
                }
                return true;
            }
            matches.RemoveRange(before, matches.Count - before); return false;
        }

        private static PlaneGeometry.Line FitLine(List<PointF> points)
        {
            if (points.Count < 10) return null;
            PlaneGeometry.Line line = null;
            for (int iteration = 0; iteration < 3; iteration++)
            {
                double x = 0, y = 0; foreach (PointF p in points) { x += p.X; y += p.Y; } x /= points.Count; y /= points.Count;
                double xx = 0, xy = 0, yy = 0; foreach (PointF p in points) { xx += Square(p.X - x); xy += (p.X - x) * (p.Y - y); yy += Square(p.Y - y); }
                double angle = .5 * Math.Atan2(2 * xy, xx - yy), nx = -Math.Sin(angle), ny = Math.Cos(angle), rms = 0;
                foreach (PointF p in points) rms += Square(nx * (p.X - x) + ny * (p.Y - y));
                line = new PlaneGeometry.Line(nx, ny, -nx * x - ny * y, points.Count, Math.Sqrt(rms / points.Count), Math.Sqrt((xx + yy) / points.Count) * 3.46);
                points.RemoveAll(p => Math.Abs(line.At(p)) > Math.Max(1.5, line.Rms * 1.8));
                if (points.Count < 10) return null;
            }
            return line;
        }

        private static PlaneGeometry.Pose Fit(PlaneGeometry.Pose source, double[] warp, List<Match> matches, int dimensions, double prior)
        {
            double[] x = new double[dimensions];
            for (int iteration = 0; iteration < 7; iteration++)
            {
                PlaneGeometry.Pose current = Apply(source, x);
                var information = new double[dimensions, dimensions + 1];
                for (int j = 0; j < dimensions; j++) { information[j, j] = prior; information[j, dimensions] = -prior * x[j]; }
                // The finite-difference poses are shared by every feature in this iteration.
                var shifted = new PlaneGeometry.Pose[dimensions];
                double[] derivative = new double[dimensions];
                for (int j = 0; j < dimensions; j++)
                { double old = x[j]; x[j] += .0001; shifted[j] = Apply(source, x); x[j] = old; }
                foreach (Match match in matches)
                {
                    PointF p = Project(current, warp, match.Uv);
                    for (int j = 0; j < dimensions; j++)
                    {
                        PointF step = Project(shifted[j], warp, match.Uv);
                        derivative[j] = ((step.X - p.X) * match.Axis.X + (step.Y - p.Y) * match.Axis.Y) / .0001;
                    }
                    double residual = (match.Pixel.X - p.X) * match.Axis.X + (match.Pixel.Y - p.Y) * match.Axis.Y;
                    double weight = Math.Min(1, 2 / Math.Max(2, Math.Abs(residual)));
                    for (int j = 0; j < dimensions; j++)
                    {
                        information[j, dimensions] += weight * derivative[j] * residual;
                        for (int k = 0; k < dimensions; k++) information[j, k] += weight * derivative[j] * derivative[k];
                    }
                }
                double[] delta = PlaneGeometry.Solve(information); if (delta == null) return null;
                double change = 0;
                for (int j = 0; j < dimensions; j++) { double d = Math.Clamp(delta[j], -.04, .04); x[j] += d; change += d * d; }
                if (change < 1e-10) break;
            }
            foreach (double value in x) if (!double.IsFinite(value) || Math.Abs(value) > .2) return null;
            return Apply(source, x);
        }
        private static PlaneGeometry.Pose Apply(PlaneGeometry.Pose p, double[] x)
        {
            var r = new PlaneGeometry.V3(x[0], x[1], x[2]); double angle = r.Norm;
            PlaneGeometry.V3 Rotate(PlaneGeometry.V3 v) => angle < 1e-12 ? v : v * Math.Cos(angle) + PlaneGeometry.V3.Cross(r * (1 / angle), v) * Math.Sin(angle) + r * (PlaneGeometry.V3.Dot(r, v) / (angle * angle) * (1 - Math.Cos(angle)));
            PlaneGeometry.V3 right = Rotate(p.Right), down = Rotate(p.Down);
            var center = Rotate(p.Center) + right * x[3] + down * x[4];
            if (x.Length == 6) center += PlaneGeometry.V3.Cross(right, down) * x[5];
            return new PlaneGeometry.Pose(right, down, center, p.Camera, p.Aspect, p.Conditioning);
        }
        private static PointF[] Corners(PlaneGeometry.Pose p, double[] warp)
        { var result = new PointF[4]; for (int i = 0; i < 4; i++) result[i] = Project(p, warp, ScreenCoordinates.UnitCorners[i]); return result; }
        private static PointF Project(PlaneGeometry.Pose p, double[] warp, PointF uv) => p.Project(warp == null ? uv : Projection.Apply(warp, uv));
        private static double Square(double value) => value * value;
        private static PointF Add(PointF p, PointF v, double d) => new PointF((float)(p.X + v.X * d), (float)(p.Y + v.Y * d));
        private static PointF OnLine(PointF p, PointF boundary, PlaneGeometry.Line line) => new PointF((float)(p.X - line.X * line.At(boundary)), (float)(p.Y - line.Y * line.At(boundary)));
        private static PointF Adjust(PointF p, PointF center, PointF tangent, double shift, double scale)
            => Add(p, tangent, shift + ((p.X - center.X) * tangent.X + (p.Y - center.Y) * tangent.Y) * (scale - 1));
        private bool Visible(PointF p, int margin) => p.X > margin && p.Y > margin && p.X < width - 1 - margin && p.Y < height - 1 - margin;
        private double Sample(byte[] pixels, PointF rectified)
        {
            PointF p = lens.Distort(rectified);
            if (!Visible(p, 1)) return double.NaN;
            int x = (int)p.X, y = (int)p.Y, i = (y * width + x) * 4;
            double fx = p.X - x, fy = p.Y - y;
            return (pixels[i] * (1 - fx) + pixels[i + 4] * fx) * (1 - fy) + (pixels[i + width * 4] * (1 - fx) + pixels[i + width * 4 + 4] * fx) * fy;
        }
    }
}
