using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    // Predict recent plane pose/velocity and correct position, rotation, and distance using two sides and inner band edges.
    internal sealed class TwoEdgeTracking
    {
        private readonly PlaneMotionTracking motion = new PlaneMotionTracking();
        private readonly double[] bandBias = new double[4];
        private readonly int[] bandSamples = new int[4];
        private PlaneGeometry.Pose anchor;
        private PlaneGeometry.Camera validationCamera;
        private double validationAspect;
        private PointF[] previous;
        private long lastTicks;
        private long lastBandTicks;
        private double distortion;
        internal string Diagnostic { get; private set; }
        private PlaneGeometry.Line[] measuredLines;
        private long linesTicks;
        private string verificationStatus;

        internal void Reset()
        { LoseTracking(); validationCamera = null; lastBandTicks = 0; Array.Clear(bandBias, 0, 4); Array.Clear(bandSamples, 0, 4); }

        private void LoseTracking()
        { anchor = null; previous = null; lastTicks = linesTicks = 0; measuredLines = null; motion.Reset(); }

        internal bool FitsMeasuredPlane(BorderObservation observation)
        {
            // Four measured sides define a homography; do not reject them for small differences from estimated camera intrinsics.
            return !observation.Partial || validationCamera == null || PoseFromCorners(observation.Corners, validationCamera, validationAspect) != null;
        }

        // If a game line incorrectly closes a full-frame candidate, recover the normal plane from three measured sides.
        internal BorderObservation RecoverThree(byte[] pixels, int width, int height, int threshold, GameBorderHint game, long ticks,
            BorderObservation imagePrior=null,PlaneGeometry.Camera currentCamera=null)
        {
            PlaneGeometry.Pose basis=anchor;
            double currentDistortion=distortion;
            PlaneGeometry.Line[] currentLines=measuredLines;
            if(imagePrior!=null)
            {
                if(currentCamera==null)return null;
                basis=PoseFromCorners(imagePrior.Corners,currentCamera,game.Width/(double)game.Height,Math.Max(8,width*.04));
                if(basis==null)return null;
                currentDistortion=imagePrior.Distortion;
                var lensPrior=new LensProjection(width,height,currentDistortion);
                double[] inverse=Projection.Fit(imagePrior.Corners,ScreenCoordinates.UnitCorners);
                if(inverse==null)return null;
                currentLines=new PlaneGeometry.Line[4];
                for(int edge=0;edge<4;edge++)currentLines[edge]=Measure(pixels,width,height,threshold,lensPrior,
                    imagePrior.Corners[edge],imagePrior.Corners[(edge+1)%4],basis,inverse,edge,game);
            }
            else if(linesTicks!=ticks)return null;
            if (basis == null || currentLines == null) return null;
            int count = 0; foreach (PlaneGeometry.Line line in currentLines) if (line != null) count++;
            Diagnostic = "three-edge measured=" + count;
            if (count < 3) return null;
            LensProjection lens = new LensProjection(width, height, currentDistortion);
            // Even with an extra inner line, use only the three sides consistent with the prior plane and current bands.
            for (int omitted = count == 4 ? 0 : -1; omitted < (count == 4 ? 4 : 0); omitted++)
            {
            PlaneGeometry.Line[] verified = currentLines;
            if (omitted >= 0) { verified = (PlaneGeometry.Line[])currentLines.Clone(); verified[omitted] = null; }
            for (int direction = 0; direction < 2; direction++)
            {
                PlaneGeometry.Pose pose = PlaneGeometry.FromThreeLinesOriented(verified, basis.Camera, basis.Aspect, direction != 0);
                if (pose == null || pose.Conditioning < .002 || PlaneGeometry.V3.Dot(pose.Right, basis.Right) < .9 || PlaneGeometry.V3.Dot(pose.Down, basis.Down) < .9) continue;
                bool valid = true;
                for (int edge = 0; edge < 4; edge++) if (verified[edge] != null &&
                    !VerifyEdge(pixels, width, height, threshold, lens, pose, verified[edge], edge, game)) { valid = false; Diagnostic = "three-edge verification=" + edge + " " + verificationStatus; }
                if (!valid) continue;
                PointF[] corners = Project(pose); if (corners == null) continue;
                PointF[] raw = new PointF[4]; for (int i = 0; i < 4; i++) raw[i] = lens.Distort(corners[i]);
                return new BorderObservation { Corners = corners, ImageCorners = raw, Distortion = currentDistortion,
                    Aim = pose.Aim(new PointF(width / 2f, height / 2f)), Partial = true, Confidence = .5 };
            }
            }
            return null;
        }

        internal void Observe(BorderObservation observation, PlaneGeometry.Camera camera, GameBorderHint game, long ticks, byte[] pixels, int width, int height, int threshold)
        {
            if (camera == null || game == null || observation == null || observation.TwoEdgeAssisted || ticks <= 0) return;
            validationCamera = camera; validationAspect = game.Width / (double)game.Height;
            PlaneGeometry.Pose measured = PoseFromCorners(observation.Corners, camera, game.Width / (double)game.Height);
            if (measured == null) return;
            anchor = measured; motion.SetAimPoint(game.Offset.CameraPoint(new LensProjection(width, height, observation.Distortion), width, height)); motion.Observe(measured, ticks);
            previous = Project(anchor); distortion = observation.Distortion;
            lastTicks = ticks;
            if (pixels != null && (lastBandTicks == 0 || ticks - lastBandTicks >= Stopwatch.Frequency / 30))
            {
                lastBandTicks = ticks;
                LensProjection lens = new LensProjection(width, height, distortion);
                for (int edge = 0; edge < 4; edge++)
                {
                    PlaneGeometry.Line inner = MeasureInner(pixels, width, height, threshold, lens, anchor, Edge(previous, edge), edge, game);
                    if (inner == null) continue;
                    double bias = inner.At(anchor.Project(EdgePoint(edge, .5, game.Band, game)));
                    if (Math.Abs(bias) > 3) continue;
                    bandBias[edge] = bandSamples[edge]++ == 0 ? bias : bandBias[edge] * .8 + bias * .2;
                }
            }
        }

        internal BorderObservation Detect(byte[] pixels, int width, int height, int threshold, GameBorderHint game, long ticks)
        {
            Diagnostic = "no anchor";
            if (anchor == null || game == null) return null;
            PlaneGeometry.Pose predicted = motion.Predict(ticks);
            if (predicted == null || ticks <= lastTicks || (ticks - lastTicks) * 1000.0 / Stopwatch.Frequency > 250)
            { Diagnostic = "observation gap"; LoseTracking(); return null; }
            LensProjection lens = new LensProjection(width, height, distortion);
            PointF[] predictedCorners = Project(predicted); if (predictedCorners == null) return null;
            double[] inverse = Projection.Fit(predictedCorners, ScreenCoordinates.UnitCorners);
            if (inverse == null) return null;
            PlaneGeometry.Line[] lines = new PlaneGeometry.Line[4];
            PlaneGeometry.Line[] innerLines = new PlaneGeometry.Line[4];
            int count = 0;
            for (int edge = 0; edge < 4; edge++)
            {
                lines[edge] = Measure(pixels, width, height, threshold, lens, predictedCorners[edge], predictedCorners[(edge + 1) % 4], predicted, inverse, edge, game);
                if (lines[edge] == null) continue;
                innerLines[edge] = MeasureInner(pixels, width, height, threshold, lens, predicted, lines[edge], edge, game);
                count++;
            }
            measuredLines = lines; linesTicks = ticks;
            Diagnostic = "edges=" + count + " mask=";
            for(int i=0;i<4;i++) Diagnostic += lines[i]==null?"0":"1";
            if (count < 2) return null;
            // Match a possible third game-image line using current two-side geometry and the camera's visible bounds.
            for (int first = 0; first < 4; first++)
            for (int second = first + 1; second < 4; second++)
            {
                if (lines[first] == null || lines[second] == null) continue;
                List<PlaneMotionTracking.Measurement> constraints = new List<PlaneMotionTracking.Measurement>();
                foreach (int edge in new[] { first, second })
                {
                    PlaneGeometry.Line line = lines[edge];
                    PointF a = Projection.Apply(inverse, new PointF((float)(line.Center.X + line.Y * line.Span * .3), (float)(line.Center.Y - line.X * line.Span * .3)));
                    PointF b = Projection.Apply(inverse, new PointF((float)(line.Center.X - line.Y * line.Span * .3), (float)(line.Center.Y + line.X * line.Span * .3)));
                    double t1 = edge == 0 ? a.X : edge == 1 ? a.Y : edge == 2 ? 1 - a.X : 1 - a.Y;
                    double t2 = edge == 0 ? b.X : edge == 1 ? b.Y : edge == 2 ? 1 - b.X : 1 - b.Y;
                    foreach (double t in new[] { Math.Max(.01, Math.Min(.99, t1)), Math.Max(.01, Math.Min(.99, t2)) })
                    {
                        constraints.Add(new PlaneMotionTracking.Measurement { Position = EdgePoint(edge, t, 0, game), Line = line, Sigma = Math.Max(.35, line.Rms * 2) });
                        PlaneGeometry.Line inner = innerLines[edge];
                        if (inner != null) constraints.Add(new PlaneMotionTracking.Measurement { Position = EdgePoint(edge, t, game.Band, game),
                            Line = new PlaneGeometry.Line(inner.X, inner.Y, inner.C - bandBias[edge]), Sigma = Math.Max(.7, inner.Rms * 2), Inner = true });
                    }
                }
                double mismatch;
                PlaneGeometry.Pose rigid = RotateFromLines(anchor, Project(anchor), lines, first, second, out mismatch);
                List<PlaneMotionTracking.Measurement> outer = constraints.FindAll(measurement => !measurement.Inner);
                for (int model = 0; model < 3; model++)
                {
                    // If blur makes inner edges inconsistent, solve with current outer-edge measurements and predicted covariance.
                    PlaneMotionTracking.Estimate estimate = model == 0 ? (rigid == null || mismatch > .0015 ? null : motion.Rotation(ticks, rigid)) : motion.Fit(ticks, model == 1 ? constraints : outer);
                    Diagnostic = motion.Diagnostic;
                    if (estimate == null) continue;
                    PlaneGeometry.Pose pose = estimate.Pose;
                    PointF[] corners = Project(pose);
                    if (corners == null) continue;
                    bool valid = true;
                    // Remaining sides must lie mostly outside the image, preventing a switch to room/game lines.
                    for (int edge = 0; edge < 4; edge++)
                    {
                        if (edge != first && edge != second)
                        {
                            int visible = 0;
                            for (int i = 0; i < 32; i++)
                            {
                                PointF raw = lens.Distort(Along(corners, edge, (i + .5) / 32));
                                if (Inside(raw, width, height, 3)) visible++;
                            }
                            if (visible > 8) { Diagnostic = "missing edge visible " + edge + ":" + visible; valid = false; break; }
                        }
                        else if (!VerifyEdge(pixels, width, height, threshold, lens, pose, lines[edge], edge, game)) { Diagnostic = "edge verification " + edge + " " + verificationStatus; valid = false; break; }
                    }
                    if (!valid) continue;
                    PointF aim = pose.Aim(new PointF(width / 2f, height / 2f));
                    PointF sight = pose.Aim(game.Offset.CameraPoint(lens, width, height));
                    if (!Finite(aim) || !Finite(sight) || sight.X < -.35 || sight.X > 1.35 || sight.Y < -.35 || sight.Y > 1.35) continue;
                    PointF[] rawCorners = new PointF[4];
                    for (int i = 0; i < 4; i++) rawCorners[i] = lens.Distort(corners[i]);
                    motion.Commit(estimate); if (model != 0) anchor = pose; previous = corners; lastTicks = ticks;
                    Diagnostic = "accepted model=" + model + " uncertainty=" + estimate.AimUncertainty.ToString("F4");
                    return new BorderObservation { Corners = corners, ImageCorners = rawCorners, Aim = aim,
                        Distortion = distortion, Partial = true, TwoEdgeAssisted = true,
                        Confidence = .45 / (1 + estimate.AimUncertainty / .01) };
                }
            }
            return null;
        }

        internal static PlaneGeometry.Pose PoseFromCorners(PointF[] corners, PlaneGeometry.Camera camera, double aspect, double maximumError = 3)
        {
            if (corners == null || corners.Length != 4) return null;
            double[] h = Projection.Fit(ScreenCoordinates.UnitCorners, corners);
            if (h == null) return null;
            PlaneGeometry.V3 right = camera.Ray(new PlaneGeometry.V3(h[0], h[3], h[6])) * (1 / aspect);
            PlaneGeometry.V3 down = camera.Ray(new PlaneGeometry.V3(h[1], h[4], h[7]));
            if (right.Norm < 1e-8 || down.Norm < 1e-8) return null;
            double scale = 2 / (right.Norm + down.Norm);
            right = right.Unit(); down = down - right * PlaneGeometry.V3.Dot(right, down);
            if (down.Norm < 1e-8) return null;
            down = down.Unit();
            PlaneGeometry.V3 center = camera.Ray(new PointF((float)h[2], (float)h[5])) * scale + right * (aspect / 2) + down * .5;
            PlaneGeometry.Pose pose = new PlaneGeometry.Pose(right, down, center, camera, aspect, 1);
            PointF[] projected = Project(pose);
            if (projected == null) return null;
            for (int i = 0; i < 4; i++) if (Distance(projected[i], corners[i]) > maximumError) return null;
            return pose;
        }

        private static PlaneGeometry.Pose RotateFromLines(PlaneGeometry.Pose source, PointF[] corners,
            PlaneGeometry.Line[] lines, int first, int second, out double mismatch)
        {
            PlaneGeometry.V3 a = Normal(source.Camera, Edge(corners, first));
            PlaneGeometry.V3 b = Normal(source.Camera, Edge(corners, second));
            PlaneGeometry.V3 c = Normal(source.Camera, lines[first]);
            PlaneGeometry.V3 d = Normal(source.Camera, lines[second]);
            double oldAngle = Math.Acos(Clamp(PlaneGeometry.V3.Dot(a, b)));
            double newAngle = Math.Acos(Clamp(PlaneGeometry.V3.Dot(c, d)));
            mismatch = Math.Abs(oldAngle - newAngle);
            if (Math.Sin(oldAngle) < .15 || Math.Sin(newAngle) < .15) return null;
            // Fit rotation using the bisector of two normals without concentrating measurement error on one side.
            PlaneGeometry.V3 x = (a + b).Unit(), y = (a - b).Unit(), z = PlaneGeometry.V3.Cross(x, y);
            PlaneGeometry.V3 u = (c + d).Unit(), v = (c - d).Unit(), w = PlaneGeometry.V3.Cross(u, v);
            double angle = Math.Acos(Clamp((PlaneGeometry.V3.Dot(x, u) + PlaneGeometry.V3.Dot(y, v) + PlaneGeometry.V3.Dot(z, w) - 1) / 2));
            if (angle > 1.6) return null;
            PlaneGeometry.V3 right = Rotate(source.Right, x, y, z, u, v, w);
            PlaneGeometry.V3 down = Rotate(source.Down, x, y, z, u, v, w);
            PlaneGeometry.V3 center = Rotate(source.Center, x, y, z, u, v, w);
            return new PlaneGeometry.Pose(right, down, center, source.Camera, source.Aspect, Math.Sin(newAngle));
        }

        private static PlaneGeometry.V3 Rotate(PlaneGeometry.V3 p, PlaneGeometry.V3 x, PlaneGeometry.V3 y, PlaneGeometry.V3 z,
            PlaneGeometry.V3 u, PlaneGeometry.V3 v, PlaneGeometry.V3 w)
        { return u * PlaneGeometry.V3.Dot(p, x) + v * PlaneGeometry.V3.Dot(p, y) + w * PlaneGeometry.V3.Dot(p, z); }

        private static PlaneGeometry.V3 Normal(PlaneGeometry.Camera camera, PlaneGeometry.Line line)
        { return new PlaneGeometry.V3(camera.Fx * line.X, camera.Fy * line.Y, camera.Cx * line.X + camera.Cy * line.Y + line.C).Unit(); }

        private static PlaneGeometry.Line Edge(PointF[] corners, int edge)
        {
            PointF a = corners[edge], b = corners[(edge + 1) % 4];
            return new PlaneGeometry.Line(b.Y - a.Y, a.X - b.X, a.Y * (double)b.X - a.X * (double)b.Y);
        }

        private static PlaneGeometry.Line Measure(byte[] pixels, int width, int height, int threshold, LensProjection lens, PointF a, PointF b,
            PlaneGeometry.Pose pose, double[] inverse, int edge, GameBorderHint game)
        {
            double dx = b.X - a.X, dy = b.Y - a.Y, length = Math.Sqrt(dx * dx + dy * dy);
            if (!(length > 1)) return null;
            double nx = dy / length, ny = -dx / length;
            double start, end;
            if (!VisibleRange(lens, a, b, width, height, out start, out end)) return null;
            List<PointF> points = new List<PointF>();
            List<PointF> preferred = new List<PointF>();
            int votes = 0, preferredVotes = 0;
            for (int i = 1; i < 48; i++)
            {
                double t = start + (end - start) * i / 48.0, x = a.X + dx * t, y = a.Y + dy * t;
                PointF uv = Projection.Apply(inverse, new PointF((float)x, (float)y));
                double along = edge == 0 ? uv.X : edge == 1 ? uv.Y : edge == 2 ? 1 - uv.X : 1 - uv.Y;
                PointF whiteExpected = pose.Project(EdgePoint(edge, along, game.Band * .5, game));
                PointF blackExpected = pose.Project(EdgePoint(edge, along, game.Band + game.Gap * .5, game));
                List<PointF> roots = new List<PointF>(); bool voted = false, preferredVote = false;
                for (int step = 0; step <= 64; step++)
                {
                    int offset = step == 0 ? 0 : (step + 1) / 2 * (step % 2 == 1 ? 1 : -1);
                    PointF outside = lens.Distort(new PointF((float)(x + nx * (offset + 1.5)), (float)(y + ny * (offset + 1.5))));
                    PointF inside = lens.Distort(new PointF((float)(x + nx * (offset - 1.5)), (float)(y + ny * (offset - 1.5))));
                    if (!Inside(outside, width, height, 2) || !Inside(inside, width, height, 2)) continue;
                    double dark = Brightness(pixels, width, outside), light = Brightness(pixels, width, inside);
                    if (dark >= threshold - 8 || light <= threshold + 8 || light - dark < 64) continue;
                    double low = offset - 1.5, high = offset + 1.5;
                    for (int refine = 0; refine < 6; refine++)
                    {
                        double middle = (low + high) * .5;
                        PointF raw = lens.Distort(new PointF((float)(x + nx * middle), (float)(y + ny * middle)));
                        if (Brightness(pixels, width, raw) >= threshold) low = middle; else high = middle;
                    }
                    double boundary = (low + high) * .5;
                    PointF measured = new PointF((float)(x + nx * boundary), (float)(y + ny * boundary));
                    bool duplicate = false; foreach (PointF root in roots) if (Distance(root, measured) < .8) duplicate = true;
                    if (duplicate) continue; roots.Add(measured);
                    PointF whiteBand = new PointF((float)(whiteExpected.X + nx * boundary), (float)(whiteExpected.Y + ny * boundary));
                    PointF blackGap = new PointF((float)(blackExpected.X + nx * boundary), (float)(blackExpected.Y + ny * boundary));
                    // Do not reject measured outer edges using predicted band width; validate the corrected pose's bands later.
                    points.Add(measured); if (!voted) { votes++; voted = true; }
                    if (BandMatches(pixels, width, height, threshold, lens, whiteBand, blackGap))
                    { preferred.Add(measured); if (!preferredVote) { preferredVotes++; preferredVote = true; } }
                }
            }
            return FitPoints(preferred, nx, ny, preferredVotes) ?? FitPoints(points, nx, ny, votes);
        }

        private static PlaneGeometry.Line MeasureInner(byte[] pixels, int width, int height, int threshold, LensProjection lens,
            PlaneGeometry.Pose pose, PlaneGeometry.Line outer, int edge, GameBorderHint game)
        {
            List<PointF> points = new List<PointF>();
            PointF first = pose.Project(EdgePoint(edge, 0, 0, game)), last = pose.Project(EdgePoint(edge, 1, 0, game));
            double start, end;
            if (!VisibleRange(lens, first, last, width, height, out start, out end)) return null;
            for (int i = 1; i < 40; i++)
            {
                double t = start + (end - start) * i / 40.0;
                PointF p = pose.Project(EdgePoint(edge, t, 0, game)), inside = pose.Project(EdgePoint(edge, t, game.Band, game));
                double correction = outer.At(p), x = p.X - outer.X * correction, y = p.Y - outer.Y * correction;
                if (!Inside(lens.Distort(new PointF((float)x, (float)y)), width, height, 3)) continue;
                double expected = -(inside.X - p.X) * outer.X - (inside.Y - p.Y) * outer.Y;
                int limit = (int)Math.Min(48, Math.Max(6, expected * 1.8 + 4));
                for (int distance = 2; distance <= limit; distance++)
                {
                    PointF lightPoint = lens.Distort(new PointF((float)(x - outer.X * (distance - .8)), (float)(y - outer.Y * (distance - .8))));
                    PointF darkPoint = lens.Distort(new PointF((float)(x - outer.X * (distance + .8)), (float)(y - outer.Y * (distance + .8))));
                    if (!Inside(lightPoint, width, height, 2) || !Inside(darkPoint, width, height, 2)) continue;
                    double light = Brightness(pixels, width, lightPoint), dark = Brightness(pixels, width, darkPoint);
                    if (light < threshold + 8 || dark > threshold - 8 || light - dark < 48) continue;
                    double lo = distance - .8, hi = distance + .8;
                    for (int refine = 0; refine < 6; refine++)
                    {
                        double mid = (lo + hi) / 2;
                        PointF raw = lens.Distort(new PointF((float)(x - outer.X * mid), (float)(y - outer.Y * mid)));
                        if (Brightness(pixels, width, raw) >= threshold) lo = mid; else hi = mid;
                    }
                    double measured = (lo + hi) / 2;
                    points.Add(new PointF((float)(x - outer.X * measured), (float)(y - outer.Y * measured))); break;
                }
            }
            return FitPoints(points, outer.X, outer.Y);
        }

        // Concentrate the same sample count on the visible interval plus search margin, not the full projected side.
        // Preserve enough samples on a short third side and avoid searching completely invisible edges.
        private static bool VisibleRange(LensProjection lens, PointF a, PointF b, int width, int height, out double start, out double end)
        {
            int first = 65, last = -1;
            for (int i = 0; i <= 64; i++)
            {
                float t = i / 64f;
                PointF raw = lens.Distort(new PointF(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t));
                if (!Inside(raw, width, height, -24)) continue;
                first = Math.Min(first, i); last = i;
            }
            start = Math.Max(0, (first - 1) / 64.0); end = Math.Min(1, (last + 1) / 64.0);
            return last >= first;
        }

        private static PlaneGeometry.Line FitPoints(List<PointF> points, double nx, double ny, int votes = 0)
        {
            if (points.Count < 10) return null;
            // Measure finite segments, remove sparse image-edge outliers, then refit orthogonal distance.
            int bestCount = 0; double bestX = 0, bestY = 0, bestC = 0;
            for (int i = 0; i < points.Count; i++)
            for (int j = i + 4; j < points.Count; j += 4)
            {
                PointF p = points[i], q = points[j];
                double lx = q.Y - p.Y, ly = p.X - q.X, norm = Math.Sqrt(lx * lx + ly * ly);
                if (norm < 60) continue;
                lx /= norm; ly /= norm;
                if (lx * nx + ly * ny < 0) { lx = -lx; ly = -ly; }
                if (lx * nx + ly * ny < .97) continue;
                double c = -lx * p.X - ly * p.Y;
                int support = 0;
                foreach (PointF point in points) if (Math.Abs(lx * point.X + ly * point.Y + c) < 1.3) support++;
                if (support > bestCount) { bestCount = support; bestX = lx; bestY = ly; bestC = c; }
            }
            if (bestCount < 10 || bestCount < (votes == 0 ? points.Count : votes) * .7) return null;
            List<PointF> best = new List<PointF>(bestCount);
            foreach (PointF point in points) if (Math.Abs(bestX * point.X + bestY * point.Y + bestC) < 1.3) best.Add(point);
            double mx = 0, my = 0; foreach (PointF p in best) { mx += p.X / best.Count; my += p.Y / best.Count; }
            double xx = 0, xy = 0, yy = 0;
            foreach (PointF p in best) { double x = p.X - mx, y = p.Y - my; xx += x * x; xy += x * y; yy += y * y; }
            double angle = .5 * Math.Atan2(2 * xy, xx - yy), normalX = -Math.Sin(angle), normalY = Math.Cos(angle);
            if (normalX * nx + normalY * ny < 0) { normalX = -normalX; normalY = -normalY; }
            double intercept = -normalX * mx - normalY * my, error = 0, min = double.MaxValue, max = double.MinValue;
            foreach (PointF p in best)
            {
                double at = -normalY * p.X + normalX * p.Y, residual = normalX * p.X + normalY * p.Y + intercept;
                min = Math.Min(min, at); max = Math.Max(max, at); error += residual * residual;
            }
            double rms = Math.Sqrt(error / best.Count);
            return max - min < 80 || rms > .9 ? null : new PlaneGeometry.Line(normalX, normalY, intercept, best.Count, rms, max - min, new PointF((float)mx, (float)my));
        }

        private bool VerifyEdge(byte[] pixels, int width, int height, int threshold, LensProjection lens,
            PlaneGeometry.Pose pose, PlaneGeometry.Line measured, int edge, GameBorderHint game)
        {
            int visible = 0, supported = 0, whiteCount = 0, blackCount = 0; double error = 0;
            string middle = "";
            for (int i = 1; i < 40; i++)
            {
                double t = i / 40.0;
                if (CodedBorderPattern.IsGap(edge, t, game)) continue;
                PointF uv = EdgePoint(edge, t, 0, game), boundary = pose.Project(uv);
                PointF white = lens.Distort(pose.Project(EdgePoint(edge, t, game.Band * .5, game)));
                PointF black = lens.Distort(pose.Project(EdgePoint(edge, t, game.Band + game.Gap * .5, game)));
                PointF bandEnd = lens.Distort(pose.Project(EdgePoint(edge, t, game.Band, game)));
                PointF raw = lens.Distort(boundary);
                if (i == 20) middle = " boundary=" + raw + " bandEnd=" + bandEnd + " gap=" + black + " threshold=" + threshold;
                if (!Inside(raw, width, height, 3) || !Inside(white, width, height, 2) || !Inside(black, width, height, 2)) continue;
                double residual = measured.At(boundary); error += residual * residual; visible++;
                // Use the same one-pixel tolerance for the stripe and dark gap.
                // A subpixel fit must not reject a real stripe just because its
                // single sampled centre lands on a blurred intensity crossing.
                double darkest = 255,brightest=0;
                for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++)
                {
                    darkest = Math.Min(darkest, Brightness(pixels, width, new PointF(black.X + x, black.Y + y)));
                    brightest = Math.Max(brightest, Brightness(pixels,width,new PointF(white.X+x,white.Y+y)));
                }
                bool whiteSeen = brightest >= threshold;
                bool gapSeen = darkest < threshold || BorderTracker.GapHasDark(pixels, width, height, raw, bandEnd, black, threshold);
                if (whiteSeen) whiteCount++; if (gapSeen) blackCount++; if (whiteSeen && gapSeen) supported++;
            }
            verificationStatus = "visible=" + visible + " white=" + whiteCount + " gap=" + blackCount + " supported=" + supported + " rms=" + (visible == 0 ? 0 : Math.Sqrt(error / visible)).ToString("F3") + middle;
            return visible >= 8 && supported >= visible * .9 && Math.Sqrt(error / visible) < 1.6;
        }

        private static bool BandMatches(byte[] pixels, int width, int height, int threshold, LensProjection lens, PointF white, PointF black)
        {
            white = lens.Distort(white); black = lens.Distort(black);
            if (!Inside(white, width, height, 2) || !Inside(black, width, height, 2) || Brightness(pixels, width, white) < threshold) return false;
            double darkest = 255;
            for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++)
                darkest = Math.Min(darkest, Brightness(pixels, width, new PointF(black.X + x, black.Y + y)));
            return darkest < threshold;
        }

        private static PointF EdgePoint(int edge, double t, double inset, GameBorderHint game)
        {
            switch (edge)
            {
                case 0: return new PointF((float)t, (float)(inset / game.Height));
                case 1: return new PointF((float)(1 - inset / game.Width), (float)t);
                case 2: return new PointF((float)(1 - t), (float)(1 - inset / game.Height));
                default: return new PointF((float)(inset / game.Width), (float)(1 - t));
            }
        }

        private static PointF Along(PointF[] corners, int edge, double t)
        { PointF a = corners[edge], b = corners[(edge + 1) % 4]; return new PointF((float)(a.X + (b.X - a.X) * t), (float)(a.Y + (b.Y - a.Y) * t)); }
        private static PointF[] Project(PlaneGeometry.Pose pose)
        {
            PointF[] corners = new PointF[4];
            for (int i = 0; i < 4; i++) { corners[i] = pose.Project(ScreenCoordinates.UnitCorners[i]); if (!Finite(corners[i]) || Math.Abs(corners[i].X) > 10000 || Math.Abs(corners[i].Y) > 10000) return null; }
            return corners;
        }
        private static double Brightness(byte[] pixels, int width, PointF p)
        {
            int x = (int)p.X, y = (int)p.Y; double dx = p.X - x, dy = p.Y - y;
            int a = (y * width + x) * 4, b = a + width * 4;
            return ((1 - dx) * Gray(pixels, a) + dx * Gray(pixels, a + 4)) * (1 - dy) +
                ((1 - dx) * Gray(pixels, b) + dx * Gray(pixels, b + 4)) * dy;
        }
        private static double Gray(byte[] pixels, int offset) { return (pixels[offset] + pixels[offset + 1] + pixels[offset + 2]) / 3.0; }
        private static bool Inside(PointF p, int width, int height, int margin)
        { return Finite(p) && p.X >= margin && p.Y >= margin && p.X < width - margin && p.Y < height - margin; }
        private static bool Finite(PointF p) { return float.IsFinite(p.X) && float.IsFinite(p.Y); }
        private static double Distance(PointF a, PointF b) { double x = a.X - b.X, y = a.Y - b.Y; return Math.Sqrt(x * x + y * y); }
        private static double Clamp(double value) { return Math.Max(-1, Math.Min(1, value)); }
    }
}
