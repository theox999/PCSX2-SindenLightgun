using System;
using System.Collections.Generic;
using System.Drawing;

namespace SindenLightgun
{
    internal sealed class ReferenceLandmark
    {
        internal readonly PointF Position;
        internal readonly Size Screen;
        internal ReferenceLandmark(PointF position, Size screen) { Position = position; Screen = screen; }
    }

    // For dark setup screens, solve planar projection from four lines or three lines plus a known target.
    // Do not assume setup targets exist in games or report unobserved coordinates as shots.
    internal sealed class ReferenceTracking
    {
        private byte[] component, colored;
        private int[] queue, largest;
        private int width, height, maskWidth, maskHeight, minX, maxX, minY, maxY;
        private int componentSize;
        private LensProjection lens;
        private uint random;
        private PlaneGeometry.Line[] measuredLines;
        private readonly List<PointF>[] edgePoints = { new List<PointF>(), new List<PointF>(), new List<PointF>(), new List<PointF>() };
        internal string Reason { get; private set; }
        internal PointF[] OrientationCorners { get; set; }

        // For gameplay, solve the rectangle-plane pose from three current sides and established camera characteristics.
        // Four measured sides need no intrinsic model; reject fewer than three sides or inconsistent white/black bands.
        internal BorderObservation DetectGamePlane(byte[] pixels, int imageWidth, int imageHeight, byte[] white, int threshold,
            double distortion, GameBorderHint game, PlaneGeometry.Camera camera)
        {
            width=imageWidth; height=imageHeight; maskWidth=width/2; maskHeight=height/2;
            if (component==null || component.Length!=white.Length || colored.Length!=width*height)
            { component=new byte[white.Length]; colored=new byte[width*height]; queue=new int[width*height]; largest=new int[white.Length]; }
            lens=new LensProjection(width,height,distortion);
            int maximum=int.MaxValue;
            for(int attempt=0;attempt<4;attempt++)
            {
            PointF center;
            if(!LargestComponent(white,out center,true,maximum))break;
            maximum=componentSize;
            PlaneGeometry.Line[] lines=MeasureLines(pixels,threshold,center,true);
            int count=0;foreach(PlaneGeometry.Line line in lines)if(line!=null)count++;
            if(count<3)continue;
            if(count==4)
            {
                PointF[] corners=new PointF[4];
                for(int i=0;i<4;i++)
                {
                    PointF? p=PlaneGeometry.Intersection(lines[(i+3)%4],lines[i]);
                    if(!p.HasValue)return null;corners[i]=p.Value;
                }
                BorderObservation four=GameObservation(corners,pixels,white,threshold,distortion,game,false);
                if(four!=null)return four;
                continue;
            }
            if(camera==null)continue;
            PlaneGeometry.Line[] observedLines=lines;
            for(int direction=0;direction<2;direction++)
            {
                PlaneGeometry.Pose pose=PlaneGeometry.FromThreeLinesOriented(observedLines,camera,game.Width/(double)game.Height,direction!=0);
                if(pose==null || pose.Conditioning<.002)continue;
                PointF middle=pose.Project(new PointF(.5f,.5f));bool inside=true;
                foreach(PlaneGeometry.Line line in observedLines)if(line!=null && line.At(middle)>-2)inside=false;
                if(!inside)continue;
                PointF[] corners=new PointF[4];for(int i=0;i<4;i++)corners[i]=pose.Project(ScreenCoordinates.UnitCorners[i]);
                measuredLines=observedLines;
                BorderObservation observed=GameObservation(corners,pixels,white,threshold,distortion,game,true);
                if(observed!=null)return observed;
            }
            }
            return null;
        }

        private BorderObservation GameObservation(PointF[] points, byte[] pixels, byte[] white, int threshold,
            double distortion, GameBorderHint game, bool partial)
        {
            double[] h=Projection.Fit(ScreenCoordinates.UnitCorners,points);
            if(h==null)return null;
            PointF[] corners=Corners(h);
            if(corners==null || !BorderTracker.DarkGameGap(pixels,width,height,corners,distortion,game,threshold))return null;
            if(!partial && !BorderTracker.GameBandsMatch(pixels,width,height,corners,distortion,game,threshold))return null;
            if (game.PatternVersion >= 3 && BorderTracker.HasSolidSides(pixels, width, height, h, lens, game, threshold)) return null;
            double[] imageToFrame = Projection.Fit(corners, ScreenCoordinates.UnitCorners);
            int visible=0,matched=0,edges=0,observedMask=0;
            for(int method=0;method<(partial?2:1);method++)
            {
            visible=matched=edges=observedMask=0;
            for(int edge=0;edge<4;edge++)
            {
                int edgeVisible=0,edgeMatched=0;
                PlaneGeometry.Line measured = method==1 && measuredLines != null ? measuredLines[edge] : null;
                if (method==1 && measured == null) continue;
                // Place validation samples even on short clipped segments; 20 uniform divisions can miss the third side.
                for(int sample=0;sample<64;sample++)
                {
                    PointF a=corners[edge],b=corners[(edge+1)%4];float t=(sample+.5f)/64;
                    // Validate the measured segments in three-side recovery, without requiring white pixels on missing or inferred sides.
                    PointF rectified = measured == null ? new PointF(a.X+(b.X-a.X)*t,a.Y+(b.Y-a.Y)*t) :
                        new PointF((float)(measured.Center.X + measured.Y * (t - .5) * measured.Span * .9),
                            (float)(measured.Center.Y - measured.X * (t - .5) * measured.Span * .9));
                    if (imageToFrame != null)
                    {
                        PointF uv = Projection.Apply(imageToFrame, rectified);
                        double along = edge==0 ? uv.X : edge==1 ? uv.Y : edge==2 ? 1-uv.X : 1-uv.Y;
                        // A measured line can extend beyond the proposed screen.
                        // Its white fragments outside that screen do not support
                        // this rectangle (for example a monitor edge plus curtains).
                        if(!IsWithinSideSpan(uv,edge))continue;
                        if (game.PatternVersion>=3 && CodedBorderPattern.IsGap(edge, along, game)) continue;
                    }
                    PointF p=lens.Distort(rectified);
                    int x=(int)Math.Round(p.X/2),y=(int)Math.Round(p.Y/2);
                    if(x<1 || y<1 || x>=maskWidth-1 || y>=maskHeight-1)continue;
                    bool found=false;
                    for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++)found|=white[(y+dy)*maskWidth+x+dx]!=0;
                    visible++;edgeVisible++;if(found){matched++;edgeMatched++;}
                }
                if(edgeVisible>=5 && edgeMatched>=edgeVisible*.8){edges++;observedMask|=1<<edge;}
            }
            if(edges>=3 && visible>=30 && matched>=visible*.8)break;
            }
            if(edges<3 || visible<30 || matched<visible*.8)return null;
            // Bright reflections also contain straight white runs. Confirm the
            // stripe and its inner dark gap on the observed sides; the inferred
            // fourth side is not a required measurement.
            if(partial && !BorderTracker.ObservedBandsMatch(pixels,width,height,corners,distortion,game,threshold,observedMask))return null;
            double[] inverse=Projection.Fit(corners,ScreenCoordinates.UnitCorners);
            if(inverse==null)return null;
            PointF[] raw=new PointF[4];for(int i=0;i<4;i++)raw[i]=lens.Distort(corners[i]);
            return new BorderObservation { Corners=corners,ImageCorners=raw,Distortion=distortion,Partial=partial,
                Aim=Projection.Apply(inverse,new PointF(width/2f,height/2f)),Confidence=.5*matched/visible };
        }

        internal static bool IsWithinSideSpan(PointF uv,int edge)
        {
            if(!float.IsFinite(uv.X) || !float.IsFinite(uv.Y))return false;
            double along=edge==0?uv.X:edge==1?uv.Y:edge==2?1-uv.X:1-uv.Y;
            return along>=0 && along<=1;
        }

        internal BorderObservation Detect(byte[] pixels, int imageWidth, int imageHeight, byte[] white, int threshold, double distortion, ReferenceLandmark reference)
        {
            Reason = "The centre reference target is unavailable.";
            if (reference == null || reference.Screen.Width <= 0 || reference.Screen.Height <= 0) return null;
            width = imageWidth; height = imageHeight; maskWidth = width / 2; maskHeight = height / 2;
            if (component == null || component.Length != white.Length || colored.Length != width * height)
            { component = new byte[white.Length]; colored = new byte[width * height]; queue = new int[width * height]; largest = new int[white.Length]; }
            lens = new LensProjection(width, height, distortion);
            PointF center;
            if (!LargestComponent(white, out center)) { Reason = "The white screen border could not be detected."; return null; }
            PlaneGeometry.Line[] lines = MeasureLines(pixels, threshold, center);
            int count = 0;
            foreach (PlaneGeometry.Line line in lines) if (line != null) count++;
            if (count < 3) { Reason = "Three screen edges could not be detected."; return null; }
            // Four measured sides provide eight constraints; do not additionally require target appearance or uncalibrated focal length.
            if (count == 4)
            {
                BorderObservation measured = FromFourLines(lines, pixels, threshold, distortion);
                if (measured != null) { Reason = null; return measured; }
            }
            double bestScore = double.MaxValue;
            BorderObservation best = null;
            foreach (int brightness in new[] { 25, 50, 80 })
            {
                foreach (Marker marker in FindMarkers(pixels, brightness, lines))
                foreach (PointF observed in MarkerCenters(marker))
                for (int omitted = 0; omitted < 4; omitted++)
                {
                    if (count == 3 && lines[omitted] != null) continue;
                    double[] h = PlaneGeometry.Fit(lines, omitted, reference.Position, observed, new Size(width, height));
                    if (h == null || !PlaneGeometry.IsAdmissible(h, reference.Screen.Width / (double)reference.Screen.Height, new Size(width, height))) continue;
                    PointF[] corners = Corners(h);
                    if (corners == null || !DarkInterior(pixels, h, threshold)) continue;
                    double shape = ShapeError(h, marker, reference);
                    if (shape > 16) continue;
                    double signature = Signature(h, reference, pixels);
                    if (signature < 0) continue;
                    double score = shape + signature;
                    foreach (PlaneGeometry.Line line in lines) if (line != null) score += line.Rms * line.Rms;
                    if (score >= bestScore) continue;
                    PointF[] raw = new PointF[4];
                    for (int i = 0; i < 4; i++) raw[i] = lens.Distort(corners[i]);
                    double[] inverse = Projection.Fit(corners, ScreenCoordinates.UnitCorners);
                    if (inverse == null) continue;
                    bestScore = score;
                    best = new BorderObservation { Corners = corners, ImageCorners = raw, Distortion = distortion,
                        Aim = Projection.Apply(inverse, new PointF(width / 2f, height / 2f)),
                        Partial = true, ReferenceAssisted = true, Confidence = 1 / (1 + score) };
                }
            }
            Reason = best != null ? null : "The three edges do not match the target position and size.";
            return best;
        }

        private bool LargestComponent(byte[] white, out PointF center, bool game = false, int maximum = int.MaxValue)
        {
            for (int i = 0; i < white.Length; i++) component[i] = white[i] == 0 ? (byte)0 : (byte)1;
            int best = 0;
            for (int seed = 0; seed < component.Length; seed++)
            {
                if (component[seed] != 1) continue;
                int head = 0, tail = 1, left = maskWidth, right = 0, top = maskHeight, bottom = 0;
                queue[0] = seed; component[seed] = 2;
                while (head < tail)
                {
                    int p = queue[head++], x = p % maskWidth, y = p / maskWidth;
                    left = Math.Min(left, x); right = Math.Max(right, x); top = Math.Min(top, y); bottom = Math.Max(bottom, y);
                    for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int nx = x + dx, ny = y + dy;
                        if (nx < 0 || ny < 0 || nx >= maskWidth || ny >= maskHeight) continue;
                        int next = ny * maskWidth + nx;
                        if (component[next] != 1) continue;
                        component[next] = 2; queue[tail++] = next;
                    }
                }
                if (tail <= best || tail >= maximum || tail > white.Length * (game ? .97 : 1.0/3) || right - left < 30 || bottom - top < 30) continue;
                best = tail; Array.Copy(queue, largest, tail); minX = left; maxX = right; minY = top; maxY = bottom;
            }
            Array.Clear(component, 0, component.Length);
            double sx = 0, sy = 0;
            for (int i = 0; i < best; i++) { int p = largest[i]; component[p] = 1; sx += p % maskWidth * 2; sy += p / maskWidth * 2; }
            center = best == 0 ? new PointF() : lens.Rectify(new PointF((float)(sx / best), (float)(sy / best)));
            componentSize=best;
            if (best >= 60) IncludeClippedFragments(white, game);
            return best >= 60;
        }

        // When corners leave the image, sides of the same border become separate connected components.
        // Measure thin fragments touching the image boundary outside the largest component; validate plane and bands later.
        private void IncludeClippedFragments(byte[] white, bool game)
        {
            for (int y = 0; y < maskHeight; y++)
            for (int x = 0; x < maskWidth; x++)
            {
                int seed = y * maskWidth + x;
                if (white[seed] == 0 || component[seed] != 0) continue;
                int head = 0, tail = 1, left = x, right = x, top = y, bottom = y;
                queue[0] = seed; component[seed] = 2;
                while (head < tail)
                {
                    int p = queue[head++], px = p % maskWidth, py = p / maskWidth;
                    left = Math.Min(left, px); right = Math.Max(right, px); top = Math.Min(top, py); bottom = Math.Max(bottom, py);
                    for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int nx = px + dx, ny = py + dy;
                        if (nx < 0 || nx >= maskWidth || ny < 0 || ny >= maskHeight) continue;
                        int next = ny * maskWidth + nx;
                        if (white[next] == 0 || component[next] != 0) continue;
                        component[next] = 2; queue[tail++] = next;
                    }
                }
                int length = Math.Max(right - left, bottom - top), breadth = Math.Min(right - left, bottom - top);
                bool clipped = left <= 1 || top <= 1 || right >= maskWidth - 2 || bottom >= maskHeight - 2;
                // Motion blur can disconnect white bands at corners; do not require every fragment to touch the image boundary.
                bool extends = left < minX - 1 || right > maxX + 1 || top < minY - 1 || bottom > maxY + 1;
                bool nearby = game && extends && left <= maxX + maskWidth / 4 && right >= minX - maskWidth / 4 &&
                    top <= maxY + maskHeight / 3 && bottom >= minY - maskHeight / 3;
                if ((!clipped && !nearby) || tail < 20 || length < 20 || length < 3 * breadth) continue;
                for (int i = 0; i < tail; i++) component[queue[i]] = 1;
            }
            for (int i = 0; i < component.Length; i++) if (component[i] == 2) component[i] = 0;
        }


        private PlaneGeometry.Line[] MeasureLines(byte[] pixels, int threshold, PointF center, bool outerOnly = false)
        {
            double[] nx = { 0, 1, 0, -1 }, ny = { -1, 0, 1, 0 };
            if (OrientationCorners != null && OrientationCorners.Length == 4)
                for (int i = 0; i < 4; i++)
                {
                    PointF a = OrientationCorners[i], b = OrientationCorners[(i + 1) % 4];
                    double dx = b.X - a.X, dy = b.Y - a.Y, length = Math.Sqrt(dx * dx + dy * dy);
                    if (length > 1) { nx[i] = dy / length; ny[i] = -dx / length; }
                }
            int[] stepX = new int[4], stepY = new int[4], insideX = new int[4], insideY = new int[4];
            for (int i = 0; i < 4; i++)
            {
                stepX[i] = Math.Abs(nx[i]) < 0.382683 ? 0 : Math.Sign(nx[i]);
                stepY[i] = Math.Abs(ny[i]) < 0.382683 ? 0 : Math.Sign(ny[i]);
                // Preserve thin distant bands; check one half-resolution pixel inward instead of requiring a four-pixel margin.
                insideX[i] = (int)Math.Round(nx[i]); insideY[i] = (int)Math.Round(ny[i]);
            }
            foreach (List<PointF> points in edgePoints) points.Clear();
            for (int y = 2; y < maskHeight - 2; y++)
            for (int x = 2; x < maskWidth - 2; x++)
            {
                if (component[y * maskWidth + x] == 0) continue;
                for (int edge = 0; edge < 4; edge++)
                {
                    int dx = stepX[edge], dy = stepY[edge];
                    if (component[(y + dy) * maskWidth + x + dx] != 0 ||
                        component[(y - insideY[edge]) * maskWidth + x - insideX[edge]] == 0) continue;
                    PointF p = BorderTracker.Boundary(pixels, width, height, x * 2, y * 2, dx, dy, threshold);
                    edgePoints[edge].Add(lens.Rectify(new PointF(p.X * 2, p.Y * 2)));
                }
            }
            random = 7625;
            PlaneGeometry.Line[] lines = new PlaneGeometry.Line[4];
            for (int i = 0; i < 4; i++)
            {
                List<PointF> points=edgePoints[i];
                if(outerOnly)
                {
                    // If a flash connects to the thresholded border, measure the outer envelope rather than the game-image inner edge.
                    Dictionary<int,PointF> envelope=new Dictionary<int,PointF>();
                    foreach(PointF p in points)
                    {
                        int bin=(int)Math.Floor((-ny[i]*p.X+nx[i]*p.Y)/2);
                        PointF prior;
                        if(!envelope.TryGetValue(bin,out prior) || nx[i]*p.X+ny[i]*p.Y>nx[i]*prior.X+ny[i]*prior.Y)envelope[bin]=p;
                    }
                    points=new List<PointF>(envelope.Values);
                }
                lines[i] = FitLine(points, nx[i], ny[i], center);
            }
            measuredLines = lines;
            return lines;
        }

        private int Next(int count) { random = unchecked(random * 1664525 + 1013904223); return (int)(random % (uint)count); }

        private PlaneGeometry.Line FitLine(List<PointF> points, double nx, double ny, PointF center)
        {
            // Remove opposite-side inner edges from RANSAC so short measured top-edge segments are not overwhelmed.
            List<PointF> outward = new List<PointF>();
            foreach (PointF point in points)
                if ((point.X - center.X) * nx + (point.Y - center.Y) * ny > 10) outward.Add(point);
            points = outward;
            if (points.Count < 20) return null;
            double bestX = 0, bestY = 0, bestC = 0;
            int best = 0;
            for (int trial = 0; trial < 128; trial++)
            {
                PointF a = points[Next(points.Count)], b = points[Next(points.Count)];
                double dx = b.X - a.X, dy = b.Y - a.Y, length = Math.Sqrt(dx * dx + dy * dy);
                if (length < 30) continue;
                double x = dy / length, y = -dx / length;
                if (x * nx + y * ny < 0) { x = -x; y = -y; }
                if (x * nx + y * ny < 0.85) continue;
                double c = -(x * a.X + y * a.Y);
                if (x * center.X + y * center.Y + c > -10) continue;
                int count = 0;
                foreach (PointF p in points) if (Math.Abs(x * p.X + y * p.Y + c) < 1.5) count++;
                if (count > best) { best = count; bestX = x; bestY = y; bestC = c; }
            }
            if (best < 20) return null;
            double sx = 0, sy = 0, xx = 0, xy = 0, yy = 0;
            int found = 0;
            foreach (PointF p in points)
            {
                if (Math.Abs(bestX * p.X + bestY * p.Y + bestC) >= 1.5) continue;
                found++; sx += p.X; sy += p.Y; xx += p.X * (double)p.X; xy += p.X * (double)p.Y; yy += p.Y * (double)p.Y;
            }
            double mx = sx / found, my = sy / found;
            double angle = 0.5 * Math.Atan2(2 * (xy / found - mx * my), xx / found - mx * mx - yy / found + my * my);
            double normalX = -Math.Sin(angle), normalY = Math.Cos(angle);
            if (normalX * nx + normalY * ny < 0) { normalX = -normalX; normalY = -normalY; }
            double intercept = -(normalX * mx + normalY * my), min = double.MaxValue, max = double.MinValue, error = 0;
            foreach (PointF p in points)
            {
                if (Math.Abs(bestX * p.X + bestY * p.Y + bestC) >= 1.5) continue;
                double position = -normalY * p.X + normalX * p.Y, d = normalX * p.X + normalY * p.Y + intercept;
                min = Math.Min(min, position); max = Math.Max(max, position); error += d * d;
            }
            if (max - min < 40 || normalX * center.X + normalY * center.Y + intercept > -10) return null;
            double centerShift=(max+min)*.5-(-normalY*mx+normalX*my);
            return new PlaneGeometry.Line(normalX, normalY, intercept, found, Math.Sqrt(error / found), max - min,
                new PointF((float)(mx-normalY*centerShift),(float)(my+normalX*centerShift)));
        }

        private BorderObservation FromFourLines(PlaneGeometry.Line[] lines, byte[] pixels, int threshold, double distortion)
        {
            PointF[] intersections = new PointF[4];
            double score = 0;
            for (int i = 0; i < 4; i++)
            {
                PointF? p = PlaneGeometry.Intersection(lines[(i + 3) % 4], lines[i]);
                if (!p.HasValue) return null;
                intersections[i] = p.Value; score += lines[i].Rms * lines[i].Rms;
            }
            double[] h = Projection.Fit(ScreenCoordinates.UnitCorners, intersections);
            if (h == null || Corners(h) == null || !DarkInterior(pixels, h, threshold)) return null;
            // Recheck each visible line segment in the original image; reject point bounding boxes and unrelated short lines.
            for (int edge = 0; edge < 4; edge++)
            {
                PointF a = intersections[edge], b = intersections[(edge + 1) % 4];
                int visible = 0, supported = 0;
                for (int sample = 0; sample < 48; sample++)
                {
                    float t = (sample + 0.5f) / 48;
                    PointF raw = lens.Distort(new PointF(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t));
                    int x = (int)Math.Round(raw.X), y = (int)Math.Round(raw.Y);
                    if (x < 2 || y < 2 || x >= width - 2 || y >= height - 2) continue;
                    visible++; bool found = false;
                    for (int dy = -2; dy <= 2 && !found; dy++)
                    for (int dx = -2; dx <= 2; dx++)
                    {
                        int offset = ((y + dy) * width + x + dx) * 4;
                        if (Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2])) >= threshold) { found = true; break; }
                    }
                    if (found) supported++;
                }
                if (visible < 5 || supported < visible * 0.85) return null;
            }
            double[] inverse = Projection.Fit(intersections, ScreenCoordinates.UnitCorners);
            if (inverse == null) return null;
            PointF[] rawCorners = new PointF[4];
            for (int i = 0; i < 4; i++) rawCorners[i] = lens.Distort(intersections[i]);
            // Use this only to check saved aim, not as a measurement mixed into the original five-point calibration.
            return new BorderObservation { Corners = intersections, ImageCorners = rawCorners, Distortion = distortion,
                Aim = Projection.Apply(inverse, new PointF(width / 2f, height / 2f)), Partial = true,
                ReferenceAssisted = false, Confidence = 1 / (1 + score) };
        }

        private sealed class Marker
        {
            internal PointF Center;
            internal Rectangle Bounds;
        }

        private IEnumerable<PointF> MarkerCenters(Marker marker)
        {
            // A thin low-resolution cross's bounding-box center can differ from its true center by one pixel.
            // Generate candidates within the measured interval, then apply all existing circle/arm and plane constraints.
            PointF raw = lens.Distort(marker.Center);
            yield return marker.Center;
            for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
                if (dx != 0 || dy != 0) yield return lens.Rectify(new PointF(raw.X + dx, raw.Y + dy));
        }

        private List<Marker> FindMarkers(byte[] pixels, int brightness, PlaneGeometry.Line[] lines)
        {
            Array.Clear(colored, 0, colored.Length);
            for (int y = minY * 2; y <= Math.Min(height - 1, maxY * 2); y++)
            for (int x = minX * 2; x <= Math.Min(width - 1, maxX * 2); x++)
            {
                int offset = (y * width + x) * 4, b = pixels[offset], g = pixels[offset + 1], r = pixels[offset + 2];
                if ((r > brightness && r * 100 > g * 135 && r * 100 > b * 135) ||
                    (g > brightness && g * 100 > r * 135 && g * 100 > b * 135)) colored[y * width + x] = 1;
            }
            List<Marker> result = new List<Marker>();
            for (int seed = 0; seed < colored.Length; seed++)
            {
                if (colored[seed] != 1) continue;
                int head = 0, tail = 1, left = width, right = 0, top = height, bottom = 0;
                queue[0] = seed; colored[seed] = 2;
                while (head < tail)
                {
                    int p = queue[head++], x = p % width, y = p / width;
                    left = Math.Min(left, x); right = Math.Max(right, x); top = Math.Min(top, y); bottom = Math.Max(bottom, y);
                    // A thin cross can split across one dark pixel; count original colored pixels but merge across those gaps.
                    for (int dy = -2; dy <= 2; dy++)
                    for (int dx = -2; dx <= 2; dx++)
                    {
                        int px = x + dx, py = y + dy;
                        if (px < 0 || py < 0 || px >= width || py >= height) continue;
                        int next = py * width + px;
                        if (colored[next] != 1) continue;
                        colored[next] = 2; queue[tail++] = next;
                    }
                }
                int w = right - left + 1, h = bottom - top + 1;
                if (tail < 6 || w < 5 || h < 5 || w > h * 2.5 || h > w * 2.5 || w * h > width * height / 10) continue;
                PointF center = lens.Rectify(new PointF((left + right) / 2f, (top + bottom) / 2f));
                bool inside = true;
                foreach (PlaneGeometry.Line line in lines) if (line != null && line.At(center) > -3) inside = false;
                if (inside) result.Add(new Marker { Center = center, Bounds = new Rectangle(left, top, w, h) });
            }
            result.Sort((a, b) => (b.Bounds.Width * b.Bounds.Height).CompareTo(a.Bounds.Width * a.Bounds.Height));
            if (result.Count > 12) result.RemoveRange(12, result.Count - 12);
            return result;
        }

        private PointF[] Corners(double[] h)
        {
            PointF[] corners = new PointF[4];
            for (int i = 0; i < 4; i++)
            {
                PointF uv = ScreenCoordinates.UnitCorners[i];
                if (h[6] * uv.X + h[7] * uv.Y + 1 < 0.02) return null;
                corners[i] = Projection.Apply(h, uv);
                if (float.IsNaN(corners[i].X) || float.IsNaN(corners[i].Y) || Math.Abs(corners[i].X) > width * 20 || Math.Abs(corners[i].Y) > height * 20) return null;
            }
            double area = 0;
            for (int i = 0; i < 4; i++)
            {
                PointF a = corners[i], b = corners[(i + 1) % 4], c = corners[(i + 2) % 4];
                if ((b.X - a.X) * (double)(c.Y - b.Y) - (b.Y - a.Y) * (double)(c.X - b.X) <= 0) return null;
                area += a.X * (double)b.Y - a.Y * (double)b.X;
            }
            return area > width * height * 0.03 && area < width * height * 200 ? corners : null;
        }

        private bool DarkInterior(byte[] pixels, double[] h, int threshold)
        {
            int seen = 0, white = 0;
            for (int y = 1; y <= 5; y++)
            for (int x = 1; x <= 5; x++)
            {
                PointF p = lens.Distort(Projection.Apply(h, new PointF(x / 6f, y / 6f)));
                int px = (int)Math.Round(p.X), py = (int)Math.Round(p.Y);
                if (px < 0 || py < 0 || px >= width || py >= height) continue;
                int offset = (py * width + px) * 4;
                seen++; if (Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2])) >= threshold) white++;
            }
            return seen >= 6 && white <= seen / 4;
        }

        private double ShapeError(double[] h, Marker marker, ReferenceLandmark reference)
        {
            double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
            float dx = 36f / reference.Screen.Width, dy = 36f / reference.Screen.Height;
            PointF uv = reference.Position;
            foreach (PointF p in new[] { new PointF(uv.X - dx, uv.Y), new PointF(uv.X + dx, uv.Y), new PointF(uv.X, uv.Y - dy), new PointF(uv.X, uv.Y + dy) })
            {
                PointF raw = lens.Distort(Projection.Apply(h, p));
                minX = Math.Min(minX, raw.X); maxX = Math.Max(maxX, raw.X); minY = Math.Min(minY, raw.Y); maxY = Math.Max(maxY, raw.Y);
            }
            double span = Math.Max(maxX - minX, maxY - minY);
            if (span < 8 || double.IsNaN(span) || double.IsInfinity(span)) return double.MaxValue;
            double sigma = Math.Max(1, span * 0.08);
            double a = marker.Bounds.Left - 0.5 - minX, b = marker.Bounds.Right - 0.5 - maxX;
            double c = marker.Bounds.Top - 0.5 - minY, d = marker.Bounds.Bottom - 0.5 - maxY;
            return (a * a + b * b + c * c + d * d) / (sigma * sigma);
        }

        // Color/bounds also select text and green preview borders; verify the actual cross arms and circumference.
        private double Signature(double[] h, ReferenceLandmark reference, byte[] pixels)
        {
            if (!Ink(h, reference.Position, pixels)) return -1;
            int arms = 0, ring = 0;
            for (int direction = 0; direction < 4; direction++)
            for (int distance = 8; distance <= 32; distance += 8)
            {
                float x = reference.Position.X, y = reference.Position.Y;
                if (direction < 2) x += (direction == 0 ? -1 : 1) * distance / (float)reference.Screen.Width;
                else y += (direction == 2 ? -1 : 1) * distance / (float)reference.Screen.Height;
                if (Ink(h, new PointF(x, y), pixels)) arms++;
            }
            for (int sample = 0; sample < 16; sample++)
            {
                double angle = sample * Math.PI / 8;
                PointF uv = new PointF(reference.Position.X + (float)(25 * Math.Cos(angle) / reference.Screen.Width),
                    reference.Position.Y + (float)(25 * Math.Sin(angle) / reference.Screen.Height));
                if (Ink(h, uv, pixels)) ring++;
            }
            return arms >= 11 && ring >= 10 ? (32 - arms - ring) / 4.0 : -1;
        }

        private bool Ink(double[] h, PointF uv, byte[] pixels)
        {
            PointF point = lens.Distort(Projection.Apply(h, uv));
            int x = (int)Math.Round(point.X), y = (int)Math.Round(point.Y);
            for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                int px = x + dx, py = y + dy;
                if (px < 0 || py < 0 || px >= width || py >= height) continue;
                int offset = (py * width + px) * 4, b = pixels[offset], g = pixels[offset + 1], r = pixels[offset + 2];
                if ((r > 25 && r * 100 > g * 135 && r * 100 > b * 135) || (g > 25 && g * 100 > r * 135 && g * 100 > b * 135)) return true;
            }
            return false;
        }
    }
}
