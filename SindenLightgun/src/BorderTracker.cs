using System;
using System.Collections.Generic;
using System.Drawing;

namespace SindenLightgun
{
    internal sealed class BorderObservation
    {
        internal PointF[] Corners;
        internal PointF[] ImageCorners;
        internal PointF Aim;
        internal double Confidence;
        internal double Distortion;
        internal bool Partial;
        internal bool ReferenceAssisted;
        internal bool TwoEdgeAssisted;
        internal double[] SegmentState;
        internal bool WhiteSegments;
        internal bool VerifiedPattern;
        internal bool VerifiedMotion;
        internal bool ReacquiredOrientation;
        internal int CodedEdges;
        internal string TrackingModel;
    }

    internal sealed class GameBorderHint
    {
        internal readonly float Width, Height, Band, Gap;
        internal readonly CameraOptics Optics;
        internal volatile AimOffset Offset = AimOffset.Center;
        internal volatile GameDisplay CalibrationDisplay;
        internal readonly int PatternVersion;
        internal readonly Action<PlaneGeometry.Camera,double> Calibrated;
        internal GameBorderHint(float width, float height, float band, float gap, CameraOptics optics = null, Action<PlaneGeometry.Camera,double> calibrated = null, int patternVersion = 0)
        { Width = width; Height = height; Band = band; Gap = gap; Optics=optics; Calibrated=calibrated; PatternVersion=patternVersion; }
        internal bool Same(GameDisplay display)
        { return Width == display.Width && Height == display.Height && Band == display.Band && Gap == display.Gap && PatternVersion == display.PatternVersion; }
        // For bright game images, inspect the black gap inside the border rather than the whole interior.
        internal PointF GapSample(int sample)
        {
            float x = (Band + Gap * .5f) / Width, y = (Band + Gap * .5f) / Height;
            float along = (sample % 9 + 1) / 10f;
            return sample < 9 ? new PointF(along, y) : sample < 18 ? new PointF(1 - x, along) :
                sample < 27 ? new PointF(along, 1 - y) : new PointF(x, along);
        }
    }

    // Validate the dark setup interior or the reserved gap between the border and the game image.
    internal sealed class BorderTracker
    {
        private byte[] mask;
        private int[] queue;
        private int[] left;
        private int[] right;
        private int[] top, bottom;
        private int width, height;
        internal GameBorderHint GameBorder;
        internal PointF[] OrientationCorners;
        internal double? PreferredDistortion;
        internal int Threshold { get; private set; }
        internal byte[] Mask { get { return mask; } }
        internal int MaskWidth { get { return width; } }
        internal int MaskHeight { get { return height; } }

        private bool rejectedSolidCandidate;
        internal bool DimRetryDeferred { get; private set; }

        internal BorderObservation Detect(byte[] bgra, int imageWidth, int imageHeight, bool deferAfterSolid = false)
        {
            pooledThreshold = 0;
            rejectedSolidCandidate = false;
            DimRetryDeferred = false;
            BorderObservation found=DetectCore(bgra,imageWidth,imageHeight,1,false);
            if(found!=null || GameBorder==null)return found;
            DimRetryDeferred = deferAfterSolid && rejectedSolidCandidate;
            return DimRetryDeferred ? null : DetectDim(bgra, imageWidth, imageHeight);
        }

        internal BorderObservation DetectDim(byte[] bgra, int imageWidth, int imageHeight)
        {
            DimRetryDeferred = false;
            // Thin peripheral stripes can be darker than the brightest side of the TV.
            // Keep the same four-side, black-gap and coded-border verification on retries.
            BorderObservation found=DetectCore(bgra,imageWidth,imageHeight,.8,true);
            if(found!=null)return found;
            found=DetectCore(bgra,imageWidth,imageHeight,.75,true);
            return found ?? DetectCore(bgra,imageWidth,imageHeight,.65,true);
        }
        private readonly PointF[][] refinePointSets=new PointF[22][];
        private readonly bool[] refineValid=new bool[22];
        private readonly double[] refineDistortions=new double[22];
        private List<PointF> refineMeasurements;
        private readonly double[,] refineLines=new double[4,3];
        private bool pooledMask;
        private byte[] pooledBrightness;
        private int pooledThreshold;
        private BorderObservation DetectCore(byte[] bgra, int imageWidth, int imageHeight, double thresholdFactor, bool preserveThinLines)
        {
            pooledMask=preserveThinLines;
            if (imageWidth < 32 || imageHeight < 32 || bgra == null || bgra.Length != checked(imageWidth * imageHeight * 4))
                throw new ArgumentException("The frame size does not match.");
            width = imageWidth / 2;
            height = imageHeight / 2;
            int size = width * height;
            if (mask == null || mask.Length != size || left.Length != height || top.Length != width)
            {
                mask = new byte[size]; queue = new int[size];
                left = new int[height]; right = new int[height]; top = new int[width]; bottom = new int[width];
            }
            // The darker retries use the same 2x2 maximum from this image. Preserve
            // that intensity plane while component labelling rewrites the binary mask.
            byte[] brightness = mask;
            int threshold;
            if (preserveThinLines)
            {
                if (pooledBrightness == null || pooledBrightness.Length != size) pooledBrightness = new byte[size];
                brightness = pooledBrightness;
                if (pooledThreshold == 0) pooledThreshold = ReadBrightness(bgra, imageWidth, brightness, true);
                threshold = pooledThreshold;
            }
            else threshold = ReadBrightness(bgra, imageWidth, brightness, false);
            threshold=Math.Max(90,(int)Math.Round(threshold*thresholdFactor));
            Threshold = threshold;
            for (int i = 0; i < size; i++) mask[i] = brightness[i] >= threshold ? (byte)1 : (byte)0;
            bool fragmented = GameBorder != null && GameBorder.PatternVersion >= 3;
            int[] aggregateLeft = null, aggregateRight = null, aggregateTop = null, aggregateBottom = null;
            int fragmentMinX = width, fragmentMaxX = -1, fragmentMinY = height, fragmentMaxY = -1;
            if (fragmented)
            {
                aggregateLeft = new int[height]; aggregateRight = new int[height]; aggregateTop = new int[width]; aggregateBottom = new int[width];
                Array.Fill(aggregateLeft, width); Array.Fill(aggregateRight, -1); Array.Fill(aggregateTop, height); Array.Fill(aggregateBottom, -1);
            }
            BorderObservation best = null;
            double second = 0;
            for (int seed = 0; seed < size; seed++)
            {
                if (mask[seed] != 1) continue;
                for (int y = 0; y < height; y++) { left[y] = width; right[y] = -1; }
                for (int x = 0; x < width; x++) { top[x] = height; bottom[x] = -1; }
                int head = 0, tail = 1, minX = width, maxX = 0, minY = height, maxY = 0;
                queue[0] = seed; mask[seed] = 2;
                while (head < tail)
                {
                    int pixel = queue[head++], x = pixel % width, y = pixel / width;
                    left[y] = Math.Min(left[y], x); right[y] = Math.Max(right[y], x);
                    top[x] = Math.Min(top[x], y); bottom[x] = Math.Max(bottom[x], y);
                    minX = Math.Min(minX, x); maxX = Math.Max(maxX, x);
                    minY = Math.Min(minY, y); maxY = Math.Max(maxY, y);
                    for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int nx = x + dx, ny = y + dy;
                        if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
                        int neighbour = ny * width + nx;
                        if (mask[neighbour] != 1) continue;
                        mask[neighbour] = 2; queue[tail++] = neighbour;
                    }
                }
                // Full-depth gaps split the frame into line segments and white L corners.
                // Pool their measured boundaries, then retain the same lens, quadrilateral,
                // white-segment and black-surround checks as for a connected frame.
                if (fragmented && tail >= 12 && Math.Max(maxX-minX, maxY-minY) >= 12 && minX > 0 && minY > 0 && maxX < width-1 && maxY < height-1 &&
                    (Math.Max(maxX-minX+1,maxY-minY+1) >= 3*Math.Min(maxX-minX+1,maxY-minY+1) || tail < (maxX-minX+1)*(maxY-minY+1)*.65))
                {
                    for (int i=0;i<tail;i++)
                    {
                        int x=queue[i]%width,y=queue[i]/width;
                        aggregateLeft[y]=Math.Min(aggregateLeft[y],x);aggregateRight[y]=Math.Max(aggregateRight[y],x);
                        aggregateTop[x]=Math.Min(aggregateTop[x],y);aggregateBottom[x]=Math.Max(aggregateBottom[x],y);
                    }
                    fragmentMinX=Math.Min(fragmentMinX,minX);fragmentMaxX=Math.Max(fragmentMaxX,maxX);
                    fragmentMinY=Math.Min(fragmentMinY,minY);fragmentMaxY=Math.Max(fragmentMaxY,maxY);
                }
                if (tail < 60 || maxX - minX < 40 || maxY - minY < 30) continue;
                // A border touching the camera boundary has an unmeasurable outer edge; use partial tracking.
                if (minX == 0 || minY == 0 || maxX == width - 1 || maxY == height - 1) continue;
                BorderObservation candidate = FitCurrentBounds(bgra, imageWidth, imageHeight, minX, maxX, minY, maxY);
                if (candidate == null) continue;
                double score = candidate.Confidence;
                if (best == null || score > best.Confidence)
                {
                    if (best != null) second = Math.Max(second, best.Confidence);
                    best = candidate;
                }
                else second = Math.Max(second, score);
            }
            if (best == null && fragmented && fragmentMaxX-fragmentMinX>=40 && fragmentMaxY-fragmentMinY>=30)
            {
                left=aggregateLeft;right=aggregateRight;top=aggregateTop;bottom=aggregateBottom;
                best=FitCurrentBounds(bgra,imageWidth,imageHeight,fragmentMinX,fragmentMaxX,fragmentMinY,fragmentMaxY);
            }
            // Do not commit an aim point when two similarly plausible candidates remain.
            return best != null && second < best.Confidence * 0.75 ? best : null;
        }

        private int ReadBrightness(byte[] bgra, int imageWidth, byte[] brightness, bool preserveThinLines)
        {
            int[] histogram = new int[256];
            for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
            {
                int pixel = (y * 2 * imageWidth + x * 2) * 4;
                int value = Math.Min(bgra[pixel], Math.Min(bgra[pixel + 1], bgra[pixel + 2]));
                if(preserveThinLines)
                {
                    int below = pixel + imageWidth * 4;
                    value = Math.Max(value, Math.Min(bgra[pixel+4], Math.Min(bgra[pixel+5], bgra[pixel+6])));
                    value = Math.Max(value, Math.Min(bgra[below], Math.Min(bgra[below+1], bgra[below+2])));
                    value = Math.Max(value, Math.Min(bgra[below+4], Math.Min(bgra[below+5], bgra[below+6])));
                }
                histogram[value]++;
                brightness[y * width + x] = (byte)value;
            }
            int high = 255, count = 0;
            while (high > 0 && count < brightness.Length / 50) count += histogram[high--];
            int threshold = Math.Max(90, Math.Min(200, high * 3 / 4));
            // Two white bands covering less than 2% of the image can make the background the white reference.
            // Only after a dark result, inspect the brightest 0.5%; do not tie band width to background area.
            if (GameBorder != null && threshold < 128)
            {
                high = 255; count = 0;
                while (high > 0 && count < brightness.Length / 200) count += histogram[high--];
                threshold = Math.Max(threshold, Math.Min(200, high * 3 / 4));
            }
            return threshold;
        }

        private BorderObservation FitCurrentBounds(byte[] bgra, int imageWidth, int imageHeight, int minX, int maxX, int minY, int maxY)
        {
            int size = width * height; int threshold = Threshold;
            List<PointF> points = new List<PointF>();
            for (int y = minY; y <= maxY; y++)
                if (right[y] >= 0) { points.Add(new PointF(left[y], y)); points.Add(new PointF(right[y], y)); }
            List<PointF> hull = Hull(points);
            double hullArea = Area(hull);
            if (hullArea < size * 0.015 || hullArea > size * 0.97 || hull.Count < 4) return null;
            List<PointF> measurements = new List<PointF>();
            for (int y = minY; y <= maxY; y++)
                if (right[y] >= 0)
                {
                    measurements.Add(MeasuredBoundary(bgra, imageWidth, imageHeight, left[y] * 2, y * 2, -1, 0, threshold));
                    measurements.Add(MeasuredBoundary(bgra, imageWidth, imageHeight, right[y] * 2, y * 2, 1, 0, threshold));
                }
            for (int x = minX; x <= maxX; x++)
                if (bottom[x] >= 0)
                {
                    measurements.Add(MeasuredBoundary(bgra, imageWidth, imageHeight, x * 2, top[x] * 2, 0, -1, threshold));
                    measurements.Add(MeasuredBoundary(bgra, imageWidth, imageHeight, x * 2, bottom[x] * 2, 0, 1, threshold));
                }
            QuadFit fit = FitLens(hull, measurements, bgra, imageWidth, imageHeight);
            if (fit == null) return null;
            double score = fit.Coverage * (hullArea / size);
            PointF[] full = new PointF[4], imageCorners = new PointF[4];
            LensProjection lens = new LensProjection(width, height, fit.Distortion);
            for (int i = 0; i < 4; i++)
            {
                full[i] = new PointF(fit.Corners[i].X * 2, fit.Corners[i].Y * 2);
                PointF raw = lens.Distort(fit.Corners[i]); imageCorners[i] = new PointF(raw.X * 2, raw.Y * 2);
            }
            if (GameBorder?.PatternVersion >= 3)
            {
                if (HasSolidSides(bgra, imageWidth, imageHeight, fit.GameProjection,
                    new LensProjection(imageWidth, imageHeight, fit.Distortion), GameBorder, threshold))
                {
                    rejectedSolidCandidate = true;
                    return null;
                }
            }
            double[] matrix = Projection.Fit(full, new PointF[] { new PointF(0, 0), new PointF(1, 0), new PointF(1, 1), new PointF(0, 1) });
            if (matrix == null) return null;
            return new BorderObservation { Corners = full, ImageCorners = imageCorners, Distortion = fit.Distortion, ReacquiredOrientation = fit.ReacquiredOrientation,
                Aim = Projection.Apply(matrix, new PointF(imageWidth / 2f, imageHeight / 2f)), Confidence = score };
        }

        // The coded frame has three full-depth cuts on every edge, in any rotation.
        // A continuous bright line on two resolved sides identifies an unrelated
        // rectangle. Reject it before it can suppress the pooled fragment fit.
        internal static bool HasSolidSides(byte[] pixels, int width, int height, double[] projection,
            LensProjection lens, GameBorderHint game, int threshold)
        {
            int solid = 0;
            for (int edge = 0; edge < 4; edge++)
            {
                PointF At(double along) => lens.Distort(Projection.Apply(projection, CodedBorderPattern.Point(edge, along, .5, game)));
                // Sample an existing grid point in the first cut before checking the rest.
                const int firstCutSample = 8;
                bool Bright(int sample)
                {
                    PointF p = At((sample + .5) / 48);
                    return ProfileValue(pixels, width, height, p.X, p.Y, 0) >= threshold;
                }
                if (!Bright(firstCutSample)) continue;
                PointF start = At(0), end = At(1);
                double dx = end.X - start.X, dy = end.Y - start.Y;
                if (dx * dx + dy * dy < 100 * 100) continue;
                bool continuous = true;
                for (int sample = 0; sample < 48; sample++)
                {
                    if (sample != firstCutSample && !Bright(sample))
                    {
                        continuous = false;
                        break;
                    }
                }
                if (continuous && ++solid >= 2) return true;
            }
            return false;
        }

        private sealed class QuadFit
        {
            internal PointF[] Corners;
            internal double Coverage, Distortion, Error;
            internal double[] GameProjection;
            internal bool ReacquiredOrientation;
        }

        // Only a rejected prior may use this path. Identify the complete, unclipped
        // frame from its current cuts without another image scan or historical pose.
        private bool TryCodedOrientation(PointF[] corners, byte[] pixels, int imageWidth, int imageHeight, double distortion, out PointF[] oriented)
        {
            oriented = null;
            if (GameBorder == null || GameBorder.PatternVersion < 3 || OrientationCorners == null) return false;
            var lens = new LensProjection(width, height, distortion);
            foreach (PointF corner in corners)
            {
                PointF raw = lens.Distort(corner);
                if (raw.X <= 2 || raw.Y <= 2 || raw.X >= width - 3 || raw.Y >= height - 3) return false;
            }
            for (int shift = 0; shift < 4; shift++)
            {
                var full = new PointF[4];
                for (int i = 0; i < 4; i++) full[i] = new PointF(corners[(i + shift) % 4].X * 2, corners[(i + shift) % 4].Y * 2);
                if (!CodedIdentityMatch(pixels, imageWidth, imageHeight, full, distortion, GameBorder, Threshold, 3, 6) ||
                    !GameBandsMatch(pixels, imageWidth, imageHeight, full, distortion, GameBorder, Threshold) ||
                    !DarkGameGap(pixels, imageWidth, imageHeight, full, distortion, GameBorder, Threshold)) continue;
                if (oriented != null) { oriented = null; return false; }
                oriented = new PointF[4];
                for (int i = 0; i < 4; i++) oriented[i] = corners[(i + shift) % 4];
            }
            return oriented != null;
        }

        internal bool RecheckOrientation(BorderObservation observation, byte[] pixels, int imageWidth, int imageHeight)
        {
            if (CodedIdentityMatch(pixels, imageWidth, imageHeight, observation.Corners, observation.Distortion, GameBorder, Threshold, 3, 6)) return false;
            var half = new PointF[4];
            for (int i = 0; i < 4; i++) half[i] = new PointF(observation.Corners[i].X * .5f, observation.Corners[i].Y * .5f);
            if (!TryCodedOrientation(half, pixels, imageWidth, imageHeight, observation.Distortion, out PointF[] oriented)) return false;
            for (int shift = 1; shift < 4; shift++)
                if (oriented[0] == half[shift])
                {
                    var corners = new PointF[4]; var raw = new PointF[4];
                    for (int i = 0; i < 4; i++) { corners[i] = observation.Corners[(i + shift) % 4]; raw[i] = observation.ImageCorners[(i + shift) % 4]; }
                    double[] inverse = Projection.Fit(corners, ScreenCoordinates.UnitCorners);
                    if (inverse == null) return false;
                    observation.Corners = corners; observation.ImageCorners = raw;
                    observation.Aim = Projection.Apply(inverse, new PointF(imageWidth / 2f, imageHeight / 2f));
                    observation.ReacquiredOrientation = true;
                    return true;
                }
            return false;
        }

        private double Coverage(PointF[] corners, LensProjection lens)
        {
            double coverage = 1;
            for (int edge = 0; edge < 4; edge++)
            {
                int covered = 0, expected = 0;
                for (int step = 0; step < 64; step++)
                {
                    float t = step / 63f;
                    if (CodedBorderPattern.IsGap(edge, t, GameBorder)) continue;
                    expected++;
                    PointF a = corners[edge], b = corners[(edge + 1) % 4];
                    PointF raw = lens.Distort(new PointF(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t));
                    int x = (int)Math.Round(raw.X), y = (int)Math.Round(raw.Y);
                    bool white = false;
                    for (int dy = -2; dy <= 2; dy++)
                    for (int dx = -2; dx <= 2; dx++)
                        if (x + dx >= 0 && x + dx < width && y + dy >= 0 && y + dy < height)
                            white |= mask[(y + dy) * width + x + dx] != 0;
                    if (white) covered++;
                }
                coverage = Math.Min(coverage, covered / (double)Math.Max(1, expected));
            }
            return coverage;
        }

        // Refit each side from many measurements rather than only four thresholded contour extrema.
        private PointF[] RefineEdges(PointF[] corners, LensProjection lens, List<PointF> measurements, double distortion, int slot, out double error)
        {
            error = 0;
            double[] imageToFrame = GameBorder != null && GameBorder.PatternVersion >= 3 ? Projection.Fit(corners, ScreenCoordinates.UnitCorners) : null;
            // The alternate quadrilateral fit reuses the same edge measurements and lens trials.
            if(!ReferenceEquals(refineMeasurements,measurements)){refineMeasurements=measurements;Array.Clear(refineValid,0,refineValid.Length);}
            int measurementCount=measurements.Count;
            PointF[] points=refinePointSets[slot];
            if(points==null || points.Length<measurementCount){points=refinePointSets[slot]=new PointF[measurementCount];refineValid[slot]=false;}
            if(!refineValid[slot] || refineDistortions[slot]!=distortion)
            {
                for(int i=0;i<measurementCount;i++)points[i]=lens.Rectify(measurements[i]);
                refineValid[slot]=true;refineDistortions[slot]=distortion;
            }
            double[,] lines=refineLines;
            for (int edge = 0; edge < 4; edge++)
            {
                PointF a = corners[edge], b = corners[(edge + 1) % 4];
                double dx = b.X - a.X, dy = b.Y - a.Y, length2 = dx * dx + dy * dy;
                double length = Math.Sqrt(length2), sx = 0, sy = 0, xx = 0, xy = 0, yy = 0;
                int count = 0;
                double minT = 1, maxT = 0;
                for(int sample=0;sample<measurementCount;sample++)
                {
                    PointF p=points[sample];
                    double t = ((p.X - a.X) * dx + (p.Y - a.Y) * dy) / length2;
                    // Include residual lens curvature and compare distortion candidates using all measured points.
                    if (t < 0.08 || t > 0.92 || Math.Abs(Cross(a, b, p)) / length > Math.Max(3, length * 0.025)) continue;
                    if (imageToFrame != null)
                    {
                        PointF uv=Projection.Apply(imageToFrame,p);
                        double along=edge==0?uv.X:edge==1?uv.Y:edge==2?1-uv.X:1-uv.Y;
                        if(CodedBorderPattern.IsGap(edge,along,GameBorder))continue;
                    }
                    minT = Math.Min(minT, t); maxT = Math.Max(maxT, t);
                    count++; sx += p.X; sy += p.Y; xx += p.X * (double)p.X; xy += p.X * (double)p.Y; yy += p.Y * (double)p.Y;
                }
                if (count < Math.Max(12, length * 0.4) || minT > 0.2 || maxT < 0.8) return null;
                double mx = sx / count, my = sy / count;
                double vx = xx / count - mx * mx, vy = yy / count - my * my, vxy = xy / count - mx * my;
                double angle = 0.5 * Math.Atan2(2 * vxy, vx - vy);
                double nx = -Math.Sin(angle), ny = Math.Cos(angle);
                lines[edge, 0] = nx; lines[edge, 1] = ny; lines[edge, 2] = -(nx * mx + ny * my);
                // Compare lens candidates against the whole current stripe, not just
                // the low-residual subset used to initialize its line. Otherwise an
                // over-corrected arc can discard its middle and win on its endpoints.
                double validationError=0;int validationCount=0;
                for(int sample=0;sample<measurementCount;sample++)
                {
                    PointF p=points[sample];double t=((p.X-a.X)*dx+(p.Y-a.Y)*dy)/length2;
                    if(t<.08 || t>.92 || Math.Abs(Cross(a,b,p))/length>Math.Max(6,length*.05))continue;
                    if(imageToFrame!=null){PointF uv=Projection.Apply(imageToFrame,p);double along=edge==0?uv.X:edge==1?uv.Y:edge==2?1-uv.X:1-uv.Y;if(CodedBorderPattern.IsGap(edge,along,GameBorder))continue;}
                    double residual=nx*p.X+ny*p.Y+lines[edge,2];validationError+=Math.Min(9,residual*residual);validationCount++;
                }
                error+=validationCount>0?validationError/validationCount:Math.Max(0,nx*nx*vx+2*nx*ny*vxy+ny*ny*vy);
            }
            PointF[] result = new PointF[4];
            for (int i = 0; i < 4; i++)
            {
                int j = (i + 3) % 4;
                double det = lines[j, 0] * lines[i, 1] - lines[i, 0] * lines[j, 1];
                if (Math.Abs(det) < 0.15) return null;
                result[i] = new PointF((float)((lines[j, 1] * lines[i, 2] - lines[i, 1] * lines[j, 2]) / det),
                    (float)((lines[i, 0] * lines[j, 2] - lines[j, 0] * lines[i, 2]) / det));
                double dx = result[i].X - corners[i].X, dy = result[i].Y - corners[i].Y;
                if (dx * dx + dy * dy > 36) return null;
            }
            return result;
        }

        private PointF MeasuredBoundary(byte[] pixels,int width,int height,int x,int y,int dx,int dy,int threshold)
        {
            if(pooledMask)
            {
                int best=-1,bestX=x,bestY=y;
                for(int by=0;by<2;by++)for(int bx=0;bx<2;bx++)
                {int i=((y+by)*width+x+bx)*4;int light=Math.Min(pixels[i],Math.Min(pixels[i+1],pixels[i+2]));if(light>best){best=light;bestX=x+bx;bestY=y+by;}}
                x=bestX;y=bestY;
            }
            return Boundary(pixels,width,height,x,y,dx,dy,threshold);
        }
        internal static PointF Boundary(byte[] pixels, int width, int height, int x, int y, int dx, int dy, int threshold)
        {
            int offset = (y * width + x) * 4;
            int previous = Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2]));
            for (int step = 1; step <= 2; step++)
            {
                int px = x + step * dx, py = y + step * dy;
                if (px < 0 || py < 0 || px >= width || py >= height) break;
                offset = (py * width + px) * 4;
                int value = Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2]));
                if (value < threshold && previous >= threshold)
                {
                    double distance = step - 1 + (previous - threshold) / (double)(previous - value);
                    return new PointF((float)((x + dx * distance) / 2), (float)((y + dy * distance) / 2));
                }
                previous = value;
            }
            return new PointF(x / 2f, y / 2f);
        }

        private QuadFit FitLens(List<PointF> rawHull, List<PointF> measurements, byte[] pixels, int imageWidth, int imageHeight)
        {
            // Preserve real corners on curved wide contours; validate older candidates against the same bands and edges.
            return FitLens(rawHull, measurements, pixels, imageWidth, imageHeight, true) ??
                FitLens(rawHull, measurements, pixels, imageWidth, imageHeight, false);
        }

        // Maximize the areas of two triangles sharing a diagonal. Convex-hull searches advance monotonically in O(n^2).
        // Removing small triangles greedily can keep a curved side point while discarding a real corner.
        private static List<PointF> LargestQuad(List<PointF> hull)
        {
            if (hull.Count <= 4) return hull;
            double largestArea = 0;
            int first = 0, second = 1, third = 2, fourth = 3;
            for (int i = 0; i < hull.Count - 3; i++)
            {
                int j = i + 1, l = i + 3;
                for (int k = i + 2; k < hull.Count - 1; k++)
                {
                    while (j + 1 < k && Math.Abs(Cross(hull[i], hull[j + 1], hull[k])) >= Math.Abs(Cross(hull[i], hull[j], hull[k]))) j++;
                    l = Math.Max(l, k + 1);
                    while (l + 1 < hull.Count && Math.Abs(Cross(hull[i], hull[k], hull[l + 1])) >= Math.Abs(Cross(hull[i], hull[k], hull[l]))) l++;
                    double area = (Math.Abs(Cross(hull[i], hull[j], hull[k])) + Math.Abs(Cross(hull[i], hull[k], hull[l]))) / 2;
                    if (area > largestArea)
                    { largestArea = area; first = i; second = j; third = k; fourth = l; }
                }
            }
            return new List<PointF> { hull[first], hull[second], hull[third], hull[fourth] };
        }

        private QuadFit FitLens(List<PointF> rawHull, List<PointF> measurements, byte[] pixels, int imageWidth, int imageHeight, bool largestQuad)
        {
            QuadFit best = null;
            double bestCost = double.MaxValue;
            bool priorAccepted = false;
            double priorError=0;
            bool hasPrior = PreferredDistortion.HasValue && PreferredDistortion.Value >= 0 && PreferredDistortion.Value <= .4;
            int finalTrial = hasPrior && GameBorder != null && GameBorder.PatternVersion >= 3 && GameBorder.Optics != null ? -1 : 20;
            for (int trial = hasPrior ? -1 : 0; trial <= finalTrial; trial++)
            {
                double distortion = trial < 0 ? PreferredDistortion.Value : trial * 0.02;
                LensProjection lens = new LensProjection(width, height, distortion);
                List<PointF> rectified = new List<PointF>();
                foreach (PointF point in rawHull) rectified.Add(lens.Rectify(point));
                List<PointF> hull = Hull(new List<PointF>(rectified));
                double hullArea = Area(hull);
                if (hull.Count < 4 || hullArea <= 0) continue;
                if (largestQuad) hull = LargestQuad(hull);
                while (!largestQuad && hull.Count > 4)
                {
                    double least = double.MaxValue; int remove = 0;
                    for (int i = 0; i < hull.Count; i++)
                    {
                        double change = Math.Abs(Cross(hull[(i + hull.Count - 1) % hull.Count], hull[i], hull[(i + 1) % hull.Count]));
                        if (change < least) { least = change; remove = i; }
                    }
                    hull.RemoveAt(remove);
                }
                if (Area(hull) / hullArea < 0.88) continue;
                int first = 0;
                for (int i = 1; i < 4; i++) if (hull[i].X + hull[i].Y < hull[first].X + hull[first].Y) first = i;
                PointF[] corners = new PointF[4];
                for (int i = 0; i < 4; i++) corners[i] = hull[(first + i) % 4];
                bool reacquiredOrientation = false;
                if (GameBorder != null && GameBorder.PatternVersion >= 3 && OrientationCorners != null)
                {
                    // Label the currently measured edges before applying their different gap
                    // patterns. Rotation must not make the right-edge gaps look like missing top-edge white.
                    var full = new PointF[4];
                    for (int i=0;i<4;i++) full[i]=new PointF(corners[i].X*2,corners[i].Y*2);
                    var aligned = BorderTracking.AlignCorners(new BorderObservation { Corners=full, ImageCorners=(PointF[])full.Clone() },
                        OrientationCorners,true,new Size(imageWidth,imageHeight));
                    if (aligned == null)
                    {
                        if (trial >= 0 || !TryCodedOrientation(corners, pixels, imageWidth, imageHeight, distortion, out corners)) continue;
                        reacquiredOrientation = true;
                    }
                    else for(int i=0;i<4;i++)corners[i]=new PointF(aligned.Corners[i].X*.5f,aligned.Corners[i].Y*.5f);
                }
                double error;
                corners = RefineEdges(corners, lens, measurements, distortion, trial<0?21:trial, out error);
                if (corners == null) continue;
                // Lens distortion does not change with pose. Keep a validated coefficient unless
                // the complete stripe fit improves substantially; refit all corners immediately.
                // Refit all corners to the current image without blending historical aim positions.
                double cost = error + (priorAccepted && trial >= 0 ? Math.Max(.02,priorError*.2) : 0);
                if (best != null && cost >= bestCost) continue;
                double coverage = Coverage(corners, lens);
                if (coverage < .8)
                {
                    if (reacquiredOrientation || trial >= 0 || !TryCodedOrientation(corners, pixels, imageWidth, imageHeight, distortion, out corners)) continue;
                    reacquiredOrientation = true;
                    coverage = Coverage(corners, lens);
                }
                if (coverage < 0.8) continue;
                double[] gameProjection = null;
                if (GameBorder != null)
                {
                    PointF[] fullCorners = new PointF[4];
                    for (int i = 0; i < 4; i++) fullCorners[i] = new PointF(corners[i].X * 2, corners[i].Y * 2);
                    gameProjection = Projection.Fit(ScreenCoordinates.UnitCorners, fullCorners);
                    if (gameProjection == null) continue;
                    if (!DarkGameGap(pixels, imageWidth, imageHeight, gameProjection, new LensProjection(imageWidth, imageHeight, distortion), GameBorder, Threshold) ||
                        !GameBandsMatch(pixels, imageWidth, imageHeight, fullCorners, distortion, GameBorder, Threshold))
                    {
                        if (reacquiredOrientation || trial >= 0 || !TryCodedOrientation(corners, pixels, imageWidth, imageHeight, distortion, out corners)) continue;
                        reacquiredOrientation = true;
                        coverage = Coverage(corners, lens);
                        if (coverage < .8) continue;
                        for (int i = 0; i < 4; i++) fullCorners[i] = new PointF(corners[i].X * 2, corners[i].Y * 2);
                        gameProjection = Projection.Fit(ScreenCoordinates.UnitCorners, fullCorners);
                        if (gameProjection == null) continue;
                    }
                }
                else
                {
                    double[] inverse = Projection.Fit(ScreenCoordinates.UnitCorners, corners);
                    if (inverse == null) continue;
                    int insideWhite = 0;
                    for (int sample = 0; sample < 25; sample++)
                    {
                        PointF raw = lens.Distort(Projection.Apply(inverse, new PointF((sample % 5 + 1) / 6f, (sample / 5 + 1) / 6f)));
                        int px = (int)Math.Round(raw.X), py = (int)Math.Round(raw.Y);
                        if (px >= 0 && py >= 0 && px < width && py < height && mask[py * width + px] != 0) insideWhite++;
                    }
                    if (insideWhite > 8) continue;
                }
                best = new QuadFit { Corners = corners, GameProjection = gameProjection, Distortion = distortion, Coverage = coverage, Error = error, ReacquiredOrientation = reacquiredOrientation };
                bestCost = cost;
                if (trial < 0)
                {
                    priorAccepted = true;priorError=error;
                    // Skip the 21-candidate search when the sum of side residual variances is sufficiently small.
                    // Keep geometry and white/black-band checks; resume the full search if they no longer fit.
                    if (error < .04) return best;
                }
            }
            return best;
        }

        // Search only inward for the black gap, accounting for projected white-band width and motion blur.
        internal static bool DarkGameGap(byte[] pixels, int width, int height, PointF[] corners, double distortion, GameBorderHint game, int threshold)
        {
            double[] projection = Projection.Fit(ScreenCoordinates.UnitCorners, corners);
            return projection != null && DarkGameGap(pixels, width, height, projection, new LensProjection(width, height, distortion), game, threshold);
        }

        private static bool DarkGameGap(byte[] pixels, int width, int height, double[] projection, LensProjection lens, GameBorderHint game, int threshold)
        {
            int visible = 0, white = 0;
            for (int sample = 0; sample < 36; sample++)
            {
                int edge = sample / 9; float along = (sample % 9 + 1) / 10f;
                PointF raw = lens.Distort(Projection.Apply(projection, game.GapSample(sample)));
                int x = (int)Math.Round(raw.X), y = (int)Math.Round(raw.Y);
                if (x < 0 || y < 0 || x >= width || y >= height) continue;
                visible++;
                if (DarkPixelNear(pixels, width, height, x, y, threshold)) continue;
                PointF boundary = lens.Distort(Projection.Apply(projection, GameEdgePoint(edge, along, 0, game)));
                PointF bandEnd = lens.Distort(Projection.Apply(projection, GameEdgePoint(edge, along, game.Band, game)));
                if (!GapHasDark(pixels, width, height, boundary, bandEnd, raw, threshold)) white++;
            }
            return visible >= 18 && white <= visible / 4;
        }

        // A partial pose must also explain its other in-view boundaries.
        // Fitting one labelled strip alone can put the opposite edge across the room.
        internal static bool PartialBandsMatch(byte[] pixels, int width, int height, PointF[] corners, double distortion, GameBorderHint game, int threshold)
            => PartialObservedBandsMatch(pixels,width,height,corners,distortion,game,threshold,0);

        // Validate identity before replacing the reference plane with a very different
        // rectangle. A plain UI outline can pass white-band tests but has no coded cuts.
        internal static bool CodedIdentityMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int minimumEdges=2,int minimumCuts=4,int minimumLight=90)
            => CodedSupportMatch(pixels,width,height,corners,distortion,game,threshold,minimumEdges,minimumCuts,minimumLight,2);

        internal static bool IndependentCutsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold)
            => CodedSupportMatch(pixels,width,height,corners,distortion,game,threshold,2,3,90,1);

        internal static bool MotionCutsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int edges,int observedMask=0)
            => CodedSupportMatch(pixels,width,height,corners,distortion,game,threshold,edges,edges,60,1,observedMask);

        internal static bool SingleSideCutsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask)
            => CodedSupportMatch(pixels,width,height,corners,distortion,game,threshold,1,1,90,1,observedMask);

        internal static bool TrackedSidePatternConsistent(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask)
            => CodedSupportMatch(pixels,width,height,corners,distortion,game,threshold,0,0,90,1,observedMask);

        private static bool CodedSupportMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int minimumEdges,int minimumCuts,int minimumLight,int cutsPerEdge,int observedMask=0)
        {
            double[] h=Projection.Fit(ScreenCoordinates.UnitCorners,corners);if(h==null)return false;
            var lens=new LensProjection(width,height,distortion);int seen=0,good=0,edges=0;
            PointF At(int edge,double along,double inset)=>lens.Distort(Projection.Apply(h,CodedBorderPattern.Point(edge,along,inset,game)));
            bool Visible(PointF p)=>p.X>=1 && p.Y>=1 && p.X<width-1 && p.Y<height-1;
            int Bright(int edge,double along)
            {
                int value=0,count=minimumLight<=60?7:3;
                for(int sample=0;sample<count;sample++)
                {double inset=minimumLight<=60?.1+.8*sample/(count-1):.3+.2*sample;PointF p=At(edge,along,inset);value=Math.Max(value,ProfileValue(pixels,width,height,p.X,p.Y,0));}
                return value;
            }
            for(int edge=0;edge<4;edge++)
            {
                if(observedMask!=0 && (observedMask&(1<<edge))==0)continue;
                int supported=0;
                for(int gap=0;gap<3;gap++)
                {
                    double a=CodedBorderPatternData.Gaps[edge][gap*2],b=CodedBorderPatternData.Gaps[edge][gap*2+1];
                    double before=((gap==0?0:CodedBorderPatternData.Gaps[edge][gap*2-1])+a)*.5;
                    double after=(b+(gap==2?1:CodedBorderPatternData.Gaps[edge][gap*2+2]))*.5;
                    PointF p=At(edge,a,.5),q=At(edge,b,.5);
                    if(!Visible(At(edge,before,.5)) || !Visible(At(edge,after,.5)) || !Visible(p) || !Visible(q) ||
                        Math.Sqrt(Math.Pow(p.X-q.X,2)+Math.Pow(p.Y-q.Y,2))<3)continue;
                    seen++;int white=Math.Min(Bright(edge,before),Bright(edge,after)),black=Bright(edge,(a+b)*.5);
                    if(white>=Math.Max(minimumLight,threshold*.65) && white-black>=45 && black<=white*.55){good++;supported++;}
                }
                if(supported>=cutsPerEdge)edges++;
            }
            return edges>=minimumEdges && good>=minimumCuts && good>=seen*.8;
        }

        internal static bool PartialObservedBandsMatch(byte[] pixels, int width, int height, PointF[] corners, double distortion, GameBorderHint game, int threshold,int observedMask)
            => PartialBandsMatchCore(pixels,width,height,corners,distortion,game,threshold,observedMask,95);

        internal static bool ObservedBandsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask)
            => GameBandsMatchCore(pixels,width,height,corners,distortion,game,threshold,observedMask);

        internal static bool MotionBandsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold)
            => PartialBandsMatchCore(pixels,width,height,corners,distortion,game,threshold,0,60);

        internal static bool SingleSideBandsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask)
            => PartialBandsMatchCore(pixels,width,height,corners,distortion,game,threshold,observedMask,95,!FullyVisible(corners,width,height,distortion));

        internal static bool MotionMeasuredBandsMatch(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask)
            => PartialBandsMatchCore(pixels,width,height,corners,distortion,game,threshold,observedMask,60,!FullyVisible(corners,width,height,distortion));

        private static bool FullyVisible(PointF[] corners,int width,int height,double distortion)
        {
            var lens=new LensProjection(width,height,distortion);
            foreach(PointF corner in corners){PointF p=lens.Distort(corner);if(!float.IsFinite(p.X) || !float.IsFinite(p.Y) || p.X<5 || p.Y<5 || p.X>=width-5 || p.Y>=height-5)return false;}
            return true;
        }

        private static bool PartialBandsMatchCore(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask,int minimumLight,bool observedOnly=false)
        {
            if (game.PatternVersion < 3) return true;
            double[] h = Projection.Fit(ScreenCoordinates.UnitCorners, corners);
            if (h == null) return false;
            var lens = new LensProjection(width, height, distortion);
            int total = 0;
            for (int edge = 0; edge < 4; edge++)
            {
                if(observedOnly && (observedMask&(1<<edge))==0)continue;
                int visible = 0, supported = 0;
                for (int sample = 0; sample < 96; sample++)
                {
                    float t = (sample + .5f) / 96;
                    if (CodedBorderPattern.IsGap(edge, edge < 2 ? t : 1-t, game)) continue;
                    PointF p = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, game.Band * .5f, game)));
                    PointF outer = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, 0, game)));
                    bool Visible(PointF point)=>point.X>=1 && point.Y>=1 && point.X<width-1 && point.Y<height-1;
                    if (p.X<5 || p.Y<5 || p.X>=width-5 || p.Y>=height-5)
                    {
                        // An inferred side with only a boundary sliver is weak evidence;
                        // use camera-edge pixels only for sides measured in this frame.
                        if((observedMask&(1<<edge))==0)continue;
                        if(!Visible(p))
                        {
                        // Near the camera edge, the stripe centre can be outside while
                        // a useful part of its width and its coded caps remain visible.
                        int first=10,last=0;
                        for(int inset=1;inset<10;inset++)
                        {
                            PointF q=lens.Distort(Projection.Apply(h,GameEdgePoint(edge,t,game.Band*inset/10,game)));
                            if(Visible(q)){first=Math.Min(first,inset);last=Math.Max(last,inset);}
                        }
                        if(last<first)continue;
                            p=lens.Distort(Projection.Apply(h,GameEdgePoint(edge,t,game.Band*(first+last)/20,game)));
                        }
                    }
                    double dx = p.X - outer.X, dy = p.Y - outer.Y, length = Math.Sqrt(dx * dx + dy * dy);
                    if (!(length > .05)) continue;
                    dx /= length; dy /= length;
                    visible++; int peak = 0;
                    int tolerance = Math.Clamp((int)Math.Ceiling(length * .5), 3, 6);
                    for (int step = -tolerance; step <= tolerance; step++)
                        peak = Math.Max(peak, ProfileValue(pixels, width, height, p.X + dx * step, p.Y + dy * step, 0));
                    if (peak >= Math.Max(minimumLight, threshold * .8)) supported++;
                }
                // A tiny sliver at a lens-model boundary does not observe a whole side.
                if (visible >= 18 && supported < visible * .7) return false;
                total += supported;
            }
            return total >= 12;
        }

        // When all four sides are measured, validate the white band and inner black gap on every side.
        // Accepting only three dark sides can close the frame using a line from the game image.
        internal static bool GameBandsMatch(byte[] pixels, int width, int height, PointF[] corners, double distortion, GameBorderHint game, int threshold)
            => GameBandsMatchCore(pixels,width,height,corners,distortion,game,threshold,15);

        private static bool GameBandsMatchCore(byte[] pixels,int width,int height,PointF[] corners,double distortion,GameBorderHint game,int threshold,int observedMask)
        {
            double[] h = Projection.Fit(ScreenCoordinates.UnitCorners, corners);
            if (h == null) return false;
            LensProjection lens = new LensProjection(width, height, distortion);
            for (int edge = 0; edge < 4; edge++)
            {
                if((observedMask&(1<<edge))==0)continue;
                int visible = 0, supported = 0;
                int samples=observedMask==15?24:64;
                for (int sample = 0; sample < samples; sample++)
                {
                    float t = (sample + .5f) / samples;
                    if (CodedBorderPattern.IsGap(edge, edge < 2 ? t : 1-t, game)) continue;
                    PointF white = GameEdgePoint(edge, t, game.Band * (game.PatternVersion > 0 ? .25f : .5f), game);
                    PointF black = GameEdgePoint(edge, t, game.Band + game.Gap * .5f, game);
                    white = lens.Distort(Projection.Apply(h, white)); black = lens.Distort(Projection.Apply(h, black));
                    int x = (int)Math.Round(white.X), y = (int)Math.Round(white.Y);
                    int gx = (int)Math.Round(black.X), gy = (int)Math.Round(black.Y);
                    if (x < 1 || y < 1 || x >= width - 1 || y >= height - 1 || gx < 0 || gy < 0 || gx >= width || gy >= height) continue;
                    visible++; int offset = (y * width + x) * 4;
                    int light = Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2]));
                    if (light < threshold) continue;
                    if (DarkPixelNear(pixels, width, height, gx, gy, threshold)) { supported++; continue; }
                    PointF boundary = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, 0, game)));
                    PointF bandEnd = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, game.Band, game)));
                    if (GapHasDark(pixels, width, height, boundary, bandEnd, black, threshold)) supported++;
                }
                if (visible < 5 || supported < visible * .85)
                    return BlurredGameBandsMatch(pixels, width, height, h, lens, game, threshold,observedMask);
            }
            return true;
        }

        // For blurred complete frames, validate the projected white peak and dark regions on both sides.
        // Search inward only; do not mistake a game-image contrast boundary for a white band.
        private static bool BlurredGameBandsMatch(byte[] pixels, int width, int height, double[] h, LensProjection lens, GameBorderHint game, int threshold,int observedMask=15)
        {
            for (int edge = 0; edge < 4; edge++)
            {
                if((observedMask&(1<<edge))==0)continue;
                int visible = 0, matched = 0;
                for (int sample = 0; sample < 24; sample++)
                {
                    float t = (sample + .5f) / 24;
                    if (CodedBorderPattern.IsGap(edge, edge < 2 ? t : 1-t, game)) continue;
                    PointF boundary = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, 0, game)));
                    PointF end = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, game.Band, game)));
                    PointF white = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, game.Band * (game.PatternVersion > 0 ? .25f : .5f), game)));
                    PointF gap = lens.Distort(Projection.Apply(h, GameEdgePoint(edge, t, game.Band + game.Gap * .5f, game)));
                    double dx = end.X - boundary.X, dy = end.Y - boundary.Y, band = Math.Sqrt(dx * dx + dy * dy);
                    if (!(band > .1)) continue; dx /= band; dy /= band;
                    if (white.X < 1 || white.Y < 1 || white.X >= width - 1 || white.Y >= height - 1) continue;
                    visible++; int peak = 0;
                    for (int step = 0; step <= Math.Min(2, Math.Max(1, (int)Math.Ceiling(band * .25))); step++)
                        peak = Math.Max(peak, ProfileValue(pixels, width, height, white.X + dx * step, white.Y + dy * step, 0));
                    if (peak < Math.Max(90, threshold * .8)) continue;
                    int dark = Math.Min(threshold, peak - 32); bool outside = false, inside = false;
                    for (int step = 2; step <= Math.Min(32, Math.Max(4, (int)Math.Ceiling(band * 4))); step++)
                        outside |= ProfileValue(pixels, width, height, boundary.X - dx * step, boundary.Y - dy * step, 255) < dark;
                    for (int step = 0; step <= Math.Min(32, Math.Max(4, (int)Math.Ceiling(band * 4))); step++)
                        if (ProfileValue(pixels, width, height, gap.X + dx * step, gap.Y + dy * step, 255) < dark) { inside = true; break; }
                    if (outside && inside) matched++;
                }
                if (visible < 5 || matched < visible * .85) return false;
            }
            return true;
        }

        private static int ProfileValue(byte[] pixels, int width, int height, double x, double y, int missing)
        {
            int px = (int)Math.Round(x), py = (int)Math.Round(y);
            if (px < 0 || py < 0 || px >= width || py >= height) return missing;
            int at = (py * width + px) * 4;
            return Math.Min(pixels[at], Math.Min(pixels[at + 1], pixels[at + 2]));
        }

        private static PointF GameEdgePoint(int edge, float along, float inset, GameBorderHint game)
        {
            switch (edge)
            {
                case 0: return new PointF(along, inset / game.Height);
                case 1: return new PointF(1 - inset / game.Width, along);
                case 2: return new PointF(along, 1 - inset / game.Height);
                default: return new PointF(inset / game.Width, along);
            }
        }

        private static bool DarkPixelNear(byte[] pixels, int width, int height, int x, int y, int threshold)
        {
            // Resolve a sharp black gap in the existing one-pixel neighborhood to avoid extra projections.
            for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++)
            {
                int px = x + dx, py = y + dy;
                if (px < 0 || py < 0 || px >= width || py >= height) continue;
                int offset = (py * width + px) * 4;
                if (Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2])) < threshold) return true;
            }
            return false;
        }

        internal static bool GapHasDark(byte[] pixels, int width, int height, PointF boundary, PointF bandEnd, PointF gap, int threshold)
        {
            if (DarkPixelNear(pixels, width, height, (int)Math.Round(gap.X), (int)Math.Round(gap.Y), threshold)) return true;
            double dx = gap.X - boundary.X, dy = gap.Y - boundary.Y, length = Math.Sqrt(dx * dx + dy * dy);
            if (!(length > .1)) return false;
            dx /= length; dy /= length;
            double bandX = bandEnd.X - boundary.X, bandY = bandEnd.Y - boundary.Y;
            // Search inward by at most one projected white-band width, capped at eight pixels, never into dark room objects.
            int limit = (int)Math.Ceiling(Math.Min(8, Math.Max(2, Math.Sqrt(bandX * bandX + bandY * bandY))));
            for (int step = 0; step <= limit; step++)
            for (int tangent = -1; tangent <= 1; tangent++)
            {
                int x = (int)Math.Round(gap.X + dx * step - dy * tangent), y = (int)Math.Round(gap.Y + dy * step + dx * tangent);
                if (x < 0 || y < 0 || x >= width || y >= height) continue;
                int offset = (y * width + x) * 4;
                if (Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2])) < threshold) return true;
            }
            return false;
        }

        private static double Cross(PointF a, PointF b, PointF c)
        { return (b.X - a.X) * (double)(c.Y - a.Y) - (b.Y - a.Y) * (double)(c.X - a.X); }
        private static double Area(IList<PointF> points)
        {
            double area = 0;
            for (int i = 0; i < points.Count; i++)
            { PointF a = points[i], b = points[(i + 1) % points.Count]; area += a.X * (double)b.Y - a.Y * (double)b.X; }
            return Math.Abs(area) / 2;
        }
        internal static List<PointF> Hull(List<PointF> points)
        {
            points.Sort((a, b) => a.X == b.X ? a.Y.CompareTo(b.Y) : a.X.CompareTo(b.X));
            List<PointF> hull = new List<PointF>();
            foreach (PointF point in points)
            {
                while (hull.Count >= 2 && Cross(hull[hull.Count - 2], hull[hull.Count - 1], point) <= 0) hull.RemoveAt(hull.Count - 1);
                hull.Add(point);
            }
            int lower = hull.Count;
            for (int i = points.Count - 2; i >= 0; i--)
            {
                PointF point = points[i];
                while (hull.Count > lower && Cross(hull[hull.Count - 2], hull[hull.Count - 1], point) <= 0) hull.RemoveAt(hull.Count - 1);
                hull.Add(point);
            }
            if (hull.Count > 0) hull.RemoveAt(hull.Count - 1);
            return hull;
        }
    }

    internal static class Projection
    {
        internal static double[] Fit(PointF[] from, PointF[] to)
        {
            if (from.Length != 4 || to.Length != 4) throw new ArgumentException("Four corners are required.");
            for(int i=0;i<4;i++)
                if(!float.IsFinite(from[i].X) || !float.IsFinite(from[i].Y) || !float.IsFinite(to[i].X) || !float.IsFinite(to[i].Y))return null;
            double[,] rows = new double[8, 9];
            for (int i = 0; i < 4; i++)
            {
                double x = from[i].X, y = from[i].Y, u = to[i].X, v = to[i].Y;
                int a = i * 2, b = a + 1;
                rows[a, 0] = x; rows[a, 1] = y; rows[a, 2] = 1; rows[a, 6] = -u * x; rows[a, 7] = -u * y; rows[a, 8] = u;
                rows[b, 3] = x; rows[b, 4] = y; rows[b, 5] = 1; rows[b, 6] = -v * x; rows[b, 7] = -v * y; rows[b, 8] = v;
            }
            for (int column = 0; column < 8; column++)
            {
                int pivot = column;
                for (int row = column + 1; row < 8; row++) if (Math.Abs(rows[row, column]) > Math.Abs(rows[pivot, column])) pivot = row;
                if (!double.IsFinite(rows[pivot,column]) || Math.Abs(rows[pivot, column]) < 1e-10) return null;
                for (int j = column; j < 9; j++) { double value = rows[column, j]; rows[column, j] = rows[pivot, j]; rows[pivot, j] = value; }
                double scale = rows[column, column];
                for (int j = column; j < 9; j++) rows[column, j] /= scale;
                for (int row = 0; row < 8; row++)
                {
                    if (row == column) continue;
                    double factor = rows[row, column];
                    for (int j = column; j < 9; j++) rows[row, j] -= factor * rows[column, j];
                }
            }
            double[] result = new double[8];
            for (int i = 0; i < 8; i++) result[i] = rows[i, 8];
            return IsFinite(result)?result:null;
        }
        internal static bool IsFinite(double[] matrix)
        {if(matrix==null || matrix.Length!=8)return false;foreach(double value in matrix)if(!double.IsFinite(value))return false;return true;}
        internal static PointF Apply(double[] matrix, PointF point)
        {
            double z = matrix[6] * point.X + matrix[7] * point.Y + 1;
            if (Math.Abs(z) < 1e-9) return new PointF(float.NaN, float.NaN);
            return new PointF((float)((matrix[0] * point.X + matrix[1] * point.Y + matrix[2]) / z),
                (float)((matrix[3] * point.X + matrix[4] * point.Y + matrix[5]) / z));
        }
    }
}
