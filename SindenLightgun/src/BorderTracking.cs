using System;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    // After establishing the complete frame, continue alignment from the three currently visible sides.
    // During gameplay, predict calibrated camera-plane motion and correct it using the two visible sides.
    internal sealed class BorderTracking
    {
        private readonly CodedBorderTracking coded = new CodedBorderTracking();
        private WhiteSegmentTracking segments = new WhiteSegmentTracking();
        private readonly BorderTracker detector = new BorderTracker();
        private readonly ReferenceTracking referenceTracker = new ReferenceTracking();
        private readonly TwoEdgeTracking twoEdgeTracker = new TwoEdgeTracking();
        private readonly double[] lensSamples = new double[31];
        private int lensCount, lensIndex;
        private double referenceDistortion;
        private PlaneCameraCalibration cameraCalibration = new PlaneCameraCalibration();
        private bool cameraReported;
        internal string Reason { get; private set; }
        internal string MotionDiagnostic { get; private set; }
        internal double[] WhitePieceState { get { return segments.Export(); } }
        internal string MarkerDiagnostic { get { return string.Join(" / ", coded.EdgeDiagnostics) + " residual=" + coded.ResidualDiagnostic; } }
        internal string SegmentDiagnostic { get { return segments.Diagnostic; } }
        private BorderObservation previous;
        private PointF[] orientationCorners;
        private long supportedTicks;
        private long acceptedTicks;
        private PointF[] acceptedCorners;
        private PointF imageVelocity;
        private PointF[] reacquisitionCorners;
        private long reacquisitionTicks;
        private int reacquisitionFrames;
        private long orientationCheckTicks;
        private readonly PointF[] motionMarkers=new PointF[24];
        private readonly PointF[] motionCodeBefore=new PointF[12],motionCodeAfter=new PointF[12],motionCodeBlack=new PointF[12];
        private readonly PointF[] motionCenterA=new PointF[4],motionCenterB=new PointF[4];
        private double fullConfidence;
        private int imageWidth, imageHeight;
        private int[] distance;
        private int width, height;
        private PointF[] samples;
        private readonly double[] motionFractions=new double[80];
        private readonly bool[] motionVisible=new bool[4];
        private PointF center;
        private LensProjection lens;
        private bool codedMotion;
        private int motionThreshold;
        private byte[] motionPixels;
        private int motionMaxEdges,motionMaxVisible;

        internal BorderObservation Detect(byte[] pixels, int frameWidth, int frameHeight, long ticks, ReferenceLandmark reference = null, GameBorderHint game = null)
        {
            BorderObservation prior = previous;
            BorderObservation found=DetectFrame(pixels,frameWidth,frameHeight,ticks,reference,game);
            if(found!=null)
            {
                found.TrackingModel=found.WhiteSegments?segments.Diagnostic:MotionDiagnostic!=null?"measured-image-motion":"screen-lines";
                if(game!=null && game.PatternVersion>=3)segments.ObserveMotion(found,ticks);
                long elapsed=ticks-acceptedTicks;imageVelocity=default(PointF);
                if (game?.PatternVersion >= 3 && acceptedCorners != null && elapsed > 0)
                {
                    double dx = prior == null ? 0 : (found.Aim.X - prior.Aim.X) * (1080d * game.Width / game.Height);
                    double dy = prior == null ? 0 : (found.Aim.Y - prior.Aim.Y) * 1080d;
                    // A current, independently identified border can resume a track even after a capture gap.
                    if ((elapsed > TrackingConfirmation.ReacquisitionGap || dx * dx + dy * dy >= 16 * 16) &&
                        BorderTracker.CodedIdentityMatch(pixels, frameWidth, frameHeight,
                            found.Corners, found.Distortion, game, detector.Threshold, minimumEdges: 3, minimumCuts: 6))
                    {
                        found.VerifiedPattern = true;
                        found.VerifiedMotion = true;
                    }
                }
                if(acceptedCorners!=null && elapsed>0 && elapsed*1000.0/Stopwatch.Frequency<=100)
                {
                    double[] flow=Projection.Fit(acceptedCorners,found.Corners);
                    if(flow!=null){PointF center=new PointF(frameWidth/2f,frameHeight/2f),moved=Projection.Apply(flow,center);
                        if(float.IsFinite(moved.X) && float.IsFinite(moved.Y) && Math.Abs(moved.X-center.X)<frameWidth/2 && Math.Abs(moved.Y-center.Y)<frameHeight/2)
                            imageVelocity=new PointF((float)((moved.X-center.X)*Stopwatch.Frequency/elapsed),(float)((moved.Y-center.Y)*Stopwatch.Frequency/elapsed));}
                }
                acceptedCorners=(PointF[])found.Corners.Clone();acceptedTicks=ticks;
            }
            return found;
        }

        private BorderObservation DetectFrame(byte[] pixels,int frameWidth,int frameHeight,long ticks,ReferenceLandmark reference,GameBorderHint game)
        {
            MotionDiagnostic=null;
            Reason = "The screen shape is not being tracked.";
            if (frameWidth != imageWidth || frameHeight != imageHeight)
            { previous = null; orientationCorners = acceptedCorners = null;imageVelocity=default(PointF); supportedTicks = acceptedTicks = 0; lensCount = lensIndex = 0; imageWidth = frameWidth; imageHeight = frameHeight; cameraCalibration=new PlaneCameraCalibration();cameraReported=false;twoEdgeTracker.Reset();coded.Reset();segments.Reset();reacquisitionCorners=null;reacquisitionFrames=0;orientationCheckTicks=0; }
            detector.GameBorder = game;
            detector.OrientationCorners = orientationCorners;
            detector.PreferredDistortion = game!=null && game.Optics!=null ? (double?)game.Optics.Distortion : previous != null ? (double?)previous.Distortion :
                lensCount > 0 ? (double?)referenceDistortion : null;
            // While tracking two sides, measure current RGB edges first instead of repeating a full-frame search.
            if (game != null && game.PatternVersion == 0 && previous != null && previous.TwoEdgeAssisted)
            {
                BorderObservation continued = twoEdgeTracker.Detect(pixels, frameWidth, frameHeight, detector.Threshold, game, ticks);
                if (continued != null) { previous = continued; orientationCorners = continued.Corners; Reason = null; return continued; }
            }
            bool establishedThreeSides = game?.PatternVersion >= 3 && reacquisitionFrames == 0 &&
                previous is { WhiteSegments: true, VerifiedPattern: true, CodedEdges: 3 };
            BorderObservation full = detector.Detect(pixels, frameWidth, frameHeight, establishedThreeSides);
            if (detector.DimRetryDeferred)
            {
                // A solid game outline can survive the bright pass while the actual
                // border is clipped. Use three independently labelled current sides
                // only when the missing side still projects outside the image.
                BorderObservation clipped = segments.Detect(pixels, frameWidth, frameHeight, game, ticks, detector.Threshold);
                if (clipped is { VerifiedPattern: true, CodedEdges: 3 } && HasSideOutsideImage(clipped, frameWidth, frameHeight))
                    return AcceptPiece(clipped, game, ticks, pixels);
                full = detector.DetectDim(pixels, frameWidth, frameHeight);
            }
            // Audit only an already measured complete frame, at most twice a second
            // during normal tracking. Partial tracking needs no extra image searches.
            if (game != null && game.PatternVersion >= 3 && full != null && !full.ReacquiredOrientation &&
                !HasClippedCorner(full, frameWidth, frameHeight) &&
                (reacquisitionFrames > 0 || ticks - orientationCheckTicks >= Stopwatch.Frequency / 2))
            {
                orientationCheckTicks = ticks;
                detector.RecheckOrientation(full, pixels, frameWidth, frameHeight);
            }
            if (full != null && full.ReacquiredOrientation)
            {
                // Keep tracking until three consecutive current images independently
                // identify the complete coded frame. Never expire valid partial tracking.
                if (!ConfirmReacquisition(full, ticks, frameWidth, frameHeight)) full = null;
                else
                {
                    segments = new WhiteSegmentTracking(); coded.Reset(); twoEdgeTracker.Reset();
                    previous = null; orientationCorners = acceptedCorners = null;
                    supportedTicks = acceptedTicks = 0; imageVelocity = default(PointF);
                    full.VerifiedPattern = true;
                }
            }
            else { reacquisitionCorners = null; reacquisitionFrames = 0; }
            if (full != null)
            {
                full = AlignCorners(full, orientationCorners, true, new Size(frameWidth, frameHeight));
                if (full == null) Reason = "The screen orientation could not be determined.";
                if (full!=null && !twoEdgeTracker.FitsMeasuredPlane(full)) full = null;
                if(full!=null && !AcceptsGamePlane(full,game,pixels,frameWidth,frameHeight))full=null;
            }
            // A clipped contour can mistake the end of the visible stripe for a
            // corner. Prefer independently identified white pieces when three
            // current sides constrain the fit, before updating the plane anchor.
            BorderObservation piece = null;
            if (game?.PatternVersion >= 3 && previous != null &&
                (full == null || HasClippedCorner(full, frameWidth, frameHeight)))
            {
                piece = segments.Detect(pixels, frameWidth, frameHeight, game, ticks, detector.Threshold);
                if (piece != null && piece.CodedEdges >= 3 && piece.VerifiedPattern)
                    return AcceptPiece(piece, game, ticks, pixels);
            }
            if (full != null)
            {
                orientationCorners = full.Corners;
                previous = full; supportedTicks = ticks; fullConfidence = full.Confidence; Reason = null;
                lensSamples[lensIndex] = full.Distortion; lensIndex = (lensIndex + 1) % lensSamples.Length; lensCount = Math.Min(lensSamples.Length, lensCount + 1);
                double[] sorted = new double[lensCount]; Array.Copy(lensSamples, sorted, lensCount); Array.Sort(sorted); referenceDistortion = sorted[lensCount / 2];
                if(game!=null && game.Optics==null && Math.Abs(full.Distortion-referenceDistortion)<.005)
                {
                    cameraCalibration.Observe(full,game.Width/(double)game.Height,new Size(frameWidth,frameHeight));
                    if(!cameraReported && cameraCalibration.Estimate!=null && game.Calibrated!=null)
                    {cameraReported=true;game.Calibrated(cameraCalibration.Estimate,referenceDistortion);}
                }
                RememberGamePlane(full, game, ticks, pixels);
                return full;
            }
            if(game!=null && (lensCount>0 || game.Optics!=null))
            {
                referenceTracker.OrientationCorners=orientationCorners;
                PlaneGeometry.Camera camera=game.Optics==null?cameraCalibration.Estimate:game.Optics.Geometry();
                double distortion=game.Optics==null?referenceDistortion:game.Optics.Distortion;
                BorderObservation plane=referenceTracker.DetectGamePlane(pixels,frameWidth,frameHeight,detector.Mask,detector.Threshold,distortion,game,camera);
                if(plane!=null)plane=AlignCorners(plane,orientationCorners,false,new Size(frameWidth,frameHeight));
                if(plane!=null && !twoEdgeTracker.FitsMeasuredPlane(plane))plane=null;
                if(plane!=null && !AcceptsGamePlane(plane,game,pixels,frameWidth,frameHeight))plane=null;
                // Establish the plane with at least three sides; use two sides and band width to correct clipped poses.
                if(plane==null)
                {
                    BorderObservation two=game.PatternVersion>=3?null:twoEdgeTracker.Detect(pixels,frameWidth,frameHeight,detector.Threshold,game,ticks);
                    if (game.PatternVersion >= 2)
                    {
                        // White three-edge geometry takes precedence over optional sparse markers.
                        plane = twoEdgeTracker.RecoverThree(pixels, frameWidth, frameHeight, detector.Threshold, game, ticks,
                            game.PatternVersion>=3?previous:null,camera);
                        if (plane != null) plane = AlignCorners(plane, orientationCorners, false, new Size(frameWidth, frameHeight));
                        if(plane!=null && !AcceptsGamePlane(plane,game,pixels,frameWidth,frameHeight))plane=null;
                        if (plane == null)
                        {
                            BorderObservation sparse = game.PatternVersion>=3?null:coded.Detect(pixels, frameWidth, frameHeight, game, ticks);
                            BorderObservation stable = sparse ?? two;
                            if(stable==two && stable!=null && !BorderTracker.PartialBandsMatch(pixels,frameWidth,frameHeight,stable.Corners,stable.Distortion,game,detector.Threshold))stable=null;
                            if (game.PatternVersion < 3 || previous == null)
                                piece = segments.Detect(pixels, frameWidth, frameHeight, game, ticks, detector.Threshold);
                            if (piece != null) return AcceptPiece(piece, game, ticks, pixels);
                            if (stable != null) { previous = stable; orientationCorners = stable.Corners; Reason = null; return stable; }
                            Reason = "White segments: " + segments.Diagnostic + "; border: " + twoEdgeTracker.Diagnostic + "; coded border: " + coded.Diagnostic;
                            if (Environment.GetEnvironmentVariable("LIGHTGUN_TRACE_TRACKING") == "1") Reason += "; " + MarkerDiagnostic;
                        }
                    }
                    else
                    {
                        if(two!=null){previous=two;orientationCorners=two.Corners;Reason=null;return two;}
                        Reason = "Two-edge tracking: " + twoEdgeTracker.Diagnostic;
                        plane=twoEdgeTracker.RecoverThree(pixels,frameWidth,frameHeight,detector.Threshold,game,ticks);
                        if(plane!=null)plane=AlignCorners(plane,orientationCorners,false,new Size(frameWidth,frameHeight));
                    }
                }
                if(plane!=null){previous=plane;orientationCorners=plane.Corners;supportedTicks=ticks;fullConfidence=plane.Confidence;Reason=null;RememberGamePlane(plane,game,ticks,pixels);return plane;}
            }
            if (game == null && reference != null && lensCount > 0)
            {
                referenceTracker.OrientationCorners = orientationCorners;
                BorderObservation measured = referenceTracker.Detect(pixels, frameWidth, frameHeight, detector.Mask, detector.Threshold, referenceDistortion, reference);
                if (measured != null)
                {
                    measured = AlignCorners(measured, orientationCorners, false, new Size(frameWidth, frameHeight));
                    if (measured == null) Reason = "The screen orientation could not be determined.";
                }
                else Reason = referenceTracker.Reason;
                if (measured != null) { previous = measured; orientationCorners = measured.Corners; supportedTicks = ticks; Reason = null; return measured; }
            }
            return RecoverMotion(pixels,frameWidth,frameHeight,ticks,game);
        }

        private static bool HasSideOutsideImage(BorderObservation observation, int width, int height)
        {
            for (int edge = 0; edge < 4; edge++)
            {
                PointF a = observation.ImageCorners[edge], b = observation.ImageCorners[(edge + 1) % 4];
                if (Math.Max(a.X, b.X) < 0 || Math.Min(a.X, b.X) >= width ||
                    Math.Max(a.Y, b.Y) < 0 || Math.Min(a.Y, b.Y) >= height) return true;
            }
            return false;
        }
        private static bool HasClippedCorner(BorderObservation observation, int width, int height)
        {
            foreach (PointF corner in observation.ImageCorners)
                if (corner.X <= 2 || corner.Y <= 2 || corner.X >= width - 3 || corner.Y >= height - 3)
                    return true;
            return false;
        }

        private bool ConfirmReacquisition(BorderObservation observed, long ticks, int width, int height)
        {
            double limit = (width * (double)width + height * (double)height) * .0064;
            bool consistent = reacquisitionCorners != null && ticks > reacquisitionTicks &&
                ticks - reacquisitionTicks <= Stopwatch.Frequency / 10;
            if (consistent)
                for (int i = 0; i < 4; i++)
                {
                    double x = observed.Corners[i].X - reacquisitionCorners[i].X;
                    double y = observed.Corners[i].Y - reacquisitionCorners[i].Y;
                    if (x * x + y * y > limit) { consistent = false; break; }
                }
            reacquisitionFrames = consistent ? reacquisitionFrames + 1 : 1;
            reacquisitionCorners = observed.Corners; reacquisitionTicks = ticks;
            return reacquisitionFrames >= 3;
        }

        private BorderObservation AcceptPiece(BorderObservation piece, GameBorderHint game, long ticks, byte[] pixels)
        {
            segments.Commit(piece);
            if (!piece.TwoEdgeAssisted)
            {
                supportedTicks = ticks;
                fullConfidence = piece.Confidence;
                RememberGamePlane(piece, game, ticks, pixels);
            }
            previous = piece;
            orientationCorners = piece.Corners;
            Reason = null;
            return piece;
        }

        private BorderObservation RecoverMotion(byte[] pixels,int frameWidth,int frameHeight,long ticks,GameBorderHint game)
        {
            codedMotion=game!=null && game.PatternVersion>=3;
            long motionTicks=codedMotion?acceptedTicks:supportedTicks;
            if (previous == null || ticks < motionTicks || (ticks - motionTicks) * 1000.0 / Stopwatch.Frequency > (codedMotion?100:80))
            { MotionDiagnostic="no previous / age="+((ticks-motionTicks)*1000.0/Stopwatch.Frequency).ToString("F1");previous = null; return null; }
            width = detector.MaskWidth; height = detector.MaskHeight;
            byte[] mask = detector.Mask;
            if (distance == null || distance.Length != mask.Length) distance = new int[mask.Length];
            int white = 0;
            motionThreshold=codedMotion?Math.Max(60,(int)(detector.Threshold*.3)):detector.Threshold;
            motionPixels=pixels;
            for (int i = 0; i < mask.Length; i++)
            {
                bool bright=mask[i]!=0;
                if(codedMotion){int at=((i/width*2)*imageWidth+i%width*2)*4;bright=Math.Min(pixels[at],Math.Min(pixels[at+1],pixels[at+2]))>=motionThreshold;}
                distance[i] = bright ? 0 : 1000; if(bright)white++;
            }
            if (white < 60 || white > mask.Length * (game == null ? 1.0 / 3 : .97)){MotionDiagnostic="white="+white;return null;}
            // Compute the 3/4 chamfer distance once instead of searching white pixels for every trial.
            for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
            {
                int i = y * width + x, d = distance[i];
                if (x > 0) d = Math.Min(d, distance[i - 1] + 3);
                if (y > 0)
                {
                    d = Math.Min(d, distance[i - width] + 3);
                    if (x > 0) d = Math.Min(d, distance[i - width - 1] + 4);
                    if (x + 1 < width) d = Math.Min(d, distance[i - width + 1] + 4);
                }
                distance[i] = d;
            }
            for (int y = height - 1; y >= 0; y--)
            for (int x = width - 1; x >= 0; x--)
            {
                int i = y * width + x, d = distance[i];
                if (x + 1 < width) d = Math.Min(d, distance[i + 1] + 3);
                if (y + 1 < height)
                {
                    d = Math.Min(d, distance[i + width] + 3);
                    if (x > 0) d = Math.Min(d, distance[i + width - 1] + 4);
                    if (x + 1 < width) d = Math.Min(d, distance[i + width + 1] + 4);
                }
                distance[i] = d;
            }
            center = new PointF(); samples = new PointF[80];
            lens = new LensProjection(width, height, previous.Distortion);
            double[] motionInverse=codedMotion?Projection.Fit(previous.Corners,ScreenCoordinates.UnitCorners):null;
            double[] motionImage=codedMotion?Projection.Fit(ScreenCoordinates.UnitCorners,previous.Corners):null;
            if(codedMotion && motionInverse==null)return null;
            foreach (PointF p in previous.Corners) { center.X += p.X / 8; center.Y += p.Y / 8; }
            for (int edge = 0; edge < 4; edge++)
            {
            PointF a = new PointF(previous.Corners[edge].X/2,previous.Corners[edge].Y/2),b = new PointF(previous.Corners[(edge+1)%4].X/2,previous.Corners[(edge+1)%4].Y/2);
            double start=0,end=1;motionVisible[edge]=!codedMotion || ClipMotionEdge(a,b,out start,out end);
            double gridStart=0,gridStep=0;
            if(codedMotion)
            {
                double Fraction(double t){PointF uv=Projection.Apply(motionInverse,new PointF((float)(2*(a.X+(b.X-a.X)*t)),(float)(2*(a.Y+(b.Y-a.Y)*t))));return edge==0?uv.X:edge==1?uv.Y:edge==2?1-uv.X:1-uv.Y;}
                double lo=Fraction(start),hi=Fraction(end);gridStep=1d/128;while(gridStep*2<=Math.Abs(hi-lo)/18)gridStep*=2;
                gridStart=Math.Floor(Math.Min(lo,hi)/gridStep)*gridStep+gridStep*.5;
            }
            for (int sample = 0; sample < 20; sample++)
            {
                double t=start+(end-start)*(sample+.5)/20;
                samples[edge * 20 + sample] = new PointF((float)(a.X+(b.X-a.X)*t),(float)(a.Y+(b.Y-a.Y)*t));
                if(codedMotion)
                {
                    double clockwise=gridStart+gridStep*sample;
                    motionFractions[edge*20+sample]=clockwise>=0 && clockwise<=1?clockwise:double.NaN;
                    double length=edge%2==0?game.Width:game.Height,guard=Math.Min(CodedBorderPatternData.GuardBands*game.Band,length*.2);
                    PointF whiteUV=CodedBorderPattern.Point(edge,(clockwise*length-guard)/(length-2*guard),.5,game);
                    PointF middle=Projection.Apply(motionImage,whiteUV);
                    samples[edge*20+sample]=new PointF(middle.X/2,middle.Y/2);
                }
                else motionFractions[edge*20+sample]=t;
            }
            }
            if(codedMotion)
            {
                double[] image=Projection.Fit(ScreenCoordinates.UnitCorners,previous.Corners);if(image==null)return null;
                for(int edge=0;edge<4;edge++)
                {PointF a=Projection.Apply(image,CodedBorderPattern.Point(edge,0,.5,game)),b=Projection.Apply(image,CodedBorderPattern.Point(edge,1,.5,game));motionCenterA[edge]=new PointF(a.X/2,a.Y/2);motionCenterB[edge]=new PointF(b.X/2,b.Y/2);}
                for(int edge=0;edge<4;edge++)for(int marker=0;marker<6;marker++)
                {PointF p=Projection.Apply(image,CodedBorderPattern.Point(edge,CodedBorderPatternData.Gaps[edge][marker],.5,game));motionMarkers[edge*6+marker]=new PointF(p.X/2,p.Y/2);}
                for(int edge=0;edge<4;edge++)for(int gap=0;gap<3;gap++)
                {
                    double a=CodedBorderPatternData.Gaps[edge][gap*2],b=CodedBorderPatternData.Gaps[edge][gap*2+1];
                    PointF At(double f){PointF p=Projection.Apply(image,CodedBorderPattern.Point(edge,f,.5,game));return new PointF(p.X/2,p.Y/2);}
                    motionCodeBefore[edge*3+gap]=At(a-Math.Min(.02,(a-(gap==0?0:CodedBorderPatternData.Gaps[edge][gap*2-1]))*.3));
                    motionCodeAfter[edge*3+gap]=At(b+Math.Min(.02,((gap==2?1:CodedBorderPatternData.Gaps[edge][gap*2+2])-b)*.3));
                    motionCodeBlack[edge*3+gap]=At((a+b)*.5);
                }
            }
            Candidate best = null;
            motionMaxEdges=motionMaxVisible=0;
            double predictedX=codedMotion?Math.Clamp(imageVelocity.X*(ticks-acceptedTicks)/Stopwatch.Frequency/2,-128,128):0;
            double predictedY=codedMotion?Math.Clamp(imageVelocity.Y*(ticks-acceptedTicks)/Stopwatch.Frequency/2,-128,128):0;
            int searches=codedMotion && Math.Abs(predictedX)+Math.Abs(predictedY)>8?2:1;
            for(int search=0;search<searches;search++)
            for (int scale = -1; scale <= 1; scale++)
            for (int angle = -1; angle <= 1; angle++)
            for (int dy = -32; dy <= 32; dy += 8)
            for (int dx = -32; dx <= 32; dx += 8)
                Consider(new Candidate(dx+(search==0?predictedX:0),dy+(search==0?predictedY:0),1+scale*.02,angle*.015),ref best,true);
            if (best == null){MotionDiagnostic="coarse edges="+motionMaxEdges+" visible="+motionMaxVisible;return null;}
            Candidate coarse = best;
            best = null;
            for (int dy = -4; dy <= 4; dy++)
            for (int dx = -4; dx <= 4; dx++)
                Consider(new Candidate(coarse.Dx + dx, coarse.Dy + dy, coarse.Scale, coarse.Angle), ref best, false);
            if (best == null){MotionDiagnostic="fine";return null;}
            Candidate initial=best;
            best = RefineMotion(best, pixels);
            if(best==null && codedMotion && initial.Edges>=2)
                best=RefineMotion(new Candidate(initial.Dx,initial.Dy,initial.Scale,initial.Angle) {Edges=1},pixels);
            if (best == null){MotionDiagnostic="refine "+MotionDiagnostic;return null;}
            PointF[] corners = new PointF[4], raw = new PointF[4];
            double[] projection=null;bool accepted=false;
            for(int attempt=0;attempt<2;attempt++)
            {
                Candidate verified=null;int modelEdges=best.Edges;
                if(codedMotion && best.Edges==1)verified=best;else Consider(best,ref verified,false);best.Edges=modelEdges;
                if(verified!=null)
                {
                    for(int i=0;i<4;i++){PointF p=Transform(new PointF(previous.Corners[i].X/2,previous.Corners[i].Y/2),best);corners[i]=new PointF(p.X*2,p.Y*2);p=lens.Distort(p);raw[i]=new PointF(p.X*2,p.Y*2);}
                    projection=Projection.Fit(corners,ScreenCoordinates.UnitCorners);
                    if(projection!=null)
                    {
                        if(codedMotion)
                        {
                            bool bands=best.Edges==1?BorderTracker.MotionMeasuredBandsMatch(pixels,frameWidth,frameHeight,corners,previous.Distortion,game,motionThreshold,best.MeasuredMask):BorderTracker.MotionBandsMatch(pixels,frameWidth,frameHeight,corners,previous.Distortion,game,motionThreshold);
                            bool codes=BorderTracker.MotionCutsMatch(pixels,frameWidth,frameHeight,corners,previous.Distortion,game,motionThreshold,best.Edges==1?1:2,best.Edges==1?best.MeasuredMask:0);
                            accepted=bands && codes;if(!accepted)MotionDiagnostic="bands="+bands+" codes="+codes;
                        }
                        else accepted=DarkInterior(mask,corners,game,pixels);
                    }
                    else MotionDiagnostic="H";
                }
                else MotionDiagnostic="verification";
                if(accepted)break;
                if(!codedMotion || best.Edges==1 || attempt!=0)break;
                best=RefineMotion(new Candidate(initial.Dx,initial.Dy,initial.Scale,initial.Angle) {Edges=1},pixels);
                if(best==null)break;
            }
            if(!accepted)return null;
            var recovered = new BorderObservation { Corners = corners, ImageCorners = raw, Distortion = previous.Distortion,
                Aim = Projection.Apply(projection, new PointF(frameWidth / 2f, frameHeight / 2f)),
                Confidence = fullConfidence * best.Support, Partial = true,TwoEdgeAssisted=codedMotion,CodedEdges=codedMotion?best.Edges:0,
                VerifiedPattern=codedMotion && BorderTracker.CodedIdentityMatch(pixels,frameWidth,frameHeight,corners,previous.Distortion,game,motionThreshold) };
            if(!codedMotion && !AcceptsGamePlane(recovered,game,pixels,frameWidth,frameHeight))return null;
            previous=recovered;
            // Plain borders need three current edges. Coded recovery updates the
            // accepted measurement time in Detect, without replacing the anchor.
            if(!codedMotion)supportedTicks = ticks;
            orientationCorners = previous.Corners;
            if(!codedMotion)RememberGamePlane(previous, game, ticks, pixels);
            Reason = null;
            return previous;
        }

        private bool AcceptsGamePlane(BorderObservation observation,GameBorderHint game,byte[] pixels,int width,int height)
            => game==null || game.PatternVersion<3 || segments.AcceptsAnchor(observation,game.Optics==null?cameraCalibration.Estimate:game.Optics.Geometry(),game,width,height,pixels,detector.Threshold);

        private void RememberGamePlane(BorderObservation observation, GameBorderHint game, long ticks, byte[] pixels)
        {
            if (game == null) return;
            if(game.PatternVersion<3)
                twoEdgeTracker.Observe(observation, game.Optics == null ? cameraCalibration.Estimate : game.Optics.Geometry(), game, ticks, pixels, imageWidth, imageHeight, detector.Threshold);
            if (game.PatternVersion == 2 && !observation.TwoEdgeAssisted)
                coded.Anchor(observation, game, imageWidth, imageHeight, pixels, ticks, cameraCalibration.Estimate);
            if (game.PatternVersion >= 3 && !observation.TwoEdgeAssisted)
            {
                segments.Anchor(observation, game.Optics == null ? cameraCalibration.Estimate : game.Optics.Geometry(), game, imageWidth, imageHeight, ticks, pixels, detector.Threshold);
                observation.SegmentState = segments.Export();
            }
        }

        // Minimum image x+y does not identify screen top-left; match four cyclic labelings using prior directions and aspect ratio.
        // Preserve only the labels of currently measured corners, not predicted positions. Acquire initially in the normal orientation.
        internal static BorderObservation AlignCorners(BorderObservation observation, PointF[] reference, bool permitShift, Size camera)
        {
            if (reference == null) return observation;
            double[] oldLengths = new double[4], newLengths = new double[4];
            for (int i = 0; i < 4; i++)
            {
                PointF a = reference[i], b = reference[(i + 1) % 4];
                oldLengths[i] = Math.Sqrt((b.X - a.X) * (double)(b.X - a.X) + (b.Y - a.Y) * (double)(b.Y - a.Y));
                a = observation.Corners[i]; b = observation.Corners[(i + 1) % 4];
                newLengths[i] = Math.Sqrt((b.X - a.X) * (double)(b.X - a.X) + (b.Y - a.Y) * (double)(b.Y - a.Y));
                if (oldLengths[i] < 1 || newLengths[i] < 1) return null;
            }
            double oldRatio = (oldLengths[0] + oldLengths[2]) / (oldLengths[1] + oldLengths[3]);
            double best = double.MinValue, second = double.MinValue;
            int shift = 0;
            for (int candidate = 0; candidate < 4; candidate++)
            {
                double score = 0;
                for (int i = 0; i < 4; i++)
                {
                    int j = (i + candidate) % 4;
                    PointF a = reference[i], b = reference[(i + 1) % 4], c = observation.Corners[j], d = observation.Corners[(j + 1) % 4];
                    score += ((b.X - a.X) * (double)(d.X - c.X) + (b.Y - a.Y) * (double)(d.Y - c.Y)) / (oldLengths[i] * newLengths[j]);
                }
                double ratio = (newLengths[candidate] + newLengths[(candidate + 2) % 4]) / (newLengths[(candidate + 1) % 4] + newLengths[(candidate + 3) % 4]);
                score -= 2 * Math.Abs(Math.Log(ratio / oldRatio));
                if (score > best) { second = best; best = score; shift = candidate; } else second = Math.Max(second, score);
            }
            if (best < 2.4 || best - second < 0.5 || (!permitShift && shift != 0)) return null;
            if (shift != 0)
            {
                PointF[] corners = new PointF[4], raw = new PointF[4];
                for (int i = 0; i < 4; i++) { corners[i] = observation.Corners[(i + shift) % 4]; raw[i] = observation.ImageCorners[(i + shift) % 4]; }
                observation.Corners = corners; observation.ImageCorners = raw;
                double[] inverse = Projection.Fit(corners, ScreenCoordinates.UnitCorners);
                if (inverse == null) return null;
                observation.Aim = Projection.Apply(inverse, new PointF(camera.Width / 2f, camera.Height / 2f));
            }
            return observation;
        }

        private sealed class Candidate
        {
            internal readonly double Dx, Dy, Scale, Angle, Cos, Sin;
            internal readonly double A,B,C,D;
            internal readonly double G,H;
            internal double Score;
            internal double Support;
            internal int Edges;
            internal int MeasuredMask;
            internal Candidate(double dx, double dy, double scale, double angle)
            { Dx = dx; Dy = dy; Scale = scale; Angle = angle; Cos = Math.Cos(angle) * scale; Sin = Math.Sin(angle) * scale;A=Cos;B=-Sin;C=Sin;D=Cos; }
            internal Candidate(double dx,double dy,double a,double b,double c,double d,double g=0,double h=0)
            {Dx=dx;Dy=dy;A=a;B=b;C=c;D=d;G=g;H=h;Cos=a;Sin=c;Scale=Math.Sqrt(Math.Max(0,a*d-b*c));Angle=Math.Atan2(c,a);}
        }

        private PointF Transform(PointF p, Candidate c)
        {
            double x = p.X - center.X, y = p.Y - center.Y;
            double denominator=1+(c.G*x+c.H*y)/Math.Max(width,height);
            return new PointF((float)(center.X + (x * c.A + y * c.B)/denominator + c.Dx), (float)(center.Y + (x * c.C + y * c.D)/denominator + c.Dy));
        }

        private bool ClipMotionEdge(PointF a,PointF b,out double start,out double end)
        {
            // Sample the part near the sensor, not an entire mostly off-screen edge.
            // Keep a search margin so a moving boundary can enter the current view.
            double left=double.MaxValue,top=double.MaxValue,right=double.MinValue,bottom=double.MinValue;
            foreach(PointF raw in new[]{new PointF(0,0),new PointF(width,0),new PointF(width,height),new PointF(0,height)})
            {PointF p=lens.Rectify(raw);left=Math.Min(left,p.X);right=Math.Max(right,p.X);top=Math.Min(top,p.Y);bottom=Math.Max(bottom,p.Y);}
            left-=32;right+=32;top-=32;bottom+=32;double lo=0,hi=1,dx=b.X-a.X,dy=b.Y-a.Y;
            bool Clip(double p,double q)
            {if(Math.Abs(p)<1e-9)return q>=0;double t=q/p;if(p<0)lo=Math.Max(lo,t);else hi=Math.Min(hi,t);return lo<=hi;}
            bool visible=Clip(-dx,a.X-left) && Clip(dx,right-a.X) && Clip(-dy,a.Y-top) && Clip(dy,bottom-a.Y);
            start=lo;end=hi;return visible;
        }

        // Plain borders fit three outer boundaries with a similarity transform.
        // Coded borders fit a projectivity to stripe centres and notch caps,
        // so two sides constrain motion both across and along the visible lines.
        private Candidate RefineMotion(Candidate candidate, byte[] pixels)
        {
            int iterations=codedMotion && candidate.Edges==1?6:4;
            for (int iteration = 0; iteration < iterations; iteration++)
            {
                bool projective=codedMotion && candidate.Edges>=2;
                int minimumEdges=codedMotion && !projective?1:codedMotion?2:3;
                int dimensions=projective?8:4;
                double[,] rows = new double[dimensions, dimensions+1];
                int count = 0, edges = 0;
                double error = 0;
                int retained=0,retainedEdges=0,retainedMask=0;double retainedError=0;
                for (int edge = 0; edge < 4; edge++)
                {
                    if(!motionVisible[edge])continue;
                    PointF a = Transform(new PointF(previous.Corners[edge].X / 2, previous.Corners[edge].Y / 2), candidate);
                    PointF b = Transform(new PointF(previous.Corners[(edge + 1) % 4].X / 2, previous.Corners[(edge + 1) % 4].Y / 2), candidate);
                    if(codedMotion){a=Transform(motionCenterA[edge],candidate);b=Transform(motionCenterB[edge],candidate);}
                    double length = Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
                    if (length < 1) return null;
                    double nx = (b.Y - a.Y) / length, ny = (a.X - b.X) / length;
                    int edgeCount = 0;
                    int edgeRetained=0;
                    for (int sample = 0; sample < 20; sample++)
                    {
                        if(codedMotion && (!double.IsFinite(motionFractions[edge*20+sample]) || CodedBorderPattern.IsGap(edge,motionFractions[edge*20+sample],detector.GameBorder)))continue;
                        PointF p = Transform(samples[edge * 20 + sample], candidate);
                        PointF raw = lens.Distort(p);
                        if (raw.X < 0 || raw.Y < 0 || raw.X >= width || raw.Y >= height) continue;
                        PointF along = lens.Distort(new PointF((float)(p.X - ny * 2), (float)(p.Y + nx * 2)));
                        double tx = along.X - raw.X, ty = along.Y - raw.Y, tangent = Math.Sqrt(tx * tx + ty * ty);
                        if (tangent < 0.01) continue;
                        double normalX = ty / tangent, normalY = -tx / tangent;
                        PointF? boundary = codedMotion?FindBandCentre(pixels,raw.X*2,raw.Y*2,normalX,normalY):FindBoundary(pixels, raw.X * 2, raw.Y * 2, normalX, normalY);
                        if (!boundary.HasValue) continue;
                        PointF source=samples[edge*20+sample];
                        PointF measured = lens.Rectify(new PointF(boundary.Value.X / 2, boundary.Value.Y / 2));
                        double residual = nx * (measured.X - p.X) + ny * (measured.Y - p.Y);
                        double qx = p.X - center.X - candidate.Dx, qy = p.Y - center.Y - candidate.Dy;
                        double sx=source.X-center.X,sy=source.Y-center.Y;
                        double denominator=1+(candidate.G*sx+candidate.H*sy)/Math.Max(width,height),dot=nx*qx+ny*qy;
                        double[] jacobian=projective?new[]{nx,ny,nx*sx/denominator,nx*sy/denominator,ny*sx/denominator,ny*sy/denominator,-dot*sx/Math.Max(width,height)/denominator,-dot*sy/Math.Max(width,height)/denominator}:new[]{nx,ny,(nx*qx+ny*qy)/candidate.Scale,-nx*qy+ny*qx};
                        double weight=codedMotion?Math.Min(1,1.25/Math.Max(1.25,Math.Abs(residual))):1;
                        for (int i = 0; i < dimensions; i++)
                        {
                            for (int j = 0; j < dimensions; j++) rows[i, j] += weight*jacobian[i] * jacobian[j];
                            rows[i, dimensions] += weight*jacobian[i] * residual;
                        }
                        count++; edgeCount++; error += residual * residual;
                        if(Math.Abs(residual)<=2){retained++;edgeRetained++;retainedError+=residual*residual;}
                    }
                    if (edgeCount >= 5) edges++;
                    if(edgeRetained>=5 && edgeRetained>=edgeCount*.65){retainedEdges++;retainedMask|=1<<edge;}
                }
                if (edges < minimumEdges || count < (minimumEdges==1?5:codedMotion?12:30)){MotionDiagnostic="edges="+edges+" count="+count;return null;}
                if(codedMotion)
                {
                    int markers=0,markerEdges=0,retainedMarkerEdges=0,retainedMarkers=0;
                    for(int edge=0;edge<4;edge++)
                    {
                        if(!motionVisible[edge])continue;
                        PointF a=Transform(motionCenterA[edge],candidate),b=Transform(motionCenterB[edge],candidate);
                        double length=Math.Sqrt(Math.Pow(b.X-a.X,2)+Math.Pow(b.Y-a.Y,2));if(length<1)continue;
                        double tx=(b.X-a.X)/length,ty=(b.Y-a.Y)/length;
                        int edgeMarkers=0;
                        int edgeRetained=0;
                        for(int marker=0;marker<6;marker++)
                        {
                            PointF p=Transform(motionMarkers[edge*6+marker],candidate),raw=lens.Distort(p);
                            if(raw.X<2 || raw.Y<2 || raw.X>=width-2 || raw.Y>=height-2)continue;
                            PointF along=lens.Distort(new PointF((float)(p.X+tx*2),(float)(p.Y+ty*2)));
                            double dx=along.X-raw.X,dy=along.Y-raw.Y,norm=Math.Sqrt(dx*dx+dy*dy);if(norm<.01)continue;
                            double polarity=marker%2==0?1:-1;
                            PointF? boundary=null;double nearest=double.PositiveInfinity;
                            // Exposure and blur change the visible band thickness.
                            // Locate each cap on several nearby cross-band profiles;
                            // only its position along the measured edge is constrained.
                            for(int search=0;search<2 && !boundary.HasValue;search++)
                            foreach(double offset in new[]{0d,-3,3,-6,6})
                            {
                                PointF? cap=FindBoundary(pixels,raw.X*2-dy/norm*offset,raw.Y*2+dx/norm*offset,dx/norm*polarity,dy/norm*polarity,search==0?16:48);
                                if(!cap.HasValue)continue;
                                double distance=Math.Abs((cap.Value.X-raw.X*2)*dx/norm+(cap.Value.Y-raw.Y*2)*dy/norm)+Math.Abs(offset)*.05;
                                if(distance<nearest){nearest=distance;boundary=cap;}
                            }
                            if(!boundary.HasValue)continue;
                            PointF measured=lens.Rectify(new PointF(boundary.Value.X/2,boundary.Value.Y/2));
                            double residual=tx*(measured.X-p.X)+ty*(measured.Y-p.Y),qx=p.X-center.X-candidate.Dx,qy=p.Y-center.Y-candidate.Dy;
                            PointF source=motionMarkers[edge*6+marker];double sx=source.X-center.X,sy=source.Y-center.Y;
                            double denominator=1+(candidate.G*sx+candidate.H*sy)/Math.Max(width,height),dot=tx*qx+ty*qy;
                            double[] jacobian=projective?new[]{tx,ty,tx*sx/denominator,tx*sy/denominator,ty*sx/denominator,ty*sy/denominator,-dot*sx/Math.Max(width,height)/denominator,-dot*sy/Math.Max(width,height)/denominator}:new[]{tx,ty,(tx*qx+ty*qy)/candidate.Scale,-tx*qy+ty*qx};
                            double weight=Math.Min(1,1.25/Math.Max(1.25,Math.Abs(residual)));
                            for(int i=0;i<dimensions;i++){for(int j=0;j<dimensions;j++)rows[i,j]+=weight*jacobian[i]*jacobian[j];rows[i,dimensions]+=weight*jacobian[i]*residual;}
                            count++;markers++;edgeMarkers++;error+=residual*residual;
                            if(Math.Abs(residual)<=2){retained++;retainedMarkers++;edgeRetained++;retainedError+=residual*residual;}
                        }
                        if(edgeMarkers>0)markerEdges++;
                        if(edgeRetained>0)retainedMarkerEdges++;
                    }
                    int minimumMarkers=!projective || edges>=3?2:4,minimumMarkerEdges=!projective || edges>=3?1:2;
                    if(markers<minimumMarkers || markerEdges<minimumMarkerEdges){MotionDiagnostic="notch caps="+markers+" edges="+markerEdges;return null;}
                    if(iteration==iterations-1 && (retainedMarkerEdges<minimumMarkerEdges || retainedMarkers<minimumMarkers)){MotionDiagnostic="inlier marker edges="+retainedMarkerEdges+" caps="+retainedMarkers;return null;}
                }
                if (iteration == iterations-1)
                {
                    double rms=Math.Sqrt((codedMotion?retainedError:error)/(codedMotion?Math.Max(1,retained):count));
                    MotionDiagnostic="rms="+rms.ToString("F2")+" retained="+retained+"/"+count;
                    candidate.MeasuredMask=retainedMask;
                    candidate.Support=(codedMotion?retained:count)/(double)count;
                    return rms<=1.25 && (!codedMotion || retainedEdges>=minimumEdges && retained>=count*.8)?candidate:null;
                }
                double[] delta = codedMotion?PlaneGeometry.Solve(rows):Solve(rows);
                if(projective)
                {
                    bool valid=delta!=null;
                    if(delta!=null)for(int i=0;i<dimensions;i++)valid &= double.IsFinite(delta[i]) && Math.Abs(delta[i])<(i<2?32:.12);
                    if(!valid){MotionDiagnostic="projective solve";return null;}
                    candidate=new Candidate(candidate.Dx+delta[0],candidate.Dy+delta[1],candidate.A+delta[2],candidate.B+delta[3],candidate.C+delta[4],candidate.D+delta[5],candidate.G+delta[6],candidate.H+delta[7]) {Edges=candidate.Edges};
                    if(candidate.A*candidate.D-candidate.B*candidate.C<=.3){MotionDiagnostic="projective handedness";return null;}
                    continue;
                }
                if (delta == null || Math.Abs(delta[0]) > (codedMotion?24:8) || Math.Abs(delta[1]) > (codedMotion?24:8) || Math.Abs(delta[2]) > (codedMotion?.08:.04) || Math.Abs(delta[3]) > (codedMotion?.08:.04))
                {MotionDiagnostic="delta="+(delta==null?"singular":string.Join(",",delta));return null;}
                candidate = new Candidate(candidate.Dx + delta[0], candidate.Dy + delta[1], candidate.Scale + delta[2], candidate.Angle + delta[3]) {Edges=candidate.Edges};
            }
            return null;
        }

        private PointF? FindBoundary(byte[] pixels, double x, double y, double nx, double ny,int range=16)
        {
            double closest = double.MaxValue;
            PointF? result = null;
            if(codedMotion)
            {
                // Reuse one sampled profile for the crossing and both contrast sides.
                // A wide fallback search should not read every pixel three times.
                Span<double> values=stackalloc double[2*range+7];
                double high=double.NegativeInfinity,low=double.PositiveInfinity;
                for(int step=-range-3;step<=range+3;step++){double value=Brightness(pixels,x+nx*step,y+ny*step);values[step+range+3]=value;if(double.IsFinite(value)){high=Math.Max(high,value);low=Math.Min(low,value);}}
                if(high<60 || high-low<40)return null;double threshold=(high+low)*.5;
                for(int step=1-range;step<=range;step++)
                {
                    int i=step+range+3;double inside=values[i-3],outside=values[i+3],previous=values[i-1],value=values[i];
                    if(inside>=60 && inside-outside>=Math.Max(25,(high-low)*.3) && previous>=threshold && value<threshold)
                    {
                        double crossing=step-1+(previous-threshold)/(previous-value);
                        if(Math.Abs(crossing)<closest){closest=Math.Abs(crossing);result=new PointF((float)(x+nx*crossing),(float)(y+ny*crossing));}
                    }
                }
                return result;
            }
            double previousValue = Brightness(pixels, x - nx * range, y - ny * range);
            for (int step = 1-range; step <= range; step++)
            {
                double value = Brightness(pixels, x + nx * step, y + ny * step);
                if (previousValue >= motionThreshold && value < motionThreshold)
                {
                    double crossing = step - 1 + (previousValue - motionThreshold) / (previousValue - value);
                    double inside = Brightness(pixels, x + nx * (crossing - 2), y + ny * (crossing - 2));
                    double outside = Brightness(pixels, x + nx * (crossing + 2), y + ny * (crossing + 2));
                    if (Math.Abs(crossing) < closest && inside >= motionThreshold && outside < motionThreshold && (!codedMotion || inside-outside>=35))
                    { closest = Math.Abs(crossing); result = new PointF((float)(x + nx * crossing), (float)(y + ny * crossing)); }
                }
                previousValue = value;
            }
            return result;
        }

        private PointF? FindBandCentre(byte[] pixels,double x,double y,double nx,double ny)
        {
            // Symmetric exposure blur widens a stripe but preserves its centre.
            // Fitting the outer blurred shoulder would bias the inferred screen size.
            const int range=32;Span<double> values=stackalloc double[range*2+1];
            for(int i=-range;i<=range;i++)values[i+range]=Brightness(pixels,x+nx*i,y+ny*i);
            int peak=0;double nearest=double.PositiveInfinity;
            for(int i=-16;i<=16;i++)
            {
                double value=values[i+range];if(value<60 || value<values[i+range-2] || value<values[i+range+2])continue;
                if(Math.Abs(i)<nearest){nearest=Math.Abs(i);peak=i;}
            }
            if(!double.IsFinite(nearest))return null;
            double high=values[peak+range],leftBase=values[0],rightBase=values[range*2];
            if(!double.IsFinite(leftBase) || !double.IsFinite(rightBase) || high-Math.Max(leftBase,rightBase)<40)return null;
            double left=double.NaN,right=double.NaN,leftTarget=(high+leftBase)*.5,rightTarget=(high+rightBase)*.5;
            for(int i=peak-1;i>=-range;i--)if(values[i+range]<leftTarget)
            {double a=values[i+range],b=values[i+range+1];left=i+(leftTarget-a)/(b-a);break;}
            for(int i=peak+1;i<=range;i++)if(values[i+range]<rightTarget)
            {double a=values[i+range-1],b=values[i+range];right=i-1+(a-rightTarget)/(a-b);break;}
            if(!double.IsFinite(left) || !double.IsFinite(right) || right-left<2 || right-left>48)return null;
            double middle=(left+right)*.5;return new PointF((float)(x+nx*middle),(float)(y+ny*middle));
        }

        private double Brightness(byte[] pixels, double x, double y)
        {
            int px = (int)Math.Floor(x), py = (int)Math.Floor(y);
            if (px < 0 || py < 0 || px + 1 >= imageWidth || py + 1 >= imageHeight) return double.NaN;
            double value = 0;
            for (int dy = 0; dy <= 1; dy++)
            for (int dx = 0; dx <= 1; dx++)
            {
                int offset = ((py + dy) * imageWidth + px + dx) * 4;
                double weight = (dx == 0 ? 1 - (x - px) : x - px) * (dy == 0 ? 1 - (y - py) : y - py);
                value += weight * Math.Min(pixels[offset], Math.Min(pixels[offset + 1], pixels[offset + 2]));
            }
            return value;
        }

        private static double[] Solve(double[,] rows)
        {
            for (int column = 0; column < 4; column++)
            {
                int pivot = column;
                for (int row = column + 1; row < 4; row++) if (Math.Abs(rows[row, column]) > Math.Abs(rows[pivot, column])) pivot = row;
                if (Math.Abs(rows[pivot, column]) < 1e-8) return null;
                for (int j = column; j <= 4; j++) { double value = rows[column, j]; rows[column, j] = rows[pivot, j]; rows[pivot, j] = value; }
                double scale = rows[column, column];
                for (int j = column; j <= 4; j++) rows[column, j] /= scale;
                for (int row = 0; row < 4; row++)
                {
                    if (row == column) continue;
                    double factor = rows[row, column];
                    for (int j = column; j <= 4; j++) rows[row, j] -= factor * rows[column, j];
                }
            }
            return new[] { rows[0, 4], rows[1, 4], rows[2, 4], rows[3, 4] };
        }

        private void Consider(Candidate candidate, ref Candidate best, bool coarse)
        {
            int visible = 0, matched = 0, edges = 0, clipped = 0;
            double cost = 0;
            for (int edge = 0; edge < 4; edge++)
            {
                if(!motionVisible[edge]){clipped+=20;continue;}
                int edgeVisible = 0, edgeMatched = 0;
                for (int sample = 0; sample < 20; sample++)
                {
                    if(codedMotion && (!double.IsFinite(motionFractions[edge*20+sample]) || CodedBorderPattern.IsGap(edge,motionFractions[edge*20+sample],detector.GameBorder)))continue;
                    PointF p = lens.Distort(Transform(samples[edge * 20 + sample], candidate));
                    int x = (int)Math.Round(p.X), y = (int)Math.Round(p.Y);
                    if (x < 0 || y < 0 || x >= width || y >= height) { clipped++; continue; }
                    int d = distance[y * width + x];
                    visible++; edgeVisible++; cost += Math.Min(15, d);
                    if (d <= (coarse ? 15 : 6)) { matched++; edgeMatched++; }
                }
                if (edgeVisible >= 5 && edgeMatched >= edgeVisible * (coarse ? 0.65 : 0.8)) edges++;
            }
            // Do not treat broken image segments or a switch to another white object as valid completion.
            if(edges>motionMaxEdges || edges==motionMaxEdges && visible>motionMaxVisible){motionMaxEdges=edges;motionMaxVisible=visible;}
            if (clipped < 4 || visible < (codedMotion?5:30) || edges < (codedMotion?1:3) || matched < visible * (coarse ? 0.7 : 0.9)) return;
            candidate.Edges=edges;
            candidate.Support = matched / (double)visible;
            candidate.Score = cost / visible + 0.0005 * (candidate.Dx * candidate.Dx + candidate.Dy * candidate.Dy) +
                0.1 * Math.Abs(candidate.Scale - 1) + Math.Abs(candidate.Angle);
            if(codedMotion)
            {
                double mismatch=0;int codes=0;
                double Read(PointF p){PointF raw=lens.Distort(Transform(p,candidate));return Brightness(motionPixels,raw.X*2,raw.Y*2);}
                for(int i=0;i<12;i++)
                {
                    double a=Read(motionCodeBefore[i]),b=Read(motionCodeAfter[i]),black=Read(motionCodeBlack[i]);
                    if(!double.IsFinite(a) || !double.IsFinite(b) || !double.IsFinite(black))continue;
                    mismatch+=(150-Math.Clamp(Math.Min(a,b)-black,-150,150))/75;codes++;
                }
                candidate.Score+=codes>=2?mismatch/codes:4;
            }
            if (best == null || candidate.Score < best.Score) best = candidate;
        }

        private bool DarkInterior(byte[] mask, PointF[] corners, GameBorderHint game, byte[] pixels)
        {
            if (game != null) return BorderTracker.DarkGameGap(pixels, imageWidth, imageHeight, corners, previous.Distortion, game, detector.Threshold);
            double[] projection = Projection.Fit(ScreenCoordinates.UnitCorners, corners);
            if (projection == null) return false;
            int visible = 0, white = 0;
            for (int sample = 0; sample < 16; sample++)
            {
                PointF test = new PointF((sample % 4 + 1) / 5f, (sample / 4 + 1) / 5f);
                PointF p = Projection.Apply(projection, test);
                p = lens.Distort(new PointF(p.X / 2, p.Y / 2));
                int px = (int)Math.Round(p.X), py = (int)Math.Round(p.Y);
                if (px < 0 || py < 0 || px >= width || py >= height) continue;
                visible++; if (mask[py * width + px] != 0) white++;
            }
            return visible >= 8 && white <= 3;
        }
    }
}
