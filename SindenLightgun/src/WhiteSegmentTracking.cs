using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;

namespace SindenLightgun
{
    // Fit the current white pieces' centre lines and actual intensity crossings at
    // their ends. Known interval lengths observe approach; band width checks the fit.
    internal sealed class WhiteSegmentTracking
    {
        private PlaneGeometry.Pose pose;
        private PlaneGeometry.Pose referencePose;
        private double[] warp;
        private double[] associationImage;
        private long associationTicks;
        private GameBorderHint hint;
        private LensProjection lens;
        private int width, height;
        private double distortion;
        private long lastTicks;
        private long widthCalibrationTicks;
        private bool extendCaps;
        private bool censorCorners;
        private byte[] mask, pixels;
        private int[] queue;
        private readonly double[] widthBias = {1,1,1,1};
        private PlaneGeometry.Pose pendingPose;
        private BorderObservation pending;
        private long pendingTicks;
        private List<BandSample> pendingBands;
        private readonly int[] rejected = new int[6];
        internal string Diagnostic { get; private set; }
        internal string FitDiagnostic { get; private set; }
        private sealed class Piece
        {
            internal PointF A, B, Axis;
            internal bool ClipA, ClipB;
            internal bool WidthClipped;
            internal int BoundarySide;
            internal double Width;
        }
        private sealed class Group
        {
            internal PointF Center, Axis;
            internal readonly List<Piece> Pieces = new List<Piece>();
        }
        private sealed class PointMatch { internal PointF Uv, Pixel; }
        private sealed class PendingState
        {
            internal BorderObservation Observation;internal PlaneGeometry.Pose Pose;internal long Ticks;
            internal List<BandSample> Bands;
        }
        private PendingState CapturePending()=>pending==null?null:new PendingState {Observation=pending,Pose=pendingPose,Ticks=pendingTicks,Bands=pendingBands};
        private BorderObservation RestorePending(PendingState state)
        {if(state==null)return null;pending=state.Observation;pendingPose=state.Pose;pendingTicks=state.Ticks;pendingBands=state.Bands;return pending;}
        private sealed class Cap { internal double Fraction, At; internal PointF Pixel; }
        private sealed class BandSample { internal int Edge; internal double Fraction, Width; }
        private sealed class Hypothesis
        {
            internal int Edge, Group;
            internal double Score, Span;
            internal bool RequiresSecondEdge;
            internal PointF Start, End;
            internal double StartSigma, EndSigma;
            internal readonly List<PointMatch> Points = new List<PointMatch>();
            internal readonly List<Cap> Caps = new List<Cap>();
            internal readonly List<BandSample> Bands = new List<BandSample>();
        }

        internal void Reset() { pose = referencePose = pendingPose = null; pending = null; pendingBands = null; warp = associationImage = null; hint = null; lastTicks = widthCalibrationTicks = associationTicks = 0; }

        internal bool AcceptsAnchor(BorderObservation observed,PlaneGeometry.Camera camera,GameBorderHint game,int w,int h,byte[] image,int threshold)
        {
            if(game==null || game.PatternVersion<3)return true;
            double[] projection=Projection.Fit(ScreenCoordinates.UnitCorners,observed.Corners);if(projection==null)return false;
            var currentLens=new LensProjection(w,h,observed.Distortion);var bands=new List<double>();
            for(int edge=0;edge<4;edge++)
            {
                PointF a=currentLens.Distort(Projection.Apply(projection,CodedBorderPattern.Point(edge,.5,0,game)));
                PointF b=currentLens.Distort(Projection.Apply(projection,CodedBorderPattern.Point(edge,.5,1,game)));
                if(a.X<0 || a.Y<0 || a.X>=w || a.Y>=h || b.X<0 || b.Y<0 || b.X>=w || b.Y>=h)continue;
                bands.Add(Distance(a,b));
            }
            bands.Sort();bool unresolved=bands.Count>0 && bands[bands.Count/2]<2.4,jump=false;
            if(pose!=null && ReferenceEquals(hint,game) && camera!=null)
            {
                var measured=TwoEdgeTracking.PoseFromCorners(observed.Corners,camera,game.Width/(double)game.Height,Math.Max(8,w*.04));
                if(measured==null)return false;
                double ratio=measured.Distance/pose.Distance;jump=ratio<.55 || ratio>1.8 || !double.IsFinite(ratio);
            }
            return !unresolved && !jump || BorderTracker.CodedIdentityMatch(image,w,h,observed.Corners,observed.Distortion,game,threshold);
        }

        internal void Anchor(BorderObservation observed, PlaneGeometry.Camera camera, GameBorderHint game, int w, int h, long ticks, byte[] image, int threshold)
        {
            if (observed == null || camera == null || game == null || game.PatternVersion < 3 || observed.TwoEdgeAssisted) return;
            var candidate = TwoEdgeTracking.PoseFromCorners(observed.Corners, camera, game.Width / (double)game.Height, Math.Max(8, w * .04));
            if (candidate == null) return;
            var metric = new PointF[4]; for (int i=0;i<4;i++) metric[i]=candidate.Project(ScreenCoordinates.UnitCorners[i]);
            double[] inverse=Projection.Fit(metric,ScreenCoordinates.UnitCorners), actual=Projection.Fit(ScreenCoordinates.UnitCorners,observed.Corners);
            if(inverse==null || actual==null)return;
            var corrected=new PointF[4];for(int i=0;i<4;i++)corrected[i]=Projection.Apply(inverse,Projection.Apply(actual,ScreenCoordinates.UnitCorners[i]));
            double[] correction=Projection.Fit(ScreenCoordinates.UnitCorners,corrected);if(correction==null)return;
            pose=referencePose=candidate;warp=correction;hint=game;width=w;height=h;distortion=observed.Distortion;lens=new LensProjection(w,h,distortion);lastTicks=ticks;
            ObserveMotion(observed,ticks);
            pixels=image;pending=null;
            if(widthCalibrationTicks!=0 && ticks-widthCalibrationTicks<Stopwatch.Frequency/4)return;
            widthCalibrationTicks=ticks;
            double[] toFrame=Projection.Fit(observed.Corners,ScreenCoordinates.UnitCorners),toImage=Projection.Fit(ScreenCoordinates.UnitCorners,observed.Corners);
            if(toFrame==null || toImage==null)return;
            var ratios=new List<double>[] {new List<double>(),new List<double>(),new List<double>(),new List<double>()};
            foreach(Piece piece in Extract(Math.Clamp(threshold,110,210)))
            {
                if(piece.ClipA || piece.ClipB || piece.WidthClipped)continue;
                PointF uv=Projection.Apply(toFrame,Mid(piece.A,piece.B));double[] distance={Math.Abs(uv.Y)*game.Height,Math.Abs(1-uv.X)*game.Width,Math.Abs(1-uv.Y)*game.Height,Math.Abs(uv.X)*game.Width};
                int edge=0;for(int i=1;i<4;i++)if(distance[i]<distance[edge])edge=i;
                if(distance[edge]>game.Band*1.5)continue;
                double along=edge==0?uv.X:edge==1?uv.Y:edge==2?1-uv.X:1-uv.Y;
                double length=edge%2==0?game.Width:game.Height,guard=Math.Min(CodedBorderPatternData.GuardBands*game.Band,length*.2);
                double fraction=(along*length-guard)/(length-guard*2);
                double expected=Distance(Projection.Apply(toImage,CodedBorderPattern.Point(edge,fraction,0,game)),Projection.Apply(toImage,CodedBorderPattern.Point(edge,fraction,1,game)));
                double ratio=piece.Width/expected;if(ratio>.5 && ratio<1.5)ratios[edge].Add(ratio);
            }
            for(int edge=0;edge<4;edge++)if(ratios[edge].Count>0){ratios[edge].Sort();widthBias[edge]=ratios[edge][ratios[edge].Count/2];}
        }

        internal BorderObservation Detect(byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            if(pose==null || game!=hint || w!=width || h!=height || ticks<=lastTicks)return null;
            pixels=image;
            extendCaps=false;
            censorCorners=false;
            BorderObservation found=DetectLayered(image,w,h,game,ticks,threshold);
            if(found!=null)return found;
            try
            {
                censorCorners=true;found=DetectLayered(image,w,h,game,ticks,threshold);
                if(found!=null)return found;
            }
            finally{censorCorners=false;}
            try
            {
                extendCaps=true;found=DetectLayered(image,w,h,game,ticks,threshold);
                if(found!=null && BorderTracker.CodedIdentityMatch(image,w,h,found.Corners,distortion,game,threshold,1,2))return found;
                pending=null;return null;
            }
            finally{extendCaps=false;}
        }

        private BorderObservation DetectLayered(byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            List<Piece> bright=Extract(Math.Clamp(threshold,110,210));
            BorderObservation found=DetectPieces(image,w,h,game,ticks,threshold,bright);
            if(found!=null && (found.CodedEdges>=2 || found.VerifiedPattern))return found;
            PendingState fallback=CapturePending();
            // Keep successful measurements unchanged. Only after a failed bright-side
            // extraction, look for a dimmer side at the validators' brightness floor.
            // This is a segmentation seed, not the white/cut acceptance threshold.
            // A dim stripe's peak can sit at the old seed and fragment into dots.
            int lower=Math.Max(130,(int)Math.Round(threshold*.8));
            if(threshold-lower<10)return RestorePending(fallback);
            List<Piece> dim=Extract(lower),combined=new List<Piece>(bright);
            foreach(Piece piece in dim)
            {
                bool duplicate=false;
                foreach(Piece old in bright)
                {
                    if(Math.Abs(Dot(old.Axis,piece.Axis))<.99)continue;
                    PointF delta=Sub(Mid(piece.A,piece.B),Mid(old.A,old.B));
                    double normal=Math.Abs(delta.X*old.Axis.Y-delta.Y*old.Axis.X);
                    if(normal>Math.Max(3,(old.Width+piece.Width)*.5))continue;
                    double a=Dot(Sub(piece.A,old.A),old.Axis),b=Dot(Sub(piece.B,old.A),old.Axis);
                    double length=Distance(old.A,old.B),overlap=Math.Min(length,Math.Max(a,b))-Math.Max(0,Math.Min(a,b));
                    if(overlap>=Math.Min(length,Distance(piece.A,piece.B))*.65){duplicate=true;break;}
                }
                if(!duplicate)combined.Add(piece);
            }
            // Dim-side recovery must not replace precise bright-side cap positions.
            // The merged set preserves those measurements while adding missing arms.
            if(combined.Count>bright.Count)
            {
                found=DetectPieces(image,w,h,game,ticks,threshold,combined);
                if(found!=null && (found.CodedEdges>=2 || found.VerifiedPattern))return found;
                if(fallback==null)fallback=CapturePending();
            }
            found=DetectPieces(image,w,h,game,ticks,threshold,dim);
            if(found!=null && (found.CodedEdges>=2 || found.VerifiedPattern))return found;
            if(fallback==null)fallback=CapturePending();
            return RestorePending(fallback);
        }

        private BorderObservation DetectPieces(byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold,List<Piece> pieces)
        {
            pending=null;
            Array.Clear(rejected,0,rejected.Length);
            List<Group> groups=GroupPieces(pieces);
            var hypotheses=new List<Hypothesis>();
            for(int group=0;group<groups.Count;group++)for(int edge=0;edge<4;edge++)
                Associate(groups[group],group,edge,ticks,threshold,hypotheses);
            hypotheses.Sort((a,b)=>a.Score.CompareTo(b.Score));
            Diagnostic="pieces="+pieces.Count+" groups="+groups.Count+" associations="+hypotheses.Count+" rejected="+string.Join(",",rejected);
            if(hypotheses.Count==0)return TryTrackedCap(pieces,hypotheses,image,w,h,game,ticks,threshold);
            var choices=new List<(Hypothesis First,Hypothesis Second,double Score)>();
            int candidates=Math.Min(48,hypotheses.Count);
            for(int i=0;i<candidates;i++)
            {
                Hypothesis first=hypotheses[i];
                if(!first.RequiresSecondEdge)choices.Add((first,null,first.Score));
                for(int j=i+1;j<candidates;j++)
                {
                    Hypothesis second=hypotheses[j];
                    if(second.Group==first.Group || (second.Edge-first.Edge+4)%2!=1)continue;
                    bool follows=(first.Edge+1)%4==second.Edge;
                    double distance=Distance(follows?first.End:first.Start,follows?second.Start:second.End);
                    double sigma=(follows?first.EndSigma:first.StartSigma)+(follows?second.StartSigma:second.EndSigma)+4;
                    if(distance<=sigma || censorCorners && (first.RequiresSecondEdge || second.RequiresSecondEdge))
                        choices.Add((first,second,first.Score+second.Score+distance/sigma));
                }
            }
            choices.Sort((a,b)=>a.Second==null && b.Second!=null?1:a.Second!=null && b.Second==null?-1:a.Score.CompareTo(b.Score));
            BorderObservation currentPlane=TryThreeProjectivity(hypotheses,image,w,h,game,ticks,threshold);
            if(currentPlane==null)currentPlane=TryProjectivity(choices,hypotheses,image,w,h,game,ticks,threshold);
            if(currentPlane!=null)return currentPlane;
            foreach(var choice in choices)
            {
                if(choice.Second!=null || choice.First.RequiresSecondEdge)continue;
                BorderObservation tracked=TrackObservedSide(choice.First,hypotheses,image,w,h,game,ticks,threshold);
                if(tracked!=null)return tracked;
            }
            BorderObservation capMotion=TryTrackedCap(pieces,hypotheses,image,w,h,game,ticks,threshold);if(capMotion!=null)return capMotion;
            Diagnostic+="; rectangle pose rejected";return null;
        }

        // One labelled cap plus its current line direction observes translation
        // and roll. If the other cap is cropped, retain scale from the last image;
        // never manufacture a fresh distance from that underdetermined view.
        private BorderObservation TryTrackedCap(List<Piece> pieces,List<Hypothesis> hypotheses,byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            double age=(ticks-associationTicks)/(double)Stopwatch.Frequency;
            if(associationImage==null || age<=0 || age>.1)return null;
            PointF[] best=null;double bestCost=double.PositiveInfinity;
            foreach(Piece piece in pieces)for(int edge=0;edge<4;edge++)
            {
                PointF oldA=Predict(CodedBorderPattern.Point(edge,0,.5,hint)),oldB=Predict(CodedBorderPattern.Point(edge,1,.5,hint));double length=Distance(oldA,oldB);if(length<40)continue;
                PointF oldAxis=Mul(Sub(oldB,oldA),1/length),axis=Dot(oldAxis,piece.Axis)<0?Mul(piece.Axis,-1):piece.Axis;
                double cosine=Dot(oldAxis,axis),sine=oldAxis.X*(double)axis.Y-oldAxis.Y*(double)axis.X;if(cosine<.985)continue;
                bool forward=Dot(Sub(piece.B,piece.A),axis)>0;
                for(int cap=0;cap<2;cap++)
                {
                    if(cap==0?piece.ClipA:piece.ClipB)continue;PointF measured=cap==0?piece.A:piece.B;bool whiteAfter=forward?cap==0:cap!=0;
                    PointF normal=new PointF(-axis.Y,axis.X);double Read(double along){double peak=0;foreach(double across in new[]{0d,-2,2}){double value=Sample(Add(Add(measured,axis,along),normal,across));if(double.IsFinite(value))peak=Math.Max(peak,value);}return peak;}
                    double probe=Math.Min(6,Distance(piece.A,piece.B)*.1),white=Read(whiteAfter?probe:-probe),black=Read(whiteAfter?-probe:probe);
                    if(white<Math.Max(95,threshold*.65) || white-black<45 || black>white*.55)continue;
                    double inset=piece.BoundarySide==0?.5:(forward?piece.BoundarySide:-piece.BoundarySide)>0?1:0;
                    for(int marker=whiteAfter?1:0;marker<6;marker+=2)
                    {
                        PointF uv=CodedBorderPattern.Point(edge,CodedBorderPatternData.Gaps[edge][marker],inset,hint),predicted=Predict(uv);double movement=Distance(predicted,measured),cost=movement+Math.Abs(sine)*40;
                        if(movement>64+width*age || cost>=bestCost)continue;
                        PointF At(PointF p){PointF q=Sub(Predict(p),predicted);return new PointF((float)(measured.X+cosine*q.X-sine*q.Y),(float)(measured.Y+sine*q.X+cosine*q.Y));}
                        var corners=new PointF[4];bool valid=true;for(int i=0;i<4;i++){corners[i]=At(ScreenCoordinates.UnitCorners[i]);valid &= float.IsFinite(corners[i].X) && float.IsFinite(corners[i].Y);}if(!valid)continue;
                        if(!BorderTracker.SingleSideBandsMatch(image,w,h,corners,distortion,game,threshold,1<<edge) || !BorderTracker.TrackedSidePatternConsistent(image,w,h,corners,distortion,game,threshold,1<<edge) || !MatchesProjectedGroups(At,hypotheses))continue;
                        best=corners;bestCost=cost;
                    }
                }
            }
            if(best==null)return null;double[] inverse=Projection.Fit(best,ScreenCoordinates.UnitCorners);if(inverse==null)return null;
            var raw=new PointF[4];for(int i=0;i<4;i++)raw[i]=lens.Distort(best[i]);pendingPose=pose;pendingTicks=ticks;pendingBands=new List<BandSample>();
            pending=new BorderObservation {Corners=best,ImageCorners=raw,Distortion=distortion,Aim=Projection.Apply(inverse,new PointF(w/2f,h/2f)),Partial=true,TwoEdgeAssisted=true,CodedEdges=1,WhiteSegments=true,Confidence=.6};
            Diagnostic="current cap and line; measured scale retained";return pending;
        }

        // Current cap spacings observe position, roll and distance. Keep line
        // inclination and the unobserved twist from the multi-side plane instead
        // of turning blurred, nearly collinear points into a new free tilt.
        private BorderObservation TrackObservedSide(Hypothesis side,List<Hypothesis> hypotheses,byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            if(associationImage==null || side.Points.Count<2)return null;
            double age=(ticks-associationTicks)/(double)Stopwatch.Frequency;
            if(age<=0 || age>.1 && side.Points.Count<4)return null;
            if(age<=.1)
            {
                double movement=0;foreach(PointMatch match in side.Points)movement+=Distance(Predict(match.Uv),match.Pixel);
                if(movement/side.Points.Count>64+width*age)return null;
            }
            var fitted=ObservedLinePose(side.Points,side.Edge);if(fitted==null)return null;
            double error=Error(fitted,side.Points);if(!double.IsFinite(error) || error>1.6)return null;
            var corners=new PointF[4];var raw=new PointF[4];for(int i=0;i<4;i++){corners[i]=Project(fitted,ScreenCoordinates.UnitCorners[i]);raw[i]=lens.Distort(corners[i]);}
            if(!BorderTracker.SingleSideBandsMatch(image,w,h,corners,distortion,game,threshold,1<<side.Edge) ||
                !BorderTracker.SingleSideCutsMatch(image,w,h,corners,distortion,game,threshold,1<<side.Edge) || !MatchesObservedGroups(fitted,hypotheses))return null;
            double[] inverse=Projection.Fit(corners,ScreenCoordinates.UnitCorners);if(inverse==null)return null;
            pendingPose=fitted;pendingTicks=ticks;pendingBands=new List<BandSample>(side.Bands);
            pending=new BorderObservation {Corners=corners,ImageCorners=raw,Distortion=distortion,Aim=Projection.Apply(inverse,new PointF(w/2f,h/2f)),Partial=true,TwoEdgeAssisted=true,CodedEdges=1,WhiteSegments=true,VerifiedPattern=side.Points.Count>=4,Confidence=Math.Max(.6,1-error*.15)};
            Diagnostic="current labelled line rms="+error.ToString("F2");return pending;
        }

        private PlaneGeometry.Pose ObservedLinePose(List<PointMatch> points,int edge)
        {
            var matches=new List<PointMatch>();
            foreach(PointMatch origin in points)
            {
                var group=new List<PointMatch>();foreach(PointMatch p in points)
                    if(Math.Abs(edge%2==0?p.Uv.Y-origin.Uv.Y:p.Uv.X-origin.Uv.X)<.0001)group.Add(p);
                if(group.Count>matches.Count)matches=group;
            }
            if(matches.Count<2)return null;
            PointF first=Projection.Apply(warp,matches[0].Uv),last=Projection.Apply(warp,matches[matches.Count-1].Uv);
            double x0=(first.X-.5)*pose.Aspect,y0=first.Y-.5,dx=(last.X-first.X)*pose.Aspect,dy=last.Y-first.Y,length=Math.Sqrt(dx*dx+dy*dy);
            if(length<.02)return null;dx/=length;dy/=length;
            var prior=pose.Right*dx+pose.Down*dy;var normal=PlaneGeometry.V3.Cross(pose.Camera.Ray(matches[0].Pixel),pose.Camera.Ray(matches[matches.Count-1].Pixel));
            double transverse=Math.Sqrt(normal.X*normal.X+normal.Y*normal.Y);if(transverse<1e-9)return null;
            double nx=normal.X/transverse,ny=normal.Y/transverse,z=prior.Z,across=-normal.Z*z/transverse,remaining=1-z*z-across*across;
            if(remaining<0)return null;double along=Math.Sqrt(remaining);
            var positive=new PlaneGeometry.V3(nx*across-ny*along,ny*across+nx*along,z);var negative=new PlaneGeometry.V3(nx*across+ny*along,ny*across-nx*along,z);
            var direction=PlaneGeometry.V3.Dot(positive,prior)>=PlaneGeometry.V3.Dot(negative,prior)?positive:negative;
            var rows=new double[3,4];
            foreach(PointMatch match in matches)
            {
                PointF uv=Projection.Apply(warp,match.Uv);double s=((uv.X-.5)*pose.Aspect-x0)*dx+(uv.Y-.5-y0)*dy;var ray=pose.Camera.Ray(match.Pixel);
                void Add(double[] r,double target){for(int i=0;i<3;i++){for(int j=0;j<3;j++)rows[i,j]+=r[i]*r[j];rows[i,3]+=r[i]*target;}}
                Add(new[]{1d,0,-ray.X},s*(ray.X*direction.Z-direction.X));Add(new[]{0d,1,-ray.Y},s*(ray.Y*direction.Z-direction.Y));
            }
            double[] solved=PlaneGeometry.Solve(rows);if(solved==null || solved[2]<=0)return null;
            var originCamera=new PlaneGeometry.V3(solved[0],solved[1],solved[2]);var basis=referencePose??pose;
            var before=basis.Right*dx+basis.Down*dy;var cross=PlaneGeometry.V3.Cross(before,direction);double sine=cross.Norm,cosine=Math.Clamp(PlaneGeometry.V3.Dot(before,direction),-1,1);
            if(cosine<-.95)return null;
            PlaneGeometry.V3 Rotate(PlaneGeometry.V3 v){if(sine<1e-9)return v;var axis=cross*(1/sine);return v*cosine+PlaneGeometry.V3.Cross(axis,v)*sine+axis*(PlaneGeometry.V3.Dot(axis,v)*(1-cosine));}
            var right=Rotate(basis.Right);var down=Rotate(basis.Down);var fitted=new PlaneGeometry.Pose(right,down,originCamera-right*x0-down*y0,pose.Camera,pose.Aspect,1);
            return ValidPose(fitted)?fitted:null;
        }
        private BorderObservation TryProjectivity(List<(Hypothesis First,Hypothesis Second,double Score)> choices,List<Hypothesis> hypotheses,
            byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            int projectiveAttempts=0;
            foreach(var choice in choices)
            {
                Hypothesis first=choice.First,second=choice.Second;
                if(second==null || first.Points.Count<2 || second.Points.Count<2)continue;
                if(projectiveAttempts++>=8)break;
                BorderObservation found=TryProjectivityChoice(new[]{first,second},hypotheses,image,w,h,game,ticks,threshold);
                if(found!=null)return found;
            }
            return null;
        }

        private BorderObservation TryThreeProjectivity(List<Hypothesis> hypotheses,
            byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            var observedGroups=new HashSet<int>();foreach(Hypothesis side in hypotheses)if(side.Points.Count>=3)observedGroups.Add(side.Group);
            if(observedGroups.Count<3)return null;
            // A fit to two sides can disagree with a measured third side because
            // endpoint errors are amplified on the unobserved part of the plane.
            // Fit all three current sides together before trying a two-side model.
            var triples=new List<(Hypothesis[] Sides,double Score)>();
            int count=Math.Min(40,hypotheses.Count);
            for(int i=0;i<count;i++)for(int j=i+1;j<count;j++)for(int k=j+1;k<count;k++)
            {
                Hypothesis a=hypotheses[i],b=hypotheses[j],c=hypotheses[k];
                if(a.Points.Count<3 || b.Points.Count<3 || c.Points.Count<3 || a.Group==b.Group || a.Group==c.Group || b.Group==c.Group ||
                    a.Edge==b.Edge || a.Edge==c.Edge || b.Edge==c.Edge)continue;
                triples.Add((new[]{a,b,c},a.Score+b.Score+c.Score));
            }
            triples.Sort((a,b)=>a.Score.CompareTo(b.Score));
            for(int i=0;i<Math.Min(32,triples.Count);i++)
            {
                BorderObservation found=TryProjectivityChoice(triples[i].Sides,hypotheses,image,w,h,game,ticks,threshold);
                if(found!=null)return found;
            }
            return null;
        }

        private BorderObservation TryProjectivityChoice(Hypothesis[] sides,List<Hypothesis> hypotheses,
            byte[] image,int w,int h,GameBorderHint game,long ticks,int threshold)
        {
            var measured=new List<PointMatch>();int observedMask=0;
            foreach(Hypothesis side in sides){measured.AddRange(side.Points);observedMask|=1<<side.Edge;}
            double[] homography=FitHomography(measured,false);
            double error=homography==null?double.PositiveInfinity:ProjectedError(p=>Projection.Apply(homography,p),measured);
            if(double.IsFinite(error) && error>1.6)
            {
                // Corner joins and blurred caps can bias a few endpoints. Apply
                // the same current-frame inlier rule as the metric-plane fit,
                // retaining independent support on both labelled sides.
                var inliers=new List<PointMatch>();
                foreach(PointMatch match in measured)
                    if(Distance(Projection.Apply(homography,match.Uv),match.Pixel)<=2.5)
                        inliers.Add(match);
                bool independent=true;foreach(Hypothesis side in sides)
                {int n=0;foreach(PointMatch match in inliers)if(side.Points.Contains(match))n++;independent &= n>=2;}
                if(independent && inliers.Count>=sides.Length*2+1 && inliers.Count>=measured.Count*.65)
                {
                    double[] robust=FitHomography(inliers,false);
                    if(robust!=null){homography=robust;measured=inliers;error=ProjectedError(p=>Projection.Apply(homography,p),measured);}
                }
            }
            PlaneGeometry.Pose metric=null;
            // Both models use the same current labelled sides and validation.
            // The calibrated six-parameter plane remains observable when cap
            // noise makes an unrestricted eight-parameter projectivity unstable.
            for(int model=0;model<2;model++)
            {
            if(model==1)
            {
                metric=FitMetric(measured);error=Error(metric,measured);
                if(metric==null || !double.IsFinite(error) || error>1.6)continue;
                var projected=new PointF[4];for(int i=0;i<4;i++)projected[i]=Project(metric,ScreenCoordinates.UnitCorners[i]);
                homography=Projection.Fit(ScreenCoordinates.UnitCorners,projected);
            }
            if(homography==null || !double.IsFinite(error) || error>1.6)continue;
            var corners=new PointF[4];var raw=new PointF[4];bool valid=true;
            for(int i=0;i<4;i++)
            {
                PointF uv=ScreenCoordinates.UnitCorners[i];corners[i]=Projection.Apply(homography,uv);raw[i]=lens.Distort(corners[i]);
                valid &= 1+homography[6]*uv.X+homography[7]*uv.Y>.05 && float.IsFinite(raw[i].X) && float.IsFinite(raw[i].Y) && Math.Abs(corners[i].X)<w*20 && Math.Abs(corners[i].Y)<h*20;
            }
            for(int i=0;i<4;i++)
            {PointF a=corners[i],b=corners[(i+1)%4],c=corners[(i+2)%4];valid &= (b.X-a.X)*(double)(c.Y-b.Y)-(b.Y-a.Y)*(double)(c.X-b.X)>1;}
            if(!valid || !BorderTracker.PartialObservedBandsMatch(image,w,h,corners,distortion,game,threshold,observedMask) ||
                !MatchesProjectedGroups(p=>Projection.Apply(homography,p),hypotheses) ||
                extendCaps && !BorderTracker.CodedIdentityMatch(image,w,h,corners,distortion,game,threshold,1,2))continue;
            pendingBands=new List<BandSample>();foreach(Hypothesis side in sides)pendingBands.AddRange(side.Bands);
            if(pendingBands.Count>0)
            {
                double bandError=BandError(corners);
                if(bandError>.35 && !(bandError<=.5 && BorderTracker.IndependentCutsMatch(image,w,h,corners,distortion,game,threshold)))continue;
            }
            metric=metric??FitMetric(measured);
            double metricError=Error(metric,measured);
            if(metric==null || !double.IsFinite(metricError) || metricError>4)continue;
            double[] inverse=Projection.Fit(corners,ScreenCoordinates.UnitCorners);if(inverse==null)continue;
            // Keep the UV correction anchored to the last verified three-edge plane.
            // Re-estimating it together with metric depth each partial frame allowed
            // scale to migrate between them, eventually producing invalid corners.
            pendingPose=ValidPose(metric)?metric:pose;pendingTicks=ticks;
            pending=new BorderObservation {Corners=corners,ImageCorners=raw,Distortion=distortion,Partial=true,TwoEdgeAssisted=sides.Length<3,
                CodedEdges=sides.Length,WhiteSegments=true,VerifiedPattern=measured.Count>=5,Confidence=Math.Max(.5,1-error*.15),Aim=Projection.Apply(inverse,new PointF(w/2f,h/2f))};
            Diagnostic="current "+sides.Length+"-side "+(model==0?"projectivity":"metric plane")+" rms="+error.ToString("F2");return pending;
            }
            return null;
        }

        private bool MatchesObservedGroups(PlaneGeometry.Pose fitted,List<Hypothesis> hypotheses)
            => MatchesProjectedGroups(p=>Project(fitted,p),hypotheses);

        private bool MatchesProjectedGroups(Func<PointF,PointF> project,List<Hypothesis> hypotheses)
        {
            // A pose cannot ignore another identified side by projecting its own
            // remaining borders outside the camera. Check observed -> predicted too.
            var groups=new HashSet<int>();foreach(Hypothesis h in hypotheses)if(h.Points.Count>=4)groups.Add(h.Group);
            foreach(int group in groups)
            {
                double best=double.PositiveInfinity,width=0;
                foreach(Hypothesis h in hypotheses)
                {
                    if(h.Group!=group || h.Points.Count<4)continue;
                    double residual=ProjectedError(project,h.Points);if(double.IsFinite(residual))best=Math.Min(best,residual);
                    foreach(BandSample sample in h.Bands)width=Math.Max(width,sample.Width);
                }
                if(best>Math.Max(3,width*.4))return false;
            }
            return true;
        }

        private List<Piece> Extract(int threshold)
        {
            int size=width*height;
            if(mask==null || mask.Length!=size){mask=new byte[size];queue=new int[size];}
            for(int i=0;i<size;i++){int at=i*4;mask[i]=(byte)(Math.Min(pixels[at],Math.Min(pixels[at+1],pixels[at+2]))>=threshold?1:0);}
            var result=new List<Piece>();
            for(int seed=0;seed<size;seed++)
            {
                if(mask[seed]!=1)continue;
                int head=0,tail=1,minX=width,maxX=0,minY=height,maxY=0;queue[0]=seed;mask[seed]=2;
                var boundary=new List<PointF>();var rawBoundary=new List<PointF>();
                while(head<tail)
                {
                    int at=queue[head++],x=at%width,y=at/width;minX=Math.Min(minX,x);maxX=Math.Max(maxX,x);minY=Math.Min(minY,y);maxY=Math.Max(maxY,y);
                    bool edge=false;
                    for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++)
                    {
                        int nx=x+dx,ny=y+dy;if(nx<0 || ny<0 || nx>=width || ny>=height){edge=true;continue;}
                        int next=ny*width+nx;if(mask[next]==0){edge=true;continue;}
                        if(mask[next]==1){mask[next]=2;queue[tail++]=next;}
                    }
                    if(edge){var raw=new PointF(x,y);rawBoundary.Add(raw);boundary.Add(lens.Rectify(raw));}
                }
                if(tail<45 || tail>size*.12 || Math.Max(maxX-minX,maxY-minY)<24 || boundary.Count<12)continue;
                double rawArea=Math.Abs(Area(BorderTracker.Hull(rawBoundary)));if(rawArea<25)continue;
                Piece piece=tail/rawArea>=.7?PieceFromBoundary(boundary,minX,maxX,minY,maxY):null;
                if(piece!=null)result.Add(piece);
                else SplitCorner(boundary,minX,maxX,minY,maxY,threshold,result);
                if(result.Count>=64)break;
            }
            return result;
        }

        // The white L at a screen corner joins two valid strips into a
        // non-rectangular component. Measure both arms instead of discarding that corner.
        private void SplitCorner(List<PointF> boundary,int minX,int maxX,int minY,int maxY,int threshold,List<Piece> pieces)
        {
            int firstPiece=pieces.Count;
            List<PointF> hull=BorderTracker.Hull(boundary);
            var sides=new List<(PointF A,PointF B,double Length)>();
            for(int i=0;i<hull.Count;i++)
            {PointF a=hull[i],b=hull[(i+1)%hull.Count];double length=Distance(a,b);if(length>=25)sides.Add((a,b,length));}
            sides.Sort((a,b)=>b.Length.CompareTo(a.Length));
            for(int side=0;side<Math.Min(8,sides.Count);side++)
            {
                var line=sides[side];PointF axis=Mul(Sub(line.B,line.A),1/line.Length),normal=new PointF(-axis.Y,axis.X);
                double positive=0,negative=0;int visible=0;
                for(int sample=1;sample<=5;sample++)
                {
                    PointF p=Add(line.A,axis,line.Length*sample/6);double plus=Sample(Add(p,normal,2.5)),minus=Sample(Add(p,normal,-2.5));
                    if(!double.IsFinite(plus)||!double.IsFinite(minus))continue;positive+=plus;negative+=minus;visible++;
                }
                if(visible<3 || Math.Abs(positive-negative)<visible*40)continue;
                if(negative>positive)normal=Mul(normal,-1);
                var widths=new List<double>();
                for(int sample=1;sample<=5;sample++)
                {
                    PointF p=Add(line.A,axis,line.Length*sample/6);double start=double.NaN,end=double.NaN;
                    for(double d=-2;d<=48;d+=.5)
                    {
                        double value=Sample(Add(p,normal,d));if(!double.IsFinite(value))break;
                        if(double.IsNaN(start)){if(value>=threshold)start=d;}
                        else if(value<threshold){end=d;break;}
                    }
                    if(double.IsFinite(end) && start<=3 && end-start>=2.4)widths.Add(end-start);
                }
                if(widths.Count<3)continue;widths.Sort();double band=widths[widths.Count/2];
                var arm=new List<PointF>();
                foreach(PointF p in boundary)
                {double d=Dot(Sub(p,line.A),normal);if(d>=-2 && d<=band+2)arm.Add(p);}
                Piece piece=PieceFromBoundary(arm,minX,maxX,minY,maxY);if(piece==null)continue;
                bool duplicate=false;
                foreach(Piece old in pieces)
                    if(Math.Abs(Dot(old.Axis,piece.Axis))>.99 && Distance(Mid(old.A,old.B),Mid(piece.A,piece.B))<Math.Max(5,Math.Abs(Distance(old.A,old.B)-Distance(piece.A,piece.B))*.5+2))duplicate=true;
                if(!duplicate)pieces.Add(piece);
            }
            // An L-shaped white component has no dark cap at its joined corner.
            // Splitting it into arms creates artificial endpoints there. They must
            // not be labelled as a measured notch/corner in the projective fit.
            if(censorCorners)for(int i=firstPiece;i<pieces.Count;i++)for(int j=i+1;j<pieces.Count;j++)
            {
                Piece a=pieces[i],b=pieces[j];if(Math.Abs(Dot(a.Axis,b.Axis))>.5)continue;
                double nearest=double.PositiveInfinity;int capA=0,capB=0;
                for(int x=0;x<2;x++)for(int y=0;y<2;y++){double d=Distance(x==0?a.A:a.B,y==0?b.A:b.B);if(d<nearest){nearest=d;capA=x;capB=y;}}
                if(nearest>Math.Max(a.Width,b.Width)*2)continue;
                if(capA==0)a.ClipA=true;else a.ClipB=true;if(capB==0)b.ClipA=true;else b.ClipB=true;
            }
        }

        private Piece PieceFromBoundary(List<PointF> boundary,int minX,int maxX,int minY,int maxY)
        {
            PlaneGeometry.Line initial=Line(boundary);if(initial==null)return null;
            PointF axis=new PointF((float)initial.Y,(float)-initial.X),normal=new PointF(-axis.Y,axis.X),origin=default(PointF);
            foreach(PointF point in boundary){origin.X+=point.X/boundary.Count;origin.Y+=point.Y/boundary.Count;}
            double lo=double.MaxValue,hi=double.MinValue;foreach(PointF point in boundary){double at=Dot(Sub(point,origin),axis);lo=Math.Min(lo,at);hi=Math.Max(hi,at);}
            if(hi-lo<25)return null;
            const int bins=16;var minimum=new double[bins];var maximum=new double[bins];var minAt=new double[bins];var maxAt=new double[bins];
            Array.Fill(minimum,double.MaxValue);Array.Fill(maximum,double.MinValue);Array.Fill(minAt,double.MaxValue);Array.Fill(maxAt,double.MinValue);
            foreach(PointF point in boundary)
            {
                PointF delta=Sub(point,origin);double at=Dot(delta,axis),v=Dot(delta,normal);int bin=Math.Clamp((int)((at-lo)/(hi-lo)*bins),0,bins-1);
                minimum[bin]=Math.Min(minimum[bin],v);maximum[bin]=Math.Max(maximum[bin],v);minAt[bin]=Math.Min(minAt[bin],at);maxAt[bin]=Math.Max(maxAt[bin],at);
            }
            var centers=new List<PointF>();var widths=new List<double>();double sum=0,sumV=0,sum2=0,sumUV=0;
            for(int bin=1;bin<bins-1;bin++)
            {
                if(maximum[bin]-minimum[bin]<1.5 || minAt[bin]==double.MaxValue)continue;
                double at=(minAt[bin]+maxAt[bin])*.5,v=(minimum[bin]+maximum[bin])*.5;
                centers.Add(new PointF((float)at,(float)v));widths.Add(maximum[bin]-minimum[bin]);sum+=at;sumV+=v;sum2+=at*at;sumUV+=at*v;
            }
            if(centers.Count<5)return null;
            double denominator=centers.Count*sum2-sum*sum;if(denominator<1e-6)return null;
            double slope=(centers.Count*sumUV-sum*sumV)/denominator,intercept=(sumV-slope*sum)/centers.Count,error=0;
            foreach(PointF p in centers)error+=(p.Y-intercept-slope*p.X)*(p.Y-intercept-slope*p.X);
            widths.Sort();double band=widths[widths.Count/2];if(band<2.4 || (hi-lo)/band<3.5 || Math.Sqrt(error/centers.Count)>Math.Max(1,band*.2))return null;
            PointF At(double u)=>Add(Add(origin,axis,u),normal,intercept+slope*u);
            bool ClippedCap(PointF p)
            {
                p=lens.Distort(p);double margin=Math.Max(3,band);
                return minX<=2 && p.X<margin || maxX>=width-3 && p.X>width-1-margin || minY<=2 && p.Y<margin || maxY>=height-3 && p.Y>height-1-margin;
            }
            bool clipA=false,clipB=false;
            double Cap(double approximate,bool start,bool clipped,PointF offset=default(PointF),Func<double,PointF> mapping=null)
            {
                if(clipped)return approximate;
                PointF On(double at)=>mapping==null?Add(At(at),offset,1):mapping(at);
                double sign=start?1:-1,outside=Sample(On(approximate-sign*2)),inside=Sample(On(approximate+sign*Math.Min(band, (hi-lo)*.15)));
                double Extend()
                {
                    // A global brightness mask can stop in the middle of a dim
                    // stripe. Continue along the measured line to its actual dark
                    // boundary; do not mistake that mask boundary for a coded cap.
                    double inner=Math.Min(band,(hi-lo)*.15),peak=Sample(On(approximate+sign*inner));
                    if(!double.IsFinite(peak) || peak<95)return double.NaN;
                    double target=peak*.5,previous=peak,previousAt=approximate+sign*inner;
                    double limit=Math.Min(64,(hi-lo)*.5+band*2);
                    for(double d=inner-.5;d>=-limit;d-=.5)
                    {
                        double at=approximate+sign*d,value=Sample(On(at));
                        if(!double.IsFinite(value))
                        {if(start)clipA=true;else clipB=true;return previousAt;}
                        if(value<target && previous>=target)
                            return previousAt+(at-previousAt)*(previous-target)/(previous-value);
                        previous=value;previousAt=at;
                    }
                    return double.NaN;
                }
                if(extendCaps)return Extend();
                if(!double.IsFinite(outside) || !double.IsFinite(inside) || inside-outside<50)return double.NaN;
                double threshold=(inside+outside)*.5,previous=outside,previousAt=approximate-sign*2;
                for(double d=-1.75;d<=Math.Max(3,band*.8);d+=.25)
                {
                    double at=approximate+sign*d,value=Sample(On(at));
                    if(double.IsFinite(value) && value>=threshold && previous<threshold)
                        return previousAt+(at-previousAt)*(threshold-previous)/(value-previous);
                    previous=value;previousAt=at;
                }
                return double.NaN;
            }
            // A strip touching an image side can still have two visible, measurable
            // gap boundaries. Test their actual contrast before declaring either clipped.
            double capA=Cap(lo,true,false),capB=Cap(hi,false,false);
            if(!double.IsFinite(capA) && ClippedCap(At(lo))){capA=lo;clipA=true;}
            if(!double.IsFinite(capB) && ClippedCap(At(hi))){capB=hi;clipB=true;}
            if(!double.IsFinite(capA) || !double.IsFinite(capB) || capB-capA<24)return null;
            PointF a=At(capA),b=At(capB);PointF direction=Mul(Sub(b,a),1/Distance(a,b));
            PointF middle=lens.Distort(Mid(a,b));double margin=band*.75+1;
            bool widthClipped=minX<=2 && middle.X<margin || maxX>=width-3 && middle.X>width-1-margin || minY<=2 && middle.Y<margin || maxY>=height-3 && middle.Y>height-1-margin;
            int boundarySide=0;
            if(widthClipped)
            {
                // The midpoint of a censored stripe is not the physical stripe centre.
                // Measure its visible long edge and label that as inset 0 or 1 instead.
                PointF perpendicular=new PointF(-direction.Y,direction.X),center=Mid(a,b);double peak=Sample(center);
                double Boundary(int side)
                {
                    if(!double.IsFinite(peak) || peak<90)return double.NaN;
                    double previous=peak;
                    for(double d=.25;d<=Math.Min(64,band*4+4);d+=.25)
                    {
                        double value=Sample(Add(center,perpendicular,side*d));if(!double.IsFinite(value))return double.NaN;
                        if(value<peak*.5)return side*(d-.25+(previous-peak*.5)/(previous-value)*.25);
                        previous=value;
                    }
                    return double.NaN;
                }
                double positive=Boundary(1),negative=Boundary(-1);
                if(double.IsFinite(positive) && double.IsFinite(negative))widthClipped=false;
                else
                {
                    double offset=double.IsFinite(positive)?positive:negative;if(!double.IsFinite(offset))return null;
                    PointF shift=Mul(perpendicular,offset);
                    // The other side follows the camera crop and can bend after lens
                    // rectification. Fit the visible physical edge itself, not a parallel
                    // translation of the midpoint of that tapered component.
                    var visibleEdge=new List<PointF>();PointF guess=Add(center,shift,1);
                    foreach(PointF point in boundary)
                    {
                        double along=Dot(Sub(point,origin),axis);if(along<lo+(hi-lo)*.08 || along>hi-(hi-lo)*.08)continue;
                        PointF raw=lens.Distort(point);if(raw.X<=2 || raw.Y<=2 || raw.X>=width-3 || raw.Y>=height-3)continue;
                        if(Math.Abs(Dot(Sub(point,guess),perpendicular))<=Math.Max(1.5,band*.35))visibleEdge.Add(point);
                    }
                    PlaneGeometry.Line edgeLine=Line(visibleEdge);if(edgeLine==null)return null;
                    PointF EdgeAt(double at)
                    {PointF p=At(at);double d=edgeLine.At(p);return new PointF((float)(p.X-edgeLine.X*d),(float)(p.Y-edgeLine.Y*d));}
                    double edgeA=Cap(capA,true,clipA,shift,EdgeAt),edgeB=Cap(capB,false,clipB,shift,EdgeAt);
                    if(!double.IsFinite(edgeA) || !double.IsFinite(edgeB))return null;
                    a=EdgeAt(edgeA);b=EdgeAt(edgeB);boundarySide=offset>0?1:-1;
                    direction=Mul(Sub(b,a),1/Distance(a,b));
                }
            }
            return new Piece {A=a,B=b,Axis=direction,Width=band,ClipA=clipA,ClipB=clipB,WidthClipped=widthClipped,BoundarySide=boundarySide};
        }

        private static List<Group> GroupPieces(List<Piece> pieces)
        {
            var groups=new List<Group>();
            pieces.Sort((a,b)=>Distance(b.A,b.B).CompareTo(Distance(a.A,a.B)));
            foreach(Piece piece in pieces)
            {
                Group target=null;PointF middle=Mid(piece.A,piece.B);
                foreach(Group group in groups)
                {
                    if(Math.Abs(Dot(group.Axis,piece.Axis))<.99)continue;
                    bool boundary=piece.BoundarySide!=0;double widest=piece.Width;
                    var ends=new List<PointF> {piece.A,piece.B};foreach(Piece old in group.Pieces){ends.Add(old.A);ends.Add(old.B);boundary|=old.BoundarySide!=0;widest=Math.Max(widest,old.Width);}
                    PlaneGeometry.Line line=Line(ends);double maximum=0;foreach(PointF end in ends)maximum=Math.Max(maximum,Math.Abs(line.At(end)));
                    if(maximum>(boundary?Math.Max(2,widest*.75+2):Math.Max(2,piece.Width*.3)))continue;
                    target=group;
                    PointF axis=new PointF((float)line.Y,(float)-line.X);if(Dot(axis,group.Axis)<0)axis=Mul(axis,-1);
                    double x=0,y=0;foreach(PointF end in ends){x+=end.X;y+=end.Y;}group.Center=new PointF((float)(x/ends.Count),(float)(y/ends.Count));group.Axis=axis;break;
                }
                if(target==null){target=new Group {Center=middle,Axis=piece.Axis};groups.Add(target);}
                if(target.Pieces.Count<6)target.Pieces.Add(piece);
            }
            return groups;
        }

        private void Associate(Group group,int groupId,int edge,long ticks,int threshold,List<Hypothesis> output)
        {
            PointF predictedA=Predict(CodedBorderPattern.Point(edge,0,.5,hint)),predictedB=Predict(CodedBorderPattern.Point(edge,1,.5,hint));
            PointF wanted=Sub(predictedB,predictedA);double length=Distance(predictedA,predictedB);if(!(length>20))return;
            wanted=Mul(wanted,1/length);if(Math.Abs(Dot(wanted,group.Axis))<.82)return;
            PointF axis=Dot(wanted,group.Axis)<0?Mul(group.Axis,-1):group.Axis;
            var ordered=new List<Piece>(group.Pieces);ordered.Sort((a,b)=>Dot(Sub(Mid(a.A,a.B),Mid(b.A,b.B)),axis).CompareTo(0));
            var chosen=new List<(Piece Piece,int Interval)>();int count=0;
            void Search(int index,int after)
            {
                if(index==ordered.Count)
                {
                    if(chosen.Count==0 || ++count>160)return;
                    Hypothesis candidate=Build(group,groupId,axis,edge,chosen,ticks,threshold);
                    if(candidate!=null)output.Add(candidate);return;
                }
                Search(index+1,after);
                Piece piece=ordered[index];bool forward=Dot(Sub(piece.B,piece.A),axis)>0;
                bool clipA=forward?piece.ClipA:piece.ClipB,clipB=forward?piece.ClipB:piece.ClipA;
                for(int interval=after+1;interval<4;interval++)
                {
                    if(clipA && clipB)continue;
                    chosen.Add((piece,interval));Search(index+1,interval);chosen.RemoveAt(chosen.Count-1);
                }
            }
            Search(0,-1);
        }

        private Hypothesis Build(Group group,int groupId,PointF axis,int edge,List<(Piece Piece,int Interval)> chosen,long ticks,int threshold)
        {
            var candidate=new Hypothesis {Edge=edge,Group=groupId};
            double edgeLength=edge%2==0?hint.Width:hint.Height,guard=Math.Min(CodedBorderPatternData.GuardBands*hint.Band,edgeLength*.2);
            double cornerStart=-guard/(edgeLength-guard*2),cornerEnd=1-cornerStart;
            foreach(var item in chosen)
            {
                Piece piece=item.Piece;bool forward=Dot(Sub(piece.B,piece.A),axis)>0;
                PointF a=forward?piece.A:piece.B,b=forward?piece.B:piece.A;
                double inset=piece.BoundarySide==0?.5:(forward?piece.BoundarySide:-piece.BoundarySide)>0?1:0;
                if(!(forward?piece.ClipA:piece.ClipB))
                    AddCap(item.Interval==0?cornerStart:CodedBorderPatternData.Gaps[edge][item.Interval*2-1],a,inset);
                if(!(forward?piece.ClipB:piece.ClipA))
                    AddCap(item.Interval==3?cornerEnd:CodedBorderPatternData.Gaps[edge][item.Interval*2],b,inset);
            }
            void AddCap(double fraction,PointF center,double inset)
            {
                candidate.Caps.Add(new Cap {Fraction=fraction,At=Dot(Sub(center,group.Center),axis),Pixel=center});
                candidate.Points.Add(new PointMatch {Uv=CodedBorderPattern.Point(edge,fraction,inset,hint),Pixel=center});
            }
            if(candidate.Caps.Count<2){rejected[0]++;return null;}
            double min=double.MaxValue,max=double.MinValue;foreach(Cap cap in candidate.Caps){min=Math.Min(min,cap.At);max=Math.Max(max,cap.At);}
            candidate.Span=max-min;if(candidate.Span<24){rejected[1]++;return null;}
            double[] map=FitMap(candidate.Caps,edge,group.Center,axis);if(map==null){rejected[2]++;return null;}
            double startAt=Map(map,(hint.Band*.5-guard)/(edgeLength-guard*2)),endAt=Map(map,(edgeLength-hint.Band*.5-guard)/(edgeLength-guard*2));
            candidate.Start=Add(group.Center,axis,startAt);candidate.End=Add(group.Center,axis,endAt);
            candidate.StartSigma=4+Math.Max(0,Math.Max(min-startAt,startAt-max))*.1;
            candidate.EndSigma=4+Math.Max(0,Math.Max(min-endAt,endAt-max))*.1;
            // A model must explain the other visible pieces, not merely a convenient
            // two-endpoint subset. Otherwise the same piece can jump to another interval.
            int observedCaps=0,explainedCaps=0,looselyExplained=0;double widest=0;foreach(Piece p in group.Pieces)widest=Math.Max(widest,p.Width);
            foreach(Piece piece in group.Pieces)
            {
                bool forward=Dot(Sub(piece.B,piece.A),axis)>0;
                PointF a=forward?piece.A:piece.B,b=forward?piece.B:piece.A;
                bool clipA=forward?piece.ClipA:piece.ClipB,clipB=forward?piece.ClipB:piece.ClipA;
                for(int cap=0;cap<2;cap++)
                {
                    if(cap==0?clipA:clipB)continue;
                    double at=Dot(Sub(cap==0?a:b,group.Center),axis),nearest=double.MaxValue;
                    for(int interval=0;interval<4;interval++)
                    {
                        double fraction=cap==0?(interval==0?cornerStart:CodedBorderPatternData.Gaps[edge][interval*2-1]):(interval==3?cornerEnd:CodedBorderPatternData.Gaps[edge][interval*2]);
                        nearest=Math.Min(nearest,Math.Abs(Map(map,fraction)-at));
                    }
                    observedCaps++;if(nearest<2.5)explainedCaps++;if(nearest<Math.Max(2.5,widest*.5))looselyExplained++;
                }
            }
            bool uncertainCaps=explainedCaps<Math.Max(2,observedCaps*.8);
            if(uncertainCaps)
            {
                if(looselyExplained<Math.Max(2,observedCaps*.8)){rejected[3]++;return null;}
                candidate.RequiresSecondEdge=true;
            }
            foreach(var item in chosen)
            {
                if(item.Piece.ClipA || item.Piece.ClipB || item.Piece.WidthClipped)continue;
                double at=Dot(Sub(Mid(item.Piece.A,item.Piece.B),group.Center),axis),denominator=at*map[2]-map[0];
                if(Math.Abs(denominator)>1e-9)candidate.Bands.Add(new BandSample {Edge=edge,Fraction=(map[1]-at)/denominator,Width=item.Piece.Width});
            }
            double error=0,prior=0;
            foreach(Cap cap in candidate.Caps)
            {
                double at=Map(map,cap.Fraction);error+=(at-cap.At)*(at-cap.At);
                PointF expected=Predict(CodedBorderPattern.Point(edge,cap.Fraction,.5,hint));prior+=Distance(expected,cap.Pixel);
            }
            error=Math.Sqrt(error/candidate.Caps.Count);
            if(error>1.6)
            {
                if(error>Math.Max(3,widest*.4)){rejected[4]++;return null;}
                candidate.RequiresSecondEdge=true;
            }
            int white=0,whiteGood=0,black=0,blackGood=0;
            bool boundaryProfile=false;foreach(Piece piece in group.Pieces)boundaryProfile |= piece.BoundarySide!=0;
            double Profile(double fraction)
            {
                PointF p=Add(group.Center,axis,Map(map,fraction));double value=Sample(p);
                if(!boundaryProfile)return value;
                PointF normal=new PointF(-axis.Y,axis.X);
                foreach(double offset in new[]{-1d,1d}){double v=Sample(Add(p,normal,offset));if(double.IsFinite(v))value=double.IsFinite(value)?Math.Max(value,v):v;}
                return value;
            }
            for(int interval=0;interval<4;interval++)
            {
                double a=interval==0?0:CodedBorderPatternData.Gaps[edge][interval*2-1],b=interval==3?1:CodedBorderPatternData.Gaps[edge][interval*2];
                for(int sample=1;sample<=3;sample++)
                {
                    double value=Profile(a+(b-a)*sample/4);
                    if(double.IsFinite(value)){white++;if(value>=Math.Max(100,threshold*.8))whiteGood++;}
                }
                if(interval<3)
                {
                    double value=Profile((CodedBorderPatternData.Gaps[edge][interval*2]+CodedBorderPatternData.Gaps[edge][interval*2+1])*.5);
                    if(double.IsFinite(value)){black++;if(value<Math.Max(65,threshold*.65))blackGood++;}
                }
            }
            if(white<2 || black<1 || whiteGood<white*.85 || blackGood<black*.85)
            {
                // Two caps alone do not determine a 1-D projectivity. Retain this as
                // a labelled hypothesis only when an independent measured side can test it.
                if(candidate.Caps.Count!=2 || observedCaps!=2 || chosen.Count>(censorCorners?2:1)){rejected[5]++;return null;}
                candidate.RequiresSecondEdge=true;
            }
            else if(uncertainCaps && candidate.Caps.Count>=3 && observedCaps>=4 && error<=1.6 && black>=2 && blackGood==black && white>=6 && whiteGood>=white*.85)
            {
                // A blurred cap is uncertain across part of the stripe width.
                // Independently confirmed white runs and two dark gaps can label
                // the same side without forcing every shoulder into the fit.
                candidate.RequiresSecondEdge=false;
            }
            double age=Math.Max(0,(ticks-Math.Max(lastTicks,associationTicks))/(double)Stopwatch.Frequency);
            // Three collinear caps can also fit the opposite edge under a
            // different 1-D projectivity. It may not jump there between adjacent
            // frames; require another independently observed side for that change.
            bool labelledRedundantly=candidate.Caps.Count>=4 && error<=1.6 && black>=2 && blackGood==black && white>=6 && whiteGood>=white*.85;
            if(!labelledRedundantly && age<=.1 && prior/candidate.Caps.Count>64+width*age)candidate.RequiresSecondEdge=true;
            candidate.Score=error+prior/candidate.Caps.Count/90/(1+age)-candidate.Caps.Count*.35;
            return candidate;
        }

        private double[] FitMap(List<Cap> caps,int edge,PointF center,PointF axis)
        {
            double fixedC=0;
            if(caps.Count==2)
            {
                var prior=new List<Cap>();
                foreach(double f in new[]{0d,.5,1d})prior.Add(new Cap {Fraction=f,At=Dot(Sub(Predict(CodedBorderPattern.Point(edge,f,.5,hint)),center),axis)});
                double[] old=FitMap(prior,edge,center,axis);if(old==null)return null;fixedC=old[2];
            }
            int dimensions=caps.Count==2?2:3;var rows=new double[dimensions,dimensions+1];double scale=Math.Max(width,height);
            foreach(Cap cap in caps)
            {
                double f=cap.Fraction,s=cap.At/scale;double[] row=dimensions==2?new[]{f,1d}:new[]{f,1d,-s*f};double target=dimensions==2?s*(1+fixedC*f):s;
                for(int i=0;i<dimensions;i++){for(int j=0;j<dimensions;j++)rows[i,j]+=row[i]*row[j];rows[i,dimensions]+=row[i]*target;}
            }
            double[] solved=PlaneGeometry.Solve(rows);if(solved==null)return null;
            double c=dimensions==2?fixedC:solved[2];if(1+c<=.1 || Math.Abs(c)>4)return null;
            return new[]{solved[0]*scale,solved[1]*scale,c};
        }
        private static double Map(double[] map,double fraction)=>(map[0]*fraction+map[1])/(1+map[2]*fraction);

        private double BandError(PointF[] corners)
        {
            double[] h=Projection.Fit(ScreenCoordinates.UnitCorners,corners);if(h==null)return double.PositiveInfinity;
            double total=0;foreach(BandSample sample in pendingBands)
            {
                double predicted=Distance(Projection.Apply(h,CodedBorderPattern.Point(sample.Edge,sample.Fraction,0,hint)),Projection.Apply(h,CodedBorderPattern.Point(sample.Edge,sample.Fraction,1,hint)))*widthBias[sample.Edge];
                if(!(predicted>0))return double.PositiveInfinity;total+=Math.Abs(Math.Log(sample.Width/predicted));
            }
            return total/pendingBands.Count;
        }
        internal void Commit(BorderObservation accepted)
        {
            if(!ReferenceEquals(accepted,pending))return;
            if(!ValidPose(pendingPose) || !Projection.IsFinite(warp)){pending=null;return;}
            pose=pendingPose;
            lastTicks=pendingTicks;ObserveMotion(accepted,pendingTicks);accepted.SegmentState=Export();pending=null;
        }

        // Keep a recent measured image prior for labelling cuts. It is deliberately
        // separate from the metric pose and never changes the anchored plane tilt.
        internal void ObserveMotion(BorderObservation observed,long ticks)
        {
            double[] image=Projection.Fit(ScreenCoordinates.UnitCorners,observed.Corners);if(image==null)return;
            associationImage=image;associationTicks=ticks;
        }
        private PointF Predict(PointF uv)=>associationImage==null?Project(pose,uv):Projection.Apply(associationImage,uv);

        private static bool ValidPose(PlaneGeometry.Pose candidate)
        {
            if(candidate==null)return false;
            foreach(PointF uv in ScreenCoordinates.UnitCorners)
            {PointF p=candidate.Project(uv);if(!float.IsFinite(p.X) || !float.IsFinite(p.Y))return false;}
            return true;
        }

        // This solver is used only with independently labelled multiple sides.
        // A single side continues the current image mapping instead.
        private PlaneGeometry.Pose FitMetric(List<PointMatch> matches)
        {
            FitDiagnostic=null;
            var basis=PlaneFromPoints(matches)??pose;
            var x=new double[6];
            for(int iteration=0;iteration<14;iteration++)
            {
                PlaneGeometry.Pose current=Apply(basis,x);var normal=new double[6,7];
                for(int j=0;j<6;j++){normal[j,j]=j<3?30:1;normal[j,6]=-normal[j,j]*x[j];}
                var shifted=new PlaneGeometry.Pose[6];
                for(int j=0;j<6;j++){x[j]+=.0001;shifted[j]=Apply(basis,x);x[j]-=.0001;}
                foreach(PointMatch match in matches)
                {
                    PointF p=Project(current,match.Uv);if(!float.IsFinite(p.X) || !float.IsFinite(p.Y))return null;
                    var dx=new double[6];var dy=new double[6];
                    for(int j=0;j<6;j++){PointF q=Project(shifted[j],match.Uv);dx[j]=(q.X-p.X)/.0001;dy[j]=(q.Y-p.Y)/.0001;}
                    double rx=match.Pixel.X-p.X,ry=match.Pixel.Y-p.Y,weight=Math.Min(1,2/Math.Max(2,Math.Sqrt(rx*rx+ry*ry)));
                    for(int j=0;j<6;j++){normal[j,6]+=weight*(dx[j]*rx+dy[j]*ry);for(int k=0;k<6;k++)normal[j,k]+=weight*(dx[j]*dx[k]+dy[j]*dy[k]);}
                }
                double[] step=PlaneGeometry.Solve(normal);if(step==null)return null;double change=0;
                for(int j=0;j<6;j++){double d=Math.Clamp(step[j],j<3?-.08:-.15,j<3?.08:.15);x[j]+=d;change+=d*d;}
                if(change<1e-11)break;
            }
            for(int j=0;j<6;j++)if(!double.IsFinite(x[j]) || Math.Abs(x[j])>(j<3?.7:2))
            {FitDiagnostic="pose limit axis="+j+" value="+x[j].ToString("F4");return null;}
            return Apply(basis,x);
        }
        private PlaneGeometry.Pose PlaneFromPoints(List<PointMatch> matches)
        {
            if(matches.Count<5)return null;
            double[] h=FitHomography(matches,true);if(h==null)return null;
            var corners=new PointF[4];for(int i=0;i<4;i++)corners[i]=Projection.Apply(h,ScreenCoordinates.UnitCorners[i]);
            return TwoEdgeTracking.PoseFromCorners(corners,pose.Camera,pose.Aspect,Math.Max(8,width*.04));
        }

        private double[] FitHomography(List<PointMatch> matches,bool corrected)
        {
            var rows=new double[8,9];double scale=Math.Max(width,height);
            foreach(PointMatch match in matches)
            {
                PointF p=corrected?Projection.Apply(warp,match.Uv):match.Uv;double u=(match.Pixel.X-width*.5)/scale,v=(match.Pixel.Y-height*.5)/scale;
                void Add(double[] r,double target)
                {for(int i=0;i<8;i++){for(int j=0;j<8;j++)rows[i,j]+=r[i]*r[j];rows[i,8]+=r[i]*target;}}
                Add(new[]{(double)p.X,p.Y,1d,0,0,0,-u*p.X,-u*p.Y},u);
                Add(new[]{0d,0,0,p.X,p.Y,1d,-v*p.X,-v*p.Y},v);
            }
            double[] h=PlaneGeometry.Solve(rows);if(!Projection.IsFinite(h))return null;
            h[0]=h[0]*scale+width*.5*h[6];h[1]=h[1]*scale+width*.5*h[7];h[2]=h[2]*scale+width*.5;
            h[3]=h[3]*scale+height*.5*h[6];h[4]=h[4]*scale+height*.5*h[7];h[5]=h[5]*scale+height*.5;
            return Projection.IsFinite(h)?h:null;
        }

        private static double ProjectedError(Func<PointF,PointF> project,List<PointMatch> matches)
        {double error=0;foreach(PointMatch m in matches){PointF q=project(m.Uv);double dx=q.X-m.Pixel.X,dy=q.Y-m.Pixel.Y;error+=dx*dx+dy*dy;}return Math.Sqrt(error/matches.Count);}

        private double Error(PlaneGeometry.Pose p,List<PointMatch> matches)
        {if(p==null)return double.PositiveInfinity;double error=0;foreach(PointMatch m in matches){PointF q=Project(p,m.Uv);error+=(q.X-m.Pixel.X)*(q.X-m.Pixel.X)+(q.Y-m.Pixel.Y)*(q.Y-m.Pixel.Y);}return Math.Sqrt(error/matches.Count);}
        private PointF Project(PlaneGeometry.Pose p,PointF uv)=>p.Project(Projection.Apply(warp,uv));
        private static PlaneGeometry.Pose Apply(PlaneGeometry.Pose p,double[] x)
        {
            var r=new PlaneGeometry.V3(x[0],x[1],x[2]);double angle=r.Norm;
            PlaneGeometry.V3 Rotate(PlaneGeometry.V3 v)=>angle<1e-12?v:v*Math.Cos(angle)+PlaneGeometry.V3.Cross(r*(1/angle),v)*Math.Sin(angle)+r*(PlaneGeometry.V3.Dot(r,v)/(angle*angle)*(1-Math.Cos(angle)));
            var right=Rotate(p.Right);var down=Rotate(p.Down);var normal=PlaneGeometry.V3.Cross(right,down);
            return new PlaneGeometry.Pose(right,down,Rotate(p.Center)+right*x[3]+down*x[4]+normal*x[5],p.Camera,p.Aspect,p.Conditioning);
        }

        internal double[] Export()
        {
            if(pose==null || Environment.GetEnvironmentVariable("LIGHTGUN_TRACE_TRACKING")!="1")return null;
            var state=new double[associationImage==null?33:42];double[] values={pose.Right.X,pose.Right.Y,pose.Right.Z,pose.Down.X,pose.Down.Y,pose.Down.Z,pose.Center.X,pose.Center.Y,pose.Center.Z,distortion};
            Array.Copy(values,state,10);Array.Copy(warp,0,state,10,8);Array.Copy(widthBias,0,state,18,4);state[22]=lastTicks;
            var basis=referencePose??pose;double[] reference={basis.Right.X,basis.Right.Y,basis.Right.Z,basis.Down.X,basis.Down.Y,basis.Down.Z,basis.Center.X,basis.Center.Y,basis.Center.Z};Array.Copy(reference,0,state,23,9);state[32]=widthCalibrationTicks;
            if(associationImage!=null){Array.Copy(associationImage,0,state,33,8);state[41]=associationTicks;}return state;
        }
        internal void Restore(double[] state,GameBorderHint game,int w,int h,long ticks)
        {
            if(state==null || state.Length<18 || game?.Optics?.Geometry()==null)return;
            foreach(double value in state)if(!double.IsFinite(value)){Reset();return;}
            hint=game;width=w;height=h;distortion=state[9];lens=new LensProjection(w,h,distortion);warp=new double[8];Array.Copy(state,10,warp,0,8);
            pose=new PlaneGeometry.Pose(new PlaneGeometry.V3(state[0],state[1],state[2]),new PlaneGeometry.V3(state[3],state[4],state[5]),new PlaneGeometry.V3(state[6],state[7],state[8]),game.Optics.Geometry(),game.Width/(double)game.Height,1);lastTicks=state.Length>=23?(long)state[22]:ticks;
            if(state.Length>=22)Array.Copy(state,18,widthBias,0,4);
            widthCalibrationTicks=state.Length>=33?(long)state[32]:0;
            referencePose=state.Length>=32?new PlaneGeometry.Pose(new PlaneGeometry.V3(state[23],state[24],state[25]),new PlaneGeometry.V3(state[26],state[27],state[28]),new PlaneGeometry.V3(state[29],state[30],state[31]),game.Optics.Geometry(),game.Width/(double)game.Height,1):pose;
            associationImage=null;associationTicks=0;if(state.Length>=42){associationImage=new double[8];Array.Copy(state,33,associationImage,0,8);associationTicks=(long)state[41];}
        }
        private double Sample(PointF p)
        {
            p=lens.Distort(p);if(!(p.X>=0 && p.Y>=0 && p.X<width-1 && p.Y<height-1))return double.NaN;
            int x=(int)p.X,y=(int)p.Y,i=(y*width+x)*4;double fx=p.X-x,fy=p.Y-y;
            return (Light(i)*(1-fx)+Light(i+4)*fx)*(1-fy)+(Light(i+width*4)*(1-fx)+Light(i+width*4+4)*fx)*fy;
        }
        private int Light(int at)=>Math.Min(pixels[at],Math.Min(pixels[at+1],pixels[at+2]));
        private static PlaneGeometry.Line Line(List<PointF> points)
        {
            if(points.Count<3)return null;double x=0,y=0;foreach(PointF p in points){x+=p.X;y+=p.Y;}x/=points.Count;y/=points.Count;
            double xx=0,xy=0,yy=0;foreach(PointF p in points){xx+=(p.X-x)*(p.X-x);xy+=(p.X-x)*(p.Y-y);yy+=(p.Y-y)*(p.Y-y);}
            double angle=.5*Math.Atan2(2*xy,xx-yy),nx=-Math.Sin(angle),ny=Math.Cos(angle);return new PlaneGeometry.Line(nx,ny,-nx*x-ny*y);
        }
        private static double Area(IList<PointF> p){double area=0;for(int i=0;i<p.Count;i++){PointF a=p[i],b=p[(i+1)%p.Count];area+=a.X*(double)b.Y-a.Y*(double)b.X;}return area*.5;}
        private static double Distance(PointF a,PointF b)=>Math.Sqrt((a.X-b.X)*(double)(a.X-b.X)+(a.Y-b.Y)*(double)(a.Y-b.Y));
        private static PointF Mid(PointF a,PointF b)=>new PointF((a.X+b.X)*.5f,(a.Y+b.Y)*.5f);
        private static PointF Sub(PointF a,PointF b)=>new PointF(a.X-b.X,a.Y-b.Y);
        private static PointF Mul(PointF p,double s)=>new PointF((float)(p.X*s),(float)(p.Y*s));
        private static PointF Add(PointF p,PointF v,double d)=>new PointF((float)(p.X+v.X*d),(float)(p.Y+v.Y*d));
        private static double Dot(PointF a,PointF b)=>a.X*(double)b.X+a.Y*(double)b.Y;
    }
}
