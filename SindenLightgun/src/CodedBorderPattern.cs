using System;
using System.Collections.Generic;
using System.Drawing;
namespace SindenLightgun
{
    internal static class CodedBorderPattern
    {
        // Expected blank intervals are excluded only from white-line support tests.
        // They are still measured from the current image for marker tracking.
        internal static bool IsGap(int edge, double clockwise, GameBorderHint hint)
        {
            if (hint == null || hint.PatternVersion < 3) return false;
            double length = edge % 2 == 0 ? hint.Width : hint.Height;
            double guard = Math.Min(CodedBorderPatternData.GuardBands * hint.Band, length * .2);
            double along = clockwise * length, margin = hint.Band * .35;
            for (int gap = 0; gap < 3; gap++)
            {
                double a = guard + CodedBorderPatternData.Gaps[edge][gap * 2] * (length - 2 * guard);
                double b = guard + CodedBorderPatternData.Gaps[edge][gap * 2 + 1] * (length - 2 * guard);
                if (along >= a - margin && along <= b + margin) return true;
            }
            return false;
        }
        // Along is a fraction of the usable edge, clockwise from its guarded corner.
        internal static PointF Point(int edge, double along, double inset, GameBorderHint hint)
        {
            float length = edge % 2 == 0 ? hint.Width : hint.Height;
            double guard = Math.Min(CodedBorderPatternData.GuardBands * hint.Band, length * .2f);
            float t = (float)((guard + along * (length - 2 * guard)) / length);
            float x = (float)(inset * hint.Band / hint.Width), y = (float)(inset * hint.Band / hint.Height);
            return edge == 0 ? new PointF(t,y) : edge == 1 ? new PointF(1-x,t) : edge == 2 ? new PointF(1-t,1-y) : new PointF(x,1-t);
        }
        internal static RectangleF[] Notches(GameBorderHint hint)
        {
            var result = new List<RectangleF>();
            for (int edge=0;edge<4;edge++) for(int gap=0;gap<3;gap++)
            {
                PointF a=Point(edge,CodedBorderPatternData.Gaps[edge][gap*2],CodedBorderPatternData.Rail,hint);
                PointF b=Point(edge,CodedBorderPatternData.Gaps[edge][gap*2+1],1,hint);
                result.Add(RectangleF.FromLTRB(Math.Min(a.X,b.X)*hint.Width,Math.Min(a.Y,b.Y)*hint.Height,Math.Max(a.X,b.X)*hint.Width,Math.Max(a.Y,b.Y)*hint.Height));
            }
            return result.ToArray();
        }
        internal static void Paint(Graphics graphics,RectangleF bounds,GameBorderHint hint)
        {
            if(hint.PatternVersion!=CodedBorderPatternData.Version)return;
            foreach(RectangleF r in Notches(hint)) graphics.FillRectangle(Brushes.Black,bounds.X+r.X,bounds.Y+r.Y,r.Width,r.Height);
        }
    }
}
