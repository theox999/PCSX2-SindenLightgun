using System;
using System.Drawing;

namespace SindenLightgun
{
    // Correct outward line curvature using a one-coefficient division model.
    // Estimate from border straightness and revalidate history against current sides without changing device settings.
    internal sealed class LensProjection
    {
        private readonly double centerX, centerY, scale, coefficient;
        internal LensProjection(int width, int height, double coefficient)
        { centerX = width / 2.0; centerY = height / 2.0; scale = Math.Max(width, height) / 2.0; this.coefficient = coefficient; }

        internal PointF Rectify(PointF point)
        {
            double x = (point.X - centerX) / scale, y = (point.Y - centerY) / scale;
            double factor = 1.0 / (1 - coefficient * (x * x + y * y));
            return new PointF((float)(centerX + x * factor * scale), (float)(centerY + y * factor * scale));
        }

        internal PointF Distort(PointF point)
        {
            double x = (point.X - centerX) / scale, y = (point.Y - centerY) / scale;
            double factor = 2.0 / (1 + Math.Sqrt(1 + 4 * coefficient * (x * x + y * y)));
            return new PointF((float)(centerX + x * factor * scale), (float)(centerY + y * factor * scale));
        }
    }
}
