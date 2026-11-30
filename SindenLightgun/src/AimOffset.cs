using System;
using System.Drawing;
using System.Text.Json.Serialization;

namespace SindenLightgun
{
    // X and Y are in ten-thousandths of the camera width and height.
    internal sealed record AimOffset(int X, int Y,
        [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] int EdgeCorrectionX = 0,
        [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] int? RightEdgeCorrectionX = null)
    {
        internal static readonly AimOffset Center = new AimOffset(0, 0);
        private const int Origin = 10000;
        private const int Limit = 2000;
        private const int EdgeLimit = Origin / 100;

        internal bool IsValid => X >= -Limit && X <= Limit && Y >= -Limit && Y <= Limit;

        // Edge corrections are in ten-thousandths of the game area width.
        // Preserve the centre and keep the mapping continuous beyond the edges.
        internal PointF CorrectEdges(PointF position)
        {
            int edge = position.X > .5f ? RightEdgeCorrectionX ?? EdgeCorrectionX : EdgeCorrectionX;
            float correction = Math.Clamp(edge, -EdgeLimit, EdgeLimit) / (float)Origin;
            position.X += correction * EdgeWeight(position.X);
            return position;
        }

        internal static float EdgeWeight(float x)
        {
            float distance = Math.Min(1f, Math.Abs(2f * x - 1f));
            return distance * distance;
        }

        internal static int EdgeUnits(float correction)
            => (int)Math.Round(Math.Clamp(correction * Origin, -EdgeLimit, EdgeLimit));

        internal PointF CameraPoint(LensProjection lens, int width, int height)
        {
            var raw = new PointF(width * (.5f + X / (float)Origin), height * (.5f + Y / (float)Origin));
            return this == Center ? raw : lens.Rectify(raw);
        }

        internal static AimOffset FromTarget(CameraSnapshot frame, PointF target)
        {
            double[] projection = Projection.Fit(ScreenCoordinates.UnitCorners, frame.Border.Corners);
            if (projection == null) return null;
            PointF rectified = Projection.Apply(projection, target);
            PointF raw = new LensProjection(frame.Width, frame.Height, frame.Border.Distortion).Distort(rectified);
            float x = raw.X / frame.Width - .5f;
            float y = raw.Y / frame.Height - .5f;
            if (!float.IsFinite(x) || !float.IsFinite(y) || Math.Abs(x) > .2f || Math.Abs(y) > .2f) return null;
            return new AimOffset((int)Math.Round(x * Origin), (int)Math.Round(y * Origin));
        }
    }
}
