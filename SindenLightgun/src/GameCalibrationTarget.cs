using System;
using System.Drawing;

namespace SindenLightgun
{
    // Recognize the GunCon2 calibration screen from its layout and target, independent of the game's serial.
    internal static class GameCalibrationTarget
    {
        internal static bool IsPresent(byte[] pixels, int width, int height, BorderObservation border, GameDisplay display)
        {
            double[] projection = Projection.Fit(ScreenCoordinates.UnitCorners, border.Corners);
            if (projection == null) return false;
            var image = new GameImage(pixels, width, height, projection, border.Distortion, display);
            Color left = image.At(.14f, .33f), right = image.At(.86f, .33f);
            int background = (left.G + right.G) / 2;
            if (background < 30 || background > 235 ||
                !IsBackground(left, background) || !IsBackground(right, background) ||
                !IsBackground(image.At(.14f, .50f), background) || !IsBackground(image.At(.86f, .50f), background) ||
                !IsBackground(image.At(.14f, .67f), background) || !IsBackground(image.At(.86f, .67f), background))
                return false;

            int white = background + Math.Max(13, (255 - background) / 5);
            bool target = IsSolidTarget(image, background, white) || IsOutlineTarget(image, background, white);
            if (!target || CountRed(image, .36f, .37f, .64f, .65f, 24, 22) > 2) return false;

            // The center alone could be an aiming reticle in ordinary play. Require both instructions and the logo.
            if (CountRed(image, .17f, .17f, .83f, .29f, 30, 13) < 5 ||
                CountRed(image, .12f, .84f, .88f, .94f, 32, 12) < 5)
                return false;

            int light = 0, dark = 0;
            for (int row = 0; row < 7; row++)
            for (int column = 0; column < 25; column++)
            {
                Color pixel = image.At(.34f + column * .32f / 24, .075f + row * .085f / 6);
                if (IsWhite(pixel, white)) light++;
                else if (pixel.G < background - 20) dark++;
            }
            return light >= 8 && dark >= 8;
        }

        private static bool IsSolidTarget(GameImage image, int background, int white)
        {
            if (!IsWhite(image.At(.46f, .45f), white) || !IsWhite(image.At(.54f, .45f), white) ||
                !IsWhite(image.At(.46f, .55f), white) || !IsWhite(image.At(.54f, .55f), white))
                return false;

            // Locate the thin dark cross within a few pixels of the optical center.
            bool horizontal = false, vertical = false;
            for (int step = -4; step <= 4; step++)
            {
                float center = .5f + step * .003f;
                horizontal |= image.At(.46f, center).G < white && image.At(.54f, center).G < white;
                vertical |= image.At(center, .45f).G < white && image.At(center, .55f).G < white;
            }
            return horizontal && vertical && IsBackground(image.At(.35f, .50f), background) &&
                IsBackground(image.At(.65f, .50f), background);
        }

        private static bool IsOutlineTarget(GameImage image, int background, int white)
        {
            if (!IsBackground(image.At(.46f, .45f), background) || !IsBackground(image.At(.54f, .45f), background) ||
                !IsBackground(image.At(.46f, .55f), background) || !IsBackground(image.At(.54f, .55f), background))
                return false;

            bool cross = false;
            int ring = 0;
            for (int step = -5; step <= 5; step++)
            {
                float delta = step * .003f;
                cross |= IsWhite(image.At(.5f + delta, .5f), white) || IsWhite(image.At(.5f, .5f + delta), white);
            }
            if (HasWhiteStroke(image, .414f, .5f, true, white)) ring++;
            if (HasWhiteStroke(image, .586f, .5f, true, white)) ring++;
            if (HasWhiteStroke(image, .5f, .38f, false, white)) ring++;
            if (HasWhiteStroke(image, .5f, .62f, false, white)) ring++;
            return cross && ring >= 3;
        }

        private static bool HasWhiteStroke(GameImage image, float x, float y, bool horizontal, int white)
        {
            for (int step = -5; step <= 5; step++)
            {
                float delta = step * .003f;
                if (IsWhite(image.At(x + (horizontal ? delta : 0), y + (horizontal ? 0 : delta)), white)) return true;
            }
            return false;
        }

        private static bool IsBackground(Color pixel, int background) =>
            Math.Abs(pixel.G - background) <= 25 && Math.Abs(pixel.R - pixel.G) <= 34 && Math.Abs(pixel.B - pixel.G) <= 34;

        private static bool IsWhite(Color pixel, int threshold) =>
            pixel.G >= threshold && pixel.R >= threshold - 12 && pixel.B >= threshold - 12;

        private static int CountRed(GameImage image, float left, float top, float right, float bottom, int columns, int rows)
        {
            int count = 0;
            for (int row = 0; row < rows; row++)
            for (int column = 0; column < columns; column++)
            {
                Color pixel = image.At(left + column * (right - left) / (columns - 1), top + row * (bottom - top) / (rows - 1));
                if (pixel.R - Math.Max(pixel.G, pixel.B) >= 32) count++;
            }
            return count;
        }

        private readonly struct GameImage
        {
            private readonly byte[] pixels;
            private readonly int width, height;
            private readonly double[] projection;
            private readonly LensProjection lens;
            private readonly GameDisplay display;

            internal GameImage(byte[] pixels, int width, int height, double[] projection, double distortion, GameDisplay display)
            {
                this.pixels = pixels; this.width = width; this.height = height; this.projection = projection; this.display = display;
                lens = new LensProjection(width, height, distortion);
            }

            internal Color At(float x, float y)
            {
                var frame = new PointF(display.Left + (display.Right - display.Left) * x, display.Top + (display.Bottom - display.Top) * y);
                PointF raw = lens.Distort(Projection.Apply(projection, frame));
                if (!(raw.X >= 0 && raw.X < width && raw.Y >= 0 && raw.Y < height)) return Color.Empty;
                int index = ((int)raw.Y * width + (int)raw.X) * 4;
                return Color.FromArgb(pixels[index + 2], pixels[index + 1], pixels[index]);
            }
        }
    }
}
