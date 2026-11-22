using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace SindenLightgun
{
    internal sealed class BorderForm : Form
    {
        private readonly CameraSession session;
        private readonly GunInput input;
        private readonly Timer refresh = new Timer();
        private readonly GameDisplay checkDisplay;
        private readonly Button calibrate, save;
        private CameraCheckSession checkSession;
        private CameraCheckSnapshot checkState;
        private CameraSnapshot frame;
        private Bitmap cameraPreview;
        private CameraSnapshot previewObservation;
        private long previewTicks;
        private bool saving;
        private string saveStatus;

        private bool Capturing => checkState?.CalibrationStep >= 0 && !checkState.CalibrationComplete;

        internal BorderForm(CameraSession session, GunInput input, Rectangle bounds, AimProfile profile, GameDisplay display)
        {
            this.session = session;
            this.input = input;
            checkDisplay = display ?? GameDisplay.Preview(bounds.Size);
            Text = "Sinden Lightgun · " + UiText.T("Aim Setup");
            FormBorderStyle = FormBorderStyle.None;
            StartPosition = FormStartPosition.Manual;
            Bounds = bounds;
            BackColor = Color.Black;
            TopMost = true;
            DoubleBuffered = true;
            RectangleF area = checkDisplay.ImageBounds(ClientSize);
            int width = Math.Max(32, Math.Min(165, ((int)area.Width - 16) / 3));
            int left = (int)(area.Left + (area.Width - (width * 3 + 16)) / 2), top = (int)area.Top + 73;
            calibrate = AddButton(UiText.T("Start calibration"), left, top, width, BeginCalibration);
            save = AddButton(UiText.T("Save"), left + width + 8, top, width, SaveCalibration);
            AddButton(UiText.T("Back to settings"), left + (width + 8) * 2, top, width, Close);
            save.Enabled = false;
            KeyPreview = true;
            KeyDown += (s, e) => { if (e.KeyCode == Keys.Escape) Close(); };
            refresh.Interval = 16;
            refresh.Tick += (s, e) => {
                if (checkSession != null) { checkState = checkSession.Read(); frame = checkState.Frame; }
                calibrate.Enabled = !saving && input.ControlReady;
                save.Enabled = !saving && checkState?.CalibrationComplete == true;
                if (!Capturing) UpdateGuidePreview();
                Invalidate();
            };
            refresh.Start();
            Shown += (s, e) => { checkSession = new CameraCheckSession(session, input, profile, checkDisplay); };
            FormClosed += (s, e) => {
                if (checkSession != null) checkSession.Dispose();
                refresh.Stop();
                refresh.Dispose();
                if (cameraPreview != null) cameraPreview.Dispose();
            };
        }

        private Button AddButton(string text, int left, int top, int width, Action click)
        {
            Button button = new Button {
                Text = text, Location = new Point(left, top), Size = new Size(width, 44), FlatStyle = FlatStyle.Flat,
                BackColor = Color.FromArgb(32, 32, 32), ForeColor = Color.Silver, Font = new Font(SystemFonts.MessageBoxFont.FontFamily.Name, 11)
            };
            button.Click += (s, e) => click();
            Controls.Add(button);
            return button;
        }

        private void BeginCalibration()
        {
            checkSession.BeginCalibration();
            checkState = checkSession.Read();
            save.Enabled = false;
            saveStatus = null;
            calibrate.Text = UiText.T("Start over");
        }

        private async void SaveCalibration()
        {
            saving = true;
            save.Enabled = calibrate.Enabled = false;
            saveStatus = UiText.T("Saving calibration…");
            bool saved = await checkSession.SaveCalibrationAsync();
            if (IsDisposed) return;
            saving = false;
            if (saved) calibrate.Text = UiText.T("Start calibration");
            saveStatus = saved ? UiText.T("Calibration saved.") :
                UiText.T("Could not save calibration. Select Save to try again.");
        }

        private void UpdateGuidePreview()
        {
            if (Stopwatch.GetTimestamp() - previewTicks <= Stopwatch.Frequency / 10) return;
            previewTicks = Stopwatch.GetTimestamp(); CameraSnapshot snapshot = session.Snapshot(true);
            Bitmap previous = cameraPreview; cameraPreview = MakeGuidePreview(snapshot.Image);
            if (snapshot.Image != null) { snapshot.Image.Dispose(); snapshot.Image = null; }
            previewObservation = snapshot; if (previous != null) previous.Dispose();
        }

        private static Bitmap MakeGuidePreview(Bitmap source)
        {
            if (source == null) return null;
            Bitmap result = new Bitmap(320, 240, PixelFormat.Format32bppArgb);
            using (Graphics graphics = Graphics.FromImage(result)) graphics.DrawImage(source, 0, 0, result.Width, result.Height);
            BitmapData data = result.LockBits(new Rectangle(0, 0, result.Width, result.Height), ImageLockMode.ReadWrite, PixelFormat.Format32bppArgb);
            try
            {
                byte[] pixels = new byte[data.Stride * result.Height];
                Marshal.Copy(data.Scan0, pixels, 0, pixels.Length);
                byte[] tone = new byte[256];
                for (int value = 0; value < tone.Length; value++) tone[value] = (byte)(85 * Math.Sqrt(value / 255.0));
                // Brighten dark preview regions but cap intensity at 85 so the nested preview is not detected as a border.
                for (int index = 0; index < pixels.Length; index += 4)
                { pixels[index] = tone[pixels[index]]; pixels[index + 1] = tone[pixels[index + 1]]; pixels[index + 2] = tone[pixels[index + 2]]; pixels[index + 3] = 255; }
                Marshal.Copy(pixels, 0, data.Scan0, pixels.Length);
            }
            finally { result.UnlockBits(data); }
            return result;
        }

        private void PaintCameraCheck(Graphics graphics)
        {
            Graphics g = graphics; RectangleF outer = checkDisplay.FrameBounds(ClientSize), area = checkDisplay.ImageBounds(ClientSize);
            g.Clear(Color.Black); g.SmoothingMode = SmoothingMode.None;
            using (Brush white = new SolidBrush(Color.White))
            {
                float band = checkDisplay.Band;
                g.FillRectangle(white, outer.Left, outer.Top, outer.Width, band);
                g.FillRectangle(white, outer.Left, outer.Bottom - band, outer.Width, band);
                g.FillRectangle(white, outer.Left, outer.Top, band, outer.Height);
                g.FillRectangle(white, outer.Right - band, outer.Top, band, outer.Height);
            }
            CodedBorderPattern.Paint(g, outer, checkDisplay.Hint());
            using (Brush background = new SolidBrush(Color.FromArgb(18, 22, 27))) g.FillRectangle(background, area);
            GraphicsState clip = g.Save(); g.SetClip(area); g.SmoothingMode = SmoothingMode.AntiAlias;
            using (Pen grid = new Pen(Color.FromArgb(33, 40, 47)))
                for (int i = 1; i < 8; i++)
                {
                    float x = area.Left + area.Width * i / 8, y = area.Top + area.Height * i / 8;
                    g.DrawLine(grid, x, area.Top, x, area.Bottom); g.DrawLine(grid, area.Left, y, area.Right, y);
                }
            bool capturing = Capturing;
            float targetReach = Math.Min(40f, Math.Min(area.Width, area.Height) * .045f);
            float targetRadius = targetReach * .8f;
            using (Pen target = new Pen(capturing ? Color.OrangeRed : Color.FromArgb(120, 135, 145), 3))
                for (int i = 0; i < AimCalibration.Targets.Length; i++)
                {
                    if (capturing && i != checkState.CalibrationStep) continue;
                    PointF p = AimCalibration.Targets[i];
                    float x = area.Left + p.X * area.Width, y = area.Top + p.Y * area.Height;
                    g.DrawEllipse(target, x - targetRadius, y - targetRadius, targetRadius * 2, targetRadius * 2);
                    g.DrawLine(target, x - targetReach, y, x + targetReach, y);
                    g.DrawLine(target, x, y - targetReach, x, y + targetReach);
                    float dot=Math.Max(3,targetReach*.12f);
                    using(Brush center=new SolidBrush(Color.FromArgb(220,45,45)))g.FillEllipse(center,x-dot,y-dot,dot*2,dot*2);
                }
            bool tracked = checkState != null && checkState.Tracked, onScreen = checkState != null && checkState.OnScreen;
            Color color = !tracked ? Color.Silver : onScreen ? Color.LimeGreen : Color.DarkOrange;
            using (Font title = new Font(SystemFonts.MessageBoxFont.FontFamily.Name, 20, FontStyle.Bold))
            using (Brush text = new SolidBrush(Color.White))
            using (StringFormat centered = new StringFormat { Alignment = StringAlignment.Center })
                g.DrawString(UiText.T("Aim Setup"), title, text, new RectangleF(area.Left + area.Width * .18f, area.Top + 20, area.Width * .64f, 55), centered);
            if (!capturing && cameraPreview != null)
            {
                int previewWidth = (int)Math.Min(280, area.Width / 3), previewHeight = previewWidth * 3 / 4;
                Rectangle view = new Rectangle((int)(area.Left + (area.Width - previewWidth) / 2), (int)area.Bottom - previewHeight - 105, previewWidth, previewHeight);
                g.DrawImage(cameraPreview, view);
                CameraSnapshot observation = previewObservation;
                if (observation != null && observation.Border != null && observation.Width > 0 && observation.Height > 0)
                {
                    PointF[] outline = new PointF[4], corners = observation.Border.ImageCorners ?? observation.Border.Corners;
                    for (int i = 0; i < 4; i++) outline[i] = new PointF(view.X + corners[i].X / observation.Width * view.Width, view.Y + corners[i].Y / observation.Height * view.Height);
                    GraphicsState previewClip = g.Save(); g.SetClip(view);
                    using (Pen edge = new Pen(Color.LimeGreen, 2)) g.DrawPolygon(edge, outline);
                    g.Restore(previewClip);
                }
                using (Font small = new Font(SystemFonts.MessageBoxFont.FontFamily.Name, 10))
                using (Brush text = new SolidBrush(Color.Silver))
                    g.DrawString("Sinden Lightgun · " + UiText.T("Camera"), small, text, view.X, view.Bottom + 5);
            }
            if (!capturing && checkState != null && float.IsFinite(checkState.Position.X) && float.IsFinite(checkState.Position.Y))
            {
                float x = area.Left + checkState.Position.X * area.Width, y = area.Top + checkState.Position.Y * area.Height;
                if (!onScreen) { x = Math.Max(area.Left + 14, Math.Min(area.Right - 14, x)); y = Math.Max(area.Top + 14, Math.Min(area.Bottom - 14, y)); }
                using (Pen cursor = new Pen(!tracked ? Color.Gray : color, 3))
                {
                    if (!tracked) cursor.DashStyle = DashStyle.Dash;
                    g.DrawEllipse(cursor, x - 9, y - 9, 18, 18); g.DrawLine(cursor, x - 15, y, x + 15, y); g.DrawLine(cursor, x, y - 15, x, y + 15);
                }
            }
            long now = Stopwatch.GetTimestamp();
            if (!capturing && checkState != null && checkState.ShotAccepted && now >= checkState.ShotTicks && (now - checkState.ShotTicks) * 1000.0 / Stopwatch.Frequency < 1000)
            {
                float x = area.Left + checkState.Shot.X * area.Width, y = area.Top + checkState.Shot.Y * area.Height;
                using (Pen mark = new Pen(Color.Gold, 3)) { g.DrawEllipse(mark, x - 15, y - 15, 30, 30); g.DrawLine(mark, x - 7, y - 7, x + 7, y + 7); g.DrawLine(mark, x - 7, y + 7, x + 7, y - 7); }
            }
            string borderStatus = tracked ? UiText.T("Border detected") : UiText.T("Border not detected");
            string status = !input.ControlReady ? UiText.T("Connecting…") :
                frame != null && (frame.Error != null || frame.Reconnecting) ? UiText.T("Checking the camera connection.") :
                saveStatus ?? (capturing ? CalibrationPrompt() :
                checkState?.CalibrationComplete == true ? UiText.T("Check the green aim marker at the centre and corners, then select Save.") :
                !tracked ? UiText.T("First aim at the full border, then aim at the screen edges and corners.") :
                !onScreen ? UiText.T("The aim is outside the game area.") :
                UiText.T("The green marker is the aim sent to the game. Pull the trigger to show the shot position in yellow."));
            using (Font font = new Font(SystemFonts.MessageBoxFont.FontFamily.Name, 12))
            using (Brush text = new SolidBrush(color))
            using (Brush prompt = new SolidBrush(capturing && checkState.CalibrationRejected ? Color.Orange : color))
            {
                StringFormat centered = new StringFormat { Alignment = StringAlignment.Center };
                g.DrawString(status, font, prompt, new RectangleF(area.Left + 24, area.Bottom - 72, area.Width - 48, 34), centered);
                g.DrawString(borderStatus + "  ·  " + UiText.T("Esc: Back"), font, text, new RectangleF(area.Left + 24, area.Bottom - 40, area.Width - 48, 32), centered);
                centered.Dispose();
            }
            g.Restore(clip);
        }

        private string CalibrationPrompt()
        {
            string message = checkState.CalibrationRejected ?
                UiText.T("Could not read the aim. Hold steady on the red target and try again.") :
                UiText.T("Aim the physical sights at the centre of the red target, hold steady and fire once.");
            return (checkState.CalibrationStep + 1) + "/" + AimCalibration.Targets.Length + "  " + message;
        }

        protected override void OnPaint(PaintEventArgs e) { PaintCameraCheck(e.Graphics); }
    }
}
