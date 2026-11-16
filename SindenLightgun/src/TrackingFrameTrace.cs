using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace SindenLightgun
{
    // Save recent tracking-loss images only in diagnostic sessions; normal startup performs no pixel copies for traces.
    internal sealed class TrackingFrameTrace
    {
        private sealed class Sample
        {
            internal byte[] Pixels;
            internal long Ticks;
            internal string Mode, Reason, Model;
            internal PointF[] Corners;
            internal double Distortion;
            internal double[] SegmentState;
        }
        private readonly Sample[] recent = new Sample[4];
        private Sample reference;
        private GameBorderHint active;
        private int index, saved, savedTwo, savedWhitePiece;
        private long lastSample, lastSave;
        private long lastAimTicks,lastJumpSave;
        private PointF lastAim;
        private bool wasVisible, wasTwo;
        private readonly bool enabled = LocalDiagnostics.Enabled && Environment.GetEnvironmentVariable("LIGHTGUN_TRACE_TRACKING") == "1";

        internal void Observe(byte[] pixels, int width, int height, long ticks, BorderObservation border, GameBorderHint hint, string reason, double[] segmentState = null)
        {
            if (!enabled) return;
            if (hint == null) { active = null; reference = null;lastAimTicks=lastJumpSave=0;Array.Clear(recent, 0, recent.Length); return; }
            if (!ReferenceEquals(active, hint)) { active = hint; reference = null;lastAimTicks=lastJumpSave=0;Array.Clear(recent, 0, recent.Length); index = savedTwo = savedWhitePiece = 0; wasVisible = wasTwo = false; }
            bool visible = border != null, two = border != null && border.TwoEdgeAssisted;
            bool jumped=visible && lastAimTicks>0 && ticks>lastAimTicks && ticks-lastAimTicks<=Stopwatch.Frequency/10 &&
                Math.Sqrt(Math.Pow(border.Aim.X-lastAim.X,2)+Math.Pow(border.Aim.Y-lastAim.Y,2))>.2;
            bool saveJump=jumped && (lastJumpSave==0 || ticks-lastJumpSave>Stopwatch.Frequency/2);
            if(visible){lastAim=border.Aim;lastAimTicks=ticks;}
            string mode = !visible ? "lost" : border.WhiteSegments ? "white-piece-" + border.CodedEdges + "-edge" : border.CodedEdges > 0 ? "coded-" + border.CodedEdges + "-edge" : two ? "two-edge" : border.Partial ? "three-edge" : "full";
            // Preserve diagnostic capacity across successful two-edge transitions; rotate 16 failure sets until capture ends.
            bool firstWhitePiece = border != null && border.WhiteSegments && border.CodedEdges == 1 && savedWhitePiece == 0;
            bool changed = (!visible && wasVisible) || (two && !wasTwo && savedTwo == 0) || firstWhitePiece || saveJump;
            if (changed && reference != null && (saveJump || lastSave == 0 || ticks - lastSave > Stopwatch.Frequency * 2))
            {
                lastSave = ticks;if(saveJump)lastJumpSave=ticks;
                int slot = firstWhitePiece ? 17 : saveJump ? saved++%16 : two ? 16 : saved++ % 16;
                if(firstWhitePiece)savedWhitePiece++;else if(two)savedTwo++;
                Sample seed = Copy(reference), current = new Sample { Pixels = (byte[])pixels.Clone(), Ticks = ticks, Mode = mode, Model=border?.TrackingModel, Reason = saveJump?"aim-jump; "+reason:reason,
                    Corners = border == null ? null : (PointF[])border.Corners.Clone(), Distortion = border == null ? 0 : border.Distortion, SegmentState = segmentState };
                Sample[] history = new Sample[4]; for (int i = 0; i < 4; i++) if (recent[(index + i) % 4] != null) history[i] = Copy(recent[(index + i) % 4]);
                ThreadPool.QueueUserWorkItem(_ => {
                    try
                    {
                        string prefix = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "data", "diagnostics", "tracking-live-" + slot);
                        Directory.CreateDirectory(Path.GetDirectoryName(prefix));
                        Save(prefix + "-reference", seed, width, height);
                        for (int i = 0; i < history.Length; i++) if (history[i] != null) Save(prefix + "-history" + i, history[i], width, height);
                        Save(prefix + "-current", current, width, height);
                        File.WriteAllText(prefix + "-display.txt", "frame=" + hint.Width + "x" + hint.Height + " band=" + hint.Band + " gap=" + hint.Gap + " pattern=" + hint.PatternVersion);
                        LocalDiagnostics.Write("tracking-trace", prefix + " mode=" + mode + " reason=" + reason);
                    }
                    catch (Exception error) { LocalDiagnostics.Write("tracking-trace", error.Message); }
                });
            }
            wasVisible = visible; wasTwo = two;
            if (lastSample != 0 && ticks - lastSample < Stopwatch.Frequency / 30) return;
            lastSample = ticks;
            Sample sample = recent[index] ?? new Sample { Pixels = new byte[pixels.Length] };
            Buffer.BlockCopy(pixels, 0, sample.Pixels, 0, pixels.Length); sample.Ticks = ticks; sample.Mode = mode; sample.Reason = reason;sample.Model=border?.TrackingModel;
            sample.Corners = border == null ? null : (PointF[])border.Corners.Clone(); sample.Distortion = border == null ? 0 : border.Distortion;
            sample.SegmentState = segmentState;
            recent[index] = sample; index = (index + 1) % recent.Length;
            if (visible && !two)
            {
                if (reference == null) reference = new Sample { Pixels = new byte[pixels.Length] };
                Buffer.BlockCopy(pixels, 0, reference.Pixels, 0, pixels.Length); reference.Ticks = ticks; reference.Mode = mode; reference.Reason = reason;reference.Model=border.TrackingModel;
                reference.Corners = sample.Corners == null ? null : (PointF[])sample.Corners.Clone(); reference.Distortion = sample.Distortion;
                reference.SegmentState = segmentState;
            }
        }

        private static Sample Copy(Sample sample) { return new Sample { Pixels = (byte[])sample.Pixels.Clone(), Ticks = sample.Ticks, Mode = sample.Mode, Reason = sample.Reason,
            Model=sample.Model,
            Corners = sample.Corners == null ? null : (PointF[])sample.Corners.Clone(), Distortion = sample.Distortion,
            SegmentState = sample.SegmentState == null ? null : (double[])sample.SegmentState.Clone() }; }
        private static void Save(string file, Sample sample, int width, int height)
        {
            using (var bitmap = CameraImage.ToBitmap(sample.Pixels, width, height)) bitmap.Save(file + ".png", ImageFormat.Png);
            StringBuilder metadata = new StringBuilder("ticks=" + sample.Ticks + "\r\nmode=" + sample.Mode + "\r\nreason=" + sample.Reason);
            metadata.Append("\r\nmodel=").Append(sample.Model);
            metadata.Append("\r\ndistortion=").Append(sample.Distortion.ToString("R", CultureInfo.InvariantCulture));
            if (sample.SegmentState != null)
            {
                metadata.Append("\r\nwhitePieceState=");
                for(int i=0;i<sample.SegmentState.Length;i++) { if(i>0)metadata.Append(',');metadata.Append(sample.SegmentState[i].ToString("R",CultureInfo.InvariantCulture)); }
            }
            if (sample.Corners != null)
                for (int i = 0; i < sample.Corners.Length; i++) metadata.Append("\r\ncorner").Append(i).Append('=')
                    .Append(sample.Corners[i].X.ToString("R", CultureInfo.InvariantCulture)).Append(',').Append(sample.Corners[i].Y.ToString("R", CultureInfo.InvariantCulture));
            File.WriteAllText(file + ".txt", metadata.ToString(), Encoding.UTF8);
        }
    }
}
