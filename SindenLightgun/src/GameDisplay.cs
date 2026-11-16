using System;
using System.Drawing;
using System.IO;
using System.IO.MemoryMappedFiles;
using System.Globalization;
using System.Threading;

namespace SindenLightgun
{
    internal sealed class GameDisplay
    {
        internal int PatternVersion;
        internal float Left, Top, Right, Bottom, Width, Height, Band, Gap;
        internal float PreviewAspect;
        internal bool Map(PointF frame, out PointF game)
        {
            game = new PointF((frame.X - Left) / (Right - Left), (frame.Y - Top) / (Bottom - Top));
            return game.X >= 0 && game.X <= 1 && game.Y >= 0 && game.Y <= 1;
        }
        internal RectangleF FrameBounds(Size viewport)
        { return new RectangleF((viewport.Width - Width) / 2, (viewport.Height - Height) / 2, Width, Height); }
        internal RectangleF ImageBounds(Size viewport)
        {
            RectangleF frame = FrameBounds(viewport);
            return new RectangleF(frame.Left + Left * Width, frame.Top + Top * Height, (Right - Left) * Width, (Bottom - Top) * Height);
        }

        // Use the live renderer geometry while running; otherwise reproduce its border/bands from PCSX2 display settings.
        internal static GameDisplay Preview(Size viewport, string settingsFile = null, GameDisplay source = null)
        {
            if (viewport.Width < 32 || viewport.Height < 32) throw new ArgumentException("Invalid preview dimensions.");
            float unit = Math.Min(viewport.Width, viewport.Height) / 100f, outer = Math.Max(1, (float)Math.Ceiling(unit * .5f));
            if (source != null && source.PreviewAspect == 0)
            {
                float factor = Math.Min((viewport.Width - outer * 2) / source.Width, (viewport.Height - outer * 2) / source.Height);
                return new GameDisplay { Width = source.Width * factor, Height = source.Height * factor, Band = source.Band * factor, Gap = source.Gap * factor,
                    PatternVersion = source.PatternVersion, Left = source.Left, Top = source.Top, Right = source.Right, Bottom = source.Bottom };
            }
            string aspect = "Auto"; bool widescreen = true; float percent = 2;
            if (settingsFile != null && File.Exists(settingsFile))
            {
                string section = "";
                foreach (string text in File.ReadLines(settingsFile))
                {
                    string line = text.Trim();
                    if (line.StartsWith("[")) { section = line; continue; }
                    int equal = line.IndexOf('='); if (equal < 0) continue;
                    string key = line.Substring(0, equal).Trim(), value = line.Substring(equal + 1).Trim();
                    if (section == "[EmuCore]" && key == "EnableWideScreenPatches") bool.TryParse(value, out widescreen);
                    if (section != "[EmuCore/GS]") continue;
                    if (key == "AspectRatio") aspect = value;
                    float border;
                    if (key == "LightgunBorder" && float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out border) && border > 0) percent = border;
                }
            }
            double ratio = source?.PreviewAspect > 0 ? source.PreviewAspect :
                aspect.StartsWith("Auto", StringComparison.OrdinalIgnoreCase) ? (widescreen ? 16.0 / 9 : 4.0 / 3) :
                aspect.IndexOf("Stretch", StringComparison.OrdinalIgnoreCase) >= 0 ? viewport.Width / (double)viewport.Height :
                aspect.Contains("16:9") ? 16.0 / 9 : aspect.Contains("3:2") ? 1.5 : 4.0 / 3;
            float originalWidth = viewport.Width, originalHeight = (float)(originalWidth / ratio);
            if (originalHeight > viewport.Height) { originalHeight = viewport.Height; originalWidth = (float)(originalHeight * ratio); }
            float band = Math.Max(2, (float)Math.Ceiling(unit * Math.Max(.5f, Math.Min(6, percent)))), gap = Math.Max(2, (float)Math.Ceiling(unit));
            float inset = outer + band + gap;
            float scale = Math.Min(1, Math.Min((viewport.Width - inset * 2) / originalWidth, (viewport.Height - inset * 2) / originalHeight));
            float width = originalWidth * scale + 2 * (band + gap), height = originalHeight * scale + 2 * (band + gap);
            return new GameDisplay { PatternVersion = 3, Width = width, Height = height, Band = band, Gap = gap,
                Left = (band + gap) / width, Right = 1 - (band + gap) / width, Top = (band + gap) / height, Bottom = 1 - (band + gap) / height };
        }
        internal GameBorderHint Hint(CameraOptics optics = null, Action<PlaneGeometry.Camera,double> calibrated = null)
        { return new GameBorderHint(Width, Height, Band, Gap,optics,calibrated,PatternVersion); }
    }

    // Read display geometry through a separate mapping without changing game RAM or emulator settings.
    internal sealed class GameDisplayReader : IDisposable
    {
        private const int PacketSize = 72;
        private readonly uint processId;
        private readonly string mappingName;
        private MemoryMappedFile mapping;
        private MemoryMappedViewAccessor view;
        private ulong nextOpen;
        private readonly byte[] bytes = new byte[PacketSize];
        private GameDisplay lastDisplay;
        private ulong lastDisplayTicks;
        internal GameDisplayReader(uint processId) : this(processId, "Local\\LightgunBridge.Display.v2." + processId) { }
        internal GameDisplayReader(uint processId, string mappingName)
        { this.processId = processId; this.mappingName = mappingName; }
        internal GameDisplay Read()
        {
            ulong now = BridgePublisher.GetTickCount64();
            if (view == null && now >= nextOpen)
            {
                nextOpen = now + 500;
                try
                {
                    mapping = MemoryMappedFile.OpenExisting(mappingName, MemoryMappedFileRights.Read);
                    view = mapping.CreateViewAccessor(0, PacketSize, MemoryMappedFileAccess.Read);
                }
                catch (IOException) { Dispose(); }
                catch (UnauthorizedAccessException) { Dispose(); }
            }
            if (view == null) return null;
            for (int attempt = 0; attempt < 3; attempt++)
            {
                uint before = view.ReadUInt32(8);
                if ((before & 1) != 0) continue;
                Thread.MemoryBarrier(); view.ReadArray(0, bytes, 0, PacketSize); Thread.MemoryBarrier();
                if (before != view.ReadUInt32(8) || before != BitConverter.ToUInt32(bytes, 8)) continue;
                // The renderer can publish a newer timestamp while this reader is copying the packet.
                lastDisplay = Parse(bytes, BridgePublisher.GetTickCount64(), processId);
                lastDisplayTicks = lastDisplay == null ? 0 : BitConverter.ToUInt64(bytes, 16);
                return lastDisplay;
            }
            // A concurrent display-mapping update must not reset camera tracking.
            // Reuse display geometry within its normal 250 ms lifetime; reject confirmed disconnects or invalid packets immediately.
            return lastDisplay != null && now >= lastDisplayTicks && now - lastDisplayTicks <= 250 ? lastDisplay : null;
        }
        internal static GameDisplay Parse(byte[] data, ulong now, uint expectedProcess)
        {
            if (data == null || data.Length != PacketSize || BitConverter.ToUInt32(data, 0) != 0x3144474c ||
                BitConverter.ToUInt32(data, 4) != 2 || (BitConverter.ToUInt32(data, 8) & 1) != 0 ||
                !(BitConverter.ToUInt32(data, 12) == 1 && BitConverter.ToUInt32(data, 60) == 0 || BitConverter.ToUInt32(data, 12) == 3 && (BitConverter.ToUInt32(data, 60) == 1 || BitConverter.ToUInt32(data, 60) == 2 || BitConverter.ToUInt32(data, 60) == 3)) || BitConverter.ToUInt32(data, 56) != expectedProcess) return null;
            ulong time = BitConverter.ToUInt64(data, 16);
            if (time > now || now - time > 250) return null;
            float previewAspect = BitConverter.ToSingle(data, 64);
            GameDisplay result = new GameDisplay {
                PatternVersion = (int)BitConverter.ToUInt32(data, 60), Left = BitConverter.ToSingle(data, 24), Top = BitConverter.ToSingle(data, 28),
                Right = BitConverter.ToSingle(data, 32), Bottom = BitConverter.ToSingle(data, 36),
                Width = BitConverter.ToSingle(data, 40), Height = BitConverter.ToSingle(data, 44),
                Band = BitConverter.ToSingle(data, 48), Gap = BitConverter.ToSingle(data, 52),
                PreviewAspect = float.IsFinite(previewAspect) && previewAspect > 0 ? previewAspect : 0 };
            if (!(result.Left >= 0 && result.Left < result.Right && result.Right <= 1 &&
                result.Top >= 0 && result.Top < result.Bottom && result.Bottom <= 1 &&
                result.Width >= 16 && result.Width <= 32768 && result.Height >= 16 && result.Height <= 32768 &&
                result.Band > 0 && result.Gap > 0 && result.Band + result.Gap < Math.Min(result.Width, result.Height) / 2)) return null;
            return result;
        }
        public void Dispose()
        {
            if (view != null) { view.Dispose(); view = null; }
            if (mapping != null) { mapping.Dispose(); mapping = null; }
            lastDisplay = null; lastDisplayTicks = 0;
        }
    }
}
