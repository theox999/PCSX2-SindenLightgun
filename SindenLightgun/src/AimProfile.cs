using System;
using System.Drawing;
using System.IO;
using System.Threading.Tasks;

namespace SindenLightgun
{
    internal sealed class AimProfile
    {
        internal readonly string Camera;
        internal readonly int CameraWidth, CameraHeight;
        private readonly string settingsFile, deviceId;
        private readonly object saveLock = new object();
        private volatile AimOffset offset;
        private Task pendingSave = Task.CompletedTask;

        internal AimOffset Offset => offset ?? AimOffset.Center;
        internal bool HasOffset => offset != null;
        internal Task PendingSave { get { lock (saveLock) return pendingSave; } }

        internal AimProfile(string camera, int width, int height, string deviceId, string settingsFile)
        {
            Camera = camera; CameraWidth = width; CameraHeight = height;
            this.settingsFile = settingsFile;
            this.deviceId = deviceId;
            try { offset = SindenDeviceAssignments.LoadAimOffset(settingsFile, deviceId); }
            catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
            { LocalDiagnostics.Write("aim-registration", error.Message); }
        }

        internal bool Register(AimOffset value)
        {
            lock (saveLock)
            {
                if (offset != null || !pendingSave.IsCompleted || !value.IsValid) return false;
                offset = value;
                QueueSave(value, false);
                return true;
            }
        }

        internal Task<bool> SaveCalibrationAsync(AimOffset value)
        {
            if (!value.IsValid) throw new ArgumentOutOfRangeException(nameof(value));
            lock (saveLock) return QueueSave(value, true);
        }

        // Serialize saves with the automatic centre registration and apply a
        // manual calibration only after the device settings were written.
        private Task<bool> QueueSave(AimOffset value, bool applyOnSuccess)
        {
            Task previous = pendingSave;
            var save = Task.Run(async () =>
            {
                await previous.ConfigureAwait(false);
                try
                {
                    SindenDeviceAssignments.SaveAimOffset(settingsFile, deviceId, value);
                    if (applyOnSuccess) offset = value;
                    LocalDiagnostics.Write("aim-registration", "offset saved: " + value.X + "," + value.Y);
                    return true;
                }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                { LocalDiagnostics.Write("aim-registration", error.Message); return false; }
            });
            pendingSave = save;
            return save;
        }
    }

    internal static class ScreenCoordinates
    {
        internal static readonly PointF[] UnitCorners = {
            new PointF(0, 0), new PointF(1, 0), new PointF(1, 1), new PointF(0, 1)
        };

        internal static PointF Aim(CameraSnapshot frame, AimOffset offset)
        {
            double[] projection = Projection.Fit(frame.Border.Corners, UnitCorners);
            if (projection == null) return new PointF(float.NaN, float.NaN);
            if (offset == AimOffset.Center)
                return Projection.Apply(projection, new PointF(frame.Width / 2f, frame.Height / 2f));
            var lens = new LensProjection(frame.Width, frame.Height, frame.Border.Distortion);
            return Projection.Apply(projection, offset.CameraPoint(lens, frame.Width, frame.Height));
        }
    }
}
