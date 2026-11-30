using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Runtime.Serialization;
using System.Runtime.Serialization.Json;
using System.Security.Cryptography;
using System.Text;

namespace SindenLightgun
{
    [DataContract]
    internal sealed class CameraOptics
    {
        [DataMember] public int Version { get; set; }
        [DataMember] public string Camera { get; set; }
        [DataMember] public int Width { get; set; }
        [DataMember] public int Height { get; set; }
        [DataMember] public double Fx { get; set; }
        [DataMember] public double Fy { get; set; }
        [DataMember] public double Cx { get; set; }
        [DataMember] public double Cy { get; set; }
        [DataMember] public double Distortion { get; set; }

        internal PlaneGeometry.Camera Geometry()
        {
            if (Version != 1 || string.IsNullOrWhiteSpace(Camera) || Width < 32 || Height < 32 ||
                !(Fx >= Width * .2 && Fx <= Width * 5 && Fy >= Height * .2 && Fy <= Height * 5 &&
                  Cx >= Width * .3 && Cx <= Width * .7 && Cy >= Height * .3 && Cy <= Height * .7 &&
                  Distortion >= 0 && Distortion <= .4)) return null;
            return new PlaneGeometry.Camera(Fx, Fy, Cx, Cy);
        }

        internal static CameraOptics Create(AimProfile profile, PlaneGeometry.Camera geometry, double distortion)
        {
            return new CameraOptics { Version = 1, Camera = profile.Camera, Width = profile.CameraWidth, Height = profile.CameraHeight,
                Fx = geometry.Fx, Fy = geometry.Fy, Cx = geometry.Cx, Cy = geometry.Cy, Distortion = distortion };
        }

        private static string FileName(AimProfile profile)
        {
            byte[] hash;
            using (SHA256 sha = SHA256.Create()) hash = sha.ComputeHash(Encoding.UTF8.GetBytes(profile.Camera + "|" + profile.CameraWidth + "x" + profile.CameraHeight));
            string name = BitConverter.ToString(hash, 0, 12).Replace("-", "").ToLowerInvariant();
            return Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "data", "camera-optics", name + ".json");
        }

        internal static CameraOptics Load(AimProfile profile)
        {
            string file = FileName(profile);
            if (!File.Exists(file)) return null;
            try
            {
                if (new FileInfo(file).Length > 16384) return null;
                CameraOptics model;
                using (FileStream input = File.OpenRead(file)) model = (CameraOptics)new DataContractJsonSerializer(typeof(CameraOptics)).ReadObject(input);
                return model != null && model.Camera == profile.Camera && model.Width == profile.CameraWidth && model.Height == profile.CameraHeight && model.Geometry() != null ? model : null;
            }
            catch (Exception error) { LocalDiagnostics.Write("camera-optics", error.Message); return null; }
        }

        internal static void Save(AimProfile profile, CameraOptics model)
        {
            if (model == null || model.Geometry() == null || model.Camera != profile.Camera || model.Width != profile.CameraWidth || model.Height != profile.CameraHeight)
                throw new InvalidDataException("The camera geometry profile does not match this device.");
            string file = FileName(profile), temporary = file + ".tmp." + Guid.NewGuid().ToString("N");
            Directory.CreateDirectory(Path.GetDirectoryName(file));
            try
            {
                using (FileStream output = File.Create(temporary)) new DataContractJsonSerializer(typeof(CameraOptics)).WriteObject(output, model);
                if (File.Exists(file)) File.Replace(temporary, file, null); else File.Move(temporary, file);
            }
            finally { if (File.Exists(temporary)) File.Delete(temporary); }
        }
    }

    // Solve orthogonality and equal-length constraints for K^-1 h1 and K^-1 h2 from multiple rectangle poses.
    // Reject repeated-pose samples and degenerate observations that cannot determine focal length.
    internal sealed class PlaneCameraCalibration
    {
        private readonly List<double[]> samples = new List<double[]>();
        private PointF[] lastCorners;
        private int observed;
        internal PlaneGeometry.Camera Estimate { get; private set; }

        internal void Observe(BorderObservation observation, double aspect, Size size)
        {
            if (Estimate != null || observation == null || observation.Partial) return;
            double movement = lastCorners == null ? double.MaxValue : 0;
            if (lastCorners != null)
                for (int i = 0; i < 4; i++) movement = Math.Max(movement, Math.Abs(observation.Corners[i].X-lastCorners[i].X) + Math.Abs(observation.Corners[i].Y-lastCorners[i].Y));
            if (movement < 5) return;
            double[] h = Projection.Fit(ScreenCoordinates.UnitCorners, observation.Corners);
            if (h == null) return;
            lastCorners = (PointF[])observation.Corners.Clone(); samples.Add(h);
            if (samples.Count > 32) samples.RemoveAt(0);
            observed++;
            if (samples.Count >= 8 && observed % 4 == 0) Estimate = Fit(samples, aspect, size);
        }

        internal static PlaneGeometry.Camera Fit(IList<double[]> samples, double aspect, Size size)
        {
            if (samples == null || samples.Count < 8 || !(aspect > 0)) return null;
            double[] p = {size.Width * .8, size.Width * .8, size.Width / 2.0, size.Height / 2.0};
            double damping = .001;
            for (int iteration = 0; iteration < 60; iteration++)
            {
                double[] residual = Residuals(p, samples, aspect, size);
                double[,] jacobian = new double[residual.Length, 4];
                for (int j = 0; j < 4; j++)
                {
                    double[] shifted = (double[])p.Clone(); shifted[j] += .05;
                    double[] r = Residuals(shifted, samples, aspect, size);
                    for (int i = 0; i < r.Length; i++) jacobian[i,j] = (r[i]-residual[i])/.05;
                }
                double[,] normal = new double[4,5], information = new double[4,5];
                for (int i = 0; i < residual.Length; i++)
                {
                    double weight = Math.Min(1, .003 / Math.Max(1e-20, Math.Abs(residual[i])));
                    for (int a = 0; a < 4; a++)
                    {
                        for (int b = 0; b < 4; b++)
                        {
                            normal[a,b] += weight*jacobian[i,a]*jacobian[i,b];
                            if (i < samples.Count*2) information[a,b] += weight*jacobian[i,a]*jacobian[i,b];
                        }
                        normal[a,4] -= weight*jacobian[i,a]*residual[i];
                    }
                }
                if (Solve(information) == null) return null;
                for (int j = 0; j < 4; j++) normal[j,j] *= 1+damping;
                double[] delta = Solve(normal);
                if (delta == null) return null;
                double[] trial = new double[4]; for (int j = 0; j < 4; j++) trial[j] = p[j]+delta[j];
                if (Valid(trial,size) && Cost(Residuals(trial,samples,aspect,size)) < Cost(residual))
                { p = trial; damping = Math.Max(damping/3,1e-9); }
                else damping *= 10;
            }
            if (!Valid(p,size)) return null;
            double[] errors = Residuals(p,samples,aspect,size);
            for (int i = 0; i < errors.Length; i++) errors[i] = Math.Abs(errors[i]);
            Array.Sort(errors,0,samples.Count*2);
            if (errors[samples.Count] > .003) return null;
            return new PlaneGeometry.Camera(p[0],p[1],p[2],p[3]);
        }

        private static bool Valid(double[] p, Size size)
        { return p[0] > size.Width*.2 && p[0] < size.Width*3 && p[1] > size.Height*.2 && p[1] < size.Height*4 && p[0]/p[1] > .7 && p[0]/p[1] < 1.4 && p[2] > size.Width*.4 && p[2] < size.Width*.6 && p[3] > size.Height*.4 && p[3] < size.Height*.6; }

        private static double[] Residuals(double[] p, IList<double[]> samples, double aspect, Size size)
        {
            double[] r = new double[samples.Count*2+3]; int i=0;
            foreach (double[] h in samples)
            {
                double ax=(h[0]-p[2]*h[6])/p[0]/aspect, ay=(h[3]-p[3]*h[6])/p[1]/aspect, az=h[6]/aspect;
                double bx=(h[1]-p[2]*h[7])/p[0], by=(h[4]-p[3]*h[7])/p[1], bz=h[7];
                double aa=ax*ax+ay*ay+az*az, bb=bx*bx+by*by+bz*bz;
                r[i++]=(ax*bx+ay*by+az*bz)/Math.Sqrt(aa*bb); r[i++]=(aa-bb)/(aa+bb);
            }
            r[i++]=.03*Math.Log(p[0]/p[1]); r[i++]=.01*(p[2]-size.Width/2.0)/size.Width; r[i]=.01*(p[3]-size.Height/2.0)/size.Height;
            return r;
        }

        private static double Cost(double[] residual)
        { double sum=0; foreach(double r in residual) sum += Math.Abs(r)<.003 ? r*r : .006*Math.Abs(r)-.000009; return sum; }

        private static double[] Solve(double[,] rows)
        {
            double scale=0; for(int i=0;i<4;i++)scale=Math.Max(scale,Math.Abs(rows[i,i]));
            if (!(scale>0)) return null;
            for (int c=0;c<4;c++)
            {
                int pivot=c;for(int r=c+1;r<4;r++)if(Math.Abs(rows[r,c])>Math.Abs(rows[pivot,c]))pivot=r;
                if(Math.Abs(rows[pivot,c])<scale*1e-9)return null;
                for(int j=c;j<5;j++){double v=rows[c,j];rows[c,j]=rows[pivot,j];rows[pivot,j]=v;}
                double d=rows[c,c];for(int j=c;j<5;j++)rows[c,j]/=d;
                for(int r=0;r<4;r++)if(r!=c){d=rows[r,c];for(int j=c;j<5;j++)rows[r,j]-=d*rows[c,j];}
            }
            return new[]{rows[0,4],rows[1,4],rows[2,4],rows[3,4]};
        }
    }
}
