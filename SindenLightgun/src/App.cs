using System;
using System.Windows.Forms;

namespace SindenLightgun
{
    internal static class App
    {
        [STAThread]
        private static void Main(string[] args)
        {
            if((args.Length==2 || args.Length==3) && args[0]=="--pcsx2-host")
            {
                Application.SetHighDpiMode(HighDpiMode.PerMonitorV2);
                if(uint.TryParse(args[1],out uint parent) && (args.Length==2 || uint.TryParse(args[2],out uint ignored) && ignored<2))Application.Run(new IntegratedHost(parent,args.Length==3?uint.Parse(args[2]):0));
                return;
            }
            if (args.Length == 4 && args[0] == "camera-worker")
            {
                try { Environment.ExitCode = CameraWorker.Run(args[1], args[2], args[3]); }
                catch (Exception error) { LocalDiagnostics.Write("camera-worker", error.GetType().Name + ": " + error.Message); Environment.ExitCode = 1; }
                return;
            }
        }
    }
}
