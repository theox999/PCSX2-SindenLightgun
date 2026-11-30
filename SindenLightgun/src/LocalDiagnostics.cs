using System;
using System.IO;
using System.Text;

namespace SindenLightgun
{
    internal static class LocalDiagnostics
    {
        private static readonly object sync = new object();
        internal static bool Enabled = true;
        // Avoid synchronous disk writes for each received input during normal gameplay.
        internal static readonly bool TraceInput = Environment.GetEnvironmentVariable("LIGHTGUNBRIDGE_TRACE_INPUT") == "1";
        internal static readonly bool TraceShots = Environment.GetEnvironmentVariable("LIGHTGUNBRIDGE_TRACE_SHOTS") == "1";
        internal static readonly bool TraceTracking = Environment.GetEnvironmentVariable("LIGHTGUN_TRACE_TRACKING") == "1";
        internal static void Write(string area, string text)
        {
            if (!Enabled) return;
            try
            {
                lock (sync)
                {
                    string directory = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "data", "logs");
                    Directory.CreateDirectory(directory);
                    string file = Path.Combine(directory, Environment.GetEnvironmentVariable("LIGHTGUNBRIDGE_PLAYER")=="2"?"connection-player2.log":"connection.log");
                    if (File.Exists(file) && new FileInfo(file).Length > 1048576)
                    {
                        File.Copy(file, file + ".previous", true);
                        File.WriteAllText(file, "", new UTF8Encoding(false));
                    }
                    File.AppendAllText(file, DateTime.UtcNow.ToString("o") + " [" + area + "] " + text + Environment.NewLine, new UTF8Encoding(false));
                }
            }
            catch (IOException) { }
            catch (UnauthorizedAccessException) { }
        }
    }
}
