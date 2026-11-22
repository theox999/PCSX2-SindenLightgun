using System;
using System.Threading;

namespace SindenLightgun
{
    // Publish camera/button notifications on a dedicated thread without waiting for UI rendering or dialogs.
    internal sealed class InputUpdateQueue : IDisposable
    {
        private readonly object sync = new object();
        private readonly AutoResetEvent wake = new AutoResetEvent(false);
        private readonly Action update;
        private readonly Action<Exception> failed;
        private readonly Thread worker;
        private readonly int interval;
        private bool stopped;

        internal InputUpdateQueue(Action update, Action<Exception> failed = null, int interval = 20)
        {
            if (update == null || interval < 1) throw new ArgumentException("Invalid input publishing settings.");
            this.update = update; this.failed = failed; this.interval = interval;
            worker = new Thread(Run) { IsBackground = true, Name = "LightgunBridge.Input" };
            worker.Start();
        }

        internal void Request()
        {
            // Coalesce notifications with AutoResetEvent without losing one arriving during an update.
            lock (sync) { if (!stopped) wake.Set(); }
        }

        private void Run()
        {
            try
            {
                while (true)
                {
                    wake.WaitOne(interval);
                    lock (sync) { if (stopped) return; }
                    try { update(); }
                    catch (Exception error)
                    {
                        LocalDiagnostics.Write("input-update", error.GetType().Name + ": " + error.Message);
                        if (failed != null)
                            try { failed(error); }
                            catch (Exception recovery) { LocalDiagnostics.Write("input-recovery", recovery.Message); }
                    }
                }
            }
            finally { wake.Dispose(); }
        }

        public void Dispose()
        {
            lock (sync) { if (!stopped) { stopped = true; wake.Set(); } }
            if (Thread.CurrentThread != worker) worker.Join();
        }
    }
}
