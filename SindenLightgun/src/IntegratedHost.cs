using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Text;
using System.Text.Json;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace SindenLightgun
{
    // PCSX2 owns this process through redirected stdio. Camera and
    // input timing remain in CameraSession/GameInputBridge, independent of UI polling.
    internal sealed class IntegratedHost : Form
    {
        private readonly uint parentId;
        private readonly uint player;
        private readonly string assignmentSession;
        private readonly CameraSession camera=new CameraSession();
        private readonly GunInput input=new GunInput();
        private readonly Timer timer=new Timer {Interval=100};
        private readonly ConcurrentQueue<JsonElement> commands=new ConcurrentQueue<JsonElement>();
        private readonly StreamWriter output;
        private readonly object buttonSync=new object();
        private uint lastButtons,pressedButtons;
        private int statusSequence;
        private SindenRawInput raw;
        private CameraDevice selectedCamera;
        private bool configured,needsConnect=true;
        private HardwareReport hardware;
        private GameInputBridge bridge;
        private ButtonBindings bindings=ButtonBindings.Defaults();
        private AimProfile profile;
        private bool scanning,started,stopping,allowClose,checking,enabled,settingsActive;
        private long retryAt;
        private string error,settingsFile;
        private Screen monitor=Screen.PrimaryScreen;
        private BorderForm cameraForm;

        internal IntegratedHost(uint parent,uint player=0)
        {
            parentId=parent;
            this.player=player;
            using(var process=Process.GetProcessById((int)parent))
                assignmentSession=parent.ToString(System.Globalization.CultureInfo.InvariantCulture)+"."+process.StartTime.ToUniversalTime().Ticks;
            Environment.SetEnvironmentVariable("LIGHTGUNBRIDGE_PLAYER",(player+1).ToString(System.Globalization.CultureInfo.InvariantCulture));
            output=new StreamWriter(Console.OpenStandardOutput(),new UTF8Encoding(false)){AutoFlush=true};
            ShowInTaskbar=false;FormBorderStyle=FormBorderStyle.None;
            timer.Tick+=Tick;
            FormClosing+=Shutdown;
            input.Changed+=()=>{lock(buttonSync){uint word=ButtonBindings.Word(input.Latest);pressedButtons|=word&~lastButtons;lastButtons=word;}};
        }
        protected override void SetVisibleCore(bool value)
        {if(!IsHandleCreated)CreateHandle();base.SetVisibleCore(false);}
        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            raw=new SindenRawInput(Handle,(button,down)=>{if(hardware!=null && hardware.Ports.Count==1)input.RawTrigger(button,down);});
            timer.Start();
            _=Task.Run(()=>{
                try
                {
                    string line;
                    while((line=Console.In.ReadLine())!=null)
                    {if(line.Length>16384)continue;try{using(var document=JsonDocument.Parse(line))commands.Enqueue(document.RootElement.Clone());}catch(JsonException){}}
                }
                catch(IOException){}
                if(!IsDisposed && IsHandleCreated)try{BeginInvoke((Action)Close);}catch(InvalidOperationException){}
            });
        }
        protected override void WndProc(ref Message m){raw?.Process(m);base.WndProc(ref m);}

        private async void Tick(object sender,EventArgs e)
        {
            if(stopping)return;
            try{using(var parent=Process.GetProcessById((int)parentId))if(parent.HasExited){Close();return;}}
            catch(ArgumentException){Close();return;}
            while(commands.TryDequeue(out JsonElement command))
            {
                try
                {
                    string name=command.GetProperty("command").GetString();
                    if(name=="stop"){Close();return;}
                    if(name=="configure")Configure(command);
                    if(name=="camera" && !checking && input.ControlReady && started)_=CheckCamera();
                    if(name=="reconnect" && !checking){needsConnect=true;retryAt=0;}
                }
                catch(Exception failure){error=failure.Message;LocalDiagnostics.Write("pcsx2-host",error);}
            }
            if(configured && !checking && !scanning && (needsConnect || !input.ControlReady) && Stopwatch.GetTimestamp()>=retryAt)await Connect();
            if(stopping)return;
            if(!needsConnect && enabled && input.ControlReady && started && bridge==null && profile!=null)
            {
                try{bridge=new GameInputBridge(input,0,camera,profile,BridgePublisher.MappingName(parentId,player));bridge.SetBindings(bindings);bridge.SetInputSuspended(settingsActive);bridge.Attach(parentId);error=null;}
                catch(Exception failure){error=failure.Message;}
            }
            GunButtons state=input.Latest;
            uint pressed;lock(buttonSync){pressed=pressedButtons;pressedButtons=0;}
            CameraSnapshot frame=camera.Snapshot(false);
            try
            {
                output.WriteLine(JsonSerializer.Serialize(new{
                    type="status",sequence=++statusSequence,connected=input.ControlReady,preparing=scanning || hardware!=null && !input.ControlReady,
                    cameraReady=input.ControlReady && started && frame.Generation>0 && !frame.Reconnecting,
                    rawButtons=ButtonBindings.Word(state),pressedButtons=pressed,trigger=state!=null && state.Trigger,
                    checking,tracking=frame.Border!=null,frames=frame.Generation,
                    message=error ?? (input.ControlReady?frame.Error:input.Status),player,enabled
                }));
            }
            catch(IOException){Close();}
        }

        private async Task Connect()
        {
            scanning=true;
            try
            {
                if(bridge!=null){bridge.Dispose();bridge=null;}
                if(profile!=null)await profile.PendingSave;
                if(stopping)return;
                bool[] stopped=await Task.Run(()=>new[]{camera.Stop(),input.Stop()});
                if(stopping)return;
                started=false;
                if(!stopped[0] || !stopped[1]){error="Waiting for the connection to close.";return;}
                needsConnect=false;
                hardware=await Task.Run(()=>SindenHardware.Inspect());
                if(stopping)return;
                hardware.Cameras.Sort((a,b)=>StringComparer.OrdinalIgnoreCase.Compare(a.Name,b.Name));
                var control=await Task.Run(()=>SindenDeviceAssignments.Resolve(settingsFile,assignmentSession,(int)player,hardware.ControlDevices));
                if(control==null || hardware.Cameras.Count==0){hardware=null;error=null;return;}
                selectedCamera=hardware.Cameras[0];
                if(hardware.Ports.Count>1 || hardware.Cameras.Count>1)
                {
                    // Match the control port to its stored camera identity, not enumeration order.
                    string stored=await Task.Run(()=>{using(var query=new SindenQuery(control.Port))return Encoding.ASCII.GetString(query.Read(102,15)).Trim('\0',' ');});
                    if(stopping)return;
                    var matches=hardware.Cameras.FindAll(c=>string.Equals(c.Name,stored,StringComparison.OrdinalIgnoreCase));
                    if(matches.Count!=1)throw new InvalidDataException("Could not identify the camera paired with the selected Sinden Lightgun.");
                    selectedCamera=matches[0];
                }
                profile=await Task.Run(()=>new AimProfile(selectedCamera.Name,640,480,SindenDevices.AimDeviceId(control.Id),settingsFile));
                if(stopping)return;
                input.Start(control.Port);
                camera.Start(selectedCamera);started=true;
                error=null;
            }
            catch(Exception failure){error=failure.Message;LocalDiagnostics.Write("pcsx2-host",error);}
            finally{scanning=false;retryAt=Stopwatch.GetTimestamp()+3*Stopwatch.Frequency;}
        }

        private void Configure(JsonElement command)
        {
            if(command.TryGetProperty("language",out JsonElement language))UiText.SetLanguage(language.GetString());
            configured=true;
            if(command.TryGetProperty("viewport",out JsonElement surface))PointerHeartbeat.SetGameViewport(new IntPtr(surface.GetInt64()));
            bindings=ButtonBindings.FromConfiguration(command);
            enabled=command.GetProperty("enabled").GetBoolean();
            settingsActive=command.TryGetProperty("settingsActive",out JsonElement active) && active.GetBoolean();
            if(command.TryGetProperty("settingsFile",out JsonElement file))settingsFile=file.GetString();
            Screen previousMonitor=monitor;
            if(command.TryGetProperty("monitor",out JsonElement device))
                foreach(Screen screen in Screen.AllScreens)if(screen.DeviceName==device.GetString())monitor=screen;
            if(started && (previousMonitor.DeviceName!=monitor.DeviceName || previousMonitor.Bounds.Size!=monitor.Bounds.Size))
            {if(bridge!=null){bridge.Dispose();bridge=null;}}
            if(bridge!=null)
            {
                if(!enabled){bridge.Dispose();bridge=null;}
                else{bridge.SetBindings(bindings);bridge.SetInputSuspended(settingsActive);}
            }
            error=null;
        }

        private async Task CheckCamera()
        {
            checking=true;
            try
            {
                if(bridge!=null)bridge.SetInputSuspended(true);
                var display=GameDisplay.Preview(monitor.Bounds.Size,settingsFile,bridge==null?null:bridge.ReadDisplay());
                using(var form=new BorderForm(camera,input,monitor.Bounds,profile,display))
                {cameraForm=form;form.ShowDialog();}
            }
            catch(Exception failure){error=failure.Message;}
            finally{cameraForm=null;checking=false;if(bridge!=null)bridge.SetInputSuspended(settingsActive);}
            await Task.CompletedTask;
        }

        private async void Shutdown(object sender,FormClosingEventArgs e)
        {
            if(allowClose)return;
            e.Cancel=true;if(stopping)return;stopping=true;timer.Stop();
            if(cameraForm!=null)cameraForm.Close();
            if(bridge!=null){bridge.Dispose();bridge=null;}
            try{await Task.WhenAll(Task.Run(()=>camera.Stop()),Task.Run(()=>input.Stop()),profile?.PendingSave ?? Task.CompletedTask);}
            catch(Exception failure){LocalDiagnostics.Write("pcsx2-host",failure.Message);}
            allowClose=true;output.Dispose();Close();
        }
    }
}
