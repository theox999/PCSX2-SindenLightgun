using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Management;
using System.Runtime.InteropServices;
using System.Text;
using Microsoft.Win32;
using Microsoft.Win32.SafeHandles;

namespace SindenLightgun
{
    internal sealed class CameraFailure : Exception
    {
        internal readonly int NativeCode;
        internal bool Retryable { get { return NativeCode == unchecked((int)0x80070005) || NativeCode == unchecked((int)0x800705b4) ||
            NativeCode == unchecked((int)0x80070490) || NativeCode == unchecked((int)0x8007048f) || NativeCode == unchecked((int)0x8007001f); } }
        internal bool PermissionDenied { get { return NativeCode == unchecked((int)0x80070005); } }
        internal CameraFailure(int code) : base("Camera connection failed (0x" + code.ToString("X8") + ")")
        { NativeCode = code; HResult = code; }
    }

    internal interface ICameraCapture : IDisposable
    {
        int Width { get; }
        int Height { get; }
        void Read(byte[] pixels, out long timestamp);
        void Cancel();
        bool SetExposure(int value);
    }
    // Use the monotonic PC arrival timestamp, not the sensor's exposure timestamp.
    internal interface ICameraFrameClock
    {
        long FrameReceivedTicks { get; }
    }
    [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
    internal struct CameraDevice
    {
        [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 256)]
        public string Name;
        [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 1024)]
        public string Path;

        public bool IsSinden
        {
            get
            {
                return Name != null && Name.StartsWith("SindenCam", StringComparison.OrdinalIgnoreCase) &&
                    Path != null && (Path.IndexOf("vid_16d0&pid_1096", StringComparison.OrdinalIgnoreCase) >= 0 ||
                    Path.IndexOf("vid_16d0&pid_1097", StringComparison.OrdinalIgnoreCase) >= 0);
            }
        }

        public override string ToString() { return Name; }
    }

    internal static class CameraNative
    {
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern int LB_CameraEnumerate([Out] CameraDevice[] items, int capacity, out int count);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl, CharSet = CharSet.Unicode)]
        internal static extern int LB_CameraOpen(string path, out IntPtr handle, out int width, out int height, out double fps);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern int LB_CameraRead(IntPtr handle, [Out] byte[] pixels, int capacity, out long timestamp);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern int LB_CameraReadTimed(IntPtr handle, [Out] byte[] pixels, int capacity, out long timestamp, out long receivedTicks);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern int LB_CameraCancel(IntPtr handle);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern int LB_CameraGetExposure(IntPtr handle, out int value, out int flags);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern int LB_CameraSetExposure(IntPtr handle, int value);
        [DllImport("LightgunBridge.Native.dll", CallingConvention = CallingConvention.Cdecl)]
        internal static extern void LB_CameraClose(IntPtr handle);

        internal static void Check(int result)
        {
            if (result >= 0) return;
            throw new CameraFailure(result);
        }
    }

    internal sealed class SindenControlDevice
    {
        internal string Port;
        internal string Id;
    }

    internal static class SindenDevices
    {
        internal static List<CameraDevice> Cameras()
        {
            CameraDevice[] buffer = new CameraDevice[32];
            int count;
            CameraNative.Check(CameraNative.LB_CameraEnumerate(buffer, buffer.Length, out count));
            List<CameraDevice> devices = new List<CameraDevice>();
            for (int i = 0; i < count; i++)
                if (buffer[i].IsSinden) devices.Add(buffer[i]);
            return devices;
        }

        internal static List<string> SerialPorts()
        {
            var ports=new List<string>();
            foreach(var device in ControlDevices())ports.Add(device.Port);
            return ports;
        }

        internal static List<SindenControlDevice> ControlDevices()
        {
            try { return PresentControlDevices(); }
            catch (Win32Exception) { return ControlDevicesFromWmi(); }
        }

        [StructLayout(LayoutKind.Sequential)]
        private struct DeviceInfo
        {
            internal uint Size;
            internal Guid Class;
            internal uint Instance;
            internal UIntPtr Reserved;
        }
        [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr SetupDiGetClassDevs(ref Guid deviceClass, string enumerator, IntPtr parent, uint flags);
        [DllImport("setupapi.dll", SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool SetupDiEnumDeviceInfo(IntPtr devices, uint index, ref DeviceInfo info);
        [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool SetupDiGetDeviceRegistryProperty(IntPtr devices, ref DeviceInfo info, uint property,
            out uint type, byte[] value, uint size, out uint required);
        [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool SetupDiGetDeviceInstanceId(IntPtr devices, ref DeviceInfo info,
            StringBuilder value, uint size, out uint required);
        [DllImport("setupapi.dll", SetLastError = true)]
        private static extern IntPtr SetupDiOpenDevRegKey(IntPtr devices, ref DeviceInfo info, uint scope, uint profile, uint type, uint access);
        [DllImport("setupapi.dll")]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool SetupDiDestroyDeviceInfoList(IntPtr devices);

        [DllImport("cfgmgr32.dll", CharSet = CharSet.Unicode, ExactSpelling = true)]
        private static extern uint CM_Locate_DevNodeW(out uint node, string id, uint flags);
        [DllImport("cfgmgr32.dll")]
        private static extern uint CM_Get_Parent(out uint parent, uint node, uint flags);
        [DllImport("cfgmgr32.dll", CharSet = CharSet.Unicode, ExactSpelling = true)]
        private static extern uint CM_Get_Device_IDW(uint node, StringBuilder id, uint size, uint flags);
        [DllImport("cfgmgr32.dll", ExactSpelling = true)]
        private static extern uint CM_Get_DevNode_Registry_PropertyW(uint node, uint property, out uint type,
            out uint value, ref uint size, uint flags);

        internal static string AimDeviceId(string interfaceId)
        {
            const uint capabilitiesProperty = 0x10;
            const uint uniqueIdCapability = 0x10;
            uint size = sizeof(uint);
            if (CM_Locate_DevNodeW(out uint node, interfaceId, 0) != 0 || CM_Get_Parent(out uint parent, node, 0) != 0 ||
                CM_Get_DevNode_Registry_PropertyW(parent, capabilitiesProperty, out _, out uint capabilities, ref size, 0) != 0 ||
                (capabilities & uniqueIdCapability) == 0)
                return interfaceId;

            // The composite USB device owns the serial; the COM interface may include the hub location.
            var id = new StringBuilder(1024);
            if (CM_Get_Device_IDW(parent, id, (uint)id.Capacity, 0) != 0) return interfaceId;
            string parentId = id.ToString();
            return parentId.StartsWith("USB\\", StringComparison.OrdinalIgnoreCase) && SindenHardware.IsSerialId(parentId)
                ? parentId : interfaceId;
        }

        // Enumerate connected COM devices with SetupAPI instead of scanning all WMI devices.
        private static List<SindenControlDevice> PresentControlDevices()
        {
            Guid portsClass = new Guid("4D36E978-E325-11CE-BFC1-08002BE10318");
            IntPtr devices = SetupDiGetClassDevs(ref portsClass, null, IntPtr.Zero, 2);
            if (devices == new IntPtr(-1)) throw new Win32Exception(Marshal.GetLastWin32Error());
            try
            {
                var ports = new List<SindenControlDevice>();
                byte[] ids = new byte[4096];
                for (uint index = 0; ; index++)
                {
                    DeviceInfo info = new DeviceInfo { Size = (uint)Marshal.SizeOf(typeof(DeviceInfo)) };
                    if (!SetupDiEnumDeviceInfo(devices, index, ref info))
                    {
                        int error = Marshal.GetLastWin32Error();
                        if (error == 259) break;
                        throw new Win32Exception(error);
                    }
                    uint type, required;
                    if (!SetupDiGetDeviceRegistryProperty(devices, ref info, 1, out type, ids, (uint)ids.Length, out required)) continue;
                    if (!SindenHardware.IsSerialId(Encoding.Unicode.GetString(ids, 0, (int)Math.Min(required, (uint)ids.Length)))) continue;
                    var identity=new StringBuilder(1024);
                    if(!SetupDiGetDeviceInstanceId(devices,ref info,identity,(uint)identity.Capacity,out required))
                        throw new Win32Exception(Marshal.GetLastWin32Error());
                    IntPtr handle = SetupDiOpenDevRegKey(devices, ref info, 1, 0, 1, 0x20019);
                    if (handle == new IntPtr(-1)) throw new Win32Exception(Marshal.GetLastWin32Error());
                    using (SafeRegistryHandle safe = new SafeRegistryHandle(handle, true))
                    using (RegistryKey key = RegistryKey.FromHandle(safe))
                    {
                        string port = key.GetValue("PortName") as string;
                        if (port != null && port.StartsWith("COM", StringComparison.Ordinal) && !ports.Exists(d=>d.Port==port))
                            ports.Add(new SindenControlDevice{Port=port,Id=identity.ToString()});
                    }
                }
                return ports;
            }
            finally { SetupDiDestroyDeviceInfoList(devices); }
        }

        private static List<SindenControlDevice> ControlDevicesFromWmi()
        {
            var ports = new List<SindenControlDevice>();
            using (ManagementObjectSearcher search = new ManagementObjectSearcher(
                "SELECT DeviceID, PNPDeviceID FROM Win32_SerialPort"))
            using (ManagementObjectCollection results = search.Get())
            {
                foreach (ManagementObject device in results)
                using (device)
                {
                    string id = Convert.ToString(device["PNPDeviceID"]);
                    string port = Convert.ToString(device["DeviceID"]);
                    if (SindenHardware.IsSerialId(id) && port.StartsWith("COM", StringComparison.Ordinal))
                        ports.Add(new SindenControlDevice{Port=port,Id=id});
                }
            }
            return ports;
        }
    }

    internal sealed class CameraCapture : ICameraCapture, ICameraFrameClock
    {
        private IntPtr handle;
        private readonly object sync = new object();
        public int Width { get; private set; }
        public int Height { get; private set; }
        internal double NominalFps { get; private set; }
        public long FrameReceivedTicks { get; private set; }

        internal CameraCapture(CameraDevice device)
        {
            if (!device.IsSinden) throw new ArgumentException("Select a Sinden Lightgun camera.");
            int width, height;
            double rate;
            CameraNative.Check(CameraNative.LB_CameraOpen(device.Path, out handle, out width, out height, out rate));
            Width = width;
            Height = height;
            NominalFps = rate;
            if (width <= 0 || height <= 0 || width > 1280 || height > 720)
            {
                Dispose();
                throw new InvalidOperationException("Unsupported camera frame size.");
            }
        }

        // Open, Read, and Dispose share one capture thread; only Cancel may run on another thread.
        public void Read(byte[] pixels, out long timestamp)
        {
            if (handle == IntPtr.Zero) throw new ObjectDisposedException("CameraCapture");
            long receivedTicks;
            CameraNative.Check(CameraNative.LB_CameraReadTimed(handle, pixels, pixels.Length, out timestamp, out receivedTicks));
            FrameReceivedTicks = receivedTicks;
        }

        public void Cancel()
        {
            // Do not block cancellation while disposal owns the resource.
            if (!System.Threading.Monitor.TryEnter(sync)) return;
            try { if (handle != IntPtr.Zero) CameraNative.LB_CameraCancel(handle); }
            finally { System.Threading.Monitor.Exit(sync); }
        }

        public bool SetExposure(int value)
        {
            return CameraNative.LB_CameraSetExposure(handle, value) >= 0;
        }

        internal string Exposure()
        {
            int value, flags;
            int hr = CameraNative.LB_CameraGetExposure(handle, out value, out flags);
            return hr >= 0 ? value + " / " + ((flags & 1) != 0 ? "Automatic" : "Manual") : "Unavailable: 0x" + hr.ToString("X8");
        }

        public void Dispose()
        {
            lock (sync)
            {
                if (handle == IntPtr.Zero) return;
                CameraNative.LB_CameraClose(handle);
                handle = IntPtr.Zero;
            }
        }
    }
}
