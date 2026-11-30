using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;
using System.Windows.Forms;

namespace SindenLightgun
{
    // Accept only OS input from the Sinden device itself; ordinary mouse clicks are not trigger events.
    internal sealed class SindenRawInput
    {
        [StructLayout(LayoutKind.Sequential)]
        private struct Registration { internal ushort Page, Usage; internal uint Flags; internal IntPtr Window; }
        [StructLayout(LayoutKind.Sequential)]
        private struct Header { internal uint Type, Size; internal IntPtr Device, WParam; }
        [DllImport("user32.dll", SetLastError = true)]
        [return: MarshalAs(UnmanagedType.Bool)]
        private static extern bool RegisterRawInputDevices(Registration[] devices, uint count, uint size);
        [DllImport("user32.dll", SetLastError = true)]
        private static extern uint GetRawInputData(IntPtr input, uint command, IntPtr data, ref uint size, uint headerSize);
        [DllImport("user32.dll", EntryPoint = "GetRawInputDeviceInfoW", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern uint GetRawInputDeviceInfo(IntPtr device, uint command, StringBuilder name, ref uint size);
        private readonly Dictionary<IntPtr, bool> devices = new Dictionary<IntPtr, bool>();
        private readonly Action<int, bool> button;

        internal SindenRawInput(IntPtr window, Action<int, bool> button)
        {
            this.button = button;
            Registration[] registration = { new Registration { Page = 1, Usage = 2, Flags = 0x100 | 0x2000, Window = window } };
            if (!RegisterRawInputDevices(registration, 1, (uint)Marshal.SizeOf(typeof(Registration))))
                throw new InvalidOperationException("Could not register Sinden Lightgun HID input: " + Marshal.GetLastWin32Error());
        }

        internal void Process(Message message)
        {
            if (message.Msg == 0xfe) { devices.Remove(message.LParam); return; }
            if (message.Msg != 0xff) return;
            uint size = 0, headerSize = (uint)Marshal.SizeOf(typeof(Header));
            if (GetRawInputData(message.LParam, 0x10000003, IntPtr.Zero, ref size, headerSize) == uint.MaxValue || size < headerSize + 24 || size > 65536) return;
            IntPtr data = Marshal.AllocHGlobal((int)size);
            try
            {
                if (GetRawInputData(message.LParam, 0x10000003, data, ref size, headerSize) != size) return;
                Header header = (Header)Marshal.PtrToStructure(data, typeof(Header));
                if (header.Type != 0 || !IsGun(header.Device)) return;
                ushort flags = (ushort)Marshal.ReadInt16(data, (int)headerSize + 4);
                // Default firmware may emit left/right mouse buttons for on-screen/off-screen trigger pulls.
                if ((flags & 1) != 0) button(1, true);
                if ((flags & 2) != 0) button(1, false);
                if ((flags & 4) != 0) button(2, true);
                if ((flags & 8) != 0) button(2, false);
            }
            finally { Marshal.FreeHGlobal(data); }
        }

        private bool IsGun(IntPtr device)
        {
            bool matches;
            if (devices.TryGetValue(device, out matches)) return matches;
            uint size = 0;
            if (GetRawInputDeviceInfo(device, 0x20000007, null, ref size) == uint.MaxValue || size == 0 || size > 4096) return false;
            StringBuilder name = new StringBuilder((int)size + 1);
            if (GetRawInputDeviceInfo(device, 0x20000007, name, ref size) == uint.MaxValue) return false;
            matches = SindenHardware.IsSerialId(name.ToString());
            devices[device] = matches;
            return matches;
        }
    }
}
