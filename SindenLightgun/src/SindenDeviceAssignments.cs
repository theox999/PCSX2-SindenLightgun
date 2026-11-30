using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Threading;

namespace SindenLightgun
{
    // Both player helpers share one atomic table for assignments and per-device aim offsets.
    internal static class SindenDeviceAssignments
    {
        private const string LegacyAimPrefix = "SindenAim-";

        private sealed class Saved
        {
            public Saved() {}
            public string Session {get;set;}
            public bool Initialized {get;set;}
            public string[] Slots {get;set;}=new string[2];
            public string[] Preferred {get;set;}=new string[2];
            public Dictionary<string, AimOffset> AimOffsets {get;set;}=new Dictionary<string, AimOffset>();
        }

        internal static SindenControlDevice Resolve(string settingsFile,string session,int player,IEnumerable<SindenControlDevice> devices)
        {
            if(player<0 || player>1)throw new ArgumentOutOfRangeException(nameof(player));
            return Update(settingsFile, state =>
            {
                var present=new List<SindenControlDevice>();
                foreach(var device in devices)
                {
                    if(string.IsNullOrWhiteSpace(device.Id) || string.IsNullOrWhiteSpace(device.Port))continue;
                    if(present.Exists(d=>Same(d.Id,device.Id)))throw new InvalidDataException("Duplicate Sinden Lightgun identity.");
                    present.Add(device);
                }
                present.Sort((a,b)=>StringComparer.OrdinalIgnoreCase.Compare(a.Id,b.Id));
                if(state.Preferred==null || state.Preferred.Length!=2)state.Preferred=new string[2];
                if(state.Session!=session || state.Slots==null || state.Slots.Length!=2 || Same(state.Slots[0],state.Slots[1]))
                {state.Session=session;state.Slots=new string[2];state.Initialized=false;}
                if(!state.Initialized && present.Count>0)
                {
                    // A lone device starts as player one. With two present, retain
                    // the previous roles even when COM numbers/enumeration order change.
                    if(present.Count==1)state.Slots[0]=present[0].Id;
                    else for(int i=0;i<2;i++)
                        if(present.Exists(d=>Same(d.Id,state.Preferred[i])) && !Contains(state.Slots,state.Preferred[i]))
                            state.Slots[i]=state.Preferred[i];
                    state.Initialized=true;
                }
                // Reserve disconnected slots for this session so player two cannot become player one.
                foreach(var device in present)
                {
                    if(Contains(state.Slots,device.Id))continue;
                    int empty=Array.FindIndex(state.Slots,string.IsNullOrEmpty);
                    if(empty>=0)state.Slots[empty]=device.Id;
                }
                if(state.Initialized)state.Preferred=(string[])state.Slots.Clone();
                return present.Find(d=>Same(d.Id,state.Slots[player]));
            });
        }

        internal static AimOffset LoadAimOffset(string settingsFile, string deviceId)
        {
            string key = Key(deviceId);
            return Update(settingsFile, state => state.AimOffsets.TryGetValue(key, out AimOffset offset) &&
                offset != null && offset.IsValid ? offset : null, importLegacyAim: true);
        }

        internal static void SaveAimOffset(string settingsFile, string deviceId, AimOffset offset)
        {
            if (offset == null || !offset.IsValid) throw new ArgumentOutOfRangeException(nameof(offset));
            string key = Key(deviceId);
            Update(settingsFile, state => state.AimOffsets[key] = offset);
        }

        private static T Update<T>(string settingsFile, Func<Saved, T> operation, bool importLegacyAim = false)
        {
            if (string.IsNullOrEmpty(settingsFile)) throw new InvalidDataException("PCSX2 settings path is missing.");
            string directory = Path.GetDirectoryName(Path.GetFullPath(settingsFile));
            string file = Path.Combine(directory, "SindenDevices.json");
            using var mutex = new Mutex(false, "Local\\LightgunBridge.DeviceAssignments." + Key(file));
            bool held = false;
            try
            {
                try { held = mutex.WaitOne(3000); }
                catch (AbandonedMutexException) { held = true; }
                if (!held) throw new IOException("Sinden Lightgun device assignment is busy.");

                string original = File.Exists(file) ? File.ReadAllText(file) : null;
                Saved state;
                try { state = original == null ? new Saved() : JsonSerializer.Deserialize<Saved>(original) ?? new Saved(); }
                catch (JsonException) { state = new Saved(); }
                state.AimOffsets ??= new Dictionary<string, AimOffset>();
                List<string> migrated = importLegacyAim ? ImportLegacyAim(directory, state.AimOffsets) : null;
                T result = operation(state);
                string updated = JsonSerializer.Serialize(state);
                if (updated != original) WriteState(file, updated);

                // Remove an old file only after the shared table contains the same offset.
                if (migrated != null)
                    foreach (string oldFile in migrated)
                        try { File.Delete(oldFile); }
                        catch (Exception error) when (error is IOException || error is UnauthorizedAccessException)
                        { LocalDiagnostics.Write("aim-registration", error.Message); }
                return result;
            }
            finally { if (held) mutex.ReleaseMutex(); }
        }

        private static List<string> ImportLegacyAim(string directory, Dictionary<string, AimOffset> offsets)
        {
            var migrated = new List<string>();
            if (!Directory.Exists(directory)) return migrated;
            foreach (string file in Directory.EnumerateFiles(directory, LegacyAimPrefix + "*.json"))
            {
                string name = Path.GetFileNameWithoutExtension(file);
                if (!name.StartsWith(LegacyAimPrefix, StringComparison.OrdinalIgnoreCase)) continue;
                string key = name[LegacyAimPrefix.Length..].ToUpperInvariant();
                if (key.Length != 64 || !key.All(Uri.IsHexDigit)) continue;
                try
                {
                    AimOffset legacy;
                    using (FileStream input = File.OpenRead(file))
                    {
                        if (input.Length > 256) continue;
                        legacy = JsonSerializer.Deserialize<AimOffset>(input);
                    }
                    if (legacy == null || !legacy.IsValid) continue;
                    if (!offsets.TryGetValue(key, out AimOffset current) || current == null || !current.IsValid)
                        offsets[key] = current = legacy;
                    if (current == legacy) migrated.Add(file);
                }
                catch (Exception error) when (error is IOException || error is UnauthorizedAccessException || error is JsonException)
                { LocalDiagnostics.Write("aim-registration", error.Message); }
            }
            return migrated;
        }

        private static void WriteState(string file, string contents)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(file));
            string temporary = file + "." + Guid.NewGuid().ToString("N") + ".tmp";
            try
            {
                File.WriteAllText(temporary, contents);
                File.Move(temporary, file, true);
            }
            finally { if (File.Exists(temporary)) File.Delete(temporary); }
        }

        private static string Key(string value) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(value.ToUpperInvariant())));
        private static bool Same(string a,string b)=>!string.IsNullOrEmpty(a) && string.Equals(a,b,StringComparison.OrdinalIgnoreCase);
        private static bool Contains(string[] slots,string id)=>Array.Exists(slots,s=>Same(s, id));
    }
}
