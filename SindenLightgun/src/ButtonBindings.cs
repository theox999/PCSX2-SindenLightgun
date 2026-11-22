using System;
using System.Diagnostics;
using System.IO;
using System.Text.Json;

namespace SindenLightgun
{
    // Shared action bits used by the native input protocol.
    internal static class Ps2Buttons
    {
        internal const uint Select = 1u << 16, L3 = 1u << 17, R3 = 1u << 18, Start = 1u << 19;
        internal const uint Up = 1u << 20, Right = 1u << 21, Down = 1u << 22, Left = 1u << 23;
        internal const uint L2 = 1u << 24, R2 = 1u << 25, L1 = 1u << 26, R1 = 1u << 27;
        internal const uint Triangle = 1u << 28, Circle = 1u << 29, Cross = 1u << 30, Square = 1u << 31;
    }

    internal static class ButtonActions
    {
        internal const uint Fire = 1;
        internal const uint HyperBlasterStart = 2, HyperBlasterSpecial = 4;
        internal const uint CaptureLeft = 8, CaptureRight = 16, CaptureDown = 32;
        internal static bool Assignable(uint value)
        { return value == 0 || value == Fire || value == HyperBlasterStart || value == HyperBlasterSpecial ||
                value == CaptureLeft || value == CaptureRight || value == CaptureDown; }
    }

    internal sealed class ButtonBinding
    {
        internal uint Mask;
        internal uint Action;
    }

    internal sealed class ButtonBindings
    {
        internal const int TriggerIndex = 9, Count = 10;
        internal static readonly uint[] PhysicalMasks = { 4, 16, 8, 32, 2, 0x100, 0x800, 0x200, 0x400, 1 };
        internal ButtonBinding[] Slots;
        internal int Emulation = 0;
        internal static ButtonBindings Defaults(int emulation = 0)
        {
            uint[] actions = emulation == 1 ? new[] { Ps2Buttons.Start, Ps2Buttons.Cross, Ps2Buttons.Select,
                Ps2Buttons.Circle, Ps2Buttons.Triangle, Ps2Buttons.Up, Ps2Buttons.Right, Ps2Buttons.Down, Ps2Buttons.Left, ButtonActions.Fire } :
                new[] { ButtonActions.HyperBlasterStart, ButtonActions.HyperBlasterSpecial, 0u, 0u, 0u,
                    0u, ButtonActions.CaptureRight, ButtonActions.CaptureDown, ButtonActions.CaptureLeft, ButtonActions.Fire };
            var profile = new ButtonBindings { Emulation = emulation, Slots = new ButtonBinding[Count] };
            for (int i = 0; i < Count; i++) profile.Slots[i] = new ButtonBinding { Mask = PhysicalMasks[i], Action = actions[i] };
            return profile;
        }

        internal static ButtonBindings FromConfiguration(JsonElement command)
        {
            var actions = command.GetProperty("bindings");
            var masks = command.GetProperty("masks");
            int count = actions.GetArrayLength();
            // Keep the former D-pad defaults for five-slot configurations and
            // the former Fire trigger for both five- and nine-slot configurations.
            if ((count != 5 && count != TriggerIndex && count != Count) || masks.GetArrayLength() != count)
                throw new InvalidDataException("The button binding count does not match.");
            var profile = Defaults(command.GetProperty("mode").GetString() == "GunCon2" ? 1 : 0);
            for (int i = 0; i < count; i++) profile.Slots[i] = new ButtonBinding { Mask = masks[i].GetUInt32(), Action = actions[i].GetUInt32() };
            profile.Validate();
            return profile;
        }

        internal static uint Word(GunButtons state)
        { return HasButtonWord(state) ? (uint)(state.First | state.Second << 8) : 0; }
        internal static bool HasButtonWord(GunButtons state) => state!=null && state.Source=="serial";
        internal static bool SingleBit(uint value) { return value != 0 && (value & (value - 1)) == 0; }

        internal void Validate()
        {
            if (Slots == null || Slots.Length != Count) throw new InvalidDataException("Configure the trigger, four side buttons, slide and four D-pad directions.");
            uint used = 0;
            for (int index = 0; index < Count; index++)
            {
                ButtonBinding binding = Slots[index];
                if (binding == null || (binding.Mask != 0 && (!SingleBit(binding.Mask) || binding.Mask > 0x8000)) ||
                    (index == TriggerIndex ? binding.Mask != 1 : (binding.Mask & 1) != 0))
                    throw new InvalidDataException("Invalid button binding.");
                if ((binding.Mask & used) != 0) throw new InvalidDataException("The same input cannot be assigned to multiple buttons.");
                if (!(Emulation == 1 ? IntegratedButton(binding.Action) : Emulation == 0 && ButtonActions.Assignable(binding.Action)))
                    throw new InvalidDataException("This assignment is not supported by the selected device.");
                used |= binding.Mask;
            }
        }

        internal static bool IntegratedButton(uint action)
            => action == 0 || action == ButtonActions.Fire || action == Ps2Buttons.Cross || action == Ps2Buttons.Circle || action == Ps2Buttons.Triangle ||
                action == Ps2Buttons.Start || action == Ps2Buttons.Select || action == Ps2Buttons.L3 || action == Ps2Buttons.R3 ||
                action == Ps2Buttons.Up || action == Ps2Buttons.Right || action == Ps2Buttons.Down || action == Ps2Buttons.Left;

    }

    internal sealed class ButtonBindingState
    {
        private static readonly long TapWindow = Stopwatch.Frequency * 150 / 1000;
        private static readonly long TriggerHold = Stopwatch.Frequency * 40 / 1000;
        private static readonly long ButtonHold = Stopwatch.Frequency * 80 / 1000;
        private ButtonBindings profile;
        private uint previous;
        private readonly long[] minimumUntil = new long[ButtonBindings.Count], pressedAt = new long[ButtonBindings.Count];
        private readonly bool[] pending = new bool[ButtonBindings.Count];
        private bool triggerWasDown, triggerPending;
        private long triggerPendingAt, triggerUntil;
        internal ButtonBindingState(ButtonBindings profile) { this.profile = Copy(profile); }
        private static ButtonBindings Copy(ButtonBindings source)
        {
            source.Validate();
            var copy = new ButtonBindings { Emulation = source.Emulation, Slots = new ButtonBinding[ButtonBindings.Count] };
            for (int i = 0; i < ButtonBindings.Count; i++) copy.Slots[i] = new ButtonBinding { Mask = source.Slots[i].Mask, Action = source.Slots[i].Action };
            return copy;
        }
        // Preserve queued taps when only the viewport, language,
        // or another non-binding setting changes. Snapshot actual assignments.
        internal void Configure(ButtonBindings next, GunButtons state)
        {
            next.Validate();
            bool same = profile.Emulation == next.Emulation;
            for (int i = 0; i < ButtonBindings.Count && same; i++)
                same = profile.Slots[i].Mask == next.Slots[i].Mask && profile.Slots[i].Action == next.Slots[i].Action;
            if (same) return;
            profile = Copy(next); Reset(state);
        }
        internal void Reset(GunButtons state)
        {
            triggerWasDown = state != null && state.Trigger;
            triggerPending = false; triggerPendingAt = triggerUntil = 0;
            ResetBindings(state);
        }
        private void ResetBindings(GunButtons state)
        {
            previous = ButtonBindings.Word(state);
            Array.Clear(minimumUntil, 0, minimumUntil.Length);
            Array.Clear(pending, 0, pending.Length);
            Array.Clear(pressedAt, 0, pressedAt.Length);
        }
        internal void Observe(GunButtons state)
        {
            if (state == null || state.Source == "disconnected") { Reset(state); return; }
            if (state.Trigger && !triggerWasDown) { triggerPending = true; triggerPendingAt = state.ReceivedTicks; }
            triggerWasDown = state.Trigger;
            if (!ButtonBindings.HasButtonWord(state)) { ResetBindings(state); return; }
            uint current = ButtonBindings.Word(state), rising = current & ~previous;
            previous = current;
            for (int index = 0; index < ButtonBindings.TriggerIndex; index++)
                if (profile.Slots[index].Mask != 0 && (rising & profile.Slots[index].Mask) != 0)
                { pressedAt[index] = state.ReceivedTicks; pending[index] = true; }
        }

        internal uint Read(GunButtons state, long now, bool active, out long fireTicks)
        {
            fireTicks = 0;
            if (!active) { Reset(state); return 0; }
            Observe(state);
            uint triggerAction = profile.Slots[ButtonBindings.TriggerIndex].Action;
            uint result = state != null && state.Trigger ? triggerAction : 0u;
            if (triggerPending)
            {
                if (now >= triggerPendingAt && now - triggerPendingAt <= TapWindow)
                {
                    triggerUntil = now + TriggerHold;
                    if (triggerAction == ButtonActions.Fire) fireTicks = triggerPendingAt;
                }
                triggerPending = false;
            }
            if (now < triggerUntil) result |= triggerAction;
            for (int index = 0; index < ButtonBindings.TriggerIndex; index++)
            {
                ButtonBinding binding = profile.Slots[index];
                // Publish every input immediately; retain short presses for 80 ms from publication.
                if (pending[index])
                {
                    long press = pressedAt[index];
                    if (now >= press && now - press <= TapWindow)
                    {
                        minimumUntil[index] = now + ButtonHold;
                        if (binding.Action == ButtonActions.Fire && (fireTicks == 0 || press < fireTicks)) fireTicks = press;
                    }
                    pending[index] = false;
                }
                if (binding.Mask != 0 && ((previous & binding.Mask) != 0 || now < minimumUntil[index])) result |= binding.Action;
            }
            return result;
        }
    }
}
