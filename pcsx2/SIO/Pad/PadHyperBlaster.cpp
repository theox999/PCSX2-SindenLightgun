// SPDX-License-Identifier: GPL-3.0+

#include "SIO/Pad/PadHyperBlaster.h"
#include "SIO/Pad/Pad.h"

#include "Host.h"
#include "Counters.h"
#include "VMManager.h"
#include "common/Console.h"

#include <algorithm>
#include <cmath>

static const InputBindingInfo s_bindings[] = {
	{"Trigger", TRANSLATE_NOOP("Pad", "Trigger"), nullptr, InputBindingInfo::Type::Button, 0, GenericInputBinding::R2},
	{"Start", TRANSLATE_NOOP("Pad", "Start"), nullptr, InputBindingInfo::Type::Button, 1, GenericInputBinding::Start},
	{"Back", TRANSLATE_NOOP("Pad", "Back"), nullptr, InputBindingInfo::Type::Button, 2, GenericInputBinding::Circle},
};

const Pad::ControllerInfo PadHyperBlaster::ControllerInfo = {Pad::ControllerType::HyperBlaster, "HyperBlaster",
	TRANSLATE_NOOP("Pad", "Hyper Blaster"), nullptr,
	s_bindings, {}, Pad::VibrationCapabilities::NoVibration};

PadHyperBlaster::PadHyperBlaster(u8 slot, size_t ticks)
	: PadBase(slot, ticks)
{
	currentMode = Pad::Mode::PS1_KONAMI_LIGHTGUN;
	Console.WriteLn("LightgunBridge: Hyper Blaster with IOP light detection selected.");
}

Pad::ControllerType PadHyperBlaster::GetType() const { return Pad::ControllerType::HyperBlaster; }
const Pad::ControllerInfo& PadHyperBlaster::GetInfo() const { return ControllerInfo; }

void PadHyperBlaster::Set(u32 index, float value)
{
	if (index >= 3 || !std::isfinite(value))
		return;
	value = std::clamp(value, 0.0f, 1.0f);
	rawInputs[index] = static_cast<u8>(value * 255.0f);
	protocol.SetButton(index, value > buttonDeadzone);
}

void PadHyperBlaster::SetRawPressureButton(u32 index, const std::tuple<bool, u8> value)
{
	Set(index, std::get<0>(value) ? 1.0f : 0.0f);
}

float PadHyperBlaster::GetEffectiveInput(u32 index) const { return GetRawInput(index) / 255.0f; }
u8 PadHyperBlaster::GetRawInput(u32 index) const { return index < 3 ? rawInputs[index] : 0; }
u32 PadHyperBlaster::GetButtons() const { return protocol.buttons; }

void PadHyperBlaster::SetButtonDeadzone(float deadzone)
{
	buttonDeadzone = std::isfinite(deadzone) ? std::clamp(deadzone, 0.0f, 1.0f) : 0.0f;
}

u8 PadHyperBlaster::SendCommandByte(u8 commandByte)
{
	const size_t index = commandBytesReceived++;
	if (index == 1)
	{
		Pad::LightgunBridgePacket packet;
		const bool connected = bridge.Read(unifiedSlot, packet);
		// Send only the three actual Hyper Blaster inputs.
		protocol.SetControllerButtons(connected ? packet.GunButtons() : 0);
		for (u32 button = 0; button < 3; button++)
			if (rawInputs[button] / 255.0f > buttonDeadzone) protocol.SetButton(button, true);
		if (Pad::HyperBlasterProtocol::SupportsCommand(commandByte))
		{
			const bool tracked = connected && (packet.flags & Pad::LightgunBridgePacket::TRACKED);
			const u64 now = GetTickCount64();
			const bool snapshot = (packet.buttons & 1) && packet.HasShotSnapshot(now);
			// Preserve trigger-time validity even if tracking changes before SIO receives the packet.
			shot.Observe(!(protocol.buttons & 0x8000), snapshot ? packet.HasShot(now) : tracked,
				snapshot ? packet.shotX : packet.x, snapshot ? packet.shotY : packet.y, g_FrameCount);
		}
	}
	return protocol.Exchange(index, commandByte);
}

bool PadHyperBlaster::SampleBeam(u32 scanline, u32& latch)
{
	// Use PAL conversion only for the verified European release, preserving Japanese behavior.
	const u32 crc = VMManager::GetDiscCRC();
	if (profileCrc != crc)
	{
		profileCrc = crc;
		europeanProfile = crc == 0x08a1c938 && VMManager::GetDiscSerial() == "SLES-50285";
		shotSyncProfile = europeanProfile || (crc == 0xd5e8f99a && VMManager::GetDiscSerial() == "SLPM-62097");
	}
	Pad::LightgunBridgePacket packet;
	const bool fresh = bridge.Read(unifiedSlot, packet);
	bool tracked = fresh && (packet.flags & Pad::LightgunBridgePacket::TRACKED);
	float x = packet.x, y = packet.y;
	if (shotSyncProfile) tracked = shot.Resolve(fresh, tracked, g_FrameCount, x, y);
	const bool pulse = beam.Step(scanline, protocol.lightpenEnabled && tracked, x, y, europeanProfile);
	latch = beam.latch;
	return pulse;
}

bool Pad::SampleLightgun(u8 port, u32 scanline, u32& latch)
{
	PadBase* pad = GetPad(port, 0);
	return pad && pad->GetType() == ControllerType::HyperBlaster &&
		static_cast<PadHyperBlaster*>(pad)->SampleBeam(scanline, latch);
}

bool PadHyperBlaster::Freeze(StateWrapper& sw)
{
	if (!PadBase::Freeze(sw) || !sw.DoMarker("HyperBlaster"))
		return false;
	sw.Do(&protocol.buttons);
	sw.Do(&protocol.latchedButtons);
	sw.Do(&protocol.polling);
	sw.Do(&protocol.lightpenEnabled);
	sw.Do(&rawInputs);
	sw.Do(&beam.lastLine);
	sw.Do(&beam.latch);
	sw.Do(&beam.emitted);
	sw.Do(&beam.latched);
	// Discard transient shot holds on state load while preserving the existing save-state format.
	if (sw.IsReading()) shot = {};
	return !sw.HasError();
}
