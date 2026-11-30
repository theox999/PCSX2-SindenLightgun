// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "SIO/Pad/PadBase.h"
#include "SIO/Pad/HyperBlasterProtocol.h"
#include "SIO/Pad/LightgunBridgeMapping.h"
#include "SIO/Pad/HyperBlasterBeam.h"

class PadHyperBlaster final : public PadBase
{
public:
	static const Pad::ControllerInfo ControllerInfo;
	PadHyperBlaster(u8 unifiedSlot, size_t ejectTicks);
	Pad::ControllerType GetType() const override;
	const Pad::ControllerInfo& GetInfo() const override;
	void Set(u32 index, float value) override;
	void SetRawPressureButton(u32 index, const std::tuple<bool, u8> value) override;
	float GetEffectiveInput(u32 index) const override;
	u8 GetRawInput(u32 index) const override;
	u32 GetButtons() const override;
	u8 SendCommandByte(u8 commandByte) override;
	bool SupportsCommand(u8 commandByte) const override { return Pad::HyperBlasterProtocol::SupportsCommand(commandByte); }
	bool Freeze(StateWrapper& sw) override;
	void SetButtonDeadzone(float deadzone) override;
	bool IsLightpenEnabled() const { return protocol.lightpenEnabled; }
	bool SampleBeam(u32 scanline, u32& latch);

	// Hyper Blaster has no analog axes, pressure-sensitive buttons, or vibration.
	void SetRawAnalogs(const std::tuple<u8, u8>, const std::tuple<u8, u8>) override {}
	void SetAxisScale(float, float) override {}
	float GetVibrationScale(u32) const override { return 0.0f; }
	void SetVibrationScale(u32, float) override {}
	float GetPressureModifier() const override { return 1.0f; }
	void SetPressureModifier(float) override {}
	void SetAnalogInvertL(bool, bool) override {}
	void SetAnalogInvertR(bool, bool) override {}
	std::tuple<u8, u8> GetRawLeftAnalog() const override { return {0x7f, 0x7f}; }
	std::tuple<u8, u8> GetRawRightAnalog() const override { return {0x7f, 0x7f}; }
	u8 GetPressure(u32) const override { return 0; }
	bool IsAnalogLightEnabled() const override { return false; }
	bool IsAnalogLocked() const override { return false; }

private:
	Pad::HyperBlasterProtocol protocol;
	Pad::LightgunBridgeMapping bridge;
	Pad::HyperBlasterBeam beam;
	Pad::HyperBlasterShot shot;
	u32 profileCrc = 0;
	bool europeanProfile = false;
	bool shotSyncProfile = false;
	float buttonDeadzone = 0.0f;
};
