// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <string_view>
#include <array>
#include <cstdint>
namespace Pad
{
	// Physical positions are fixed; only the emulated action changes.
	// Append trigger after the existing side/slide and D-pad slots to preserve saved keys.
	inline constexpr unsigned SindenTriggerIndex = 9;
	inline constexpr std::array<unsigned, 10> SindenMasks{4, 16, 8, 32, 2, 0x100, 0x800, 0x200, 0x400, 1};
	inline constexpr std::array<unsigned, 10> SindenGunDefaults{1u << 19, 1u << 30, 1u << 16, 1u << 29, 1u << 28,
		1u << 20, 1u << 21, 1u << 22, 1u << 23, 1};
	inline constexpr std::array<unsigned, 10> SindenHyperDefaults{2, 4, 0, 0, 0, 0, 16, 32, 8, 1};
	constexpr const char* SindenSection(unsigned port) { return port == 0 ? "SindenLightgun" : "SindenLightgun2"; }
	enum class SindenMode
	{
		None,
		GunCon2,
		HyperBlaster
	};
	constexpr SindenMode ParseSindenMode(std::string_view mode, bool enabled = true)
	{
		return !enabled ? SindenMode::None : mode == "GunCon2"  ? SindenMode::GunCon2 :
		                                 mode == "HyperBlaster" ? SindenMode::HyperBlaster :
		                                                          SindenMode::None;
	}
} // namespace Pad
