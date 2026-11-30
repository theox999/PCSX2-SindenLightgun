// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include "CaptureEyeMotion.h"
#include <algorithm>

namespace usb_eyetoy
{
	// Independently implement the functional ARLSI protocol used by SLPM-62097 without incorporating game code.
	// Bulk OUT selects sixteen four-bit registers; bulk IN returns images such as 32x32. Validate with the game's image processing.
	struct CaptureEyeArlsi
	{
		std::array<std::uint8_t, 16> registers{};
		float live_x = 0, live_y = -6.f;
		unsigned int live_frame = 0;
		constexpr void Write(std::uint8_t value) { registers[value >> 4] = value & 15; }
		constexpr unsigned Size() const
		{
			const unsigned mode = (registers[0] & 8) ? 2 : (registers[0] & 4) ? 1 : 0;
			constexpr unsigned sizes[] = {1024, 64, 1};
			return sizes[mode] + ((registers[12] & 2) ? (mode == 0 ? 32 : mode == 1 ? 2 : 1) : 0);
		}
		std::array<std::uint8_t, 1056> Render(bool left, bool right, bool down) const
		{
			// Player left is image right for a front-facing camera; encode motion so left input dodges left.
			const auto source = CaptureEyeMotion::RenderPosition(22.f * (static_cast<int>(left) - static_cast<int>(right)), down ? 23.f : -6.f);
			return Encode(source);
		}
		std::array<std::uint8_t, 1056> RenderLive(bool left, bool right, bool down)
		{
			// Move slowly enough for person tracking and vary brightness slightly to prevent background absorption when stationary.
			const float target_x = 22.f * (static_cast<int>(left) - static_cast<int>(right));
			// Align normal head position to the in-game setup guide; crouching puts the whole head in the lower half.
			const float target_y = down ? 23.f : -6.f;
			live_x += std::clamp(target_x - live_x, -3.f, 3.f);
			// Limit vertical speed to the head search range, retaining association at 30 fps during combat.
			live_y += std::clamp(target_y - live_y, -1.f, 1.f);
			// Use a five-frame brightness cycle so 30 fps sampling of a 60 fps stream retains variation.
			const std::uint8_t tone = (++live_frame % 5 < 3) ? 224 : 192;
			return Encode(CaptureEyeMotion::RenderPosition(live_x, live_y, tone));
		}

	private:
		std::array<std::uint8_t, 1056> Encode(const std::array<std::uint8_t, CaptureEyeMotion::SIZE>& source) const
		{
			std::array<std::uint8_t, 1056> output{};
			const int width = (registers[0] & 8) ? 1 : (registers[0] & 4) ? 8 : 32;
			const unsigned prefix = Size() - width * width;
			// Reference data precedes pixels; the game subtracts the leading black level and removes the reference block.
			for (unsigned i = 0; i < prefix; i++) output[i] = 48;
			for (int y = 0; y < width; y++)
				for (int x = 0; x < width; x++)
					output[prefix + y * width + x] = source[CaptureEyeMotion::Offset((2 * x + 1) * 80 / (2 * width),
						(2 * y + 1) * 64 / (2 * width))];
			return output;
		}
	};
}
