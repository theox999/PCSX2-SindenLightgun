// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace usb_eyetoy
{
	// Emit OV511+ 80x64 luminance in 8x8 block order; avoid zero, which denotes USB frame boundaries.
	// Synthesize person motion from physical buttons; verify against the game's motion detector and setup screen.
	struct CaptureEyeMotion
	{
		float live_x = 0, live_y = -6.f;
		unsigned int live_frame = 0;
		static constexpr std::size_t WIDTH = 80, HEIGHT = 64, SIZE = WIDTH * HEIGHT;
		static constexpr std::size_t Offset(std::size_t x, std::size_t y)
		{
			return ((y / 8) * 10 + x / 8) * 64 + (y % 8) * 8 + x % 8;
		}

		static constexpr std::array<std::uint8_t, SIZE> Render(bool left, bool right, bool down)
		{
			// Player left is camera-image right; preserve correct D-pad dodge direction in the European release too.
			return RenderPosition(22.f * (static_cast<int>(left) - static_cast<int>(right)), down ? 23.f : 0.f);
		}

		std::array<std::uint8_t, SIZE> RenderLive(bool left, bool right, bool down)
		{
			// Limit motion to European head-tracker speed and preserve brightness variation against stationary background absorption.
			const float dx = 22.f * (static_cast<int>(left) - static_cast<int>(right)) - live_x;
			const float dy = (down ? 23.f : -6.f) - live_y;
			live_x += dx < -3.f ? -3.f : dx > 3.f ? 3.f : dx;
			live_y += dy < -1.f ? -1.f : dy > 1.f ? 1.f : dy;
			return RenderPosition(live_x, live_y, (++live_frame % 5 < 3) ? 224 : 192);
		}

		static constexpr std::array<std::uint8_t, SIZE> RenderPosition(float offset_x, float offset_y, std::uint8_t tone = 208)
		{
			std::array<std::uint8_t, SIZE> frame{};
			const float center = 40 + offset_x;
			for (int y = 0; y < static_cast<int>(HEIGHT); y++)
				for (int x = 0; x < static_cast<int>(WIDTH); x++)
				{
					const float dx = x - center;
					const float bodyY = y - offset_y;
					const float headY = bodyY - 16;
					const bool head = dx * dx * 49 + headY * headY * 36 <= 36 * 49;
					const bool torso = dx >= -11 && dx <= 11 && bodyY >= 23 && bodyY <= 46;
					const bool legs = dx >= -8 && dx <= 8 && (dx <= -2 || dx >= 2) && bodyY >= 47 && bodyY <= 61;
					frame[Offset(x, y)] = (head || torso || legs) ? tone : 48;
				}
			return frame;
		}
	};
}
