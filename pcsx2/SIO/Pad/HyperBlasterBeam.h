// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <cstdint>

namespace Pad
{
	// Police 24/7 samples aim about two fields after the trigger pull.
	// Retain valid shot coordinates for four fields, including SIO arrival variation.
	// Keep invalid shots invalid for eight fields, covering the game's two-field wait and up to five retries.
	// Cancel immediately on disconnect; preserve behavior outside the supported profiles.
	struct HyperBlasterShot
	{
		bool wasDown = false, active = false, validAtTrigger = false;
		std::uint32_t firstFrame = 0;
		float x = 0, y = 0;

		constexpr void Observe(bool down, bool valid, float aimX, float aimY, std::uint32_t frame)
		{
			if (down && !wasDown)
			{
				active = true;
				validAtTrigger = valid && aimX >= 0 && aimX <= 1 && aimY >= 0 && aimY <= 1;
				x = aimX; y = aimY; firstFrame = frame;
			}
			wasDown = down;
		}

		constexpr bool Resolve(bool connected, bool valid, std::uint32_t frame, float& aimX, float& aimY)
		{
			if (!connected) { active = false; return false; }
			if (active && frame - firstFrame < (validAtTrigger ? 4u : 8u))
			{
				if (!validAtTrigger) return false;
				aimX = x; aimY = y;
				return true;
			}
			active = false;
			return valid;
		}
	};

	// Map NTSC output to IOP latch values; notify per scanline through PADMAN's fourth light sample.
	// PS2 behavior still needs testing. Latch position within one field and never resend stale untracked coordinates.
	struct HyperBlasterBeam
	{
		std::uint32_t lastLine = 0xffffffffu;
		std::uint32_t latch = 0;
		std::uint8_t emitted = 0;
		bool latched = false;

		constexpr bool Step(std::uint32_t line, bool enabled, float x, float y, bool europe = false)
		{
			if (line < lastLine) { latched = false; emitted = 0; }
			lastLine = line;
			if (!enabled || !(x >= 0 && x <= 1 && y >= 0 && y <= 1))
				return false;
			if (!latched)
			{
				// SLES-50285 uses PAL origin (64,14) and extent (640,256); real-device verification is required.
				const auto horizontal = static_cast<std::uint32_t>((europe ? 64.0f : 52.0f) + (europe ? 640.0f : 672.0f) * x + 0.5f);
				const auto vertical = static_cast<std::uint32_t>((europe ? 14.0f : 8.0f) + (europe ? 256.0f : 224.0f) * y + 0.5f);
				latch = horizontal | (vertical << 16);
				latched = true;
			}
			const std::uint32_t target = latch >> 16;
			if (line < target || line >= target + 5)
				return false;
			const auto bit = static_cast<std::uint8_t>(1u << (line - target));
			if (emitted & bit)
				return false;
			emitted |= bit;
			return true;
		}
	};
}
