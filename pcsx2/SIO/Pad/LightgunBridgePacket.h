// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace Pad
{
	// Share the C# packet layout without writing game RAM or injecting Windows input.
	struct LightgunBridgePacket
	{
		static constexpr std::uint32_t MAGIC = 0x3142474c;
		static constexpr std::uint32_t CONNECTED = 1;
		static constexpr std::uint32_t TRACKED = 2;
		std::uint32_t magic = MAGIC;
		std::uint32_t version = 1;
		std::uint32_t sequence = 0;
		std::uint32_t flags = 0;
		std::uint64_t tickMilliseconds = 0;
		float x = 0.0f;
		float y = 0.0f;
		std::uint32_t buttons = 0; // Bits 0-2: Trigger/Start/Special; bits 3-5: Capture Eye; bits 16-31: controller actions.
		std::uint32_t processId = 0;
		// Optional extension in v1 reserved bytes; legacy producers may leave them zero.
		std::uint32_t shotSequence = 0;
		float shotX = 0, shotY = 0;
		std::uint32_t shotFlags = 0;
		std::uint64_t shotTickMilliseconds = 0;

		// Preserve invalid trigger edges as events; later tracking recovery must not rewrite their original shot validity.
		constexpr bool HasShotSnapshot(std::uint64_t now) const
		{
			return (shotFlags == 0x31424800u || shotFlags == 0x31424801u) && shotSequence != 0 &&
				shotTickMilliseconds <= now && now - shotTickMilliseconds <= 150 &&
				shotX >= 0 && shotX <= 1 && shotY >= 0 && shotY <= 1;
		}

		constexpr bool HasShot(std::uint64_t now) const
		{
			return HasShotSnapshot(now) && shotFlags == 0x31424801u;
		}

		// Match PS2 wire order: Select bit 0 through Square bit 15, excluding the three Capture Eye directions.
		constexpr std::uint16_t ControllerButtons() const
		{
			return static_cast<std::uint16_t>((buttons >> 16) | GunButtons());
		}

		// Send Hyper Blaster's three actual inputs; do not also turn an ordinary pad's Square into a trigger.
		constexpr std::uint16_t GunButtons() const
		{
			return static_cast<std::uint16_t>(((buttons & 1) ? 0x8000u : 0) |
				((buttons & 2) ? 0x0008u : 0) | ((buttons & 4) ? 0x4000u : 0));
		}

		constexpr bool IsFresh(std::uint64_t now) const
		{
			return magic == MAGIC && version == 1 && (sequence & 1) == 0 &&
			       (flags & CONNECTED) != 0 && (flags & ~3u) == 0 && (buttons & ~0xffff003fu) == 0 &&
			       tickMilliseconds <= now && now - tickMilliseconds <= 150 &&
			       x >= 0.0f && x <= 1.0f && y >= 0.0f && y <= 1.0f;
		}
	};
	static_assert(sizeof(LightgunBridgePacket) == 64 && offsetof(LightgunBridgePacket, sequence) == 8 &&
				  offsetof(LightgunBridgePacket, tickMilliseconds) == 16 && offsetof(LightgunBridgePacket, buttons) == 32 &&
				  offsetof(LightgunBridgePacket, shotSequence) == 40 && offsetof(LightgunBridgePacket, shotTickMilliseconds) == 56);
} // namespace Pad
