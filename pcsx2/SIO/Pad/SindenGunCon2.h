// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include "LightgunBridgePacket.h"
#include <cstdint>
#include <utility>
namespace Pad
{
	// A shot snapshot belongs to the first USB report carrying
	// that shot, not the whole trigger hold. Subsequent reports follow live aim.
	struct SindenGunCon2Aim
	{
		std::uint32_t shotSequence = 0, producer = 0;

		constexpr std::pair<float, float> Read(const LightgunBridgePacket& packet, bool fresh)
		{
			if (!fresh)
			{
				shotSequence = producer = 0;
				return {-1.0f, -1.0f};
			}
			const bool new_shot = (packet.buttons & 1) && packet.HasShotSnapshot(packet.tickMilliseconds) &&
				(packet.shotSequence != shotSequence || packet.processId != producer);
			if (new_shot)
			{
				shotSequence = packet.shotSequence;
				producer = packet.processId;
				return packet.HasShot(packet.tickMilliseconds) ? std::pair{packet.shotX, packet.shotY} : std::pair{-1.0f, -1.0f};
			}
			return (packet.flags & LightgunBridgePacket::TRACKED) ? std::pair{packet.x, packet.y} : std::pair{-1.0f, -1.0f};
		}
	};

	// Shared actions -> GunCon2 USB report bit positions.
	constexpr std::uint32_t SindenGunCon2Buttons(std::uint32_t b)
	{
		return ((b & 1u) ? (1u << 13) : 0) |
		       ((b & (1u << 30)) ? (1u << 3) : 0) |
		       ((b & (1u << 29)) ? (1u << 2) : 0) |
		       ((b & (1u << 28)) ? (1u << 1) : 0) |
		       ((b & (1u << 19)) ? (1u << 15) : 0) |
		       ((b & (1u << 16)) ? (1u << 14) : 0) |
		       ((b & (1u << 20)) ? (1u << 4) : 0) |
		       ((b & (1u << 21)) ? (1u << 5) : 0) |
		       ((b & (1u << 22)) ? (1u << 6) : 0) |
		       ((b & (1u << 23)) ? (1u << 7) : 0) |
		       ((b & (1u << 17)) ? (1u << 16) : 0) |
		       ((b & (1u << 18)) ? (1u << 17) : 0);
	}
} // namespace Pad
