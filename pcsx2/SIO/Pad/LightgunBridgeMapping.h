// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "SIO/Pad/LightgunBridgePacket.h"
#include <cstring>
#include <string>

#ifdef _WIN32
#include "common/RedtapeWindows.h"
#endif

namespace Pad
{
	class LightgunBridgeMapping
	{
	public:
		LightgunBridgeMapping() = default;
		LightgunBridgeMapping(const LightgunBridgeMapping&) = delete;
		LightgunBridgeMapping& operator=(const LightgunBridgeMapping&) = delete;
		~LightgunBridgeMapping()
		{
#ifdef _WIN32
			if (view)
				UnmapViewOfFile(view);
			if (mapping)
				CloseHandle(mapping);
#endif
		}

		bool Read(unsigned int port, LightgunBridgePacket& packet)
		{
			packet = {};
#ifdef _WIN32
			if (port > 1)
				return false;
			const auto now = GetTickCount64();
			if (!mapping && now >= nextOpen)
			{
				nextOpen = now + 500;
				const auto name = L"Local\\LightgunBridge.Input.v1." + std::to_wstring(GetCurrentProcessId()) +
				                  L".Port" + std::to_wstring(port + 1);
				mapping = OpenFileMappingW(FILE_MAP_READ, FALSE, name.c_str());
				if (mapping)
				{
					view = MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, sizeof(LightgunBridgePacket));
					if (!view)
					{
						CloseHandle(mapping);
						mapping = nullptr;
					}
				}
			}
			if (!view)
				return false;
			const auto* sequence = reinterpret_cast<const volatile LONG*>(static_cast<const char*>(view) + 8);
			for (unsigned retry = 0; retry < 3; retry++)
			{
				const auto before = *sequence;
				if (before & 1) continue;
				MemoryBarrier();
				std::memcpy(&packet, view, sizeof(packet));
				MemoryBarrier();
				if (before != *sequence || packet.sequence != static_cast<std::uint32_t>(before)) continue;
				hasLast = packet.IsFresh(GetTickCount64());
				if (hasLast) last = packet;
				return hasLast;
			}
			// Reuse fresh committed input only during write collisions; apply confirmed disconnects, tracking loss, or expiry immediately.
			if (hasLast && last.IsFresh(GetTickCount64())) { packet = last; return true; }
			return false;
#else
			(void)port;
			return false;
#endif
		}

	private:
#ifdef _WIN32
		HANDLE mapping = nullptr;
		const void* view = nullptr;
		ULONGLONG nextOpen = 0;
		LightgunBridgePacket last;
		bool hasLast = false;
#endif
	};
} // namespace Pad
