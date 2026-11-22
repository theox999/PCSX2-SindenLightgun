// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include "LightgunDisplay.h"
#include "LightgunBorderPattern.h"
#include <cstring>
#include <string>
#ifdef _WIN32
#include "common/RedtapeWindows.h"
#endif

namespace Pad
{
	class LightgunDisplayPublisher
	{
	public:
		LightgunDisplayPublisher() = default;
		LightgunDisplayPublisher(const LightgunDisplayPublisher&) = delete;
		LightgunDisplayPublisher& operator=(const LightgunDisplayPublisher&) = delete;
		~LightgunDisplayPublisher()
		{
#ifdef _WIN32
			if (view) UnmapViewOfFile(view);
			if (mapping) CloseHandle(mapping);
#endif
		}
		void Publish(const LightgunBorderLayout& layout, float preview_aspect)
		{
#ifdef _WIN32
			if (!view && layout.enabled)
			{
				const auto name = L"Local\\LightgunBridge.Display.v2." + std::to_wstring(GetCurrentProcessId());
				if (!mapping) mapping = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0, sizeof(LightgunDisplayPacket), name.c_str());
				if (mapping) view = MapViewOfFile(mapping, FILE_MAP_WRITE, 0, 0, sizeof(LightgunDisplayPacket));
			}
			if (!view) return;
			LightgunDisplayPacket packet;
			packet.sequence = sequence | 1;
			packet.flags = layout.enabled ? 3 : 0;
			packet.reserved = layout.enabled ? CodedBorderPattern::Version : 0;
			packet.tickMilliseconds = GetTickCount64();
			packet.processId = GetCurrentProcessId();
			if (layout.enabled)
			{
				packet.game = layout.NormalizedGame();
				packet.frameWidth = layout.frame[2] - layout.frame[0];
				packet.frameHeight = layout.frame[3] - layout.frame[1];
				packet.band = layout.band; packet.gap = layout.gap;
				packet.previewAspect = preview_aspect;
			}
			auto* seq = reinterpret_cast<volatile LONG*>(static_cast<char*>(view) + 8);
			*seq = static_cast<LONG>(packet.sequence);
			MemoryBarrier();
			std::memcpy(view, &packet, sizeof(packet));
			MemoryBarrier();
			sequence += 2;
			*seq = static_cast<LONG>(sequence);
#else
			(void)layout;
			(void)preview_aspect;
#endif
		}
	private:
#ifdef _WIN32
		HANDLE mapping = nullptr;
		void* view = nullptr;
		std::uint32_t sequence = 0;
#endif
	};
}
