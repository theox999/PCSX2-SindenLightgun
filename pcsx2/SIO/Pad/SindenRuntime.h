// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <atomic>
#include "SindenMode.h"
#include "common/SettingsInterface.h"
namespace Pad
{
	inline SindenMode GetSindenMode(const SettingsInterface& settings, unsigned port = 0)
	{
#ifdef _WIN32
		return ParseSindenMode(settings.GetStringValue(SindenSection(port), "Mode", "None"));
#else
		(void)settings;
		(void)port;
		return SindenMode::None;
#endif
	}
	// Read the active input profile without locking the GS thread.
	inline std::atomic<bool> sinden_enabled{false};
	inline float SindenBorderPercent()
	{
		return sinden_enabled.load(std::memory_order_relaxed) ? 2.0f : 0.0f;
	}
} // namespace Pad
