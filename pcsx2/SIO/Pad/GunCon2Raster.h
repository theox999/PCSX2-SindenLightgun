// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace Pad
{
	// A common virtual beam counter, derived from the GS display,
	// not a game's serial or framebuffer pixel width. The nominal 12 MHz counter
	// is a model; its optical phase is still determined by in-game calibration.
	struct GunCon2Raster
	{
		float x = 0, y = 0, step_x = 0, step_y = 0;
		static constexpr GunCon2Raster FromDisplay(float dx, float dy, float dw, float dh,
			float left, float top, float width, float height, bool interlaced)
		{
			if (width <= 0 || height <= 0)
				return {};
			constexpr float clock_ratio = 12.0f / 54.0f;
			const float sx = dw / width * clock_ratio;
			const float sy = dh / height / (interlaced ? 2.0f : 1.0f);
			// DISPLAY.DY can alternate by one half-line between
			// fields. The device counts complete scanlines, not that field phase.
			const float origin_y = interlaced ? static_cast<int>(dy) / 2 : dy;
			return {dx * clock_ratio - left * sx, origin_y - top * sy, sx, sy};
		}
		constexpr std::array<float, 4> Crop(float left, float top, float right, float bottom) const
		{
			return {x + left * step_x, y + top * step_y, (right - left) * step_x, (bottom - top) * step_y};
		}
	};

	// One coherent GS->IOP snapshot, with 1/16 counter precision.
	// No locks, GPU readback, frame queue or wait is added to the input path.
	class GunCon2RasterSignal
	{
		std::atomic<std::uint64_t> bounds{0};

	public:
		void Publish(const std::array<float, 4>& value)
		{
			std::uint64_t packed = 0;
			for (unsigned i = 0; i < 4; i++)
			{
				if (!std::isfinite(value[i]) || value[i] < -2048 || value[i] > 2047)
				{
					bounds.store(0, std::memory_order_release);
					return;
				}
				packed |= static_cast<std::uint64_t>(static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(value[i] * 16)))) << (i * 16);
			}
			bounds.store(packed, std::memory_order_release);
		}
		std::array<float, 4> Read() const
		{
			const auto packed = bounds.load(std::memory_order_acquire);
			std::array<float, 4> value;
			for (unsigned i = 0; i < 4; i++)
				value[i] = static_cast<std::int16_t>(packed >> (i * 16)) / 16.0f;
			return value;
		}
	};
	inline GunCon2RasterSignal guncon2_raster;
} // namespace Pad
