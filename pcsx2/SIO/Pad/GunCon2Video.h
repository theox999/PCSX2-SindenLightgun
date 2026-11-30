// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <atomic>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
namespace Pad
{
	// Inspect a completed optical patch, ignoring alpha/row padding.
	// Never classify a merely dark image as black.
	inline bool GunCon2PixelsAreBlack(const std::uint32_t* pixels, unsigned width, unsigned height, unsigned pitch)
	{
		if (!pixels || !width || !height || pitch < width)
			return false;
		for (unsigned y = 0; y < height; y++)
			for (unsigned x = 0; x < width; x++)
				if (pixels[y * pitch + x] & 0x00ffffffu)
					return false;
		return true;
	}

	// A CRT gun loses the beam during a black calibration frame.
	// Publish only known black output, before the Sinden border/OSD is drawn.
	// No GPU waits or artificial trigger pulses are involved.
	class GunCon2VideoSignal
	{
		std::atomic<std::uint64_t> state{0};

	public:
		void Publish(bool black)
		{
			std::uint64_t previous = state.load(std::memory_order_relaxed);
			std::uint64_t next;
			do
			{
				const std::uint64_t epoch = (previous >> 1) + (black && !(previous & 1));
				next = (epoch << 1) | static_cast<unsigned>(black);
			} while (!state.compare_exchange_weak(previous, next, std::memory_order_release, std::memory_order_relaxed));
		}
		std::uint64_t Read() const { return state.load(std::memory_order_acquire); }
	};

	class GunCon2VideoReceiver
	{
		std::uint64_t last_epoch = 0;
		std::uint64_t dark_until = 0, last_clock = 0;

	public:
		void Reset(std::uint64_t signal)
		{
			last_epoch = signal >> 1;
			dark_until = last_clock = 0;
		}
		bool IsBlack(std::uint64_t signal)
		{
			const std::uint64_t epoch = signal >> 1;
			// A one-frame flash must survive a USB poll arriving just after it ended.
			const bool black = (signal & 1) || epoch != last_epoch;
			last_epoch = epoch;
			return black;
		}
		// Completed GPU copies can deliver a dark field and its
		// bright successor together. Retain that field in emulated USB time,
		// not for one USB transaction (which may last less than a millisecond).
		bool IsBlack(std::uint64_t signal, std::uint64_t now, std::uint64_t field_ticks)
		{
			const std::uint64_t epoch = signal >> 1;
			if (now < last_clock)
				Reset(signal); // State load/clock rewind must not retain an old interval.
			if (epoch != last_epoch)
				dark_until = now + field_ticks;
			last_epoch = epoch;
			last_clock = now;
			return (signal & 1) || now < dark_until;
		}
	};

	// A coherent aim point for the optical sensor, independent of
	// USB counter offsets. The renderer never delays or writes the input position.
	struct GunCon2OpticalPoint
	{
		float x = -1, y = -1;
		bool Valid() const { return std::isfinite(x) && std::isfinite(y) && x >= 0 && x <= 1 && y >= 0 && y <= 1; }
	};
	class GunCon2OpticalAim
	{
		std::atomic<std::uint64_t> packed{0xbf800000bf800000ull};

	public:
		void Publish(float x, float y)
		{
			packed.store(std::bit_cast<std::uint32_t>(x) | (static_cast<std::uint64_t>(std::bit_cast<std::uint32_t>(y)) << 32), std::memory_order_release);
		}
		GunCon2OpticalPoint Read() const
		{
			const auto word = packed.load(std::memory_order_acquire);
			return {std::bit_cast<float>(static_cast<std::uint32_t>(word)), std::bit_cast<float>(static_cast<std::uint32_t>(word >> 32))};
		}
	};
	struct GunCon2OpticalRegion
	{
		float left = 0, top = 0, right = 0, bottom = 0;
		std::uint64_t frame = 0;
		// Ignore old images and images of another aim position. In particular,
		// an asynchronous sample must never freeze a fast-moving aim or shot.
		bool Applies(GunCon2OpticalPoint point, std::uint64_t now) const
		{
			return point.Valid() && now >= frame && now - frame <= 4 &&
			       point.x >= left && point.x <= right && point.y >= top && point.y <= bottom;
		}
	};

	inline GunCon2VideoSignal guncon2_video;
	inline std::array<GunCon2VideoSignal, 2> guncon2_pixel_video;
	inline std::array<GunCon2OpticalAim, 2> guncon2_optical_aim;
	inline std::atomic<unsigned> guncon2_video_ports{0};
} // namespace Pad
