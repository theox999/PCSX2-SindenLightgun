// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace Pad
{
	// Leave a black gap inside the border and uniformly scale the complete game image without cropping or aspect changes.
	struct LightgunBorderLayout
	{
		std::array<float, 4> frame{}, game{};
		float band = 0, gap = 0;
		bool enabled = false;
		static LightgunBorderLayout Fit(float width, float height, float percent, const std::array<float, 4>& original)
		{
			LightgunBorderLayout result;
			result.game = original;
			if (width < 32 || height < 32 || !std::isfinite(percent) || percent <= 0 ||
				!(original[2] > original[0] && original[3] > original[1])) return result;
			const float unit = std::min(width, height) / 100.f;
			const float outer = std::max(1.f, std::ceil(unit * .5f));
			result.band = std::max(2.f, std::ceil(unit * std::clamp(percent, .5f, 6.f)));
			result.gap = std::max(2.f, std::ceil(unit));
			const float inset = outer + result.band + result.gap;
			const float scale = std::min({1.f, (width - inset * 2) / (original[2] - original[0]),
				(height - inset * 2) / (original[3] - original[1])});
			if (scale <= 0) return result;
			const float game_width = (original[2] - original[0]) * scale;
			const float game_height = (original[3] - original[1]) * scale;
			result.game = {(width - game_width) / 2, (height - game_height) / 2,
				(width + game_width) / 2, (height + game_height) / 2};
			// Frame the image rather than ultrawide letterboxing; ultrawide real-device tracking still needs validation.
			const float surround = result.band + result.gap;
			result.frame = {result.game[0] - surround, result.game[1] - surround,
				result.game[2] + surround, result.game[3] + surround};
			result.enabled = true;
			return result;
		}
		std::array<float, 4> NormalizedGame() const
		{
			return {(game[0] - frame[0]) / (frame[2] - frame[0]), (game[1] - frame[1]) / (frame[3] - frame[1]),
				(game[2] - frame[0]) / (frame[2] - frame[0]), (game[3] - frame[1]) / (frame[3] - frame[1])};
		}
	};

	// Publish the inner game rectangle through a separate renderer mapping, never back through the input mapping.
	struct LightgunDisplayPacket
	{
		std::uint32_t magic = 0x3144474c, version = 2, sequence = 0, flags = 0;
		std::uint64_t tickMilliseconds = 0;
		std::array<float, 4> game{};
		float frameWidth = 0, frameHeight = 0, band = 0, gap = 0;
		std::uint32_t processId = 0, reserved = 0;
		float previewAspect = 0;
		std::uint32_t reserved2 = 0;
	};
	static_assert(sizeof(LightgunDisplayPacket) == 72);
}
