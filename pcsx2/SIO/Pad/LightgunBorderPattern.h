// SPDX-License-Identifier: GPL-3.0+
// Border layout defined in SindenLightgun/shared/coded-border-pattern.json.
#pragma once
#include <algorithm>
#include <array>
namespace Pad::CodedBorderPattern
{
	inline constexpr unsigned Version = 3;
	inline constexpr float Rail = 0.0f, GuardBands = 3.0f;
	inline constexpr std::array<std::array<float, 6>, 4> Gaps = {{{0.14f, 0.19f, 0.35f, 0.43f, 0.68f, 0.75f}, {0.17f, 0.24f, 0.47f, 0.52f, 0.76f, 0.85f}, {0.13f, 0.21f, 0.38f, 0.44f, 0.69f, 0.73f}, {0.16f, 0.2f, 0.42f, 0.51f, 0.72f, 0.78f}}};
	// Three full-depth gaps per edge; guarded corners remain white.
	template <class Emit>
	void Notches(float width, float height, float band, Emit emit)
	{
		for (int edge = 0; edge < 4; edge++)
		{
			const float length = (edge % 2 == 0) ? width : height;
			const float guard = std::min(GuardBands * band, length * .2f);
			for (int gap = 0; gap < 3; gap++)
			{
				const float a = guard + Gaps[edge][gap * 2] * (length - 2 * guard);
				const float b = guard + Gaps[edge][gap * 2 + 1] * (length - 2 * guard);
				const float inset = band * Rail;
				if (edge == 0)
					emit(std::array<float, 4>{a, inset, b, band});
				else if (edge == 1)
					emit(std::array<float, 4>{width - band, a, width - inset, b});
				else if (edge == 2)
					emit(std::array<float, 4>{width - b, height - band, width - a, height - inset});
				else
					emit(std::array<float, 4>{inset, height - b, band, height - a});
			}
		}
	}
} // namespace Pad::CodedBorderPattern
