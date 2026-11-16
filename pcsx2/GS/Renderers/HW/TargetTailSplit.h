// SPDX-License-Identifier: GPL-3.0+
#pragma once
#include <array>

namespace GSHW
{
	// Removing a full-width tail leaves one rectangular prefix.
	// Interior or partial-width cuts would discard unrelated resident pixels.
	constexpr bool IsFullWidthTail(const std::array<int, 4>& source, const std::array<int, 4>& tail)
	{
		return source[0] < source[2] && source[1] < source[3] &&
			tail[0] == source[0] && tail[2] == source[2] &&
			tail[1] > source[1] && tail[1] < tail[3] && tail[3] == source[3];
	}

	// Preserve the other player's half as well, even when this draw only touches
	// half of a shared framebuffer. The entire copied row must fit the new target.
	constexpr bool CanSplitTargetTail(const std::array<int, 4>& source,
		const std::array<int, 4>& destination, const std::array<int, 2>& capacity,
		const std::array<int, 2>& offset)
	{
		return source[0] == 0 && destination[0] == 0 && destination[1] == 0 &&
			destination[2] > 0 && destination[2] <= source[2] &&
			source[2] <= capacity[0] && destination[3] <= capacity[1] && offset[0] == 0 &&
			IsFullWidthTail(source, {0, offset[1], source[2], offset[1] + destination[3]});
	}
}
