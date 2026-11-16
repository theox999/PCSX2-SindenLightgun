// SPDX-License-Identifier: GPL-3.0+
#pragma once

namespace GSHW
{
	// Absolute strides between two quads. Identical overdraw has
	// zero strides in both domains and is not evidence of a transposed shuffle.
	constexpr bool IsTransposedShuffleStep(int dx, int dy, int du, int dv)
	{
		return (dx != 0 || dy != 0) && dx == dv && dy == du;
	}
} // namespace GSHW
