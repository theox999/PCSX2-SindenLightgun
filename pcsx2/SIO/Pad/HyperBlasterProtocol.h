// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include <cstddef>
#include <cstdint>

namespace Pad
{
	// Implement the public PSX-SPX communication specification.
	// Packets contain no coordinates; beam interrupts/timers require separate implementation and PS2 validation.
	struct HyperBlasterProtocol
	{
		std::uint16_t buttons = 0xffff;
		std::uint16_t latchedButtons = 0xffff;
		bool polling = false;
		bool lightpenEnabled = false;

		static constexpr bool SupportsCommand(std::uint8_t host) { return host == 0x42; }

		// Extend the same two bytes with bridge PS2 digital buttons in addition to the standard three inputs.
		// Preserve ID 31 and optical signaling; verify each button's role in the target game.
		constexpr void SetControllerButtons(std::uint16_t pressed) { buttons = static_cast<std::uint16_t>(~pressed); }

		constexpr void SetButton(std::size_t index, bool pressed)
		{
			const unsigned int bit = index == 0 ? 15 : index == 1 ? 3 :
			                                       index == 2     ? 14 :
			                                                        16;
			if (bit >= 16)
				return;
			const auto mask = static_cast<std::uint16_t>(1u << bit);
			buttons = pressed ? static_cast<std::uint16_t>(buttons & ~mask) : static_cast<std::uint16_t>(buttons | mask);
		}

		constexpr std::uint8_t Exchange(std::size_t index, std::uint8_t host)
		{
			if (index == 1)
			{
				polling = SupportsCommand(host);
				latchedButtons = buttons;
				return polling ? 0x31 : 0xff;
			}
			if (!polling)
				return 0xff;
			if (index == 2)
				return 0x5a;
			if (index == 3)
			{
				lightpenEnabled = (host & 0x10) != 0;
				return static_cast<std::uint8_t>(latchedButtons);
			}
			if (index == 4)
				return static_cast<std::uint8_t>(latchedButtons >> 8);
			return 0xff;
		}
	};
} // namespace Pad
