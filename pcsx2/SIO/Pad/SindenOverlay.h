// SPDX-License-Identifier: GPL-3.0+
#pragma once

#include "LightgunDisplay.h"
#include "LightgunBorderPattern.h"
#include "ImGui/FullscreenUI.h"
#include "VMManager.h"
#include "imgui.h"

namespace Pad
{
	// Keep Sinden drawing separate from PCSX2's normal OSD API.
	inline void RenderSindenBorder(const LightgunBorderLayout& layout, bool had_overlay)
	{
		if (!VMManager::HasValidVM() || !layout.enabled || had_overlay || FullscreenUI::HasActiveWindow() ||
			ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
			return;

		const auto& f = layout.frame;
		const float b = layout.band;
		auto* draw = ImGui::GetBackgroundDrawList();
		draw->AddRectFilled(ImVec2(f[0], f[1]), ImVec2(f[2], f[1] + b), IM_COL32_WHITE);
		draw->AddRectFilled(ImVec2(f[0], f[3] - b), ImVec2(f[2], f[3]), IM_COL32_WHITE);
		draw->AddRectFilled(ImVec2(f[0], f[1] + b), ImVec2(f[0] + b, f[3] - b), IM_COL32_WHITE);
		draw->AddRectFilled(ImVec2(f[2] - b, f[1] + b), ImVec2(f[2], f[3] - b), IM_COL32_WHITE);
		CodedBorderPattern::Notches(f[2] - f[0], f[3] - f[1], b, [&](const auto& r) {
			draw->AddRectFilled(ImVec2(f[0] + r[0], f[1] + r[1]), ImVec2(f[0] + r[2], f[1] + r[3]), IM_COL32_BLACK);
		});
	}
} // namespace Pad
