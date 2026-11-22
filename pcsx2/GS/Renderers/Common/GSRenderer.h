// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "GS/GSState.h"
#include "SIO/Pad/LightgunDisplay.h"
#include "SIO/Pad/GunCon2Raster.h"
#include "SIO/Pad/GunCon2Video.h"
#include <memory>
#include <string>

class GSRenderer : public GSState
{
private:
	bool Merge(int field);
	bool BeginPresentFrame(bool frame_skip);
	void EndPresentFrame();
	void UpdateGunCon2Optical(GSTexture* texture, const GSVector4i& source);
	struct OpticalReadback
	{
		std::unique_ptr<GSDownloadTexture> texture;
		GSVector4i rect{};
		Pad::GunCon2OpticalRegion region;
		bool pending = false;
	};
	std::array<std::array<OpticalReadback, 4>, 2> m_optical_readbacks;
	std::array<Pad::GunCon2OpticalRegion, 2> m_optical_dark_regions{};
	u64 m_optical_frame = 0;
	bool m_optical_unsupported = false;

	u64 m_shader_time_start = 0;

	std::string m_snapshot;
	u32 m_dump_frames = 0;
	u32 m_skipped_duplicate_frames = 0;

	// Tracking draw counters for idle frame detection.
	u64 m_last_draw_n = 0;
	// Border drawing and aim sharing use the same layout derived from the actual game display.
	Pad::LightgunBorderLayout m_lightgun_layout;
	// A blank game frame must not blank the independent Sinden border.
	GSVector4i m_lightgun_src_rect{0, 0, 1, 1};
	GSVector2i m_lightgun_src_size{1, 1};
	bool m_lightgun_progressive = false;
	Pad::GunCon2Raster m_guncon2_raster;
	u64 m_last_transfer_n = 0;

protected:
	GSVector2i m_real_size{0, 0};

	virtual GSTexture* GetOutput(int i, float& scale, int& y_offset) = 0;
	virtual GSTexture* GetFeedbackOutput(float& scale) { return nullptr; }
	// Fast proof for fully blank output. Point samples handle partial blanking.
	virtual bool IsOutputBlack(const GSTexture* texture) const;

public:
	GSRenderer();
	virtual ~GSRenderer();

	virtual void Reset(bool hardware_reset) override;

	virtual void Destroy();

	virtual void UpdateRenderFixes();

	virtual void VSync(u32 field, bool registers_written, bool idle_frame);
	virtual bool CanUpscale() { return false; }
	virtual float GetUpscaleMultiplier() { return 1.0f; }
	virtual float GetTextureScaleFactor() { return 1.0f; }
	GSVector2i GetInternalResolution();
	float GetModXYOffset();

	virtual GSTexture* LookupPaletteSource(u32 CBP, u32 CPSM, u32 CBW, GSVector2i& offset, float* scale, const GSVector2i& size);

	bool IsIdleFrame() const;

	bool SaveSnapshotToMemory(u32 window_width, u32 window_height, bool apply_aspect, bool crop_borders,
		u32* width, u32* height, std::vector<u32>* pixels);

	void QueueSnapshot(const std::string& path, const u32 gsdump_frames);
	void StopGSDump();
	void PresentCurrentFrame();
	bool BeginCapture(std::string filename, const GSVector2i& size = GSVector2i(0, 0));
	void EndCapture();
};

extern std::unique_ptr<GSRenderer> g_gs_renderer;
