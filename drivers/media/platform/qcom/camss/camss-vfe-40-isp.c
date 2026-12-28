// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-40-isp.c
 *
 * Qualcomm MSM Camera Subsystem - VFE40 PIX Bayer ISP pipeline
 *
 * Programs the VFE40 hardware Bayer pipeline (linearization/black level,
 * mesh lens shading correction, DBPC/DBCC, demosaic, white balance, color
 * correction matrix, RGB gamma LUT, chroma enhance / RGB-to-YCbCr, and
 * BG/BF/BHIST statistics region configs) with double-buffered DMI bank
 * switching for tear-free per-frame parameter updates.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/media-bus-format.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "camss-vfe.h"
#include "camss-vfe-40-isp.h"

/* VFE40 MODULE_CFG register */
#define VFE40_MODULE_CFG_OFF			0x018

/* VFE40 CORE_CFG (0x01c) Bayer pixel patterns */
#define VFE40_CORE_CFG_PIXEL_PATTERN_RGGB	0
#define VFE40_CORE_CFG_PIXEL_PATTERN_GRBG	1
#define VFE40_CORE_CFG_PIXEL_PATTERN_BGGR	2
#define VFE40_CORE_CFG_PIXEL_PATTERN_GBRG	3

/* Linearization / black-level subtraction */
#define VFE40_LINEARIZATION_OFF			0x37c
#define VFE40_LINEAR_MAX_VAL			4095
#define VFE40_LINEAR_DELTA_Q			9
#define VFE40_LINEAR_TABLE_LEN			36

/* Mesh lens shading correction */
#define VFE40_MESH_ROLLOFF_OFF			0x400
#define VFE40_MESH_ROLLOFF_X_DELTA_Q		20
#define VFE40_MESH_ROLLOFF_Y_DELTA_Q		13
#define VFE40_MESH_ROLLOFF_MIN_H_GRIDS		4
#define VFE40_MESH_ROLLOFF_MIN_V_GRIDS		3
#define VFE40_MESH_ROLLOFF_MAX_H_GRIDS		(CAMSS_VFE40_MESH_H_VERTICES - 1)
#define VFE40_MESH_ROLLOFF_MAX_V_GRIDS		(CAMSS_VFE40_MESH_V_VERTICES - 1)

/* Demosaic / DBPC / DBCC */
#define VFE40_DEMOSAIC_MIX_CFG_OFF		0x440
#define VFE40_DEMOSAIC_MIX_DBPC_EN		BIT(0)
#define VFE40_DEMOSAIC_MIX_DBCC_EN		BIT(1)
#define VFE40_DEMOSAIC_MIX_ABF_EN		BIT(3)
#define VFE40_DBPC_CFG_OFF			0x444
#define VFE40_DBCC_CFG_OFF			0x454
#define VFE40_ABF2_CFG_OFF			0x464
#define VFE40_DEMOSAIC_WB_GAIN_OFF		0x518
#define VFE40_DEMOSAIC_CLASSIFIER_OFF		0x520
#define VFE40_DEMOSAIC_INTERP_GAIN_OFF		0x568

/* White balance */
#define VFE40_WB_OFF				0x580

/* Color correction matrix */
#define VFE40_COLOR_COR_OFF			0x5d0

/* RGB Gamma LUT */
#define VFE40_RGB_LUT_OFF			0x638

/* Chroma enhance / RGB-to-YCbCr conversion */
#define VFE40_CHROMA_ENHAN_OFF			0x640

/* Stats configuration registers */
#define VFE40_BG_STATS_OFF			0x898
#define VFE40_BHIST_STATS_OFF			0x8bc

/* BAF41 (MSM8953 hybrid ISP42) AF statistics registers */
#define VFE42_STATS_BAF_CFG_OFF			0xae4
#define VFE42_STATS_BAF_CFG_H1_FIR_EN		BIT(8)
#define VFE42_STATS_BAF_CFG_ROI_BANK_SEL	BIT(16)
#define VFE42_STATS_BAF_H1_FIR_OFF		0xaf0
#define VFE42_STATS_BAF_H1_CORING_OFF		0xb50
#define VFE42_STATS_BAF_CORING_GAIN_OFF		0xb8c

#define VFE42_BAF_MIN_X_OFFSET			76
#define VFE42_BAF_MIN_Y_OFFSET			64

/* Direct Memory Interface (DMI) */
#define VFE40_DMI_CFG_OFF			0x910
#define VFE40_DMI_CFG_AUTO_INC			BIT(8)
#define VFE40_DMI_ADDR				0x914
#define VFE40_DMI_DATA_HI			0x918
#define VFE40_DMI_DATA_LO			0x91c

#define VFE40_DMI_BANK_BLACK_LUT_0		0x1
#define VFE40_DMI_BANK_BLACK_LUT_1		0x2
#define VFE40_DMI_BANK_ROLLOFF_0		0x3
#define VFE40_DMI_BANK_ROLLOFF_1		0x4
#define VFE40_DMI_BANK_RGBLUT_CH0_0		0x9
#define VFE40_DMI_BANK_RGBLUT_CH0_1		0xa
#define VFE40_DMI_BANK_RGBLUT_CH1_0		0xb
#define VFE40_DMI_BANK_RGBLUT_CH1_1		0xc
#define VFE40_DMI_BANK_RGBLUT_CH2_0		0xd
#define VFE40_DMI_BANK_RGBLUT_CH2_1		0xe
#define VFE42_DMI_BANK_BAF_RGN_IND_0		0x16
#define VFE42_DMI_BANK_BAF_RGN_IND_1		0x17

/*
 * Default demosaic classifier registers extracted from s5k4h5yc
 * Chromatix 0x0309 preview tuning (wk=0.1 -> 102 in Q10, bk=1,
 * tk={3, -2}, lk=0..8).
 */
static const u32 vfe40_default_classifiers[CAMSS_VFE40_DEMOSAIC_CLASSIFIERS] = {
	0x80003066, 0x81003066, 0x82003066, 0x83003066, 0x84003066, 0x85003066,
	0x86003066, 0x87003066, 0x88003066,
	0x803fe066, 0x813fe066, 0x823fe066, 0x833fe066, 0x843fe066, 0x853fe066,
	0x863fe066, 0x873fe066, 0x883fe066,
};

/*
 * Default 64-entry 8-bit gamma table extracted from s5k4h5yc
 * Chromatix 0x0309 preview tuning (g64[i] = g512[i * 8] >> 6).
 */
static const u8 vfe40_default_gamma[CAMSS_VFE40_GAMMA_ENTRIES] = {
	  2,  15,  28,  41,  56,  68,  79,  89,
	100, 109, 117, 125, 132, 139, 146, 152,
	157, 161, 166, 170, 175, 179, 183, 186,
	189, 193, 196, 198, 201, 204, 207, 210,
	212, 215, 218, 221, 223, 225, 227, 229,
	231, 232, 233, 234, 235, 236, 237, 238,
	239, 240, 241, 242, 243, 244, 245, 246,
	247, 248, 249, 250, 251, 253, 254, 255,
};

static const s8 vfe40_default_bf_h1_fir[CAMSS_VFE40_BF_FIR_COEFFS] = {
	-1, 0, -2, 0, -3, 0, 12, 0, -3, 0, -2, 0, -1,
};

bool vfe40_isp_is_bayer(u32 mbus_code)
{
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		return true;
	default:
		return false;
	}
}

u32 vfe40_isp_pixel_pattern(u32 mbus_code)
{
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		return VFE40_CORE_CFG_PIXEL_PATTERN_RGGB;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	default:
		return VFE40_CORE_CFG_PIXEL_PATTERN_GRBG;
	case MEDIA_BUS_FMT_SBGGR10_1X10:
		return VFE40_CORE_CFG_PIXEL_PATTERN_BGGR;
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		return VFE40_CORE_CFG_PIXEL_PATTERN_GBRG;
	}
}

void vfe40_isp_demux_cfg(u32 mbus_code, u32 *even_cfg, u32 *odd_cfg)
{
	switch (mbus_code) {
	case MEDIA_BUS_FMT_SRGGB10_1X10:
		*even_cfg = 0xc9;
		*odd_cfg = 0xac;
		break;
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	default:
		*even_cfg = 0x9c;
		*odd_cfg = 0xca;
		break;
	case MEDIA_BUS_FMT_SBGGR10_1X10:
		*even_cfg = 0xca;
		*odd_cfg = 0x9c;
		break;
	case MEDIA_BUS_FMT_SGBRG10_1X10:
		*even_cfg = 0xac;
		*odd_cfg = 0xc9;
		break;
	}
}

static void vfe40_init_default_linearization(struct camss_vfe40_linearization_cfg *lin,
					     u16 black_level)
{
	u32 span = VFE40_LINEAR_MAX_VAL - black_level;
	u32 slope_q9 = DIV_ROUND_CLOSEST(VFE40_LINEAR_MAX_VAL << VFE40_LINEAR_DELTA_Q,
					 span);
	unsigned int ch, i;

	for (ch = 0; ch < 4; ch++) {
		lin->kp[ch][0] = black_level;
		for (i = 1; i < CAMSS_VFE40_LIN_KNEE_POINTS; i++)
			lin->kp[ch][i] = black_level +
					 (span * i) / CAMSS_VFE40_LIN_KNEE_POINTS;

		lin->base[ch][0] = 0;
		lin->delta[ch][0] = 0;
		lin->base[ch][1] = 0;
		lin->delta[ch][1] = slope_q9;
		for (i = 2; i < CAMSS_VFE40_LIN_SEGMENTS; i++) {
			lin->base[ch][i] =
				DIV_ROUND_CLOSEST((lin->kp[ch][i - 1] - black_level) *
						  VFE40_LINEAR_MAX_VAL, span);
			lin->delta[ch][i] = slope_q9;
		}
	}
}

void vfe40_isp_init_state(struct vfe40_isp_state *state)
{
	unsigned int ch, i;

	memset(state, 0, sizeof(*state));

	state->lin_en = true;
	state->demosaic_en = true;
	state->wb_en = true;
	state->ccm_en = true;
	state->gamma_en = true;
	state->chroma_en = true;

	vfe40_init_default_linearization(&state->lin, 256);

	for (i = 0; i < CAMSS_VFE40_MESH_TABLE_SIZE; i++) {
		state->lsc.r[i] = 1024;
		state->lsc.gr[i] = 1024;
		state->lsc.gb[i] = 1024;
		state->lsc.b[i] = 1024;
	}

	state->demosaic.rg_gain = 128;
	state->demosaic.bg_gain = 128;
	state->demosaic.gr_gain = 128;
	state->demosaic.gb_gain = 128;
	memcpy(state->demosaic.classifiers, vfe40_default_classifiers,
	       sizeof(state->demosaic.classifiers));
	state->demosaic.bl = 0;
	state->demosaic.bu = 255;
	state->demosaic.gain = 128;
	state->demosaic.dblu = 32;
	state->demosaic.a = 26;
	state->demosaic.gain_offset = 0;

	state->wb.wb_g = 128;
	state->wb.wb_b = 128;
	state->wb.wb_r = 128;

	/* D65 CCM from s5k4h5yc Chromatix 0x0309 in Q7 */
	state->ccm.matrix[0][0] = 208;
	state->ccm.matrix[0][1] = -74;
	state->ccm.matrix[0][2] = -6;
	state->ccm.matrix[1][0] = -13;
	state->ccm.matrix[1][1] = 171;
	state->ccm.matrix[1][2] = -30;
	state->ccm.matrix[2][0] = 15;
	state->ccm.matrix[2][1] = -88;
	state->ccm.matrix[2][2] = 200;
	state->ccm.q_factor = 0;

	for (ch = 0; ch < 3; ch++)
		memcpy(state->gamma.lut[ch], vfe40_default_gamma,
		       CAMSS_VFE40_GAMMA_ENTRIES);

	/* BT.601 full-range luma: {0.299, 0.587, 0.114} in Q8 */
	state->chroma.y_coeff[0] = 77;
	state->chroma.y_coeff[1] = 150;
	state->chroma.y_coeff[2] = 29;
	state->chroma.y_offset = 0;

	/* BT.601 full-range chroma: a=0.5, b=-0.338, c=0.5, d=-0.162 in Q8 */
	state->chroma.ap = 128;
	state->chroma.am = 128;
	state->chroma.bp = -87;
	state->chroma.bm = -87;
	state->chroma.cp = 128;
	state->chroma.cm = 128;
	state->chroma.dp = -41;
	state->chroma.dm = -41;
	state->chroma.kcb = 128;
	state->chroma.kcr = 128;

	state->stats_bg.h_num = CAMSS_VFE40_BG_MAX_H_NUM;
	state->stats_bg.v_num = CAMSS_VFE40_BG_MAX_V_NUM;
	state->stats_bg.r_max = 240;
	state->stats_bg.gr_max = 240;
	state->stats_bg.b_max = 240;
	state->stats_bg.gb_max = 240;

	state->stats_bf.h_num = 5;
	state->stats_bf.v_num = 5;
	state->stats_bf.h1_threshold = 16;
	state->stats_bf.h1_gain = 16;
	memcpy(state->stats_bf.h1_fir, vfe40_default_bf_h1_fir,
	       sizeof(state->stats_bf.h1_fir));
}

void vfe40_isp_set_frame_size(struct vfe40_isp_state *state,
			      u16 width, u16 height)
{
	u16 w, h, roi_w, roi_h;

	if (!width || !height)
		return;

	state->frame_width = width;
	state->frame_height = height;

	/* Default BG grid: 64x48 covering centered full frame (unless user-set) */
	if (!state->stats_bg.rgn_width) {
		w = (width / state->stats_bg.h_num) & ~1U;
		h = (height / state->stats_bg.v_num) & ~1U;
		w = max_t(u16, w, 2);
		h = max_t(u16, h, 2);
		state->stats_bg.rgn_width = w;
		state->stats_bg.rgn_height = h;
		state->stats_bg.h_offset =
			((width - w * state->stats_bg.h_num) / 2) & ~1U;
		state->stats_bg.v_offset =
			((height - h * state->stats_bg.v_num) / 2) & ~1U;
	}

	/* Default BF grid: 5x5 ROIs covering centered 50% ROI (unless user-set) */
	if (!state->stats_bf.rgn_width) {
		roi_w = width / 2;
		roi_h = height / 2;
		w = (roi_w / state->stats_bf.h_num) & ~1U;
		h = (roi_h / state->stats_bf.v_num) & ~1U;
		w = max_t(u16, w, 8);
		h = max_t(u16, h, 8);
		state->stats_bf.rgn_width = w;
		state->stats_bf.rgn_height = h;
		state->stats_bf.h_offset = max_t(u16,
			((width - w * state->stats_bf.h_num) / 2) & ~1U,
			VFE42_BAF_MIN_X_OFFSET);
		state->stats_bf.v_offset = max_t(u16,
			((height - h * state->stats_bf.v_num) / 2) & ~1U,
			VFE42_BAF_MIN_Y_OFFSET);
	}

	/* Default BHIST: full frame in 2x2 Bayer cell units (unless user-set) */
	if (!state->stats_bhist.h_num) {
		state->stats_bhist.h_offset = 0;
		state->stats_bhist.v_offset = 0;
		state->stats_bhist.h_num = width / 2;
		state->stats_bhist.v_num = height / 2;
	}
}

static void vfe40_dmi_write_u32(struct vfe_device *vfe, u32 bank,
				const u32 *data, unsigned int count)
{
	unsigned int i;

	writel_relaxed(VFE40_DMI_CFG_AUTO_INC | bank,
		       vfe->base + VFE40_DMI_CFG_OFF);
	writel_relaxed(0, vfe->base + VFE40_DMI_ADDR);

	for (i = 0; i < count; i++)
		writel_relaxed(data[i], vfe->base + VFE40_DMI_DATA_LO);

	writel_relaxed(0, vfe->base + VFE40_DMI_CFG_OFF);
}

static void vfe40_dmi_write_u16(struct vfe_device *vfe, u32 bank,
				const u16 *data, unsigned int count)
{
	unsigned int i;

	writel_relaxed(VFE40_DMI_CFG_AUTO_INC | bank,
		       vfe->base + VFE40_DMI_CFG_OFF);
	writel_relaxed(0, vfe->base + VFE40_DMI_ADDR);

	for (i = 0; i < count; i++)
		writel_relaxed(data[i], vfe->base + VFE40_DMI_DATA_LO);

	writel_relaxed(0, vfe->base + VFE40_DMI_CFG_OFF);
}

static void vfe40_dmi_write_u64(struct vfe_device *vfe, u32 bank,
				const u64 *data, unsigned int count)
{
	unsigned int i;

	writel_relaxed(VFE40_DMI_CFG_AUTO_INC | bank,
		       vfe->base + VFE40_DMI_CFG_OFF);
	writel_relaxed(0, vfe->base + VFE40_DMI_ADDR);

	for (i = 0; i < count; i++) {
		/* Downstream VFE_WRITE_DMI_64BIT writes HI then LO */
		writel_relaxed(upper_32_bits(data[i]),
			       vfe->base + VFE40_DMI_DATA_HI);
		writel_relaxed(lower_32_bits(data[i]),
			       vfe->base + VFE40_DMI_DATA_LO);
	}

	writel_relaxed(0, vfe->base + VFE40_DMI_CFG_OFF);
}

static void vfe40_isp_set_linearization(struct vfe_device *vfe,
					const struct camss_vfe40_linearization_cfg *lin,
					u8 bank)
{
	static const unsigned int reg_ch_map[4] = { 0, 3, 1, 2 }; /* R, Gb, B, Gr */
	u32 lut[VFE40_LINEAR_TABLE_LEN];
	u32 dmi_bank = bank ? VFE40_DMI_BANK_BLACK_LUT_1 :
			      VFE40_DMI_BANK_BLACK_LUT_0;
	unsigned int ch, i;

	/* DMI table: 9 entries x 4 channels interleaved as (R, Gr, Gb, B) */
	for (i = 0; i < CAMSS_VFE40_LIN_SEGMENTS; i++) {
		for (ch = 0; ch < 4; ch++) {
			u32 base = lin->base[ch][i] & 0xfff;
			u32 delta = lin->delta[ch][i] & 0x3ffff;

			lut[i * 4 + ch] = base | (delta << 12);
		}
	}

	vfe40_dmi_write_u32(vfe, dmi_bank, lut, ARRAY_SIZE(lut));

	/* 4 channels packed into knee-point registers in hardware order (R, Gb, B, Gr) */
	for (ch = 0; ch < 4; ch++) {
		unsigned int src = reg_ch_map[ch];
		u32 off = VFE40_LINEARIZATION_OFF + 4 + ch * 16;

		for (i = 0; i < 4; i++) {
			u32 val = (lin->kp[src][i * 2 + 1] & 0xfff) |
				  ((lin->kp[src][i * 2] & 0xfff) << 16);

			writel_relaxed(val, vfe->base + off + i * 4);
		}
	}

	/* Select newly populated bank (latched on next REG_UPDATE) */
	writel_relaxed(bank & 0x1, vfe->base + VFE40_LINEARIZATION_OFF);
}

static int vfe40_mesh_rolloff_calc_grid(u16 raw_w, u16 raw_h,
					int *scale_cubic, int *level_out,
					int *dh_half, int *dv_half,
					int *sgh_out, int *sgv_out)
{
	int nx = VFE40_MESH_ROLLOFF_MAX_H_GRIDS;
	int ny = VFE40_MESH_ROLLOFF_MAX_V_GRIDS;
	int w = raw_w >> 1;
	int h = raw_h >> 1;
	int level = 4;
	int sgh, sgv, gh, gv, dh, dv;

	do {
		if (level == 0 && nx <= VFE40_MESH_ROLLOFF_MIN_H_GRIDS &&
		    ny <= VFE40_MESH_ROLLOFF_MIN_V_GRIDS)
			return -EINVAL;
		if (level > 0) {
			level--;
		} else if (nx > VFE40_MESH_ROLLOFF_MIN_H_GRIDS &&
			   ny > VFE40_MESH_ROLLOFF_MIN_V_GRIDS) {
			nx -= 4;
			ny -= 3;
			level = 3;
		}

		sgh = (w + nx - 1) / nx;
		sgh = (sgh + (1 << level) - 1) >> level;
		gh = sgh << level;
		dh = gh * nx - w;

		sgv = (h + ny - 1) / ny;
		sgv = (sgv + (1 << level) - 1) >> level;
		gv = sgv << level;
		dv = gv * ny - h;
	} while ((level > 0) &&
		 (gh < 18 || gv < 9 || sgh < 9 || sgv < 9 ||
		  dh >= gh || dv >= gv ||
		  gh - (dh + 1) / 2 < 18 ||
		  sgh - (((dh + 1) / 2) % sgh) < 9));

	*scale_cubic = 1 << level;
	*level_out = level;
	*dh_half = (dh + 1) >> 1;
	*dv_half = (dv + 1) >> 1;
	*sgh_out = sgh;
	*sgv_out = sgv;

	return 0;
}

static void vfe40_isp_set_mesh_rolloff(struct vfe_device *vfe,
				       const struct camss_vfe40_mesh_rolloff_cfg *lsc,
				       u16 raw_w, u16 raw_h, u8 bank)
{
	u32 tbl[CAMSS_VFE40_MESH_TABLE_SIZE * 2];
	u32 dmi_bank = bank ? VFE40_DMI_BANK_ROLLOFF_1 :
			      VFE40_DMI_BANK_ROLLOFF_0;
	int scale_cubic, level, over_h, over_v, sgh, sgv;
	u32 block_w, block_h, subgrid_x_delta, subgrid_y_delta;
	u32 px_x, px_y, blk_x, blk_y, sg_x, sg_y, y_delta_accum;
	unsigned int i;

	if (!raw_w || !raw_h)
		return;

	if (vfe40_mesh_rolloff_calc_grid(raw_w, raw_h, &scale_cubic, &level,
					 &over_h, &over_v, &sgh, &sgv) < 0)
		return;

	/* Pack (R, Gr) then (B, Gb) in U13Q10 format */
	for (i = 0; i < CAMSS_VFE40_MESH_TABLE_SIZE; i++) {
		u32 r = min_t(u32, lsc->r[i], 0x1fff);
		u32 gr = min_t(u32, lsc->gr[i], 0x1fff);
		u32 b = min_t(u32, lsc->b[i], 0x1fff);
		u32 gb = min_t(u32, lsc->gb[i], 0x1fff);

		tbl[i] = r | (gr << 13);
		tbl[CAMSS_VFE40_MESH_TABLE_SIZE + i] = b | (gb << 13);
	}

	vfe40_dmi_write_u32(vfe, dmi_bank, tbl, ARRAY_SIZE(tbl));

	block_w = sgh * scale_cubic - 1;
	block_h = sgv * scale_cubic - 1;
	subgrid_x_delta = (1U << VFE40_MESH_ROLLOFF_X_DELTA_Q) / sgh;
	subgrid_y_delta = (1U << VFE40_MESH_ROLLOFF_Y_DELTA_Q) / sgv;

	px_x = over_h % sgh;
	px_y = over_v % sgv;
	blk_x = over_h / (sgh * scale_cubic);
	blk_y = over_v / (sgv * scale_cubic);
	sg_x = over_h / sgh;
	sg_y = over_v / sgv;
	y_delta_accum = px_y * subgrid_y_delta;

	writel_relaxed((lsc->pixel_offset & 0x1ff) | ((bank & 0x1) << 16),
		       vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x00);
	writel_relaxed((block_w & 0x1ff) | ((block_h & 0x1ff) << 9),
		       vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x04);
	writel_relaxed((subgrid_x_delta & 0x1ffff) |
		       ((subgrid_y_delta & 0x3ff) << 20) |
		       ((level & 0x3) << 30),
		       vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x08);
	writel_relaxed(((sgh - 1) & 0x1ff) | (((sgv - 1) & 0x1ff) << 9),
		       vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x0c);
	/* Right stripe registers unused in single-VFE mode */
	writel_relaxed(0, vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x10);
	writel_relaxed(0, vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x14);
	writel_relaxed(0, vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x18);
	writel_relaxed((blk_x & 0xf) | ((blk_y & 0xf) << 4) |
		       ((px_x & 0x1ff) << 8) | ((px_y & 0x1ff) << 20),
		       vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x1c);
	writel_relaxed((y_delta_accum & 0x1fff) |
		       ((sg_x & 0x7) << 16) | ((sg_y & 0x7) << 24),
		       vfe->base + VFE40_MESH_ROLLOFF_OFF + 0x20);
}

static void vfe40_isp_set_bpcc(struct vfe_device *vfe, u32 off,
			       const struct camss_vfe40_bpcc_cfg *cfg)
{
	writel_relaxed(cfg->fmin_threshold |
		       ((u32)cfg->fmax_threshold << 8) |
		       ((u32)cfg->gain << 16),
		       vfe->base + off + 0x00);
	writel_relaxed((cfg->r_offset_lo & 0x3ff) |
		       ((cfg->r_offset_hi & 0x3ff) << 10) |
		       ((cfg->gr_offset_lo & 0x3ff) << 20),
		       vfe->base + off + 0x04);
	writel_relaxed((cfg->gb_offset_lo & 0x3ff) |
		       ((cfg->gb_offset_hi & 0x3ff) << 10) |
		       ((cfg->gr_offset_hi & 0x3ff) << 20),
		       vfe->base + off + 0x08);
	writel_relaxed((cfg->b_offset_lo & 0x3ff) |
		       ((cfg->b_offset_hi & 0x3ff) << 10),
		       vfe->base + off + 0x0c);
}

static void vfe40_isp_set_abf(struct vfe_device *vfe,
			      const struct camss_vfe40_abf_cfg *cfg)
{
	unsigned int i;

	for (i = 0; i < CAMSS_VFE40_ABF2_WORDS; i++)
		writel_relaxed(cfg->regs[i],
			       vfe->base + VFE40_ABF2_CFG_OFF + i * 4);
}

static void vfe40_isp_update_demosaic_mix(struct vfe_device *vfe,
					  const struct vfe40_isp_state *state)
{
	u32 val = 0;

	if (state->bpc_en)
		val |= VFE40_DEMOSAIC_MIX_DBPC_EN;
	if (state->bcc_en)
		val |= VFE40_DEMOSAIC_MIX_DBCC_EN;
	if (state->abf_en)
		val |= VFE40_DEMOSAIC_MIX_ABF_EN;

	writel_relaxed(val, vfe->base + VFE40_DEMOSAIC_MIX_CFG_OFF);
}

static void vfe40_isp_set_demosaic(struct vfe_device *vfe,
				   const struct camss_vfe40_demosaic_cfg *dm)
{
	unsigned int i;

	writel_relaxed((dm->rg_gain & 0x1ff) | ((dm->bg_gain & 0x1ff) << 15),
		       vfe->base + VFE40_DEMOSAIC_WB_GAIN_OFF);
	writel_relaxed((dm->gr_gain & 0x1ff) | ((dm->gb_gain & 0x1ff) << 15),
		       vfe->base + VFE40_DEMOSAIC_WB_GAIN_OFF + 4);

	for (i = 0; i < CAMSS_VFE40_DEMOSAIC_CLASSIFIERS; i++)
		writel_relaxed(dm->classifiers[i],
			       vfe->base + VFE40_DEMOSAIC_CLASSIFIER_OFF + i * 4);

	writel_relaxed(dm->bl | ((u32)dm->bu << 8) | ((u32)(dm->gain & 0xfff) << 16),
		       vfe->base + VFE40_DEMOSAIC_INTERP_GAIN_OFF);
	writel_relaxed((dm->dblu & 0xfff) | ((u32)(dm->a & 0x3ff) << 12) |
		       ((u32)(dm->gain_offset & 0x3ff) << 22),
		       vfe->base + VFE40_DEMOSAIC_INTERP_GAIN_OFF + 4);
}

static void vfe40_isp_set_wb(struct vfe_device *vfe,
			     const struct camss_vfe40_wb_cfg *wb)
{
	u32 val;

	/* ch0 = G, ch1 = B, ch2 = R in U9Q7 */
	val = (wb->wb_g & 0x1ff) |
	      ((wb->wb_b & 0x1ff) << 9) |
	      ((wb->wb_r & 0x1ff) << 18);
	writel_relaxed(val, vfe->base + VFE40_WB_OFF);
}

static void vfe40_isp_set_ccm(struct vfe_device *vfe,
			      const struct camss_vfe40_ccm_cfg *ccm)
{
	/*
	 * Hardware expects GBR row/column order:
	 *   C0=M[1][1] C1=M[1][2] C2=M[1][0]
	 *   C3=M[2][1] C4=M[2][2] C5=M[2][0]
	 *   C6=M[0][1] C7=M[0][2] C8=M[0][0]
	 *   K0=off[1]  K1=off[2]  K2=off[0]
	 */
	writel_relaxed(ccm->matrix[1][1] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x00);
	writel_relaxed(ccm->matrix[1][2] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x04);
	writel_relaxed(ccm->matrix[1][0] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x08);
	writel_relaxed(ccm->matrix[2][1] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x0c);
	writel_relaxed(ccm->matrix[2][2] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x10);
	writel_relaxed(ccm->matrix[2][0] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x14);
	writel_relaxed(ccm->matrix[0][1] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x18);
	writel_relaxed(ccm->matrix[0][2] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x1c);
	writel_relaxed(ccm->matrix[0][0] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x20);
	writel_relaxed(ccm->offset[1] & 0x7ff, vfe->base + VFE40_COLOR_COR_OFF + 0x24);
	writel_relaxed(ccm->offset[2] & 0x7ff, vfe->base + VFE40_COLOR_COR_OFF + 0x28);
	writel_relaxed(ccm->offset[0] & 0x7ff, vfe->base + VFE40_COLOR_COR_OFF + 0x2c);
	writel_relaxed(ccm->q_factor & 0x3, vfe->base + VFE40_COLOR_COR_OFF + 0x30);
}

static void vfe40_isp_set_gamma(struct vfe_device *vfe,
				const struct camss_vfe40_gamma_cfg *gamma,
				u8 bank)
{
	static const u32 banks[3][2] = {
		{ VFE40_DMI_BANK_RGBLUT_CH0_0, VFE40_DMI_BANK_RGBLUT_CH0_1 },
		{ VFE40_DMI_BANK_RGBLUT_CH1_0, VFE40_DMI_BANK_RGBLUT_CH1_1 },
		{ VFE40_DMI_BANK_RGBLUT_CH2_0, VFE40_DMI_BANK_RGBLUT_CH2_1 },
	};
	u16 hw_lut[CAMSS_VFE40_GAMMA_ENTRIES];
	unsigned int ch, i;
	u32 sel = 0;

	for (ch = 0; ch < 3; ch++) {
		const u8 *src = gamma->lut[ch];

		for (i = 0; i < CAMSS_VFE40_GAMMA_ENTRIES; i++) {
			u16 next = (i + 1 < CAMSS_VFE40_GAMMA_ENTRIES) ?
				   src[i + 1] : 256;
			u16 delta = (next > src[i]) ? (next - src[i]) : 0;

			hw_lut[i] = ((delta & 0xff) << 8) | src[i];
		}
		vfe40_dmi_write_u16(vfe, banks[ch][bank & 0x1], hw_lut,
				    ARRAY_SIZE(hw_lut));
		if (bank & 0x1)
			sel |= BIT(ch);
	}

	writel_relaxed(sel, vfe->base + VFE40_RGB_LUT_OFF);
}

static void vfe40_isp_set_chroma_enhan(struct vfe_device *vfe,
				       const struct camss_vfe40_chroma_enhan_cfg *cv)
{
	writel_relaxed(cv->y_coeff[0] & 0xfff, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x00);
	writel_relaxed(cv->y_coeff[1] & 0xfff, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x04);
	writel_relaxed(cv->y_coeff[2] & 0xfff, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x08);
	writel_relaxed(cv->y_offset, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x0c);
	writel_relaxed((cv->ap & 0xfff) | ((cv->am & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x10);
	writel_relaxed((cv->bp & 0xfff) | ((cv->bm & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x14);
	writel_relaxed((cv->cp & 0xfff) | ((cv->cm & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x18);
	writel_relaxed((cv->dp & 0xfff) | ((cv->dm & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x1c);
	writel_relaxed((cv->kcb & 0x7ff) | ((cv->kcr & 0x7ff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x20);
}

void vfe40_isp_program_stats_bg(struct vfe_device *vfe,
				const struct camss_vfe40_stats_bg_cfg *cfg)
{
	u32 rw = cfg->rgn_width ? (cfg->rgn_width - 1) : 1;
	u32 rh = cfg->rgn_height ? (cfg->rgn_height - 1) : 1;
	u32 hn = cfg->h_num ? (cfg->h_num - 1) : 0;
	u32 vn = cfg->v_num ? (cfg->v_num - 1) : 0;

	writel_relaxed((cfg->h_offset & 0x1fff) | ((cfg->v_offset & 0xfff) << 16),
		       vfe->base + VFE40_BG_STATS_OFF + 0x00);
	writel_relaxed((rw & 0x1ff) | ((rh & 0xff) << 10) |
		       ((hn & 0x7f) << 18) | ((vn & 0x3f) << 25),
		       vfe->base + VFE40_BG_STATS_OFF + 0x04);
	writel_relaxed(cfg->r_max | ((u32)cfg->gr_max << 8) |
		       ((u32)cfg->b_max << 16) | ((u32)cfg->gb_max << 24),
		       vfe->base + VFE40_BG_STATS_OFF + 0x08);
}

void vfe40_isp_program_stats_bf(struct vfe_device *vfe,
				const struct camss_vfe40_stats_bf_cfg *cfg)
{
	u8 bank = vfe->isp ? (vfe->isp->bf_bank & 0x1) : 0;
	u32 dmi_bank = bank ? VFE42_DMI_BANK_BAF_RGN_IND_1 :
			      VFE42_DMI_BANK_BAF_RGN_IND_0;
	u64 rois[CAMSS_VFE40_BF_MAX_ROIS + 1];
	unsigned int n = 0, r, c, i;
	u32 fir_reg, baf_cfg;

	/* H1 FIR (13 signed 6-bit coefficients packed 4 per register) */
	for (i = 0; i < 3; i++) {
		fir_reg = ((cfg->h1_fir[i * 4 + 0] & 0x3f) << 0) |
			  ((cfg->h1_fir[i * 4 + 1] & 0x3f) << 8) |
			  ((cfg->h1_fir[i * 4 + 2] & 0x3f) << 16) |
			  ((cfg->h1_fir[i * 4 + 3] & 0x3f) << 24);
		writel_relaxed(fir_reg,
			       vfe->base + VFE42_STATS_BAF_H1_FIR_OFF + i * 4);
	}
	writel_relaxed(cfg->h1_fir[12] & 0x3f,
		       vfe->base + VFE42_STATS_BAF_H1_FIR_OFF + 12);

	/* H1 coring threshold + quadratic ramp LUT (bf_stats47_calc_coring) + gain */
	writel_relaxed(max_t(u32, cfg->h1_threshold, 16) & 0x1ffff,
		       vfe->base + VFE42_STATS_BAF_H1_CORING_OFF);
	writel_relaxed((0U << 0) | (0U << 6) | (0U << 12) | (0U << 18) | (1U << 24),
		       vfe->base + VFE42_STATS_BAF_H1_CORING_OFF + 4);
	writel_relaxed((1U << 0) | (2U << 6) | (3U << 12) | (4U << 18) | (5U << 24),
		       vfe->base + VFE42_STATS_BAF_H1_CORING_OFF + 8);
	writel_relaxed((6U << 0) | (7U << 6) | (9U << 12) | (10U << 18) | (12U << 24),
		       vfe->base + VFE42_STATS_BAF_H1_CORING_OFF + 12);
	writel_relaxed((14U << 0) | (16U << 6),
		       vfe->base + VFE42_STATS_BAF_H1_CORING_OFF + 16);
	writel_relaxed(max_t(u32, cfg->h1_gain, 1) & 0x3ff,
		       vfe->base + VFE42_STATS_BAF_CORING_GAIN_OFF);

	/* Pack ROI entries row-major into 64-bit DMI table (w-1, h-1 per bf_stats47.c) */
	for (r = 0; r < cfg->v_num && n < CAMSS_VFE40_BF_MAX_ROIS; r++) {
		u64 y = cfg->v_offset + r * cfg->rgn_height;
		u64 h = (cfg->rgn_height ? cfg->rgn_height - 1 : 0) & 0x1fff;

		for (c = 0; c < cfg->h_num && n < CAMSS_VFE40_BF_MAX_ROIS; c++) {
			u64 x = cfg->h_offset + c * cfg->rgn_width;
			u64 w = (cfg->rgn_width ? cfg->rgn_width - 1 : 0) & 0xfff;

			rois[n++] = ((x & 0x1fffULL) << 46) |
				    ((y & 0x1fffULL) << 31) |
				    (w << 15) | h;
		}
	}
	if (!n)
		return;

	/* BAF41 hardware requires duplicating the last ROI as end sentinel */
	rois[n] = rois[n - 1];
	n++;
	/*
	 * BAF41 64-bit DMI writes to bank 0x16/0x17 drop DMI_DATA_HI unless
	 * the BF CGC override (0x974 bit 10) is asserted.
	 */
	{
		u32 cgc = readl_relaxed(vfe->base + 0x974);

		if (!(cgc & BIT(10)))
			writel_relaxed(cgc | BIT(10), vfe->base + 0x974);
		vfe40_dmi_write_u64(vfe, dmi_bank, rois, n);
		if (!(cgc & BIT(10)))
			writel_relaxed(cgc, vfe->base + 0x974);
	}

	baf_cfg = VFE42_STATS_BAF_CFG_H1_FIR_EN;
	if (bank)
		baf_cfg |= VFE42_STATS_BAF_CFG_ROI_BANK_SEL;
	writel_relaxed(baf_cfg, vfe->base + VFE42_STATS_BAF_CFG_OFF);
}

void vfe40_isp_program_stats_bhist(struct vfe_device *vfe,
				   const struct camss_vfe40_stats_bhist_cfg *cfg)
{
	u32 hn = cfg->h_num ? (cfg->h_num - 1) : 0;
	u32 vn = cfg->v_num ? (cfg->v_num - 1) : 0;

	writel_relaxed((cfg->h_offset & 0x1fff) | ((cfg->v_offset & 0xfff) << 16),
		       vfe->base + VFE40_BHIST_STATS_OFF + 0x00);
	writel_relaxed((hn & 0xfff) | ((vn & 0xfff) << 12),
		       vfe->base + VFE40_BHIST_STATS_OFF + 0x04);
}

u32 vfe40_isp_module_cfg_bits(const struct vfe40_isp_state *state)
{
	/* Note: CHROMA_UPSAMPLE_EN (bit 3) must remain clear for Bayer input. */
	u32 val = VFE40_MODULE_CFG_DEMUX_EN |
		  VFE40_MODULE_CFG_SCALE_ENC_EN |
		  VFE40_MODULE_CFG_CROP_ENC_EN;

	if (state->lin_en)
		val |= VFE40_MODULE_CFG_BLACK_EN;
	if (state->lsc_en)
		val |= VFE40_MODULE_CFG_LENSROLLOFF_EN;
	if (state->demosaic_en)
		val |= VFE40_MODULE_CFG_DEMOSAIC_EN;
	if (state->wb_en)
		val |= VFE40_MODULE_CFG_WB_EN;
	if (state->ccm_en)
		val |= VFE40_MODULE_CFG_COLOR_CORRECT_EN;
	if (state->gamma_en)
		val |= VFE40_MODULE_CFG_RGB_LUT_EN;
	if (state->chroma_en)
		val |= VFE40_MODULE_CFG_CHROMA_ENHAN_EN;

	return val;
}

u32 vfe40_isp_configure(struct vfe_device *vfe,
			struct vfe40_isp_state *state)
{
	u32 stats_cfg;

	vfe40_isp_set_linearization(vfe, &state->lin, state->lin_bank);
	if (state->lsc_en)
		vfe40_isp_set_mesh_rolloff(vfe, &state->lsc,
					   state->frame_width,
					   state->frame_height,
					   state->lsc_bank);
	vfe40_isp_update_demosaic_mix(vfe, state);
	if (state->bpc_en)
		vfe40_isp_set_bpcc(vfe, VFE40_DBPC_CFG_OFF, &state->bpc);
	if (state->bcc_en)
		vfe40_isp_set_bpcc(vfe, VFE40_DBCC_CFG_OFF, &state->bcc);
	if (state->abf_en)
		vfe40_isp_set_abf(vfe, &state->abf);
	vfe40_isp_set_demosaic(vfe, &state->demosaic);
	vfe40_isp_set_wb(vfe, &state->wb);
	vfe40_isp_set_ccm(vfe, &state->ccm);
	vfe40_isp_set_gamma(vfe, &state->gamma, state->gamma_bank);
	vfe40_isp_set_chroma_enhan(vfe, &state->chroma);

	vfe40_isp_program_stats_bg(vfe, &state->stats_bg);
	vfe40_isp_program_stats_bf(vfe, &state->stats_bf);
	vfe40_isp_program_stats_bhist(vfe, &state->stats_bhist);

	stats_cfg = readl_relaxed(vfe->base + VFE40_STATS_CFG);
	stats_cfg |= VFE40_STATS_CFG_COLOR_CONV_EN |
		     VFE40_STATS_CFG_BAYER_HIST_SEL;
	writel_relaxed(stats_cfg, vfe->base + VFE40_STATS_CFG);

	return vfe40_isp_module_cfg_bits(state);
}

void vfe40_isp_disable(struct vfe_device *vfe)
{
	u32 stats_cfg = readl_relaxed(vfe->base + VFE40_STATS_CFG);

	stats_cfg &= ~(VFE40_STATS_CFG_COLOR_CONV_EN |
		       VFE40_STATS_CFG_BAYER_HIST_SEL);
	writel_relaxed(stats_cfg, vfe->base + VFE40_STATS_CFG);
}

static void vfe40_isp_update_module_bit(struct vfe_device *vfe, u32 bit, bool en)
{
	u32 val = readl_relaxed(vfe->base + VFE40_MODULE_CFG_OFF);

	if (en)
		val |= bit;
	else
		val &= ~bit;
	writel_relaxed(val, vfe->base + VFE40_MODULE_CFG_OFF);
}

static void vfe40_isp_apply_block(struct vfe_device *vfe,
				  struct vfe40_isp_state *state,
				  const struct v4l2_isp_block_header *hdr,
				  bool hw_active)
{
	bool disable = hdr->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE;
	bool enable = hdr->flags & V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;

	switch (hdr->type) {
	case CAMSS_VFE40_PARAM_BLK_LINEARIZATION: {
		const struct camss_vfe40_linearization_blk *blk =
			container_of(hdr, const struct camss_vfe40_linearization_blk, header);

		if (disable) {
			state->lin_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_BLACK_EN, false);
			break;
		}
		state->lin = blk->cfg;
		if (enable)
			state->lin_en = true;
		if (hw_active) {
			state->lin_bank ^= 1;
			vfe40_isp_set_linearization(vfe, &state->lin, state->lin_bank);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_BLACK_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_MESH_ROLLOFF: {
		const struct camss_vfe40_mesh_rolloff_blk *blk =
			container_of(hdr, const struct camss_vfe40_mesh_rolloff_blk, header);

		if (disable) {
			state->lsc_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_LENSROLLOFF_EN, false);
			break;
		}
		state->lsc = blk->cfg;
		if (enable)
			state->lsc_en = true;
		if (hw_active) {
			state->lsc_bank ^= 1;
			vfe40_isp_set_mesh_rolloff(vfe, &state->lsc,
						   state->frame_width,
						   state->frame_height,
						   state->lsc_bank);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_LENSROLLOFF_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_BPC: {
		const struct camss_vfe40_bpcc_blk *blk =
			container_of(hdr, const struct camss_vfe40_bpcc_blk, header);

		if (disable) {
			state->bpc_en = false;
		} else {
			state->bpc = blk->cfg;
			if (enable)
				state->bpc_en = true;
			if (hw_active)
				vfe40_isp_set_bpcc(vfe, VFE40_DBPC_CFG_OFF, &state->bpc);
		}
		if (hw_active)
			vfe40_isp_update_demosaic_mix(vfe, state);
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_BCC: {
		const struct camss_vfe40_bpcc_blk *blk =
			container_of(hdr, const struct camss_vfe40_bpcc_blk, header);

		if (disable) {
			state->bcc_en = false;
		} else {
			state->bcc = blk->cfg;
			if (enable)
				state->bcc_en = true;
			if (hw_active)
				vfe40_isp_set_bpcc(vfe, VFE40_DBCC_CFG_OFF, &state->bcc);
		}
		if (hw_active)
			vfe40_isp_update_demosaic_mix(vfe, state);
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_ABF: {
		const struct camss_vfe40_abf_blk *blk =
			container_of(hdr, const struct camss_vfe40_abf_blk, header);

		if (disable) {
			state->abf_en = false;
		} else {
			state->abf = blk->cfg;
			if (enable)
				state->abf_en = true;
			if (hw_active)
				vfe40_isp_set_abf(vfe, &state->abf);
		}
		if (hw_active)
			vfe40_isp_update_demosaic_mix(vfe, state);
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_DEMOSAIC: {
		const struct camss_vfe40_demosaic_blk *blk =
			container_of(hdr, const struct camss_vfe40_demosaic_blk, header);

		if (disable) {
			state->demosaic_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_DEMOSAIC_EN, false);
			break;
		}
		state->demosaic = blk->cfg;
		if (enable)
			state->demosaic_en = true;
		if (hw_active) {
			vfe40_isp_set_demosaic(vfe, &state->demosaic);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_DEMOSAIC_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_WB: {
		const struct camss_vfe40_wb_blk *blk =
			container_of(hdr, const struct camss_vfe40_wb_blk, header);

		if (disable) {
			state->wb_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_WB_EN, false);
			break;
		}
		state->wb = blk->cfg;
		if (enable)
			state->wb_en = true;
		if (hw_active) {
			vfe40_isp_set_wb(vfe, &state->wb);
			/* Keep demosaic WB ratio aligned unless overridden later in buffer */
			state->demosaic.rg_gain =
				clamp_t(u32, DIV_ROUND_CLOSEST((u32)state->wb.wb_r << 7,
							       max_t(u16, state->wb.wb_g, 1)), 1, 511);
			state->demosaic.bg_gain =
				clamp_t(u32, DIV_ROUND_CLOSEST((u32)state->wb.wb_b << 7,
							       max_t(u16, state->wb.wb_g, 1)), 1, 511);
			state->demosaic.gr_gain =
				clamp_t(u32, DIV_ROUND_CLOSEST((u32)state->wb.wb_g << 7,
							       max_t(u16, state->wb.wb_r, 1)), 1, 511);
			state->demosaic.gb_gain =
				clamp_t(u32, DIV_ROUND_CLOSEST((u32)state->wb.wb_g << 7,
							       max_t(u16, state->wb.wb_b, 1)), 1, 511);
			writel_relaxed((state->demosaic.rg_gain & 0x1ff) |
				       ((state->demosaic.bg_gain & 0x1ff) << 15),
				       vfe->base + VFE40_DEMOSAIC_WB_GAIN_OFF);
			writel_relaxed((state->demosaic.gr_gain & 0x1ff) |
				       ((state->demosaic.gb_gain & 0x1ff) << 15),
				       vfe->base + VFE40_DEMOSAIC_WB_GAIN_OFF + 4);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_WB_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_CCM: {
		const struct camss_vfe40_ccm_blk *blk =
			container_of(hdr, const struct camss_vfe40_ccm_blk, header);

		if (disable) {
			state->ccm_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_COLOR_CORRECT_EN, false);
			break;
		}
		state->ccm = blk->cfg;
		if (enable)
			state->ccm_en = true;
		if (hw_active) {
			vfe40_isp_set_ccm(vfe, &state->ccm);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_COLOR_CORRECT_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_GAMMA: {
		const struct camss_vfe40_gamma_blk *blk =
			container_of(hdr, const struct camss_vfe40_gamma_blk, header);

		if (disable) {
			state->gamma_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_RGB_LUT_EN, false);
			break;
		}
		state->gamma = blk->cfg;
		if (enable)
			state->gamma_en = true;
		if (hw_active) {
			state->gamma_bank ^= 1;
			vfe40_isp_set_gamma(vfe, &state->gamma, state->gamma_bank);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_RGB_LUT_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_CHROMA_ENHAN: {
		const struct camss_vfe40_chroma_enhan_blk *blk =
			container_of(hdr, const struct camss_vfe40_chroma_enhan_blk, header);

		if (disable) {
			state->chroma_en = false;
			if (hw_active)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_CHROMA_ENHAN_EN, false);
			break;
		}
		state->chroma = blk->cfg;
		if (enable)
			state->chroma_en = true;
		if (hw_active) {
			vfe40_isp_set_chroma_enhan(vfe, &state->chroma);
			if (enable)
				vfe40_isp_update_module_bit(vfe, VFE40_MODULE_CFG_CHROMA_ENHAN_EN, true);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_STATS_BG_CFG: {
		const struct camss_vfe40_stats_bg_cfg_blk *blk =
			container_of(hdr, const struct camss_vfe40_stats_bg_cfg_blk, header);

		state->stats_bg = blk->cfg;
		if (hw_active)
			vfe40_isp_program_stats_bg(vfe, &state->stats_bg);
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_STATS_BF_CFG: {
		const struct camss_vfe40_stats_bf_cfg_blk *blk =
			container_of(hdr, const struct camss_vfe40_stats_bf_cfg_blk, header);

		state->stats_bf = blk->cfg;
		if (hw_active) {
			state->bf_bank ^= 1;
			vfe40_isp_program_stats_bf(vfe, &state->stats_bf);
		}
		break;
	}
	case CAMSS_VFE40_PARAM_BLK_STATS_BHIST_CFG: {
		const struct camss_vfe40_stats_bhist_cfg_blk *blk =
			container_of(hdr, const struct camss_vfe40_stats_bhist_cfg_blk, header);

		state->stats_bhist = blk->cfg;
		if (hw_active)
			vfe40_isp_program_stats_bhist(vfe, &state->stats_bhist);
		break;
	}
	default:
		break;
	}
}

int vfe40_isp_apply_params_buf(struct vfe_device *vfe,
			       struct vfe40_isp_state *state,
			       const struct v4l2_isp_buffer *buf,
			       bool hw_active)
{
	u32 offset = 0;

	while (offset < buf->data_size) {
		const struct v4l2_isp_block_header *hdr =
			(const struct v4l2_isp_block_header *)(buf->data + offset);

		if (hdr->size < sizeof(*hdr) || offset + hdr->size > buf->data_size)
			return -EINVAL;

		vfe40_isp_apply_block(vfe, state, hdr, hw_active);
		offset += hdr->size;
	}

	return 0;
}
