// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-40-isp.c
 *
 * Qualcomm MSM Camera Subsystem - VFE40 PIX Bayer ISP pipeline
 *
 * Programs the VFE40 hardware Bayer pipeline (linearization/black level,
 * demosaic, white balance, color correction matrix, RGB gamma LUT, and
 * chroma enhance / RGB-to-YCbCr conversion) for PIX output.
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

/* VFE40 MODULE_CFG (0x018) bits */
#define VFE40_MODULE_CFG_BLACK_EN		BIT(0)
#define VFE40_MODULE_CFG_LENSROLLOFF_EN		BIT(1)
#define VFE40_MODULE_CFG_DEMUX_EN		BIT(2)
#define VFE40_MODULE_CFG_CHROMA_UPSAMPLE_EN	BIT(3)
#define VFE40_MODULE_CFG_DEMOSAIC_EN		BIT(4)
#define VFE40_MODULE_CFG_WB_EN			BIT(11)
#define VFE40_MODULE_CFG_COLOR_CORRECT_EN	BIT(13)
#define VFE40_MODULE_CFG_RGB_LUT_EN		BIT(14)
#define VFE40_MODULE_CFG_CHROMA_ENHAN_EN	BIT(17)
#define VFE40_MODULE_CFG_SCALE_ENC_EN		BIT(23)
#define VFE40_MODULE_CFG_CROP_ENC_EN		BIT(27)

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

/* Demosaic */
#define VFE40_DEMOSAIC_MIX_CFG_OFF		0x440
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

/* Stats / color conversion enable register */
#define VFE40_STATS_CFG				0x888
#define VFE40_STATS_CFG_COLOR_CONV_EN		BIT(0)

/* Direct Memory Interface (DMI) */
#define VFE40_DMI_CFG_OFF			0x910
#define VFE40_DMI_CFG_AUTO_INC			BIT(8)
#define VFE40_DMI_ADDR				0x914
#define VFE40_DMI_DATA_HI			0x918
#define VFE40_DMI_DATA_LO			0x91c

#define VFE40_DMI_BANK_BLACK_LUT_0		0x1
#define VFE40_DMI_BANK_RGBLUT_CH0_0		0x9
#define VFE40_DMI_BANK_RGBLUT_CH1_0		0xb
#define VFE40_DMI_BANK_RGBLUT_CH2_0		0xd

/*
 * Default demosaic classifier registers extracted from s5k4h5yc
 * Chromatix 0x0309 preview tuning (wk=0.1 -> 102 in Q10, bk=1,
 * tk={3, -2}, lk=0..8).
 */
static const u32 vfe40_default_classifiers[VFE40_ISP_DEMOSAIC_CLASSIFIERS] = {
	0x80003066, 0x81003066, 0x82003066, 0x83003066, 0x84003066, 0x85003066,
	0x86003066, 0x87003066, 0x88003066,
	0x803fe066, 0x813fe066, 0x823fe066, 0x833fe066, 0x843fe066, 0x853fe066,
	0x863fe066, 0x873fe066, 0x883fe066,
};

/*
 * Default 64-entry 8-bit gamma table extracted from s5k4h5yc
 * Chromatix 0x0309 preview tuning (g64[i] = g512[i * 8] >> 6).
 */
static const u8 vfe40_default_gamma[VFE40_ISP_GAMMA_ENTRIES] = {
	  2,  15,  28,  41,  56,  68,  79,  89,
	100, 109, 117, 125, 132, 139, 146, 152,
	157, 161, 166, 170, 175, 179, 183, 186,
	189, 193, 196, 198, 201, 204, 207, 210,
	212, 215, 218, 221, 223, 225, 227, 229,
	231, 232, 233, 234, 235, 236, 237, 238,
	239, 240, 241, 242, 243, 244, 245, 246,
	247, 248, 249, 250, 251, 253, 254, 255,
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

void vfe40_isp_default_config(struct vfe40_isp_config *cfg)
{
	/*
	 * Defaults derived from s5k4h5yc Chromatix 0x0309:
	 * - 12-bit black level 256 (10-bit pedestal 64 << 2)
	 * - Unity WB gains (1.0 in Q7 = 128)
	 * - D65 CCM in RGB row-major order, Q7
	 * - 64-entry gamma LUT
	 * - Full-range BT.601 RGB-to-YCbCr coefficients, Q8
	 */
	cfg->black_level = 256;

	cfg->wb_g = 128;
	cfg->wb_b = 128;
	cfg->wb_r = 128;

	/* D65 CCM: [[1.625, -0.576, -0.049], [-0.104, 1.337, -0.232], [0.118, -0.684, 1.566]] */
	cfg->ccm[0][0] = 208;
	cfg->ccm[0][1] = -74;
	cfg->ccm[0][2] = -6;
	cfg->ccm[1][0] = -13;
	cfg->ccm[1][1] = 171;
	cfg->ccm[1][2] = -30;
	cfg->ccm[2][0] = 15;
	cfg->ccm[2][1] = -88;
	cfg->ccm[2][2] = 200;
	cfg->ccm_offset[0] = 0;
	cfg->ccm_offset[1] = 0;
	cfg->ccm_offset[2] = 0;

	memcpy(cfg->gamma, vfe40_default_gamma, sizeof(cfg->gamma));

	/* BT.601 full-range luma: {0.299, 0.587, 0.114} in Q8 */
	cfg->y_coeff[0] = 77;
	cfg->y_coeff[1] = 150;
	cfg->y_coeff[2] = 29;
	cfg->y_offset = 0;

	/* BT.601 full-range chroma: a=0.5, b=-0.338, c=0.5, d=-0.162 in Q8 */
	cfg->cv_ap = 128;
	cfg->cv_am = 128;
	cfg->cv_bp = -87;
	cfg->cv_bm = -87;
	cfg->cv_cp = 128;
	cfg->cv_cm = 128;
	cfg->cv_dp = -41;
	cfg->cv_dm = -41;
	cfg->cv_kcb = 128;
	cfg->cv_kcr = 128;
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

static void vfe40_isp_set_linearization(struct vfe_device *vfe, u16 black_level)
{
	u32 lut[VFE40_LINEAR_TABLE_LEN];
	u16 kp[VFE40_ISP_NUM_KNEE_POINTS];
	u32 base[VFE40_ISP_NUM_KNEE_POINTS + 1];
	u32 delta[VFE40_ISP_NUM_KNEE_POINTS + 1];
	u32 span, slope_q9;
	unsigned int ch, i;

	black_level = min_t(u16, black_level, VFE40_LINEAR_MAX_VAL - 16);
	span = VFE40_LINEAR_MAX_VAL - black_level;

	/*
	 * Piecewise-linear black subtraction mapping [black_level, 4095]
	 * onto [0, 4095] with uniform knee points above black_level.
	 */
	kp[0] = black_level;
	for (i = 1; i < VFE40_ISP_NUM_KNEE_POINTS; i++)
		kp[i] = black_level + (span * i) / VFE40_ISP_NUM_KNEE_POINTS;

	slope_q9 = DIV_ROUND_CLOSEST(VFE40_LINEAR_MAX_VAL << VFE40_LINEAR_DELTA_Q,
				     span);
	base[0] = 0;
	delta[0] = 0;
	base[1] = 0;
	delta[1] = slope_q9;
	for (i = 2; i <= VFE40_ISP_NUM_KNEE_POINTS; i++) {
		base[i] = DIV_ROUND_CLOSEST((kp[i - 1] - black_level) *
					    VFE40_LINEAR_MAX_VAL, span);
		delta[i] = slope_q9;
	}

	/* lutBankSel = 0 */
	writel_relaxed(0, vfe->base + VFE40_LINEARIZATION_OFF);

	/* 4 channels (R, Gb, B, Gr), 4 packed knee-point regs each */
	for (ch = 0; ch < 4; ch++) {
		u32 off = VFE40_LINEARIZATION_OFF + 4 + ch * 16;

		for (i = 0; i < 4; i++) {
			u32 val = (kp[i * 2 + 1] & 0xfff) |
				  ((kp[i * 2] & 0xfff) << 16);

			writel_relaxed(val, vfe->base + off + i * 4);
		}
	}

	/* DMI table: 9 entries x 4 channels interleaved as (R, Gr, Gb, B) */
	for (i = 0; i < VFE40_ISP_NUM_KNEE_POINTS + 1; i++) {
		u32 entry = (base[i] & 0xfff) | ((delta[i] & 0x3ffff) << 12);

		lut[i * 4 + 0] = entry;
		lut[i * 4 + 1] = entry;
		lut[i * 4 + 2] = entry;
		lut[i * 4 + 3] = entry;
	}

	vfe40_dmi_write_u32(vfe, VFE40_DMI_BANK_BLACK_LUT_0, lut,
			    ARRAY_SIZE(lut));
}

static void vfe40_isp_set_demosaic(struct vfe_device *vfe,
				   const struct vfe40_isp_config *cfg)
{
	u32 rg, bg, gr, gb;
	unsigned int i;

	writel_relaxed(0, vfe->base + VFE40_DEMOSAIC_MIX_CFG_OFF);

	rg = clamp_t(u32, DIV_ROUND_CLOSEST((u32)cfg->wb_r << 7, cfg->wb_g), 1, 511);
	bg = clamp_t(u32, DIV_ROUND_CLOSEST((u32)cfg->wb_b << 7, cfg->wb_g), 1, 511);
	gr = clamp_t(u32, DIV_ROUND_CLOSEST((u32)cfg->wb_g << 7, cfg->wb_r), 1, 511);
	gb = clamp_t(u32, DIV_ROUND_CLOSEST((u32)cfg->wb_g << 7, cfg->wb_b), 1, 511);

	writel_relaxed((rg & 0x1ff) | ((bg & 0x1ff) << 15),
		       vfe->base + VFE40_DEMOSAIC_WB_GAIN_OFF);
	writel_relaxed((gr & 0x1ff) | ((gb & 0x1ff) << 15),
		       vfe->base + VFE40_DEMOSAIC_WB_GAIN_OFF + 4);

	for (i = 0; i < VFE40_ISP_DEMOSAIC_CLASSIFIERS; i++)
		writel_relaxed(vfe40_default_classifiers[i],
			       vfe->base + VFE40_DEMOSAIC_CLASSIFIER_OFF + i * 4);

	/*
	 * Interp G defaults from s5k4h5yc Chromatix 0x0309 (bL=0.0, aG=0.4):
	 * bl=0, bu=255, gain=128 (1.0 Q7), dblu=32 (1.0 Q5), a=26 (0.4 Q6),
	 * gain_offset=0.
	 */
	writel_relaxed(0 | (255 << 8) | (128 << 16),
		       vfe->base + VFE40_DEMOSAIC_INTERP_GAIN_OFF);
	writel_relaxed(32 | (26 << 12),
		       vfe->base + VFE40_DEMOSAIC_INTERP_GAIN_OFF + 4);
}

static void vfe40_isp_set_wb(struct vfe_device *vfe,
			     const struct vfe40_isp_config *cfg)
{
	u32 val;

	/* ch0 = G, ch1 = B, ch2 = R in U9Q7 */
	val = (cfg->wb_g & 0x1ff) |
	      ((cfg->wb_b & 0x1ff) << 9) |
	      ((cfg->wb_r & 0x1ff) << 18);
	writel_relaxed(val, vfe->base + VFE40_WB_OFF);
}

static void vfe40_isp_set_ccm(struct vfe_device *vfe,
			      const struct vfe40_isp_config *cfg)
{
	/*
	 * Hardware expects GBR row/column order:
	 *   C0=M[1][1] C1=M[1][2] C2=M[1][0]
	 *   C3=M[2][1] C4=M[2][2] C5=M[2][0]
	 *   C6=M[0][1] C7=M[0][2] C8=M[0][0]
	 *   K0=off[1]  K1=off[2]  K2=off[0]
	 *   coefQFactor=0 (Q7).
	 */
	writel_relaxed(cfg->ccm[1][1] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x00);
	writel_relaxed(cfg->ccm[1][2] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x04);
	writel_relaxed(cfg->ccm[1][0] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x08);
	writel_relaxed(cfg->ccm[2][1] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x0c);
	writel_relaxed(cfg->ccm[2][2] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x10);
	writel_relaxed(cfg->ccm[2][0] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x14);
	writel_relaxed(cfg->ccm[0][1] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x18);
	writel_relaxed(cfg->ccm[0][2] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x1c);
	writel_relaxed(cfg->ccm[0][0] & 0xfff, vfe->base + VFE40_COLOR_COR_OFF + 0x20);
	writel_relaxed(cfg->ccm_offset[1] & 0x7ff, vfe->base + VFE40_COLOR_COR_OFF + 0x24);
	writel_relaxed(cfg->ccm_offset[2] & 0x7ff, vfe->base + VFE40_COLOR_COR_OFF + 0x28);
	writel_relaxed(cfg->ccm_offset[0] & 0x7ff, vfe->base + VFE40_COLOR_COR_OFF + 0x2c);
	writel_relaxed(0, vfe->base + VFE40_COLOR_COR_OFF + 0x30);
}

static void vfe40_isp_set_gamma(struct vfe_device *vfe, const u8 *gamma)
{
	u16 hw_lut[VFE40_ISP_GAMMA_ENTRIES];
	unsigned int i;

	for (i = 0; i < VFE40_ISP_GAMMA_ENTRIES; i++) {
		u16 next = (i + 1 < VFE40_ISP_GAMMA_ENTRIES) ? gamma[i + 1] : 256;
		u16 delta = (next > gamma[i]) ? (next - gamma[i]) : 0;

		hw_lut[i] = ((delta & 0xff) << 8) | gamma[i];
	}

	/* Select bank 0 for CH0(G), CH1(B), CH2(R) */
	writel_relaxed(0, vfe->base + VFE40_RGB_LUT_OFF);

	vfe40_dmi_write_u16(vfe, VFE40_DMI_BANK_RGBLUT_CH0_0, hw_lut,
			    ARRAY_SIZE(hw_lut));
	vfe40_dmi_write_u16(vfe, VFE40_DMI_BANK_RGBLUT_CH1_0, hw_lut,
			    ARRAY_SIZE(hw_lut));
	vfe40_dmi_write_u16(vfe, VFE40_DMI_BANK_RGBLUT_CH2_0, hw_lut,
			    ARRAY_SIZE(hw_lut));
}

static void vfe40_isp_set_chroma_enhan(struct vfe_device *vfe,
				       const struct vfe40_isp_config *cfg)
{
	writel_relaxed(cfg->y_coeff[0] & 0xfff, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x00);
	writel_relaxed(cfg->y_coeff[1] & 0xfff, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x04);
	writel_relaxed(cfg->y_coeff[2] & 0xfff, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x08);
	writel_relaxed(cfg->y_offset, vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x0c);
	writel_relaxed((cfg->cv_ap & 0xfff) | ((cfg->cv_am & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x10);
	writel_relaxed((cfg->cv_bp & 0xfff) | ((cfg->cv_bm & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x14);
	writel_relaxed((cfg->cv_cp & 0xfff) | ((cfg->cv_cm & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x18);
	writel_relaxed((cfg->cv_dp & 0xfff) | ((cfg->cv_dm & 0xfff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x1c);
	writel_relaxed((cfg->cv_kcb & 0x7ff) | ((cfg->cv_kcr & 0x7ff) << 16),
		       vfe->base + VFE40_CHROMA_ENHAN_OFF + 0x20);
}

u32 vfe40_isp_configure(struct vfe_device *vfe,
			const struct vfe40_isp_config *cfg)
{
	u32 stats_cfg;

	vfe40_isp_set_linearization(vfe, cfg->black_level);
	vfe40_isp_set_demosaic(vfe, cfg);
	vfe40_isp_set_wb(vfe, cfg);
	vfe40_isp_set_ccm(vfe, cfg);
	vfe40_isp_set_gamma(vfe, cfg->gamma);
	vfe40_isp_set_chroma_enhan(vfe, cfg);

	stats_cfg = readl_relaxed(vfe->base + VFE40_STATS_CFG);
	stats_cfg |= VFE40_STATS_CFG_COLOR_CONV_EN;
	writel_relaxed(stats_cfg, vfe->base + VFE40_STATS_CFG);

	/*
	 * Note: CHROMA_UPSAMPLE_EN (bit 3) must remain clear for Bayer input.
	 */
	return VFE40_MODULE_CFG_BLACK_EN |
	       VFE40_MODULE_CFG_DEMUX_EN |
	       VFE40_MODULE_CFG_DEMOSAIC_EN |
	       VFE40_MODULE_CFG_WB_EN |
	       VFE40_MODULE_CFG_COLOR_CORRECT_EN |
	       VFE40_MODULE_CFG_RGB_LUT_EN |
	       VFE40_MODULE_CFG_CHROMA_ENHAN_EN |
	       VFE40_MODULE_CFG_SCALE_ENC_EN |
	       VFE40_MODULE_CFG_CROP_ENC_EN;
}

void vfe40_isp_disable(struct vfe_device *vfe)
{
	u32 stats_cfg = readl_relaxed(vfe->base + VFE40_STATS_CFG);

	stats_cfg &= ~VFE40_STATS_CFG_COLOR_CONV_EN;
	writel_relaxed(stats_cfg, vfe->base + VFE40_STATS_CFG);
}
