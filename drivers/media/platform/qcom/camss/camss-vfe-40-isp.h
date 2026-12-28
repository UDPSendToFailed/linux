/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe-40-isp.h
 *
 * Qualcomm MSM Camera Subsystem - VFE40 PIX Bayer ISP pipeline helpers
 */
#ifndef QC_MSM_CAMSS_VFE_40_ISP_H
#define QC_MSM_CAMSS_VFE_40_ISP_H

#include <linux/types.h>

struct vfe_device;

#define VFE40_ISP_NUM_KNEE_POINTS	8
#define VFE40_ISP_GAMMA_ENTRIES		64
#define VFE40_ISP_DEMOSAIC_CLASSIFIERS	18

struct vfe40_isp_config {
	/* 12-bit black level / knee points (uniform across R, Gr, Gb, B) */
	u16 black_level;

	/* White balance gains in U9Q7 (1.0 = 128) */
	u16 wb_g;
	u16 wb_b;
	u16 wb_r;

	/* 3x3 CCM in RGB row-major order, S12Q7 (1.0 = 128) */
	s16 ccm[3][3];
	s16 ccm_offset[3];

	/* 64-entry 8-bit gamma LUT (shared across G, B, R) */
	u8 gamma[VFE40_ISP_GAMMA_ENTRIES];

	/* RGB-to-YCbCr coefficients in S12Q8 (1.0 = 256) */
	s16 y_coeff[3];
	u8 y_offset;
	s16 cv_ap, cv_am;
	s16 cv_bp, cv_bm;
	s16 cv_cp, cv_cm;
	s16 cv_dp, cv_dm;
	s16 cv_kcb, cv_kcr;
};

bool vfe40_isp_is_bayer(u32 mbus_code);
u32 vfe40_isp_pixel_pattern(u32 mbus_code);
void vfe40_isp_demux_cfg(u32 mbus_code, u32 *even_cfg, u32 *odd_cfg);

void vfe40_isp_default_config(struct vfe40_isp_config *cfg);
u32 vfe40_isp_configure(struct vfe_device *vfe,
			const struct vfe40_isp_config *cfg);
void vfe40_isp_disable(struct vfe_device *vfe);

#endif /* QC_MSM_CAMSS_VFE_40_ISP_H */
