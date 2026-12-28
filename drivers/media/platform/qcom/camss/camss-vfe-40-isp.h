/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe-40-isp.h
 *
 * Qualcomm MSM Camera Subsystem - VFE40 PIX Bayer ISP pipeline helpers
 */
#ifndef QC_MSM_CAMSS_VFE_40_ISP_H
#define QC_MSM_CAMSS_VFE_40_ISP_H

#include <linux/media/qcom/camss-vfe40-isp.h>
#include <linux/types.h>

struct vfe_device;

/* VFE40 MODULE_CFG (0x018) bits shared with stats engines */
#define VFE40_MODULE_CFG_BLACK_EN		BIT(0)
#define VFE40_MODULE_CFG_LENSROLLOFF_EN		BIT(1)
#define VFE40_MODULE_CFG_DEMUX_EN		BIT(2)
#define VFE40_MODULE_CFG_CHROMA_UPSAMPLE_EN	BIT(3)
#define VFE40_MODULE_CFG_DEMOSAIC_EN		BIT(4)
#define VFE40_MODULE_CFG_STATS_BE_EN		BIT(5)
#define VFE40_MODULE_CFG_STATS_BG_EN		BIT(6)
#define VFE40_MODULE_CFG_STATS_BF_EN		BIT(7)
#define VFE40_MODULE_CFG_STATS_AWB_EN		BIT(8)
#define VFE40_MODULE_CFG_STATS_RS_EN		BIT(9)
#define VFE40_MODULE_CFG_STATS_CS_EN		BIT(10)
#define VFE40_MODULE_CFG_WB_EN			BIT(11)
#define VFE40_MODULE_CFG_COLOR_CORRECT_EN	BIT(13)
#define VFE40_MODULE_CFG_RGB_LUT_EN		BIT(14)
#define VFE40_MODULE_CFG_STATS_IHIST_EN		BIT(15)
#define VFE40_MODULE_CFG_CHROMA_ENHAN_EN	BIT(17)
#define VFE40_MODULE_CFG_STATS_BHIST_EN		BIT(18)
#define VFE40_MODULE_CFG_SCALE_ENC_EN		BIT(23)
#define VFE40_MODULE_CFG_CROP_ENC_EN		BIT(27)

/* VFE40 STATS_CFG (0x888) bits */
#define VFE40_STATS_CFG				0x888
#define VFE40_STATS_CFG_COLOR_CONV_EN		BIT(0)
#define VFE40_STATS_CFG_BAYER_HIST_SEL		BIT(1)

struct vfe40_isp_state {
	u16 frame_width;
	u16 frame_height;

	/* Double-buffered DMI bank trackers (0 or 1) */
	u8 lin_bank;
	u8 lsc_bank;
	u8 gamma_bank;
	u8 bf_bank;

	/* Optional module enable states */
	bool lsc_en;
	bool bpc_en;
	bool bcc_en;
	bool abf_en;
	bool lin_en;
	bool demosaic_en;
	bool wb_en;
	bool ccm_en;
	bool gamma_en;
	bool chroma_en;

	struct camss_vfe40_linearization_cfg lin;
	struct camss_vfe40_mesh_rolloff_cfg lsc;
	struct camss_vfe40_bpcc_cfg bpc;
	struct camss_vfe40_bpcc_cfg bcc;
	struct camss_vfe40_abf_cfg abf;
	struct camss_vfe40_demosaic_cfg demosaic;
	struct camss_vfe40_wb_cfg wb;
	struct camss_vfe40_ccm_cfg ccm;
	struct camss_vfe40_gamma_cfg gamma;
	struct camss_vfe40_chroma_enhan_cfg chroma;

	struct camss_vfe40_stats_bg_cfg stats_bg;
	struct camss_vfe40_stats_bf_cfg stats_bf;
	struct camss_vfe40_stats_bhist_cfg stats_bhist;
};

bool vfe40_isp_is_bayer(u32 mbus_code);
u32 vfe40_isp_pixel_pattern(u32 mbus_code);
void vfe40_isp_demux_cfg(u32 mbus_code, u32 *even_cfg, u32 *odd_cfg);

void vfe40_isp_init_state(struct vfe40_isp_state *state);
void vfe40_isp_set_frame_size(struct vfe40_isp_state *state,
			      u16 width, u16 height);

u32 vfe40_isp_module_cfg_bits(const struct vfe40_isp_state *state);
u32 vfe40_isp_configure(struct vfe_device *vfe,
			struct vfe40_isp_state *state);
void vfe40_isp_disable(struct vfe_device *vfe);

void vfe40_isp_program_stats_bg(struct vfe_device *vfe,
				const struct camss_vfe40_stats_bg_cfg *cfg);
void vfe40_isp_program_stats_bf(struct vfe_device *vfe,
				const struct camss_vfe40_stats_bf_cfg *cfg);
void vfe40_isp_program_stats_bhist(struct vfe_device *vfe,
				   const struct camss_vfe40_stats_bhist_cfg *cfg);

int vfe40_isp_apply_params_buf(struct vfe_device *vfe,
			       struct vfe40_isp_state *state,
			       const struct v4l2_isp_buffer *buf,
			       bool hw_active);

#endif /* QC_MSM_CAMSS_VFE_40_ISP_H */
