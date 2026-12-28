/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Qualcomm CAMSS VFE40 extensible ISP parameters and statistics ABI
 *
 * Reuses the generic V4L2 extensible ISP buffer/block framing defined in
 * <linux/media/v4l2-isp.h> (struct v4l2_isp_buffer, struct v4l2_isp_block_header).
 */

#ifndef _UAPI_QCOM_CAMSS_VFE40_ISP_H_
#define _UAPI_QCOM_CAMSS_VFE40_ISP_H_

#include <linux/media/v4l2-isp.h>
#include <linux/types.h>
#include <linux/videodev2.h>

#define V4L2_META_FMT_QCOM_VFE40_PARAMS	v4l2_fourcc('Q', 'V', '4', 'P')
#define V4L2_META_FMT_QCOM_VFE40_STATS	v4l2_fourcc('Q', 'V', '4', 'S')

#define CAMSS_VFE40_LIN_KNEE_POINTS	8
#define CAMSS_VFE40_LIN_SEGMENTS	9
#define CAMSS_VFE40_MESH_H_VERTICES	13
#define CAMSS_VFE40_MESH_V_VERTICES	10
#define CAMSS_VFE40_MESH_TABLE_SIZE	(CAMSS_VFE40_MESH_H_VERTICES * \
					 CAMSS_VFE40_MESH_V_VERTICES)
#define CAMSS_VFE40_DEMOSAIC_CLASSIFIERS	18
#define CAMSS_VFE40_ABF2_WORDS		45
#define CAMSS_VFE40_GAMMA_ENTRIES	64
#define CAMSS_VFE40_BF_MAX_ROIS		281
#define CAMSS_VFE40_BF_ENTRY_U64S	4
#define CAMSS_VFE40_BF_DATA_WORDS	(CAMSS_VFE40_BF_MAX_ROIS * \
					 CAMSS_VFE40_BF_ENTRY_U64S * 2)
#define CAMSS_VFE40_BF_FIR_COEFFS	13

#define CAMSS_VFE40_BG_MAX_H_NUM	64
#define CAMSS_VFE40_BG_MAX_V_NUM	48
#define CAMSS_VFE40_BG_WORDS_PER_RGN	6
#define CAMSS_VFE40_BG_DATA_WORDS	(CAMSS_VFE40_BG_MAX_H_NUM * \
					 CAMSS_VFE40_BG_MAX_V_NUM * \
					 CAMSS_VFE40_BG_WORDS_PER_RGN)

#define CAMSS_VFE40_BHIST_BINS		256
#define CAMSS_VFE40_BHIST_CHANNELS	4
#define CAMSS_VFE40_BHIST_DATA_WORDS	(CAMSS_VFE40_BHIST_BINS * \
					 CAMSS_VFE40_BHIST_CHANNELS)

enum camss_vfe40_param_block_type {
	CAMSS_VFE40_PARAM_BLK_LINEARIZATION = 0,
	CAMSS_VFE40_PARAM_BLK_MESH_ROLLOFF,
	CAMSS_VFE40_PARAM_BLK_BPC,
	CAMSS_VFE40_PARAM_BLK_BCC,
	CAMSS_VFE40_PARAM_BLK_DEMOSAIC,
	CAMSS_VFE40_PARAM_BLK_WB,
	CAMSS_VFE40_PARAM_BLK_CCM,
	CAMSS_VFE40_PARAM_BLK_GAMMA,
	CAMSS_VFE40_PARAM_BLK_CHROMA_ENHAN,
	CAMSS_VFE40_PARAM_BLK_STATS_BG_CFG,
	CAMSS_VFE40_PARAM_BLK_STATS_BF_CFG,
	CAMSS_VFE40_PARAM_BLK_STATS_BHIST_CFG,
	CAMSS_VFE40_PARAM_BLK_ABF,
	CAMSS_VFE40_PARAM_BLK_MAX
};

enum camss_vfe40_stats_block_type {
	CAMSS_VFE40_STATS_BLK_BG = 0,
	CAMSS_VFE40_STATS_BLK_BF,
	CAMSS_VFE40_STATS_BLK_BHIST,
	CAMSS_VFE40_STATS_BLK_MAX
};

/* Channel order for linearization: 0=R, 1=Gr, 2=Gb, 3=B */
struct camss_vfe40_linearization_cfg {
	__u16 kp[4][CAMSS_VFE40_LIN_KNEE_POINTS];
	__u16 base[4][CAMSS_VFE40_LIN_SEGMENTS];
	__u32 delta[4][CAMSS_VFE40_LIN_SEGMENTS];
} __attribute__((aligned(8)));

struct camss_vfe40_linearization_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_linearization_cfg cfg;
} __attribute__((aligned(8)));

/* 13x10 mesh lens shading correction gains in U13Q10 (1.0 = 1024) */
struct camss_vfe40_mesh_rolloff_cfg {
	__u16 r[CAMSS_VFE40_MESH_TABLE_SIZE];
	__u16 gr[CAMSS_VFE40_MESH_TABLE_SIZE];
	__u16 gb[CAMSS_VFE40_MESH_TABLE_SIZE];
	__u16 b[CAMSS_VFE40_MESH_TABLE_SIZE];
	__u16 pixel_offset;
	__u16 reserved;
} __attribute__((aligned(8)));

struct camss_vfe40_mesh_rolloff_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_mesh_rolloff_cfg cfg;
} __attribute__((aligned(8)));

/* Shared layout for DBPC40 (0x444) and DBCC40 (0x454) */
struct camss_vfe40_bpcc_cfg {
	__u8 fmin_threshold;
	__u8 fmax_threshold;
	__u16 gain;
	__u16 r_offset_lo;
	__u16 r_offset_hi;
	__u16 gr_offset_lo;
	__u16 gr_offset_hi;
	__u16 gb_offset_lo;
	__u16 gb_offset_hi;
	__u16 b_offset_lo;
	__u16 b_offset_hi;
	__u16 reserved;
} __attribute__((aligned(8)));

struct camss_vfe40_bpcc_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_bpcc_cfg cfg;
} __attribute__((aligned(8)));

struct camss_vfe40_demosaic_cfg {
	__u16 rg_gain;
	__u16 bg_gain;
	__u16 gr_gain;
	__u16 gb_gain;
	__u32 classifiers[CAMSS_VFE40_DEMOSAIC_CLASSIFIERS];
	__u8 bl;
	__u8 bu;
	__u16 gain;
	__u16 dblu;
	__u16 a;
	__u16 gain_offset;
	__u16 reserved;
} __attribute__((aligned(8)));

struct camss_vfe40_demosaic_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_demosaic_cfg cfg;
} __attribute__((aligned(8)));

/* White balance gains in U9Q7 (1.0 = 128) */
struct camss_vfe40_wb_cfg {
	__u16 wb_g;
	__u16 wb_b;
	__u16 wb_r;
	__u16 reserved;
} __attribute__((aligned(8)));

struct camss_vfe40_wb_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_wb_cfg cfg;
} __attribute__((aligned(8)));

/* 3x3 CCM in RGB row-major order, S12Q7 (q_factor=0) .. S12Q10 (q_factor=3) */
struct camss_vfe40_ccm_cfg {
	__s16 matrix[3][3];
	__s16 offset[3];
	__u8 q_factor;
	__u8 reserved[7];
} __attribute__((aligned(8)));

struct camss_vfe40_ccm_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_ccm_cfg cfg;
} __attribute__((aligned(8)));

/* 64-entry 8-bit gamma LUT per channel: 0=G, 1=B, 2=R */
struct camss_vfe40_gamma_cfg {
	__u8 lut[3][CAMSS_VFE40_GAMMA_ENTRIES];
} __attribute__((aligned(8)));

struct camss_vfe40_gamma_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_gamma_cfg cfg;
} __attribute__((aligned(8)));

/* RGB-to-YCbCr / chroma enhance coefficients in S12Q8 (1.0 = 256) */
struct camss_vfe40_chroma_enhan_cfg {
	__s16 y_coeff[3];
	__u8 y_offset;
	__u8 reserved;
	__s16 ap;
	__s16 am;
	__s16 bp;
	__s16 bm;
	__s16 cp;
	__s16 cm;
	__s16 dp;
	__s16 dm;
	__s16 kcb;
	__s16 kcr;
	__u32 pad;
} __attribute__((aligned(8)));

struct camss_vfe40_chroma_enhan_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_chroma_enhan_cfg cfg;
} __attribute__((aligned(8)));

struct camss_vfe40_stats_bg_cfg {
	__u16 h_offset;
	__u16 v_offset;
	__u16 rgn_width;
	__u16 rgn_height;
	__u8 h_num;
	__u8 v_num;
	__u8 r_max;
	__u8 gr_max;
	__u8 b_max;
	__u8 gb_max;
	__u16 reserved;
} __attribute__((aligned(8)));

struct camss_vfe40_stats_bg_cfg_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_stats_bg_cfg cfg;
} __attribute__((aligned(8)));

/* BAF41 (MSM8953 hybrid ISP42) AF statistics ROI & H1 FIR filter config */
struct camss_vfe40_stats_bf_cfg {
	__u16 h_offset;
	__u16 v_offset;
	__u16 rgn_width;
	__u16 rgn_height;
	__u8 h_num;
	__u8 v_num;
	__u16 h1_threshold;
	__u16 h1_gain;
	__s8 h1_fir[CAMSS_VFE40_BF_FIR_COEFFS];
	__u8 reserved[5];
} __attribute__((aligned(8)));

struct camss_vfe40_stats_bf_cfg_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_stats_bf_cfg cfg;
} __attribute__((aligned(8)));

struct camss_vfe40_stats_bhist_cfg {
	__u16 h_offset;
	__u16 v_offset;
	__u16 h_num;
	__u16 v_num;
} __attribute__((aligned(8)));

struct camss_vfe40_stats_bhist_cfg_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_stats_bhist_cfg cfg;
} __attribute__((aligned(8)));

/* Statistics output blocks */
struct camss_vfe40_stats_bg_blk {
	struct v4l2_isp_block_header header;
	__u16 h_num;
	__u16 v_num;
	__u16 rgn_width;
	__u16 rgn_height;
	__u32 data[CAMSS_VFE40_BG_DATA_WORDS];
} __attribute__((aligned(8)));

/*
 * BAF41 raw output: 4 x u64 per ROI (isp_pipeline42_parser_bf_stats layout):
 *   q[0]: bit 63 sel, bits [61:39] h1_cnt, bits [36:0] h1_sum
 *   q[1]: bits [39:0] h1_sharp
 *   q[2]: bits [61:39] v_cnt, bits [36:0] v_sum
 *   q[3]: bits [39:0] v_sharp
 */
struct camss_vfe40_stats_bf_blk {
	struct v4l2_isp_block_header header;
	__u16 num_rois;
	__u16 h_num;
	__u16 v_num;
	__u16 reserved;
	__u32 data[CAMSS_VFE40_BF_DATA_WORDS];
} __attribute__((aligned(8)));

struct camss_vfe40_stats_bhist_blk {
	struct v4l2_isp_block_header header;
	__u32 num_bins;
	__u32 reserved;
	__u32 data[CAMSS_VFE40_BHIST_DATA_WORDS];
} __attribute__((aligned(8)));

struct camss_vfe40_abf_cfg {
	__u32 regs[CAMSS_VFE40_ABF2_WORDS];
	__u32 reserved;
} __attribute__((aligned(8)));

struct camss_vfe40_abf_blk {
	struct v4l2_isp_block_header header;
	struct camss_vfe40_abf_cfg cfg;
} __attribute__((aligned(8)));

#define CAMSS_VFE40_PARAMS_MAX_DATA_SIZE (			\
	sizeof(struct camss_vfe40_linearization_blk) +		\
	sizeof(struct camss_vfe40_mesh_rolloff_blk) +		\
	sizeof(struct camss_vfe40_bpcc_blk) * 2 +		\
	sizeof(struct camss_vfe40_abf_blk) +			\
	sizeof(struct camss_vfe40_demosaic_blk) +		\
	sizeof(struct camss_vfe40_wb_blk) +			\
	sizeof(struct camss_vfe40_ccm_blk) +			\
	sizeof(struct camss_vfe40_gamma_blk) +			\
	sizeof(struct camss_vfe40_chroma_enhan_blk) +		\
	sizeof(struct camss_vfe40_stats_bg_cfg_blk) +		\
	sizeof(struct camss_vfe40_stats_bf_cfg_blk) +		\
	sizeof(struct camss_vfe40_stats_bhist_cfg_blk))

#define CAMSS_VFE40_PARAMS_MAX_BUF_SIZE				\
	(sizeof(struct v4l2_isp_buffer) + CAMSS_VFE40_PARAMS_MAX_DATA_SIZE)

#define CAMSS_VFE40_STATS_MAX_DATA_SIZE (			\
	sizeof(struct camss_vfe40_stats_bg_blk) +		\
	sizeof(struct camss_vfe40_stats_bf_blk) +		\
	sizeof(struct camss_vfe40_stats_bhist_blk))

#define CAMSS_VFE40_STATS_MAX_BUF_SIZE				\
	(sizeof(struct v4l2_isp_buffer) + CAMSS_VFE40_STATS_MAX_DATA_SIZE)

#endif /* _UAPI_QCOM_CAMSS_VFE40_ISP_H_ */
