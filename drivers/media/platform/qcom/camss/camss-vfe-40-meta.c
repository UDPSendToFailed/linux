// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-40-meta.c
 *
 * Qualcomm MSM Camera Subsystem - VFE40 extensible ISP params and stats nodes
 *
 * Exposes per-VFE V4L2 metadata video devices using the generic v4l2-isp
 * extensible block framing (<linux/media/v4l2-isp.h>):
 *   - msm_vfe{id}_params (V4L2_BUF_TYPE_META_OUTPUT, QV4P)
 *   - msm_vfe{id}_stats  (V4L2_BUF_TYPE_META_CAPTURE, QV4S)
 *
 * Drives the BG, BF, and BHIST hardware statistics ping-pong write masters
 * into coherent DMA buffers and serializes completed frames into userspace
 * metadata buffers from a workqueue.
 */

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/media/qcom/camss-vfe40-isp.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <media/media-entity.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-40-isp.h"
#include "camss-vfe-40-meta.h"

/* VFE40 registers used by stats ping-pong write masters */
#define VFE40_MODULE_CFG_OFF		0x018
#define VFE40_IRQ_MASK_0_OFF		0x028
#define VFE40_IRQ_MASK_1_OFF		0x02c
#define VFE40_BUS_CMD_OFF		0x04c
#define VFE40_STATS_BASE(idx)		(0x168 + 0x18 * (idx))
#define VFE40_BUS_PING_PONG_STATUS_OFF	0x268
#define VFE40_CGC_OVERRIDE_1_OFF	0x974

#define VFE40_NUM_STATS_TYPES		8
#define VFE40_UB_SIZE_8953		3072
#define VFE40_STATS_BURST_LEN_8953	2

#define VFE40_STATS_IDX_BG		1
#define VFE40_STATS_IDX_BF		2
#define VFE40_STATS_IDX_BHIST		7

enum vfe40_stats_eng {
	STATS_ENG_BG = 0,
	STATS_ENG_BF,
	STATS_ENG_BHIST,
	STATS_ENG_NUM
};

struct vfe40_stats_eng_desc {
	u8 hw_idx;
	u32 module_bit;
	u32 cgc_bit;
	size_t dma_size;
};

static const struct vfe40_stats_eng_desc vfe40_stats_descs[STATS_ENG_NUM] = {
	[STATS_ENG_BG] = {
		.hw_idx = VFE40_STATS_IDX_BG,
		.module_bit = VFE40_MODULE_CFG_STATS_BG_EN,
		.cgc_bit = BIT(9),
		.dma_size = CAMSS_VFE40_BG_DATA_WORDS * sizeof(u32),
	},
	[STATS_ENG_BF] = {
		.hw_idx = VFE40_STATS_IDX_BF,
		.module_bit = VFE40_MODULE_CFG_STATS_BF_EN,
		.cgc_bit = BIT(10),
		.dma_size = CAMSS_VFE40_BF_DATA_WORDS * sizeof(u32),
	},
	[STATS_ENG_BHIST] = {
		.hw_idx = VFE40_STATS_IDX_BHIST,
		.module_bit = VFE40_MODULE_CFG_STATS_BHIST_EN,
		.cgc_bit = BIT(15),
		.dma_size = CAMSS_VFE40_BHIST_DATA_WORDS * sizeof(u32),
	},
};

/* UB partition sizes matching downstream msm_vfe40_stats_cfg_ub() */
static const u16 vfe40_stats_ub_sizes[VFE40_NUM_STATS_TYPES] = {
	64,	/* BE */
	128,	/* BG */
	128,	/* BF */
	16,	/* AWB */
	8,	/* RS */
	16,	/* CS */
	16,	/* IHIST */
	16,	/* BHIST */
};

static const size_t vfe40_param_block_sizes[CAMSS_VFE40_PARAM_BLK_MAX] = {
	[CAMSS_VFE40_PARAM_BLK_LINEARIZATION] =
		sizeof(struct camss_vfe40_linearization_blk),
	[CAMSS_VFE40_PARAM_BLK_MESH_ROLLOFF] =
		sizeof(struct camss_vfe40_mesh_rolloff_blk),
	[CAMSS_VFE40_PARAM_BLK_BPC] =
		sizeof(struct camss_vfe40_bpcc_blk),
	[CAMSS_VFE40_PARAM_BLK_BCC] =
		sizeof(struct camss_vfe40_bpcc_blk),
	[CAMSS_VFE40_PARAM_BLK_DEMOSAIC] =
		sizeof(struct camss_vfe40_demosaic_blk),
	[CAMSS_VFE40_PARAM_BLK_WB] =
		sizeof(struct camss_vfe40_wb_blk),
	[CAMSS_VFE40_PARAM_BLK_CCM] =
		sizeof(struct camss_vfe40_ccm_blk),
	[CAMSS_VFE40_PARAM_BLK_GAMMA] =
		sizeof(struct camss_vfe40_gamma_blk),
	[CAMSS_VFE40_PARAM_BLK_CHROMA_ENHAN] =
		sizeof(struct camss_vfe40_chroma_enhan_blk),
	[CAMSS_VFE40_PARAM_BLK_STATS_BG_CFG] =
		sizeof(struct camss_vfe40_stats_bg_cfg_blk),
	[CAMSS_VFE40_PARAM_BLK_STATS_BF_CFG] =
		sizeof(struct camss_vfe40_stats_bf_cfg_blk),
	[CAMSS_VFE40_PARAM_BLK_STATS_BHIST_CFG] =
		sizeof(struct camss_vfe40_stats_bhist_cfg_blk),
	[CAMSS_VFE40_PARAM_BLK_ABF] =
		sizeof(struct camss_vfe40_abf_blk),
};

struct vfe40_meta_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head queue;
	void *kern_data;
};

struct vfe40_stats_dma_slot {
	void *cpu_addr;
	dma_addr_t dma_addr;
};

struct vfe40_meta {
	struct vfe_device *vfe;

	struct video_device params_vdev;
	struct media_pad params_pad;
	struct vb2_queue params_q;
	struct mutex params_lock;
	struct list_head params_pending;
	bool params_streaming;

	struct video_device stats_vdev;
	struct media_pad stats_pad;
	struct vb2_queue stats_q;
	struct mutex stats_lock;
	struct list_head stats_pending;
	bool stats_streaming;
	bool stats_hw_active;
	bool pix_streaming;
	bool wait_stats_stop;
	struct completion stats_stop_done;

	struct vfe40_stats_dma_slot dma[STATS_ENG_NUM][2];
	u32 got_mask;
	u32 active_mask;

	struct work_struct stats_work;
	bool work_ready;
	u8 work_slot[STATS_ENG_NUM];
	u32 work_seq;
	u64 work_ts;
	u32 stats_seq;
};

static inline void vfe40_reg_mod(struct vfe_device *vfe, u32 reg,
				 u32 mask, u32 val)
{
	u32 cur = readl_relaxed(vfe->base + reg);

	cur = (cur & ~mask) | (val & mask);
	writel_relaxed(cur, vfe->base + reg);
}

static void vfe40_stats_cfg_ub(struct vfe_device *vfe)
{
	u32 ub_offset = VFE40_UB_SIZE_8953;
	unsigned int i;

	for (i = 0; i < VFE40_NUM_STATS_TYPES; i++) {
		u32 reg;

		ub_offset -= vfe40_stats_ub_sizes[i];
		reg = (VFE40_STATS_BURST_LEN_8953 << 30) |
		      (ub_offset << 16) |
		      (vfe40_stats_ub_sizes[i] - 1);
		writel_relaxed(reg, vfe->base + VFE40_STATS_BASE(i) + 0x0c);
	}
}

static void vfe40_stats_hw_enable(struct vfe40_meta *meta)
{
	struct vfe_device *vfe = meta->vfe;
	u32 mod_bits = 0, cgc_bits = 0, irq0_bits = 0, irq1_bits = 0;
	u32 reload_bits = 0;
	unsigned int i;

	if (!meta->stats_streaming || !meta->pix_streaming ||
	    meta->stats_hw_active)
		return;

	for (i = 0; i < STATS_ENG_NUM; i++) {
		if (!meta->dma[i][0].dma_addr || !meta->dma[i][1].dma_addr) {
			dev_err_ratelimited(vfe->camss->dev,
					    "VFE40 stats eng %u missing DMA buffer\n",
					    i);
			return;
		}
	}

	vfe40_stats_cfg_ub(vfe);

	if (vfe->isp) {
		vfe40_isp_program_stats_bg(vfe, &vfe->isp->stats_bg);
		vfe40_isp_program_stats_bf(vfe, &vfe->isp->stats_bf);
		vfe40_isp_program_stats_bhist(vfe, &vfe->isp->stats_bhist);
	}

	meta->active_mask = 0;
	meta->got_mask = 0;

	for (i = 0; i < STATS_ENG_NUM; i++) {
		const struct vfe40_stats_eng_desc *d = &vfe40_stats_descs[i];
		u32 base = VFE40_STATS_BASE(d->hw_idx);

		writel_relaxed(meta->dma[i][0].dma_addr, vfe->base + base + 0x00);
		writel_relaxed(meta->dma[i][1].dma_addr, vfe->base + base + 0x04);
		writel_relaxed(0, vfe->base + base + 0x08);
		writel_relaxed(0xffffffff, vfe->base + base + 0x10);
		writel_relaxed(0xffffffff, vfe->base + base + 0x14);

		mod_bits |= d->module_bit;
		cgc_bits |= d->cgc_bit;
		irq0_bits |= BIT(16 + d->hw_idx);
		irq1_bits |= BIT(16 + d->hw_idx);
		reload_bits |= BIT(8 + d->hw_idx);
		meta->active_mask |= BIT(d->hw_idx);
	}

	vfe40_reg_mod(vfe, VFE40_CGC_OVERRIDE_1_OFF, cgc_bits, cgc_bits);
	vfe40_reg_mod(vfe, VFE40_IRQ_MASK_0_OFF, irq0_bits, irq0_bits);
	vfe40_reg_mod(vfe, VFE40_IRQ_MASK_1_OFF, irq1_bits, irq1_bits);
	vfe40_reg_mod(vfe, VFE40_STATS_CFG,
		      VFE40_STATS_CFG_BAYER_HIST_SEL,
		      VFE40_STATS_CFG_BAYER_HIST_SEL);
	vfe40_reg_mod(vfe, VFE40_MODULE_CFG_OFF, mod_bits, mod_bits);

	/* Ensure stats ping/pong and UB writes land before triggering BUS_CMD reload. */
	wmb();
	writel_relaxed(reload_bits, vfe->base + VFE40_BUS_CMD_OFF);
	/* Ensure BUS_CMD reload completes before proceeding. */
	wmb();

	meta->stats_hw_active = true;
}

static void vfe40_stats_hw_disable(struct vfe40_meta *meta)
{
	struct vfe_device *vfe = meta->vfe;
	u32 mod_bits = 0, cgc_bits = 0, irq0_bits = 0, irq1_bits = 0;
	unsigned int i;

	if (!meta->stats_hw_active)
		return;

	for (i = 0; i < STATS_ENG_NUM; i++) {
		const struct vfe40_stats_eng_desc *d = &vfe40_stats_descs[i];
		u32 base = VFE40_STATS_BASE(d->hw_idx);

		mod_bits |= d->module_bit;
		cgc_bits |= d->cgc_bit;
		irq0_bits |= BIT(16 + d->hw_idx);
		irq1_bits |= BIT(16 + d->hw_idx);

		writel_relaxed(0, vfe->base + base + 0x08);
		writel_relaxed(0, vfe->base + base + 0x10);
		writel_relaxed(0, vfe->base + base + 0x14);
	}

	vfe40_reg_mod(vfe, VFE40_MODULE_CFG_OFF, mod_bits, 0);
	vfe40_reg_mod(vfe, VFE40_IRQ_MASK_0_OFF, irq0_bits, 0);
	vfe40_reg_mod(vfe, VFE40_IRQ_MASK_1_OFF, irq1_bits, 0);
	vfe40_reg_mod(vfe, VFE40_CGC_OVERRIDE_1_OFF, cgc_bits, 0);

	meta->stats_hw_active = false;
	meta->got_mask = 0;
	meta->work_ready = false;
}

static void vfe40_stats_free_dma(struct vfe40_meta *meta)
{
	struct device *dev = meta->vfe->camss->dev;
	unsigned int i, s;

	for (i = 0; i < STATS_ENG_NUM; i++) {
		for (s = 0; s < 2; s++) {
			if (meta->dma[i][s].cpu_addr) {
				dma_free_coherent(dev,
						  vfe40_stats_descs[i].dma_size,
						  meta->dma[i][s].cpu_addr,
						  meta->dma[i][s].dma_addr);
				meta->dma[i][s].cpu_addr = NULL;
				meta->dma[i][s].dma_addr = 0;
			}
		}
	}
}

static int vfe40_stats_alloc_dma(struct vfe40_meta *meta)
{
	struct device *dev = meta->vfe->camss->dev;
	unsigned int i, s;

	for (i = 0; i < STATS_ENG_NUM; i++) {
		for (s = 0; s < 2; s++) {
			void *cpu;
			dma_addr_t dma;

			cpu = dma_alloc_coherent(dev,
						 vfe40_stats_descs[i].dma_size,
						 &dma, GFP_KERNEL);
			if (!cpu) {
				vfe40_stats_free_dma(meta);
				return -ENOMEM;
			}
			meta->dma[i][s].cpu_addr = cpu;
			meta->dma[i][s].dma_addr = dma;
		}
	}

	return 0;
}

static void vfe40_stats_work_fn(struct work_struct *work)
{
	struct vfe40_meta *meta = container_of(work, struct vfe40_meta,
					       stats_work);
	struct vfe_device *vfe = meta->vfe;
	struct vfe40_meta_buf *mbuf = NULL;
	struct v4l2_isp_buffer *isp_buf;
	struct camss_vfe40_stats_bg_blk *bg;
	struct camss_vfe40_stats_bf_blk *bf;
	struct camss_vfe40_stats_bhist_blk *bhist;
	u8 slot[STATS_ENG_NUM];
	u32 seq, bg_words, bf_words;
	u64 ts;
	unsigned long flags;
	u8 *dst;

	spin_lock_irqsave(&vfe->output_lock, flags);
	if (!meta->work_ready) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		return;
	}
	memcpy(slot, meta->work_slot, sizeof(slot));
	seq = meta->work_seq;
	ts = meta->work_ts;
	meta->work_ready = false;

	if (!list_empty(&meta->stats_pending)) {
		mbuf = list_first_entry(&meta->stats_pending,
					struct vfe40_meta_buf, queue);
		list_del(&mbuf->queue);
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (!mbuf)
		return;

	isp_buf = vb2_plane_vaddr(&mbuf->vb.vb2_buf, 0);
	if (!isp_buf) {
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		return;
	}

	isp_buf->version = V4L2_ISP_VERSION_V1;
	dst = isp_buf->data;

	bg = (struct camss_vfe40_stats_bg_blk *)dst;
	bg->header.type = CAMSS_VFE40_STATS_BLK_BG;
	bg->header.flags = 0;
	bg->header.size = sizeof(*bg);
	if (vfe->isp) {
		bg->h_num = vfe->isp->stats_bg.h_num;
		bg->v_num = vfe->isp->stats_bg.v_num;
		bg->rgn_width = vfe->isp->stats_bg.rgn_width;
		bg->rgn_height = vfe->isp->stats_bg.rgn_height;
	} else {
		bg->h_num = CAMSS_VFE40_BG_MAX_H_NUM;
		bg->v_num = CAMSS_VFE40_BG_MAX_V_NUM;
		bg->rgn_width = 0;
		bg->rgn_height = 0;
	}
	bg_words = min_t(u32, bg->h_num * bg->v_num * CAMSS_VFE40_BG_WORDS_PER_RGN,
			 CAMSS_VFE40_BG_DATA_WORDS);
	memcpy(bg->data, meta->dma[STATS_ENG_BG][slot[STATS_ENG_BG]].cpu_addr,
	       bg_words * sizeof(u32));
	dst += sizeof(*bg);

	bf = (struct camss_vfe40_stats_bf_blk *)dst;
	bf->header.type = CAMSS_VFE40_STATS_BLK_BF;
	bf->header.flags = 0;
	bf->header.size = sizeof(*bf);
	if (vfe->isp) {
		bf->h_num = vfe->isp->stats_bf.h_num;
		bf->v_num = vfe->isp->stats_bf.v_num;
		bf->num_rois = min_t(u16, bf->h_num * bf->v_num,
				     CAMSS_VFE40_BF_MAX_ROIS);
	} else {
		bf->h_num = 0;
		bf->v_num = 0;
		bf->num_rois = 0;
	}
	bf->reserved = 0;
	bf_words = bf->num_rois * CAMSS_VFE40_BF_ENTRY_U64S * 2;
	memcpy(bf->data, meta->dma[STATS_ENG_BF][slot[STATS_ENG_BF]].cpu_addr,
	       bf_words * sizeof(u32));
	dst += sizeof(*bf);

	bhist = (struct camss_vfe40_stats_bhist_blk *)dst;
	bhist->header.type = CAMSS_VFE40_STATS_BLK_BHIST;
	bhist->header.flags = 0;
	bhist->header.size = sizeof(*bhist);
	bhist->num_bins = CAMSS_VFE40_BHIST_BINS;
	bhist->reserved = 0;
	memcpy(bhist->data,
	       meta->dma[STATS_ENG_BHIST][slot[STATS_ENG_BHIST]].cpu_addr,
	       CAMSS_VFE40_BHIST_DATA_WORDS * sizeof(u32));

	isp_buf->data_size = CAMSS_VFE40_STATS_MAX_DATA_SIZE;
	vb2_set_plane_payload(&mbuf->vb.vb2_buf, 0,
			      CAMSS_VFE40_STATS_MAX_BUF_SIZE);
	mbuf->vb.sequence = seq;
	mbuf->vb.vb2_buf.timestamp = ts;
	mbuf->vb.field = V4L2_FIELD_NONE;
	vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

/* ---------- Params validation ---------- */

static int vfe40_validate_params_buf(struct device *dev,
				     const struct v4l2_isp_buffer *buf,
				     size_t bytesused)
{
	u32 offset = 0;

	if (bytesused < sizeof(*buf))
		return -EINVAL;
	if (buf->version != V4L2_ISP_VERSION_V1)
		return -EINVAL;
	if (buf->data_size > bytesused - sizeof(*buf))
		return -EINVAL;

	while (offset < buf->data_size) {
		const struct v4l2_isp_block_header *hdr =
			(const struct v4l2_isp_block_header *)(buf->data + offset);
		size_t expected;

		if (buf->data_size - offset < sizeof(*hdr))
			return -EINVAL;
		if (hdr->type >= CAMSS_VFE40_PARAM_BLK_MAX)
			return -EINVAL;
		expected = vfe40_param_block_sizes[hdr->type];
		if (hdr->size != expected || buf->data_size - offset < expected)
			return -EINVAL;
		if ((hdr->flags & V4L2_ISP_PARAMS_FL_BLOCK_ENABLE) &&
		    (hdr->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE))
			return -EINVAL;

		offset += hdr->size;
	}

	return 0;
}

/* ---------- Params vb2 ops ---------- */

static int vfe40_params_queue_setup(struct vb2_queue *q,
				    unsigned int *num_buffers,
				    unsigned int *num_planes,
				    unsigned int sizes[],
				    struct device *alloc_devs[])
{
	if (*num_planes)
		return sizes[0] < CAMSS_VFE40_PARAMS_MAX_BUF_SIZE ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = CAMSS_VFE40_PARAMS_MAX_BUF_SIZE;
	return 0;
}

static int vfe40_params_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe40_meta_buf *mbuf = container_of(vbuf, struct vfe40_meta_buf, vb);

	mbuf->kern_data = kzalloc(CAMSS_VFE40_PARAMS_MAX_BUF_SIZE, GFP_KERNEL);
	return mbuf->kern_data ? 0 : -ENOMEM;
}

static void vfe40_params_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe40_meta_buf *mbuf = container_of(vbuf, struct vfe40_meta_buf, vb);

	kfree(mbuf->kern_data);
	mbuf->kern_data = NULL;
}

static int vfe40_params_buf_prepare(struct vb2_buffer *vb)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe40_meta_buf *mbuf = container_of(vbuf, struct vfe40_meta_buf, vb);
	size_t bytesused = vb2_get_plane_payload(vb, 0);
	const void *src = vb2_plane_vaddr(vb, 0);

	if (!src || bytesused < sizeof(struct v4l2_isp_buffer) ||
	    bytesused > CAMSS_VFE40_PARAMS_MAX_BUF_SIZE)
		return -EINVAL;

	/* Copy into kernel-only memory before validating (matches v4l2-isp contract). */
	memcpy(mbuf->kern_data, src, bytesused);

	return vfe40_validate_params_buf(meta->vfe->camss->dev,
					 mbuf->kern_data, bytesused);
}

static void vfe40_params_buf_queue(struct vb2_buffer *vb)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(vb->vb2_queue);
	struct vfe_device *vfe = meta->vfe;
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe40_meta_buf *mbuf = container_of(vbuf, struct vfe40_meta_buf, vb);
	unsigned long flags;
	bool apply_now = false;

	spin_lock_irqsave(&vfe->output_lock, flags);
	if (meta->pix_streaming) {
		list_add_tail(&mbuf->queue, &meta->params_pending);
	} else {
		if (vfe->isp)
			vfe40_isp_apply_params_buf(vfe, vfe->isp,
						   mbuf->kern_data, false);
		apply_now = true;
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (apply_now)
		vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
}

static int vfe40_params_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(q);
	unsigned long flags;

	spin_lock_irqsave(&meta->vfe->output_lock, flags);
	meta->params_streaming = true;
	spin_unlock_irqrestore(&meta->vfe->output_lock, flags);
	return 0;
}

static void vfe40_params_stop_streaming(struct vb2_queue *q)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(q);
	struct vfe40_meta_buf *mbuf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&meta->vfe->output_lock, flags);
	meta->params_streaming = false;
	list_for_each_entry_safe(mbuf, tmp, &meta->params_pending, queue) {
		list_del(&mbuf->queue);
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&meta->vfe->output_lock, flags);
}

static const struct vb2_ops vfe40_params_vb2_ops = {
	.queue_setup = vfe40_params_queue_setup,
	.buf_init = vfe40_params_buf_init,
	.buf_cleanup = vfe40_params_buf_cleanup,
	.buf_prepare = vfe40_params_buf_prepare,
	.buf_queue = vfe40_params_buf_queue,
	.start_streaming = vfe40_params_start_streaming,
	.stop_streaming = vfe40_params_stop_streaming,
};

/* ---------- Stats vb2 ops ---------- */

static int vfe40_stats_queue_setup(struct vb2_queue *q,
				   unsigned int *num_buffers,
				   unsigned int *num_planes,
				   unsigned int sizes[],
				   struct device *alloc_devs[])
{
	if (*num_planes)
		return sizes[0] < CAMSS_VFE40_STATS_MAX_BUF_SIZE ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = CAMSS_VFE40_STATS_MAX_BUF_SIZE;
	return 0;
}

static int vfe40_stats_buf_prepare(struct vb2_buffer *vb)
{
	if (vb2_plane_size(vb, 0) < CAMSS_VFE40_STATS_MAX_BUF_SIZE)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, CAMSS_VFE40_STATS_MAX_BUF_SIZE);
	return 0;
}

static void vfe40_stats_buf_queue(struct vb2_buffer *vb)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe40_meta_buf *mbuf = container_of(vbuf, struct vfe40_meta_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&meta->vfe->output_lock, flags);
	list_add_tail(&mbuf->queue, &meta->stats_pending);
	spin_unlock_irqrestore(&meta->vfe->output_lock, flags);
}

static int vfe40_stats_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(q);
	struct vfe_device *vfe = meta->vfe;
	unsigned long flags;
	int ret;

	ret = vfe40_stats_alloc_dma(meta);
	if (ret < 0)
		goto err_flush;

	spin_lock_irqsave(&vfe->output_lock, flags);
	meta->stats_streaming = true;
	meta->stats_seq = 0;
	if (meta->pix_streaming) {
		vfe40_stats_hw_enable(meta);
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return 0;

err_flush:
	{
		struct vfe40_meta_buf *mbuf, *tmp;

		spin_lock_irqsave(&vfe->output_lock, flags);
		list_for_each_entry_safe(mbuf, tmp, &meta->stats_pending, queue) {
			list_del(&mbuf->queue);
			vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_QUEUED);
		}
		spin_unlock_irqrestore(&vfe->output_lock, flags);
	}
	return ret;
}

static void vfe40_stats_stop_streaming(struct vb2_queue *q)
{
	struct vfe40_meta *meta = vb2_get_drv_priv(q);
	struct vfe_device *vfe = meta->vfe;
	struct vfe40_meta_buf *mbuf, *tmp;
	unsigned long flags;
	bool wait_ru = false;

	spin_lock_irqsave(&vfe->output_lock, flags);
	meta->stats_streaming = false;
	if (meta->stats_hw_active) {
		vfe40_stats_hw_disable(meta);
		reinit_completion(&meta->stats_stop_done);
		meta->wait_stats_stop = true;
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
		wait_ru = true;
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (wait_ru) {
		if (!wait_for_completion_timeout(&meta->stats_stop_done,
						 msecs_to_jiffies(500))) {
			spin_lock_irqsave(&vfe->output_lock, flags);
			meta->wait_stats_stop = false;
			spin_unlock_irqrestore(&vfe->output_lock, flags);
			dev_warn_ratelimited(vfe->camss->dev,
					     "VFE40 stats stop reg_update timeout\n");
		}
	}

	cancel_work_sync(&meta->stats_work);
	vfe40_stats_free_dma(meta);

	spin_lock_irqsave(&vfe->output_lock, flags);
	list_for_each_entry_safe(mbuf, tmp, &meta->stats_pending, queue) {
		list_del(&mbuf->queue);
		vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

static const struct vb2_ops vfe40_stats_vb2_ops = {
	.queue_setup = vfe40_stats_queue_setup,
	.buf_prepare = vfe40_stats_buf_prepare,
	.buf_queue = vfe40_stats_buf_queue,
	.start_streaming = vfe40_stats_start_streaming,
	.stop_streaming = vfe40_stats_stop_streaming,
};

/* ---------- V4L2 ioctl ops ---------- */

static int vfe40_querycap_common(struct vfe40_meta *meta,
				 struct v4l2_capability *cap, u32 caps)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm Camera Subsystem", sizeof(cap->card));
	cap->capabilities = caps | V4L2_CAP_STREAMING | V4L2_CAP_DEVICE_CAPS;
	cap->device_caps = caps | V4L2_CAP_STREAMING;
	return 0;
}

static int vfe40_params_querycap(struct file *file, void *fh,
				 struct v4l2_capability *cap)
{
	return vfe40_querycap_common(video_drvdata(file), cap,
				     V4L2_CAP_META_OUTPUT);
}

static int vfe40_stats_querycap(struct file *file, void *fh,
				struct v4l2_capability *cap)
{
	return vfe40_querycap_common(video_drvdata(file), cap,
				     V4L2_CAP_META_CAPTURE);
}

static int vfe40_params_enum_fmt(struct file *file, void *fh,
				 struct v4l2_fmtdesc *f)
{
	if (f->index > 0 || f->type != V4L2_BUF_TYPE_META_OUTPUT)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_QCOM_VFE40_PARAMS;
	strscpy(f->description, "QCOM VFE40 ISP params",
		sizeof(f->description));
	return 0;
}

static int vfe40_params_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	if (f->type != V4L2_BUF_TYPE_META_OUTPUT)
		return -EINVAL;
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_VFE40_PARAMS;
	f->fmt.meta.buffersize = CAMSS_VFE40_PARAMS_MAX_BUF_SIZE;
	return 0;
}

static int vfe40_stats_enum_fmt(struct file *file, void *fh,
				struct v4l2_fmtdesc *f)
{
	if (f->index > 0 || f->type != V4L2_BUF_TYPE_META_CAPTURE)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_QCOM_VFE40_STATS;
	strscpy(f->description, "QCOM VFE40 ISP stats",
		sizeof(f->description));
	return 0;
}

static int vfe40_stats_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	if (f->type != V4L2_BUF_TYPE_META_CAPTURE)
		return -EINVAL;
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_VFE40_STATS;
	f->fmt.meta.buffersize = CAMSS_VFE40_STATS_MAX_BUF_SIZE;
	return 0;
}

static const struct v4l2_ioctl_ops vfe40_params_ioctl_ops = {
	.vidioc_querycap = vfe40_params_querycap,
	.vidioc_enum_fmt_meta_out = vfe40_params_enum_fmt,
	.vidioc_g_fmt_meta_out = vfe40_params_fmt,
	.vidioc_s_fmt_meta_out = vfe40_params_fmt,
	.vidioc_try_fmt_meta_out = vfe40_params_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_ioctl_ops vfe40_stats_ioctl_ops = {
	.vidioc_querycap = vfe40_stats_querycap,
	.vidioc_enum_fmt_meta_cap = vfe40_stats_enum_fmt,
	.vidioc_g_fmt_meta_cap = vfe40_stats_fmt,
	.vidioc_s_fmt_meta_cap = vfe40_stats_fmt,
	.vidioc_try_fmt_meta_cap = vfe40_stats_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations vfe40_meta_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/* ---------- VFE lifecycle hooks ---------- */

u32 vfe40_meta_module_cfg_bits(struct vfe_device *vfe)
{
	struct vfe40_meta *meta = vfe->meta;
	u32 bits = 0;
	unsigned int i;

	if (!meta || !meta->stats_hw_active)
		return 0;

	for (i = 0; i < STATS_ENG_NUM; i++)
		bits |= vfe40_stats_descs[i].module_bit;

	return bits;
}

void vfe40_meta_pix_start(struct vfe_device *vfe)
{
	struct vfe40_meta *meta = vfe->meta;

	if (!meta)
		return;

	meta->pix_streaming = true;
	if (meta->stats_streaming)
		vfe40_stats_hw_enable(meta);
}

void vfe40_meta_pix_stop(struct vfe_device *vfe)
{
	struct vfe40_meta *meta = vfe->meta;

	if (!meta)
		return;

	meta->pix_streaming = false;
	if (meta->stats_hw_active)
		vfe40_stats_hw_disable(meta);
	if (meta->wait_stats_stop) {
		meta->wait_stats_stop = false;
		complete_all(&meta->stats_stop_done);
	}
}

void vfe40_meta_on_reg_update(struct vfe_device *vfe)
{
	struct vfe40_meta *meta = vfe->meta;

	if (!meta || !meta->wait_stats_stop)
		return;

	meta->wait_stats_stop = false;
	complete_all(&meta->stats_stop_done);
}

void vfe40_meta_on_sof(struct vfe_device *vfe)
{
	struct vfe40_meta *meta = vfe->meta;
	struct vfe40_meta_buf *mbuf;

	if (!meta || !vfe->isp || list_empty(&meta->params_pending))
		return;

	if (vfe->line[VFE_LINE_PIX].output.state == VFE_OUTPUT_STOPPING)
		return;

	mbuf = list_first_entry(&meta->params_pending,
				struct vfe40_meta_buf, queue);
	list_del(&mbuf->queue);

	vfe40_isp_apply_params_buf(vfe, vfe->isp, mbuf->kern_data, true);
	vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);

	mbuf->vb.sequence = vfe->line[VFE_LINE_PIX].output.sequence;
	mbuf->vb.vb2_buf.timestamp = ktime_get_ns();
	mbuf->vb.field = V4L2_FIELD_NONE;
	vb2_buffer_done(&mbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

void vfe40_meta_on_stats_irq(struct vfe_device *vfe, u32 irq_status0)
{
	struct vfe40_meta *meta = vfe->meta;
	u32 pp, stats_irq;
	unsigned int i;

	if (!meta || !meta->stats_hw_active)
		return;

	stats_irq = (irq_status0 >> 16) & 0xff;
	if (!(stats_irq & meta->active_mask))
		return;

	pp = readl_relaxed(vfe->base + VFE40_BUS_PING_PONG_STATUS_OFF);
	for (i = 0; i < STATS_ENG_NUM; i++) {
		u8 hw_idx = vfe40_stats_descs[i].hw_idx;

		if (stats_irq & BIT(hw_idx)) {
			u8 hw_writing = (pp >> (8 + hw_idx)) & 0x1;

			meta->work_slot[i] = !hw_writing;
			meta->got_mask |= BIT(hw_idx);
		}
	}

	if ((meta->got_mask & meta->active_mask) == meta->active_mask) {
		meta->got_mask = 0;
		meta->work_seq = meta->stats_seq++;
		meta->work_ts = ktime_get_ns();
		meta->work_ready = true;
		schedule_work(&meta->stats_work);
	}
}

static int vfe40_params_link_validate(struct media_link *link)
{
	return link->sink->index == MSM_VFE_PAD_PARAMS ? 0 : -EINVAL;
}

static const struct media_entity_operations vfe40_params_media_ops = {
	.link_validate = vfe40_params_link_validate,
};

int vfe40_meta_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev)
{
	struct v4l2_subdev *pix_sd = &vfe->line[VFE_LINE_PIX].subdev;
	struct device *dev = vfe->camss->dev;
	struct vfe40_meta *meta;
	int ret;

	meta = kzalloc_obj(*meta, GFP_KERNEL);
	if (!meta)
		return -ENOMEM;

	meta->vfe = vfe;
	mutex_init(&meta->params_lock);
	mutex_init(&meta->stats_lock);
	INIT_LIST_HEAD(&meta->params_pending);
	INIT_LIST_HEAD(&meta->stats_pending);
	INIT_WORK(&meta->stats_work, vfe40_stats_work_fn);
	init_completion(&meta->stats_stop_done);

	/* Params video device (META_OUTPUT -> pix subdev pad 2) */
	meta->params_q.type = V4L2_BUF_TYPE_META_OUTPUT;
	meta->params_q.io_modes = VB2_MMAP | VB2_DMABUF | VB2_USERPTR;
	meta->params_q.drv_priv = meta;
	meta->params_q.buf_struct_size = sizeof(struct vfe40_meta_buf);
	meta->params_q.ops = &vfe40_params_vb2_ops;
	meta->params_q.mem_ops = &vb2_vmalloc_memops;
	meta->params_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	meta->params_q.lock = &meta->params_lock;
	meta->params_q.dev = dev;
	ret = vb2_queue_init(&meta->params_q);
	if (ret < 0)
		goto err_free;

	meta->params_pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&meta->params_vdev.entity, 1,
				     &meta->params_pad);
	if (ret < 0)
		goto err_params_q;

	snprintf(meta->params_vdev.name, sizeof(meta->params_vdev.name),
		 "msm_vfe%d_params", vfe->id);
	meta->params_vdev.fops = &vfe40_meta_fops;
	meta->params_vdev.ioctl_ops = &vfe40_params_ioctl_ops;
	meta->params_vdev.release = video_device_release_empty;
	meta->params_vdev.v4l2_dev = v4l2_dev;
	meta->params_vdev.queue = &meta->params_q;
	meta->params_vdev.lock = &meta->params_lock;
	meta->params_vdev.vfl_dir = VFL_DIR_TX;
	meta->params_vdev.device_caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING;
	meta->params_vdev.entity.function = MEDIA_ENT_F_IO_V4L;
	meta->params_vdev.entity.ops = &vfe40_params_media_ops;
	video_set_drvdata(&meta->params_vdev, meta);

	ret = video_register_device(&meta->params_vdev, VFL_TYPE_VIDEO, -1);
	if (ret < 0)
		goto err_params_ent;

	ret = media_create_pad_link(&meta->params_vdev.entity, 0,
				    &pix_sd->entity, MSM_VFE_PAD_PARAMS,
				    MEDIA_LNK_FL_ENABLED);
	if (ret < 0)
		goto err_params_reg;

	/* Stats video device (pix subdev pad 3 -> META_CAPTURE) */
	meta->stats_q.type = V4L2_BUF_TYPE_META_CAPTURE;
	meta->stats_q.io_modes = VB2_MMAP | VB2_DMABUF | VB2_USERPTR;
	meta->stats_q.drv_priv = meta;
	meta->stats_q.buf_struct_size = sizeof(struct vfe40_meta_buf);
	meta->stats_q.ops = &vfe40_stats_vb2_ops;
	meta->stats_q.mem_ops = &vb2_vmalloc_memops;
	meta->stats_q.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	meta->stats_q.lock = &meta->stats_lock;
	meta->stats_q.dev = dev;
	ret = vb2_queue_init(&meta->stats_q);
	if (ret < 0)
		goto err_params_reg;

	meta->stats_pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&meta->stats_vdev.entity, 1,
				     &meta->stats_pad);
	if (ret < 0)
		goto err_stats_q;

	snprintf(meta->stats_vdev.name, sizeof(meta->stats_vdev.name),
		 "msm_vfe%d_stats", vfe->id);
	meta->stats_vdev.fops = &vfe40_meta_fops;
	meta->stats_vdev.ioctl_ops = &vfe40_stats_ioctl_ops;
	meta->stats_vdev.release = video_device_release_empty;
	meta->stats_vdev.v4l2_dev = v4l2_dev;
	meta->stats_vdev.queue = &meta->stats_q;
	meta->stats_vdev.lock = &meta->stats_lock;
	meta->stats_vdev.vfl_dir = VFL_DIR_RX;
	meta->stats_vdev.device_caps = V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	meta->stats_vdev.entity.function = MEDIA_ENT_F_IO_V4L;
	video_set_drvdata(&meta->stats_vdev, meta);

	ret = video_register_device(&meta->stats_vdev, VFL_TYPE_VIDEO, -1);
	if (ret < 0)
		goto err_stats_ent;

	ret = media_create_pad_link(&pix_sd->entity, MSM_VFE_PAD_STATS,
				    &meta->stats_vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED);
	if (ret < 0)
		goto err_stats_reg;

	vfe->meta = meta;
	return 0;

err_stats_reg:
	video_unregister_device(&meta->stats_vdev);
err_stats_ent:
	media_entity_cleanup(&meta->stats_vdev.entity);
err_stats_q:
	vb2_queue_release(&meta->stats_q);
err_params_reg:
	video_unregister_device(&meta->params_vdev);
err_params_ent:
	media_entity_cleanup(&meta->params_vdev.entity);
err_params_q:
	vb2_queue_release(&meta->params_q);
err_free:
	mutex_destroy(&meta->stats_lock);
	mutex_destroy(&meta->params_lock);
	kfree(meta);
	return ret;
}

void vfe40_meta_unregister(struct vfe_device *vfe)
{
	struct vfe40_meta *meta = vfe->meta;

	if (!meta)
		return;

	cancel_work_sync(&meta->stats_work);
	vfe40_stats_free_dma(meta);

	video_unregister_device(&meta->stats_vdev);
	media_entity_cleanup(&meta->stats_vdev.entity);
	vb2_queue_release(&meta->stats_q);

	video_unregister_device(&meta->params_vdev);
	media_entity_cleanup(&meta->params_vdev.entity);
	vb2_queue_release(&meta->params_q);

	mutex_destroy(&meta->stats_lock);
	mutex_destroy(&meta->params_lock);
	kfree(meta);
	vfe->meta = NULL;
}
