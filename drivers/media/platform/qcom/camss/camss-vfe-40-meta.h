/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe-40-meta.h
 *
 * Qualcomm MSM Camera Subsystem - VFE40 extensible ISP params/stats nodes
 */
#ifndef QC_MSM_CAMSS_VFE_40_META_H
#define QC_MSM_CAMSS_VFE_40_META_H

#include <linux/types.h>

struct v4l2_device;
struct vfe_device;
struct vfe40_meta;

int vfe40_meta_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev);
void vfe40_meta_unregister(struct vfe_device *vfe);

u32 vfe40_meta_module_cfg_bits(struct vfe_device *vfe);
void vfe40_meta_pix_start(struct vfe_device *vfe);
void vfe40_meta_pix_stop(struct vfe_device *vfe);
void vfe40_meta_on_sof(struct vfe_device *vfe);
void vfe40_meta_on_reg_update(struct vfe_device *vfe);
void vfe40_meta_on_stats_irq(struct vfe_device *vfe, u32 irq_status0);

#endif /* QC_MSM_CAMSS_VFE_40_META_H */
