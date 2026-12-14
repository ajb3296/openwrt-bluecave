/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_XRX500_CBM_ZC_H
#define _LINUX_XRX500_CBM_ZC_H

#include <linux/types.h>

#define XRX500_CBM_ZC_SEG_SIZE		2048U
/* 32B-aligned offset leaving room for PMAC(8B) >= 128B DMA offset and
 * fitting MTU 1514 + max off(6) inside SKB_WITH_OVERHEAD(2048) (~1728B).
 */
#define XRX500_CBM_ZC_RX_OFFSET		160U
#define XRX500_CBM_ZC_RX_MAX_LEN	1568U

#ifdef CONFIG_INTEL_XRX500_CBM_CONDUIT
bool xrx500_cbm_zc_available(void);
void *xrx500_cbm_zc_seg_alloc(u32 *seg_pa_out, u16 *gen_out);
void xrx500_cbm_zc_seg_free(u32 seg_pa, u16 gen);
bool xrx500_cbm_zc_seg_is_sw_owned(u32 seg_pa, u16 gen);
bool xrx500_cbm_zc_try_free_head(void *head);
#else
static inline bool xrx500_cbm_zc_available(void) { return false; }
static inline void *xrx500_cbm_zc_seg_alloc(u32 *seg_pa_out, u16 *gen_out) { return NULL; }
static inline void xrx500_cbm_zc_seg_free(u32 seg_pa, u16 gen) {}
static inline bool xrx500_cbm_zc_seg_is_sw_owned(u32 seg_pa, u16 gen) { return false; }
static inline bool xrx500_cbm_zc_try_free_head(void *head) { return false; }
#endif

#endif /* _LINUX_XRX500_CBM_ZC_H */
