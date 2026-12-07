/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_XRX500_CBM_ZC_H
#define _LINUX_XRX500_CBM_ZC_H

#include <linux/types.h>

#define XRX500_CBM_ZC_SEG_SIZE		2048U
#define XRX500_CBM_ZC_RX_OFFSET		224U
#define XRX500_CBM_ZC_RX_MAX_LEN	(XRX500_CBM_ZC_SEG_SIZE - XRX500_CBM_ZC_RX_OFFSET)

bool xrx500_cbm_zc_available(void);
void *xrx500_cbm_zc_seg_alloc(u32 *seg_pa_out, u16 *gen_out);
void xrx500_cbm_zc_seg_free(u32 seg_pa, u16 gen);
bool xrx500_cbm_zc_seg_is_sw_owned(u32 seg_pa, u16 gen);

#endif /* _LINUX_XRX500_CBM_ZC_H */
