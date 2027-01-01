// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Blue Cave OpenWrt Bringup Contributors
 *
 * Intel / Lantiq WAV500 (WAV514/WAV524, gen5b) cfg80211 driver.
 * Hardware register, CHI, and UMI protocol details derived from
 * Intel/Lantiq/ASUS GPL-2.0 vendor sources.
 *
 * PCIe probe, BAR0 MMIO, hardware reset/PLL bring-up,
 * runtime firmware loader (/lib/firmware/wav500/), and CHI_MAGIC handshake.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/hwmon.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/thermal.h>
#include <linux/xrx500_dcdp.h>
#include <net/cfg80211.h>

#include "wav500.h"

/* DirectConnect (DC_MODE_0) hardware offload bitmask:
 *   bit 0 (1): 2.4 GHz radio (EP 9 / DQM24 / DMA1TX ch 8 / UMT1)
 *   bit 1 (2): 5 GHz radio   (EP 8 / DQM4  / DMA1TX ch 7 / UMT0)
 *   0 = legacy host rings, 2 = 5GHz DC only, 3 = both radios DC
 */
static unsigned int dc_mode = 3;
module_param(dc_mode, uint, 0444);
MODULE_PARM_DESC(dc_mode, "DirectConnect DC_MODE_0 bitmask (0=off, 1=2.4G, 2=5G, 3=both; default=3)");

struct wav500_fw_region {
	const char *filename;
	u32 bar0_off;
	u32 max_size;
};

static const struct wav500_fw_region wav500_gen5b_wrx514_fw[] = {
	{ "wav500/ap_upper_gen5b_wrx_514.bin", WAV500_UMAC_IRAM_OFF, WAV500_UMAC_IRAM_MAX_SIZE },
	{ "wav500/ap_lower_gen5b_wrx_514.bin", WAV500_LMAC_IRAM_OFF, WAV500_LMAC_IRAM_MAX_SIZE },
	{ "wav500/tx_sender_gen5b.bin",        WAV500_TX_SENDER_OFF, WAV500_TX_SENDER_MAX_SIZE },
	{ "wav500/host_interface_gen5b.bin",   WAV500_HOST_IF_OFF,   WAV500_HOST_IF_MAX_SIZE },
	{ "wav500/rx_handler_gen5b.bin",       WAV500_RX_HANDLER_OFF, WAV500_RX_HANDLER_MAX_SIZE },
};

static const struct wav500_fw_region wav500_gen5b_wrx500_fw[] = {
	{ "wav500/ap_upper_gen5b_wrx_500.bin", WAV500_UMAC_IRAM_OFF, WAV500_UMAC_IRAM_MAX_SIZE },
	{ "wav500/ap_lower_gen5b_wrx_500.bin", WAV500_LMAC_IRAM_OFF, WAV500_LMAC_IRAM_MAX_SIZE },
	{ "wav500/tx_sender_gen5b.bin",        WAV500_TX_SENDER_OFF, WAV500_TX_SENDER_MAX_SIZE },
	{ "wav500/host_interface_gen5b.bin",   WAV500_HOST_IF_OFF,   WAV500_HOST_IF_MAX_SIZE },
	{ "wav500/rx_handler_gen5b.bin",       WAV500_RX_HANDLER_OFF, WAV500_RX_HANDLER_MAX_SIZE },
};

static void wav500_umac_sec_write(struct wav500_priv *priv, u32 reg, u32 val)
{
	wav500_w32(priv, WAV500_UMAC_SEC_UNLOCK, WAV500_SEC_UNLOCK_KEY1);
	wav500_w32(priv, WAV500_UMAC_SEC_UNLOCK, WAV500_SEC_UNLOCK_KEY2);
	wav500_w32(priv, reg, val);
	wmb();
}

static void wav500_lmac_sec_write(struct wav500_priv *priv, u32 reg, u32 val)
{
	wav500_w32(priv, WAV500_LMAC_SEC_UNLOCK, WAV500_SEC_UNLOCK_KEY1);
	wav500_w32(priv, WAV500_LMAC_SEC_UNLOCK, WAV500_SEC_UNLOCK_KEY2);
	wav500_w32(priv, reg, val);
	wmb();
}

static irqreturn_t wav500_irq_handler(int irq, void *data)
{
	struct wav500_priv *priv = data;
	u32 stat = wav500_r32(priv, WAV500_IRQ_STATUS);
	unsigned long flags;
	bool handled = false;
	bool do_napi = false;

	if (unlikely(stat == U32_MAX))
		return IRQ_NONE;

	/* Acknowledge UMI/management host interrupt and drain FW->Host ring.
	 * Process management indications before checking DP bits so a MAC_FATAL
	 * arriving in the same interrupt clears dp_irq_enabled first.
	 */
	if (stat & 0x20) {
		wav500_w32(priv, WAV500_IRQ_CLEAR, 1);
		wav500_ipc_poll_rx(priv);
		handled = true;
	}

	/* Mask data-path ring IRQs until NAPI poll drains & clears them */
	if (stat & wav500_dp_irq_bits(priv)) {
		spin_lock_irqsave(&priv->irq_mask_lock, flags);
		if (priv->dp_irq_enabled) {
			wav500_w32(priv, WAV500_IRQ_MASK, 0x20);
			do_napi = true;
			handled = true;
		}
		spin_unlock_irqrestore(&priv->irq_mask_lock, flags);
	}

	if (!handled)
		return IRQ_NONE;

	WRITE_ONCE(priv->irq_count, priv->irq_count + 1);
	if (do_napi)
		napi_schedule(&priv->napi);
	return IRQ_HANDLED;
}

void wav500_put_cpus_to_reset(struct wav500_priv *priv)
{
	wav500_lmac_sec_write(priv, WAV500_LMAC_CPU_BOOT_CTRL, 0);
	msleep(20);
	wav500_umac_sec_write(priv, WAV500_UMAC_CPU_BOOT_CTRL, 0);
	msleep(20);
}

static void wav500_release_cpus_from_reset(struct wav500_priv *priv)
{
	wav500_lmac_sec_write(priv, WAV500_LMAC_CPU_BOOT_CTRL, 0x10);
	msleep(10);
	wav500_umac_sec_write(priv, WAV500_UMAC_CPU_BOOT_CTRL, 0x10);
	msleep(10);
}

static void wav500_reset_and_release_ctl(struct wav500_priv *priv)
{
	u32 val;

	/* Hold CPUs in reset first */
	wav500_put_cpus_to_reset(priv);

	/* Full WLAN SoC / MAC soft reset (vendor _mtlk_pcieg5_reset_mac):
	 * resets internal MAC timers, DMA engines, and state machines so a
	 * warm reboot / MAC_FATAL recovery starts from clean silicon state.
	 */
	val = wav500_r32(priv, WAV500_SOC_RESET_CTRL);
	wav500_w32(priv, WAV500_SOC_RESET_CTRL, val & ~BIT(0));
	wmb();
	msleep(10);

	/* Re-arm PCIe IRQ/MSI routing after WLAN SoC reset */
	wav500_w32(priv, WAV500_PCIE_IRQ_EN0,
		   wav500_r32(priv, WAV500_PCIE_IRQ_EN0) | 0xff);
	wav500_w32(priv, WAV500_PCIE_IRQ_EN1,
		   wav500_r32(priv, WAV500_PCIE_IRQ_EN1) | 1);
	wav500_w32(priv, WAV500_PCIE_MSI_CTRL,
		   wav500_r32(priv, WAV500_PCIE_MSI_CTRL) | 0x10000);
	wmb();

	/* Hold CPUs in reset again post-SoC reset and clear misc bit 0 */
	wav500_put_cpus_to_reset(priv);
	val = wav500_r32(priv, WAV500_MAC_CTRL_MISC);
	wav500_w32(priv, WAV500_MAC_CTRL_MISC, val & ~BIT(0));

	/* Release MAC subsystem controllers from reset; 0x0810 is gen5b/B11 */
	wav500_w32(priv, WAV500_PAS_CTL_EN1, 0xffffffff);
	wav500_w32(priv, WAV500_PAS_CTL_EN0, 0xffffffff);
	wav500_umac_sec_write(priv, WAV500_UMAC_B11_CTRL, 1);
}

static int wav500_init_pll(struct wav500_priv *priv)
{
	u32 val;
	int i;

	val = wav500_r32(priv, WAV500_UMAC_PLL_CTRL);
	wav500_umac_sec_write(priv, WAV500_UMAC_PLL_CTRL, val | 0x80);
	msleep(50);

	val = wav500_r32(priv, WAV500_UMAC_PLL_CTRL);
	wav500_umac_sec_write(priv, WAV500_UMAC_PLL_CTRL, val | 0x180);
	msleep(1);

	for (i = 0; i < 100; i++) {
		if (wav500_r32(priv, WAV500_UMAC_PLL_STAT) & BIT(0))
			break;
		msleep(1);
	}
	if (i == 100) {
		dev_err(&priv->pdev->dev, "PLL lock timeout (stat=0x%08x)\n",
			wav500_r32(priv, WAV500_UMAC_PLL_STAT));
		return -ETIMEDOUT;
	}

	wav500_umac_sec_write(priv, WAV500_UMAC_PLL_CFG0, 0x104);
	wav500_umac_sec_write(priv, WAV500_UMAC_PLL_CFG1, 0x11);
	wav500_umac_sec_write(priv, WAV500_UMAC_CLK_CTRL, 2);
	dev_info(&priv->pdev->dev, "PLL locked and clocks configured\n");
	return 0;
}

static int wav500_load_fw_regions(struct wav500_priv *priv)
{
	struct device *dev = &priv->pdev->dev;
	const struct wav500_fw_region *table = priv->is_5ghz ?
		wav500_gen5b_wrx500_fw : wav500_gen5b_wrx514_fw;
	size_t count = priv->is_5ghz ?
		ARRAY_SIZE(wav500_gen5b_wrx500_fw) :
		ARRAY_SIZE(wav500_gen5b_wrx514_fw);
	size_t idx;
	int ret;

	for (idx = 0; idx < count; idx++) {
		const struct wav500_fw_region *r = &table[idx];
		const char *filename = r->filename;
		const struct firmware *fw;
		const __le32 *src;
		u32 words, i;

		if (priv->dc_enabled && r->bar0_off == WAV500_HOST_IF_OFF)
			filename = "wav500/host_interface_gen5b_dc_mode0.bin";

		ret = request_firmware(&fw, filename, dev);
		if (ret) {
			dev_err(dev, "missing firmware '%s' (%d)\n",
				filename, ret);
			return ret;
		}
		if (fw->size == 0 || fw->size > r->max_size || (fw->size & 3)) {
			dev_err(dev, "invalid size %zu for '%s' (max %u)\n",
				fw->size, filename, r->max_size);
			release_firmware(fw);
			return -EINVAL;
		}

		src = (const __le32 *)fw->data;
		words = fw->size / 4;
		for (i = 0; i < words; i++)
			wav500_w32(priv, r->bar0_off + i * 4, le32_to_cpu(src[i]));
		wmb();

		dev_info(dev, "loaded '%s' (%zu B) -> BAR0+0x%06x\n",
			 filename, fw->size, r->bar0_off);
		release_firmware(fw);
	}
	return 0;
}

static int wav500_boot_firmware(struct wav500_priv *priv, bool load_psdb)
{
	struct device *dev = &priv->pdev->dev;
	u32 magic = 0, i;
	int ret;

	if (!priv->irq_requested) {
		dev_err(dev, "refusing firmware boot without registered IRQ\n");
		return -ENODEV;
	}

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		if (priv->removing) {
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
			return -ENODEV;
		}
		WRITE_ONCE(priv->fw_ready, false);
		WRITE_ONCE(priv->ipc_ready, false);
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}
	WRITE_ONCE(priv->radio_on, false);
	WRITE_ONCE(priv->test_ap_active, false);

	/*
	 * Validate factory calibration BEFORE touching hardware or setting
	 * fw_booted_once, so missing/corrupt caldata fails cleanly and can be
	 * retried in the same boot once calibration is repaired.
	 */
	ret = wav500_load_cal(priv);
	if (ret) {
		dev_err(dev, "pre-boot calibration check failed (%d); aborting FW boot before CPU start\n",
			ret);
		return ret;
	}

	priv->pre_activated = false;
	priv->hdk_configured = false;
	priv->bf_configured = false;
	priv->radio_tuned = false;
	priv->txop_configured = false;
	priv->calibrated = false;
	priv->cal_done_mask = 0;
	WRITE_ONCE(priv->radar_enabled, false);
	priv->op_freq = 0;
	priv->op_width = 0;
	priv->op_cf1 = 0;
	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		WRITE_ONCE(priv->cur_freq, 0);
		WRITE_ONCE(priv->cur_width, 0);
		WRITE_ONCE(priv->cur_cf1, 0);
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}
	priv->napi_empty_polls = 0;
	wav500_sta_clear_all_atomic(priv);
	for (i = 0; i < WAV500_MAX_VAPS; i++) {
		if (priv->vifs[i]) {
			unsigned long kflags;

			priv->vifs[i]->vap_added = false;
			priv->vifs[i]->vap_activated = false;
			priv->vifs[i]->beacon_set = false;
			priv->vifs[i]->wmm_set = false;
			priv->vifs[i]->ap_started = false;
			memset(priv->vifs[i]->key_valid, 0,
			       sizeof(priv->vifs[i]->key_valid));
			spin_lock_irqsave(&priv->vifs[i]->igtk_lock, kflags);
			memzero_explicit(priv->vifs[i]->igtk,
					 sizeof(priv->vifs[i]->igtk));
			memset(priv->vifs[i]->igtk_ipn, 0,
			       sizeof(priv->vifs[i]->igtk_ipn));
			memset(priv->vifs[i]->igtk_valid, 0,
			       sizeof(priv->vifs[i]->igtk_valid));
			priv->vifs[i]->igtk_active = 0;
			spin_unlock_irqrestore(&priv->vifs[i]->igtk_lock, kflags);
		}
	}
	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->irq_mask_lock, iflags);
		priv->dp_irq_enabled = false;
		wav500_w32(priv, WAV500_IRQ_MASK, 0);
		(void)wav500_r32(priv, WAV500_IRQ_MASK);
		spin_unlock_irqrestore(&priv->irq_mask_lock, iflags);
	}
	priv->irq_count = 0;

	/* Halt CPUs BEFORE freeing DMA rings/buffers */
	wav500_put_cpus_to_reset(priv);
	if (priv->irq_requested)
		synchronize_irq(priv->irq);

	/* Reset MAN_REQ slot tracking only after hardirq poll_rx is quiescent */
	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		priv->man_next_slot = 0;
		priv->man_pending = false;
		priv->man_err = 0;
		bitmap_zero(priv->man_slot_busy, WAV500_MAN_REQ_MAX_SLOTS);
		memset(priv->man_slot_inflight, 0,
		       sizeof(priv->man_slot_inflight));
		memset(priv->man_slot_msg_ids, 0,
		       sizeof(priv->man_slot_msg_ids));
		memset(priv->man_slot_quarantine_until, 0,
		       sizeof(priv->man_slot_quarantine_until));
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}

	/* Free any previous DMA ring/buffer pools before re-initializing */
	wav500_stats_cleanup(priv);
	wav500_dma_cleanup_rings(priv);
	priv->dp_inited = false;

	wav500_reset_and_release_ctl(priv);

	ret = wav500_init_pll(priv);
	if (ret)
		return ret;

	/* Clear CHI handshake region in SHRAM and write host efuse/boot size (0xf0) */
	for (i = 0; i < WAV500_CHI_BASE_SIZE; i += 4)
		wav500_w32(priv, WAV500_CHI_BASE_OFF + i, 0);
	wav500_w32(priv, WAV500_CHI_BASE_OFF, 0x000000f0);
	wmb();

	ret = wav500_load_fw_regions(priv);
	if (ret)
		return ret;

	/* Clear pending IRQs, enable PCIe IRQ routing, unmask, and release CPUs */
	wav500_w32(priv, WAV500_IRQ_MASK, 0);
	if (wav500_r32(priv, WAV500_IRQ_STATUS) & 0x20)
		wav500_w32(priv, WAV500_IRQ_CLEAR, 1);
	wav500_w32(priv, WAV500_PCIE_IRQ_EN0,
		   wav500_r32(priv, WAV500_PCIE_IRQ_EN0) | 0xff);
	wav500_w32(priv, WAV500_PCIE_IRQ_EN1,
		   wav500_r32(priv, WAV500_PCIE_IRQ_EN1) | 1);
	wav500_w32(priv, WAV500_PCIE_MSI_CTRL,
		   wav500_r32(priv, WAV500_PCIE_MSI_CTRL) | 0x10000);
	/* Enable UMI/management host interrupt only (data-path rings masked until wired) */
	wav500_w32(priv, WAV500_IRQ_MASK, 0x20);
	wmb();

	dev_info(dev, "pre-release: soc_rst=0x%08x chi_c8=0x%08x umac0=0x%08x lmac0=0x%08x\n",
		 wav500_r32(priv, WAV500_SOC_RESET_CTRL),
		 wav500_r32(priv, WAV500_CHI_MAGIC_OFF),
		 wav500_r32(priv, WAV500_UMAC_IRAM_OFF),
		 wav500_r32(priv, WAV500_LMAC_IRAM_OFF));

	wav500_release_cpus_from_reset(priv);

	/* Poll SHRAM CHI_MAGIC (0xbeadfeed) for up to 2 seconds */
	for (i = 0; i < 100; i++) {
		magic = wav500_r32(priv, WAV500_CHI_MAGIC_OFF);
		if (magic == WAV500_CHI_MAGIC ||
		    swab32(magic) == WAV500_CHI_MAGIC)
			break;
		msleep(20);
	}

	priv->chi_magic_seen = magic;
	for (i = 0; i < ARRAY_SIZE(priv->chi_base); i++)
		priv->chi_base[i] = wav500_r32(priv, WAV500_CHI_BASE_OFF + i * 4);

	if (magic == WAV500_CHI_MAGIC || swab32(magic) == WAV500_CHI_MAGIC) {
		u16 mib_st = 0xffff;
		u8 mib_val[8] = { };
		int ipc_ret;

		priv->fw_booted_once = true;
		dev_info(dev,
			 "FW BOOT SUCCESS! CHI_MAGIC=0x%08x irqs=%u irq_stat=0x%08x\n",
			 magic, priv->irq_count,
			 wav500_r32(priv, WAV500_IRQ_STATUS));

		ret = wav500_chi_parse(priv);
		if (ret) {
			wav500_w32(priv, WAV500_IRQ_MASK, 0);
			wav500_put_cpus_to_reset(priv);
			if (priv->irq_requested)
				synchronize_irq(priv->irq);
			return ret;
		}
		WRITE_ONCE(priv->ipc_ready, true);

		ipc_ret = wav500_umi_get_mib(priv, 0x0020, &mib_st,
					     mib_val, sizeof(mib_val));
		if (ipc_ret == 0)
			dev_info(dev,
				 "UMI GET_MIB(0x0020) SUCCESS! status=0x%04x val=%02x %02x %02x %02x irqs=%u cfms=%u inds=%u\n",
				 mib_st, mib_val[0], mib_val[1], mib_val[2], mib_val[3],
				 priv->irq_count, priv->man_cfm_count, priv->man_ind_count);
		else
			dev_warn(dev,
				 "UMI GET_MIB(0x0020) returned %d (irqs=%u cfms=%u inds=%u irq_stat=0x%08x)\n",
				 ipc_ret, priv->irq_count, priv->man_cfm_count,
				 priv->man_ind_count,
				 wav500_r32(priv, WAV500_IRQ_STATUS));

		/* Vendor order: DATA_PATH_INIT -> HW_DEP_CFG -> ProgModel -> RSSI_CAL -> PSDB
		 * (cal_wlan*.bin was already validated and parsed before CPU boot).
		 */
		ret = wav500_dma_init_rings(priv);
		if (ret) {
			unsigned long iflags;

			dev_err(dev, "wav500_dma_init_rings failed: %d\n", ret);
			WRITE_ONCE(priv->ipc_ready, false);
			WRITE_ONCE(priv->fw_ready, false);
			spin_lock_irqsave(&priv->irq_mask_lock, iflags);
			priv->dp_irq_enabled = false;
			wav500_w32(priv, WAV500_IRQ_MASK, 0);
			(void)wav500_r32(priv, WAV500_IRQ_MASK);
			spin_unlock_irqrestore(&priv->irq_mask_lock, iflags);
			wav500_put_cpus_to_reset(priv);
			if (priv->irq_requested)
				synchronize_irq(priv->irq);
			return ret;
		}
		ret = wav500_umi_hw_dep_cfg(priv, priv->xtal_val ? priv->xtal_val : 0x8c);
		if (ret) {
			dev_err(dev, "HW_DEP_CFG failed (%d), aborting FW boot\n", ret);
			goto err_fw_init;
		}
		ret = wav500_load_progmodel(priv,
			priv->is_5ghz ?
			"wav500/ProgModel_gen5b_A.bin" :
			"wav500/ProgModel_gen5b_BG_wrx5xx.bin");
		if (ret) {
			dev_err(dev, "ProgModel load failed (%d), aborting FW boot\n", ret);
			goto err_fw_init;
		}
		ret = wav500_umi_send_rssi_cal(priv);
		if (ret) {
			dev_err(dev, "RSSI calibration UMI failed (%d), aborting FW boot\n", ret);
			goto err_fw_init;
		}
		if (load_psdb) {
			ret = wav500_load_psdb(priv);
			if (ret) {
				dev_err(dev, "PSD.bin load failed (%d), aborting FW boot\n", ret);
				goto err_fw_init;
			}
		}
		if (wav500_stats_init(priv))
			dev_warn(dev, "fw_stats init failed (non-fatal)\n");
		{
			unsigned long iflags;

			spin_lock_irqsave(&priv->ind_lock, iflags);
			if (!priv->removing && priv->ipc_ready)
				WRITE_ONCE(priv->fw_ready, true);
			spin_unlock_irqrestore(&priv->ind_lock, iflags);
		}
		if (!READ_ONCE(priv->fw_ready)) {
			ret = -ENODEV;
			goto err_fw_init;
		}
		/* Start link watchdog only after FW boot fully succeeds so
		 * err_fw_init (under wiphy_lock) never runs cancel_work_sync()
		 * on link_wd_work (which takes wiphy_lock).
		 */
		wav500_dma_start_watchdog(priv);
		return 0;

err_fw_init:
		{
			unsigned long iflags;

			WRITE_ONCE(priv->ipc_ready, false);
			WRITE_ONCE(priv->fw_ready, false);
			spin_lock_irqsave(&priv->irq_mask_lock, iflags);
			priv->dp_irq_enabled = false;
			wav500_w32(priv, WAV500_IRQ_MASK, 0);
			(void)wav500_r32(priv, WAV500_IRQ_MASK);
			spin_unlock_irqrestore(&priv->irq_mask_lock, iflags);
		}
		/* Stop DCDP/UMT/DMA1TX before putting WAV500 CPUs into reset */
		wav500_dcdp_teardown(priv);
		wav500_stats_cleanup(priv);
		wav500_put_cpus_to_reset(priv);
		if (priv->irq_requested)
			synchronize_irq(priv->irq);
		wav500_dma_cleanup_rings(priv);
		return ret;
	}

	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->irq_mask_lock, iflags);
		priv->dp_irq_enabled = false;
		wav500_w32(priv, WAV500_IRQ_MASK, 0);
		(void)wav500_r32(priv, WAV500_IRQ_MASK);
		spin_unlock_irqrestore(&priv->irq_mask_lock, iflags);
	}
	wav500_put_cpus_to_reset(priv);
	if (priv->irq_requested)
		synchronize_irq(priv->irq);
	dev_err(dev,
		"CHI_MAGIC timeout: got 0x%08x (irqs=%u, irq_stat=0x%08x, umac_boot=0x%08x, lmac_boot=0x%08x)\n",
		magic, priv->irq_count,
		wav500_r32(priv, WAV500_IRQ_STATUS),
		wav500_r32(priv, WAV500_UMAC_CPU_BOOT_CTRL),
		wav500_r32(priv, WAV500_LMAC_CPU_BOOT_CTRL));
	for (i = 0; i < ARRAY_SIZE(priv->chi_base); i++) {
		if (priv->chi_base[i])
			dev_err(dev, "  SHRAM+0x%02x = 0x%08x\n", i * 4, priv->chi_base[i]);
	}
	return -ETIMEDOUT;
}

int wav500_reboot_firmware_locked(struct wav500_priv *priv)
{
	if (priv->cal_buf && priv->cal_alloc_len) {
		memset(priv->cal_buf, 0, priv->cal_alloc_len);
		wmb();
	}
	return wav500_boot_firmware(priv, true);
}

void wav500_trigger_recovery(struct wav500_priv *priv, const char *reason)
{
	unsigned long flags;
	bool scheduled = false;

	if (!priv || READ_ONCE(priv->removing))
		return;

	dev_warn(&priv->pdev->dev,
		 "triggering firmware recovery (reason: %s)\n",
		 reason ? reason : "unspecified");

	spin_lock_irqsave(&priv->ind_lock, flags);
	if (!priv->removing) {
		WRITE_ONCE(priv->ipc_ready, false);
		WRITE_ONCE(priv->fw_ready, false);
		if (priv->man_pending) {
			priv->man_err = -EIO;
			priv->man_pending = false;
			complete(&priv->man_cfm);
		}
		scheduled = true;
	}
	spin_unlock_irqrestore(&priv->ind_lock, flags);

	if (!scheduled)
		return;

	spin_lock_irqsave(&priv->irq_mask_lock, flags);
	priv->dp_irq_enabled = false;
	wav500_w32(priv, WAV500_IRQ_MASK, 0);
	(void)wav500_r32(priv, WAV500_IRQ_MASK);
	spin_unlock_irqrestore(&priv->irq_mask_lock, flags);

	schedule_work(&priv->fatal_work);
}

int wav500_boot_fw(struct wav500_priv *priv)
{
	int ret;

	mutex_lock(&priv->fw_boot_lock);
	if (priv->fw_ready) {
		ret = 0;
		goto out;
	}
	if (priv->fw_booted_once) {
		dev_err(&priv->pdev->dev,
			"fw_boot: refusing runtime re-boot after firmware fault; reboot the device instead\n");
		ret = -EBUSY;
		goto out;
	}
	ret = wav500_boot_firmware(priv, true);
out:
	mutex_unlock(&priv->fw_boot_lock);
	return ret;
}

static ssize_t fw_boot_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct wav500_priv *priv = pci_get_drvdata(pdev);
	int val = 1, ret;

	if (kstrtoint(buf, 0, &val))
		val = 1;
	/*
	 * Re-running the full boot sequence (PLL, FW image, CHI rings,
	 * datapath setup, calibration) after the firmware has already booted
	 * faults in the calibration loader (observed MIPS do_ade livelock even
	 * when the netdev is down). Require a full reboot once booted.
	 */
	wiphy_lock(priv->wiphy);
	mutex_lock(&priv->fw_boot_lock);
	if (priv->fw_ready || priv->fw_booted_once) {
		dev_err(dev,
			"fw_boot: refusing runtime re-boot while firmware has already booted; reboot the device instead\n");
		mutex_unlock(&priv->fw_boot_lock);
		wiphy_unlock(priv->wiphy);
		return -EBUSY;
	}
	ret = wav500_boot_firmware(priv, val != 2);
	mutex_unlock(&priv->fw_boot_lock);
	wiphy_unlock(priv->wiphy);
	return ret ? ret : count;
}

static ssize_t fw_boot_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct wav500_priv *priv = pci_get_drvdata(pdev);
	ssize_t ret;

	/* Lock order matches fw_boot_store()/wav500_boot_fw():
	 * wiphy_lock -> fw_boot_lock. Holding fw_boot_lock prevents
	 * wav500_dma_cleanup_rings() from freeing ring->hds while read.
	 */
	wiphy_lock(priv->wiphy);
	mutex_lock(&priv->fw_boot_lock);

	if (!READ_ONCE(priv->dp_inited)) {
		ret = sysfs_emit(buf,
			"ready=%d chi_magic=0x%08x irqs=%u rx_mgmt=%u tx_mgmt=%u rx_data=%u tx_data=%u\n",
			READ_ONCE(priv->fw_ready), priv->chi_magic_seen,
			priv->irq_count, priv->rx_mgmt_count,
			priv->tx_mgmt_count, priv->rx_data_count,
			priv->tx_data_count);
		mutex_unlock(&priv->fw_boot_lock);
		wiphy_unlock(priv->wiphy);
		return ret;
	}

	{
		struct wav500_dp_ring *r = &priv->bss_tx_ring;
		struct wav500_dp_ring *d = &priv->tx_ring;
		struct wav500_dp_ring *rx = &priv->rx_ring;
		struct wav500_dp_ring *brx = &priv->bss_rx_ring;
		int qstop = -1;
		u32 r_read = READ_ONCE(r->read_idx);
		u32 d_read = READ_ONCE(d->read_idx);
		u32 gh = r->get_hds_off ? wav500_r32(priv, r->get_hds_off) : 0;
		u32 own = (r->hds && r_read < r->count) ?
			(le32_to_cpu(r->hds[r_read].w[3]) >> 31) & 1U : 0;
		u32 dgh = d->get_hds_off ? wav500_r32(priv, d->get_hds_off) : 0;
		u32 rxgh = rx->get_hds_off ? wav500_r32(priv, rx->get_hds_off) : 0;
		u32 brxgh = brx->get_hds_off ? wav500_r32(priv, brx->get_hds_off) : 0;
		u32 irq_stat = wav500_r32(priv, WAV500_IRQ_STATUS);
		u32 dhead_own = (d->hds && d_read < d->count) ?
			(le32_to_cpu(d->hds[d_read].w[3]) >> 31) & 1U : 0;
		unsigned int d_own_count = 0;
		u32 di;

		if (d->hds)
			for (di = 0; di < d->count; di++)
				d_own_count +=
					(le32_to_cpu(d->hds[di].w[3]) >> 31) & 1U;

		if (priv->primary_vif && priv->primary_vif->ndev)
			qstop = netif_queue_stopped(priv->primary_vif->ndev);

		ret = sysfs_emit(buf,
			"ready=%d chi_magic=0x%08x irqs=%u irq_stat=0x%x rx_mgmt=%u tx_mgmt=%u rx_data=%u tx_data=%u\n"
			"bss_tx: get_hds=%u w=%u r=%u inuse=%u/%u head_own=%u db=0x%x gh_off=0x%x\n"
			"data_tx: get_hds=%u w=%u r=%u inuse=%u/%u head_own=%u own_bm=%u qstop=%d done=%u\n"
			"rx: data_get_hds=%u bss_get_hds=%u\n",
			READ_ONCE(priv->fw_ready), priv->chi_magic_seen, priv->irq_count,
			irq_stat, priv->rx_mgmt_count, priv->tx_mgmt_count,
			priv->rx_data_count, priv->tx_data_count,
			gh, READ_ONCE(r->write_idx), r_read,
			bitmap_weight(r->in_use, r->count), r->count, own,
			r->doorbell_off, r->get_hds_off,
			dgh, READ_ONCE(d->write_idx), d_read,
			bitmap_weight(d->in_use, d->count), d->count, dhead_own,
			d_own_count, qstop,
			priv->tx_done_count, rxgh, brxgh);
	}
	mutex_unlock(&priv->fw_boot_lock);
	wiphy_unlock(priv->wiphy);
	return ret;
}
static ssize_t test_ap_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct wav500_priv *priv = pci_get_drvdata(pdev);
	int mode = 0, ret;

	if (kstrtoint(buf, 0, &mode))
		mode = 0;
	wiphy_lock(priv->wiphy);
	mutex_lock(&priv->fw_boot_lock);
	ret = wav500_start_test_ap(priv, mode);
	mutex_unlock(&priv->fw_boot_lock);
	wiphy_unlock(priv->wiphy);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(test_ap);

static DEVICE_ATTR_RW(fw_boot);

static ssize_t coc_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));

	return sysfs_emit(buf, "%u\n", priv->coc_enabled ? 1 : 0);
}

static ssize_t coc_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	ret = wav500_coc_set_enabled(priv, val);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(coc_enable);

static ssize_t coc_state_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));

	return sysfs_emit(buf, "enabled=%u ant=0x%02x/0x%02x pps=%u idle_s=%u\n",
			  READ_ONCE(priv->coc_enabled) ? 1 : 0,
			  READ_ONCE(priv->cur_tx_ant), READ_ONCE(priv->cur_rx_ant),
			  READ_ONCE(priv->coc_last_pps),
			  READ_ONCE(priv->coc_idle_ticks));
}
static DEVICE_ATTR_RO(coc_state);

static ssize_t temp_raw_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));
	s32 t[3] = { 0, 0, 0 };
	int ret;

	ret = wav500_umi_get_temperature(priv, t);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d %d %d\n", t[0], t[1], t[2]);
}
static DEVICE_ATTR_RO(temp_raw);

static ssize_t dc_diag_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));
	int len = 0;

	wiphy_lock(priv->wiphy);
	mutex_lock(&priv->fw_boot_lock);
	len += sysfs_emit_at(buf, len,
			     "dc_enabled=%u dc_active=%u radio=%u (%s) bar0_phys=0x%llx rx_db=0x%x tx_db=0x%x irq_cnt=%u irq_mask=0x%08x\n",
			     priv->dc_enabled ? 1 : 0,
			     wav500_dc_active(priv) ? 1 : 0,
			     priv->radio_idx,
			     priv->is_5ghz ? "5GHz" : "2.4GHz",
			     (unsigned long long)priv->bar0_phys,
			     priv->rx_ring.doorbell_off,
			     priv->tx_ring.doorbell_off,
			     READ_ONCE(priv->irq_count),
			     wav500_r32(priv, WAV500_IRQ_MASK));
	{
		struct xrx500_dcdp_port *dcdp = READ_ONCE(priv->dcdp_port);

		if (dcdp) {
			u64 d[16];

			xrx500_dcdp_debug_info(dcdp, d);
			len += sysfs_emit_at(buf, len,
					     "dqm: cfg=0x%08llx dqpc=%llu dptr=0x%08llx bprc=%llu dma_cdba=0x%08llx\n"
					     "sw_dp: tx_pkts=%llu tx_drops=%llu rx_slow=%llu\n"
					     "umt_hw: gctrl=0x%08llx mux=0x%08llx dst=0x%08llx msg0=%llu\n"
					     "umt_sw: dq_idx=%llu writes=%llu total_pkts=%llu last_dqpc=%llu\n",
					     d[0], d[1], d[2], d[3], d[4],
					     d[5], d[6], d[7],
					     d[8], d[9], d[10], d[11],
					     d[12], d[13], d[14], d[15]);
		}
	}
	mutex_unlock(&priv->fw_boot_lock);
	wiphy_unlock(priv->wiphy);
	return len;
}
static DEVICE_ATTR_RO(dc_diag);

static ssize_t fw_stats_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));

	return wav500_stats_dump(priv, buf, PAGE_SIZE);
}
static DEVICE_ATTR_RO(fw_stats);

static ssize_t recovery_trigger_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));

	return sysfs_emit(buf, "recovery_count=%d attempts=%u fw_ready=%u\n",
			  atomic_read(&priv->recovery_count),
			  READ_ONCE(priv->recovery_attempts),
			  READ_ONCE(priv->fw_ready) ? 1 : 0);
}

static ssize_t recovery_trigger_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct wav500_priv *priv = pci_get_drvdata(to_pci_dev(dev));
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	if (val) {
		if (READ_ONCE(priv->recovering))
			return -EBUSY;
		wav500_trigger_recovery(priv, "manual sysfs request");
	}
	return count;
}
static DEVICE_ATTR_RW(recovery_trigger);

static struct attribute *wav500_attrs[] = {
	&dev_attr_fw_boot.attr,
	&dev_attr_test_ap.attr,
	&dev_attr_coc_enable.attr,
	&dev_attr_coc_state.attr,
	&dev_attr_temp_raw.attr,
	&dev_attr_dc_diag.attr,
	&dev_attr_fw_stats.attr,
	&dev_attr_recovery_trigger.attr,
	NULL,
};

static const struct attribute_group wav500_attr_group = {
	.attrs = wav500_attrs,
};

static umode_t wav500_hwmon_is_visible(const void *drvdata,
				       enum hwmon_sensor_types type,
				       u32 attr, int channel)
{
	if (type == hwmon_temp && channel >= 0 && channel < 3 &&
	    (attr == hwmon_temp_input || attr == hwmon_temp_label))
		return 0444;
	return 0;
}

static int wav500_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long *val)
{
	struct wav500_priv *priv = dev_get_drvdata(dev);
	s32 t[3] = { 0, 0, 0 };
	int ret;

	if (type != hwmon_temp || attr != hwmon_temp_input ||
	    channel < 0 || channel >= 3)
		return -EOPNOTSUPP;

	ret = wav500_umi_get_temperature(priv, t);
	if (ret)
		return ret;

	/* WAV500 UMI 0x042c returns temperature in degrees C */
	*val = (long)t[channel] * 1000L;
	return 0;
}

static int wav500_hwmon_read_string(struct device *dev,
				    enum hwmon_sensor_types type, u32 attr,
				    int channel, const char **str)
{
	static const char * const labels_5g[3] = {
		"WAV524 5GHz ch0", "WAV524 5GHz ch1", "WAV524 5GHz ch2"
	};
	static const char * const labels_2g[3] = {
		"WAV514 2.4GHz ch0", "WAV514 2.4GHz ch1", "WAV514 2.4GHz ch2"
	};
	struct wav500_priv *priv = dev_get_drvdata(dev);

	if (type != hwmon_temp || attr != hwmon_temp_label ||
	    channel < 0 || channel >= 3)
		return -EOPNOTSUPP;

	*str = priv->is_5ghz ? labels_5g[channel] : labels_2g[channel];
	return 0;
}

static const struct hwmon_channel_info * const wav500_hwmon_info[] = {
	HWMON_CHANNEL_INFO(temp,
			   HWMON_T_INPUT | HWMON_T_LABEL,
			   HWMON_T_INPUT | HWMON_T_LABEL,
			   HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_ops wav500_hwmon_ops = {
	.is_visible = wav500_hwmon_is_visible,
	.read = wav500_hwmon_read,
	.read_string = wav500_hwmon_read_string,
};

static const struct hwmon_chip_info wav500_hwmon_chip_info = {
	.ops = &wav500_hwmon_ops,
	.info = wav500_hwmon_info,
};

#define WAV500_THERMAL_MAX_STATE	3
#define WAV500_THERMAL_STEP_OFFSET	2

static int wav500_cdev_get_max_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	*state = WAV500_THERMAL_MAX_STATE;
	return 0;
}

static int wav500_cdev_get_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct wav500_priv *priv = cdev->devdata;

	*state = READ_ONCE(priv->tx_power_offset) / WAV500_THERMAL_STEP_OFFSET;
	return 0;
}

static int wav500_cdev_set_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	struct wav500_priv *priv = cdev->devdata;
	u8 offset;
	int ret = 0;

	if (state > WAV500_THERMAL_MAX_STATE)
		state = WAV500_THERMAL_MAX_STATE;
	offset = (u8)(state * WAV500_THERMAL_STEP_OFFSET);

	mutex_lock(&priv->cdev_lock);
	if (offset == READ_ONCE(priv->tx_power_offset)) {
		mutex_unlock(&priv->cdev_lock);
		return 0;
	}

	if (READ_ONCE(priv->fw_ready) && READ_ONCE(priv->radio_on))
		ret = wav500_umi_set_tx_power_offset(priv, offset);
	if (!ret || ret == -ENODATA) {
		WRITE_ONCE(priv->tx_power_offset, offset);
		ret = 0;
	}
	mutex_unlock(&priv->cdev_lock);
	return ret;
}

static const struct thermal_cooling_device_ops wav500_cdev_ops = {
	.get_max_state = wav500_cdev_get_max_state,
	.get_cur_state = wav500_cdev_get_cur_state,
	.set_cur_state = wav500_cdev_set_cur_state,
};

static const struct thermal_trip wav500_thermal_trips[] = {
	{ .type = THERMAL_TRIP_PASSIVE, .temperature = 80000, .hysteresis = 5000 },
	{ .type = THERMAL_TRIP_PASSIVE, .temperature = 90000, .hysteresis = 5000 },
};

static int wav500_tz_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct wav500_priv *priv = thermal_zone_device_priv(tz);
	s32 t[3] = { 0, 0, 0 };
	int ret;

	if (!READ_ONCE(priv->fw_ready) || !READ_ONCE(priv->radio_on) ||
	    !READ_ONCE(priv->calibrated) || !READ_ONCE(priv->cur_freq) ||
	    READ_ONCE(priv->scanning))
		return -EAGAIN;

	ret = wav500_umi_get_temperature(priv, t);
	if (ret)
		return ret;

	*temp = max3(t[0], t[1], t[2]) * 1000;
	return 0;
}

static bool wav500_tz_should_bind(struct thermal_zone_device *tz,
				  const struct thermal_trip *trip,
				  struct thermal_cooling_device *cdev,
				  struct cooling_spec *c)
{
	struct wav500_priv *priv = thermal_zone_device_priv(tz);

	if (cdev != priv->cdev)
		return false;
	c->lower = THERMAL_NO_LIMIT;
	c->upper = THERMAL_NO_LIMIT;
	c->weight = THERMAL_WEIGHT_DEFAULT;
	return true;
}

static const struct thermal_zone_device_ops wav500_tz_ops = {
	.get_temp = wav500_tz_get_temp,
	.should_bind = wav500_tz_should_bind,
};

static const struct thermal_zone_params wav500_tz_params = {
	.no_hwmon = true,
};

static int wav500_pci_probe(struct pci_dev *pdev,
			    const struct pci_device_id *id)
{
	struct wiphy *wiphy;
	struct wav500_priv *priv;
	u32 chip_raw, prog_ver;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	ret = pcim_iomap_regions(pdev, BIT(0), KBUILD_MODNAME);
	if (ret)
		return ret;

	pci_set_master(pdev);
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	wiphy = wiphy_new(&wav500_cfg80211_ops, sizeof(*priv));
	if (!wiphy)
		return -ENOMEM;

	priv = wiphy_priv(wiphy);
	priv->pdev = pdev;
	priv->wiphy = wiphy;
	priv->bar0 = pcim_iomap_table(pdev)[0];
	priv->bar0_phys = pci_resource_start(pdev, 0);
	priv->bar0_len = pci_resource_len(pdev, 0);
	priv->radio_idx = pci_domain_nr(pdev->bus) ? 1 : 0;
	priv->is_5ghz = (priv->radio_idx == 1);
	priv->dc_enabled = !!(dc_mode & (priv->is_5ghz ? BIT(1) : BIT(0)));
	spin_lock_init(&priv->ring_lock);
	spin_lock_init(&priv->ind_lock);
	spin_lock_init(&priv->irq_mask_lock);
	spin_lock_init(&priv->dp_lock);
	spin_lock_init(&priv->tx_lock);
	spin_lock_init(&priv->sta_lock);
	spin_lock_init(&priv->mgmt_log_lock);
	memset(priv->sta_by_sid, -1, sizeof(priv->sta_by_sid));
	mutex_init(&priv->fw_boot_lock);
	mutex_init(&priv->cdev_lock);
	mutex_init(&priv->man_lock);
	mutex_init(&priv->napi_lock);
	mutex_init(&priv->fw_stats.lock);
	atomic_set(&priv->recovery_count, 0);
	init_completion(&priv->man_cfm);
	INIT_WORK(&priv->radar_work, wav500_radar_work);
	INIT_WORK(&priv->fatal_work, wav500_fatal_work);
	{
		int s;

		for (s = 0; s < WAV500_MAX_STAS; s++) {
			u64_stats_init(&priv->stas[s].rx_syncp);
			u64_stats_init(&priv->stas[s].tx_syncp);
		}
	}

	if (priv->bar0_len < WAV500_BAR0_MIN_LEN) {
		wiphy_free(wiphy);
		return -EINVAL;
	}

	chip_raw = wav500_r32(priv, WAV500_UMAC_CHIP_ID);
	priv->chip_id = chip_raw & 0xffff;
	prog_ver = wav500_r32(priv, WAV500_PROGMODEL_VER);

	ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI | PCI_IRQ_INTX);
	if (ret < 0) {
		dev_warn(&pdev->dev, "pci_alloc_irq_vectors failed: %d (falling back to pdev->irq=%d)\n",
			 ret, pdev->irq);
		priv->irq = pdev->irq;
	} else {
		priv->irq = pci_irq_vector(pdev, 0);
	}

	dev_info(&pdev->dev,
		 "WAV500 gen5b (%s, dc=%u) probed: BAR0=%pR chip_id=0x%04x (raw=0x%08x) prog_ver=0x%08x irq=%d (%s)\n",
		 priv->is_5ghz ? "5GHz" : "2.4GHz",
		 priv->dc_enabled ? 1 : 0,
		 &pdev->resource[0], priv->chip_id, chip_raw, prog_ver,
		 priv->irq, pdev->msi_enabled ? "MSI" : "INTx");

	/* Keep hardware IRQs masked until firmware boot enables them. */
	wav500_w32(priv, WAV500_IRQ_MASK, 0);

	set_wiphy_dev(wiphy, &pdev->dev);
	ret = wav500_cfg_init_wiphy(priv);
	if (ret) {
		pci_free_irq_vectors(pdev);
		wiphy_free(wiphy);
		return ret;
	}

	ret = wiphy_register(wiphy);
	if (ret) {
		pci_free_irq_vectors(pdev);
		wiphy_free(wiphy);
		return ret;
	}

	ret = wav500_cfg_register_primary_vif(priv);
	if (ret) {
		pci_free_irq_vectors(pdev);
		wiphy_unregister(wiphy);
		wiphy_free(wiphy);
		return ret;
	}

	pci_set_drvdata(pdev, priv);

	/* Register IRQ handler only after wiphy, primary VIF, NAPI, workqueues,
	 * and drvdata are completely initialized. Fail probe if no IRQ can be
	 * registered so the driver never unmasks HW IRQs without a handler or
	 * exposes a dead datapath interface.
	 */
	if (priv->irq <= 0) {
		dev_err(&pdev->dev, "no valid PCIe IRQ assigned (%d)\n",
			priv->irq);
		ret = -EINVAL;
		goto err_irq;
	}
	{
		unsigned long irq_flags = pdev->msi_enabled ? 0 : IRQF_SHARED;

		ret = devm_request_irq(&pdev->dev, priv->irq, wav500_irq_handler,
				       irq_flags, KBUILD_MODNAME, priv);
		if (ret) {
			dev_err(&pdev->dev, "request_irq(%d) failed: %d\n",
				priv->irq, ret);
			goto err_irq;
		}
		priv->irq_requested = true;
	}
	ret = sysfs_create_group(&pdev->dev.kobj, &wav500_attr_group);
	if (ret)
		dev_warn(&pdev->dev, "sysfs group creation failed: %d\n", ret);
	else
		priv->sysfs_created = true;
	if (IS_REACHABLE(CONFIG_HWMON)) {
		struct device *hwmon_dev;

		hwmon_dev = hwmon_device_register_with_info(
			&pdev->dev,
			priv->is_5ghz ? "wav500_5g" : "wav500_2g",
			priv, &wav500_hwmon_chip_info, NULL);
		if (IS_ERR(hwmon_dev))
			dev_warn(&pdev->dev, "hwmon registration failed: %ld\n",
				 PTR_ERR(hwmon_dev));
		else
			priv->hwmon_dev = hwmon_dev;
	}
	if (IS_REACHABLE(CONFIG_THERMAL)) {
		const char *cdev_name = priv->is_5ghz ?
			"wav500-5g-txpwr" : "wav500-2g-txpwr";
		const char *tz_name = priv->is_5ghz ?
			"wav500-5g" : "wav500-2g";

		priv->cdev = thermal_cooling_device_register(cdev_name, priv,
							     &wav500_cdev_ops);
		if (IS_ERR(priv->cdev)) {
			dev_warn(&pdev->dev, "thermal cdev register failed: %ld\n",
				 PTR_ERR(priv->cdev));
			priv->cdev = NULL;
		}
		priv->tzd = thermal_zone_device_register_with_trips(
			tz_name, wav500_thermal_trips,
			ARRAY_SIZE(wav500_thermal_trips), priv,
			&wav500_tz_ops, &wav500_tz_params, 2000, 5000);
		if (IS_ERR(priv->tzd)) {
			dev_warn(&pdev->dev, "thermal zone register failed: %ld\n",
				 PTR_ERR(priv->tzd));
			priv->tzd = NULL;
		} else {
			thermal_zone_device_enable(priv->tzd);
		}
	}
	dev_info(&pdev->dev, "registered cfg80211 wiphy %s (trigger FW boot via sysfs fw_boot)\n",
		 wiphy_name(wiphy));
	return 0;

err_irq:
	wav500_cfg_unregister_primary_vif(priv);
	wiphy_unregister(wiphy);
	if (priv->napi_dev) {
		netif_napi_del(&priv->napi);
		free_netdev(priv->napi_dev);
		priv->napi_dev = NULL;
	}
	pci_free_irq_vectors(pdev);
	wiphy_free(wiphy);
	return ret;
}

static void wav500_pci_remove(struct pci_dev *pdev)
{
	struct wav500_priv *priv = pci_get_drvdata(pdev);

	if (!priv)
		return;
	if (priv->hwmon_dev) {
		hwmon_device_unregister(priv->hwmon_dev);
		priv->hwmon_dev = NULL;
	}
	if (priv->tzd) {
		thermal_zone_device_unregister(priv->tzd);
		priv->tzd = NULL;
	}
	if (priv->cdev) {
		thermal_cooling_device_unregister(priv->cdev);
		priv->cdev = NULL;
	}
	if (priv->sysfs_created) {
		sysfs_remove_group(&pdev->dev.kobj, &wav500_attr_group);
		priv->sysfs_created = false;
	}
	WRITE_ONCE(priv->radio_on, false);
	WRITE_ONCE(priv->test_ap_active, false);
	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->ind_lock, iflags);
		priv->removing = true;
		priv->ipc_ready = false;
		priv->fw_ready = false;
		if (priv->man_pending) {
			priv->man_err = -ENODEV;
			priv->man_pending = false;
			complete(&priv->man_cfm);
		}
		spin_unlock_irqrestore(&priv->ind_lock, iflags);
	}
	{
		unsigned long iflags;

		spin_lock_irqsave(&priv->irq_mask_lock, iflags);
		priv->dp_irq_enabled = false;
		wav500_w32(priv, WAV500_IRQ_MASK, 0);
		(void)wav500_r32(priv, WAV500_IRQ_MASK); /* flush PCIe posted write */
		spin_unlock_irqrestore(&priv->irq_mask_lock, iflags);
	}
	/* Serialize against any concurrent wav500_boot_fw() before CPU reset/IRQ free */
	mutex_lock(&priv->fw_boot_lock);
	mutex_unlock(&priv->fw_boot_lock);
	/* Drain any in-flight process-context UMI poll before teardown */
	mutex_lock(&priv->man_lock);
	mutex_unlock(&priv->man_lock);
	/* Stop DCDP/UMT/DMA1TX, flush PAE, and quiesce host DP/NAPI/TX rings
	 * BEFORE putting WAV500 CPUs into reset so neither HW DMA/UMT nor
	 * in-flight NAPI/EAPOL/non-DC TX touches BAR0 on a reset radio.
	 */
	wiphy_lock(priv->wiphy);
	mutex_lock(&priv->fw_boot_lock);
	wav500_dcdp_teardown(priv);
	mutex_unlock(&priv->fw_boot_lock);
	wiphy_unlock(priv->wiphy);
	if (priv->irq_requested)
		synchronize_irq(priv->irq);
	wav500_dma_quiesce(priv);
	wav500_put_cpus_to_reset(priv);
	if (priv->irq_requested) {
		devm_free_irq(&pdev->dev, priv->irq, priv);
		priv->irq_requested = false;
	}
	pci_free_irq_vectors(pdev);
	cancel_work_sync(&priv->radar_work);
	cancel_work_sync(&priv->fatal_work);
	wav500_recovery_snap_free(priv);
	wav500_dma_stop_watchdog(priv);
	wiphy_lock(priv->wiphy);
	wav500_coc_stop(priv);
	wiphy_unlock(priv->wiphy);
	wav500_cfg_unregister_primary_vif(priv);
	wiphy_unregister(priv->wiphy);
	if (priv->napi_dev) {
		netif_napi_del(&priv->napi);
		free_netdev(priv->napi_dev);
		priv->napi_dev = NULL;
	}
	wav500_stats_cleanup(priv);
	wav500_dma_cleanup_rings(priv);
	if (priv->dp_rings_buf) {
		dma_free_coherent(&pdev->dev, priv->dp_rings_len,
				  priv->dp_rings_buf, priv->dp_rings_dma);
		priv->dp_rings_buf = NULL;
	}
	if (priv->cal_buf) {
		dma_free_coherent(&pdev->dev, priv->cal_alloc_len,
				  priv->cal_buf, priv->cal_dma);
		priv->cal_buf = NULL;
	}
	wiphy_free(priv->wiphy);
}

static const struct pci_device_id wav500_pci_ids[] = {
	{ PCI_DEVICE(WAV500_PCI_VENDOR_ID, WAV500_PCI_DEVICE_ID_GEN5B) },
	{ }
};
MODULE_DEVICE_TABLE(pci, wav500_pci_ids);

static struct pci_driver wav500_pci_driver = {
	.name = "wav500",
	.id_table = wav500_pci_ids,
	.probe = wav500_pci_probe,
	.remove = wav500_pci_remove,
};
module_pci_driver(wav500_pci_driver);

MODULE_DESCRIPTION("Intel/Lantiq WAV500 (gen5b) cfg80211 Wi-Fi driver");
MODULE_LICENSE("GPL");
