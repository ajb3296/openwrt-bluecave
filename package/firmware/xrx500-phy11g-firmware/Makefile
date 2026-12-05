# SPDX-License-Identifier: GPL-2.0-or-later

include $(TOPDIR)/rules.mk

PKG_NAME:=xrx500-phy11g-firmware
PKG_RELEASE:=1
PKG_FLAGS:=nonshared

include $(INCLUDE_DIR)/package.mk

define Package/xrx500-phy11g-firmware
  SECTION:=firmware
  CATEGORY:=Firmware
  DEPENDS:=@TARGET_grx500
  TITLE:=xRX500/GRX350 GRX11G Gigabit Ethernet PHY firmware
endef

define Package/xrx500-phy11g-firmware/description
  Firmware blob for the GRX11G gigabit transceivers integrated in the
  Intel/Lantiq xRX500/GRX350 SoC, extracted from the ASUS Blue Cave GPL
  source drop (src-lantiq/proprietary/.../phy11g_ip_BE.bin). Installed as
  /lib/firmware/lantiq/xrx500-phy-fw.bin for the lantiq,xrx500-gswip
  Ethernet driver.
endef

define Build/Compile
endef

define Package/xrx500-phy11g-firmware/install
	$(INSTALL_DIR) $(1)/lib/firmware/lantiq
	$(INSTALL_DATA) files/xrx500-phy-fw.bin $(1)/lib/firmware/lantiq/xrx500-phy-fw.bin
endef

$(eval $(call BuildPackage,xrx500-phy11g-firmware))
