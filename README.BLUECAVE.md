# Building OpenWrt for ASUS Blue Cave (GRX350 / xRX500)

This branch (`asus-bluecave`) adds clean-room GPL-2.0 Linux 6.18 support for **ASUS Blue Cave** (Intel/Lantiq GRX350 MIPS32 BE 2C/4T, dual-band WAV514/WAV524 4×4 AC2600).

---

## 1. Extract Proprietary WAV500 Firmware Blobs

Proprietary Wi-Fi firmware blobs are intentionally excluded from Git (`.gitignore`d under `target/linux/grx500/base-files/lib/firmware/wav500/`).

Extract the following **12 files** from your ASUS Blue Cave stock firmware (`/lib/firmware/` inside stock squashfs `rootfsA`/`rootfsB` or official ASUS `.trx` image downloadable from the [ASUS Blue Cave Support Page](https://www.asus.com/kr/networking-iot-servers/whole-home-mesh-systems/aimesh-wifi-routers-and-systems/blue-cave/helpdesk_download?model2Name=Blue-Cave)) and place them into:

```text
target/linux/grx500/base-files/lib/firmware/wav500/
```

Required files:
- `ap_upper_gen5b_wrx_500.bin`
- `ap_lower_gen5b_wrx_500.bin`
- `ap_upper_gen5b_wrx_514.bin`
- `ap_lower_gen5b_wrx_514.bin`
- `ProgModel_gen5b_A.bin`
- `ProgModel_gen5b_BG_wrx5xx.bin`
- `PSD.bin`
- `host_interface_gen5b.bin`
- `rx_handler_gen5b.bin`
- `tx_sender_gen5b.bin`
- `cal_wlan0.bin` *(per-device 2.4 GHz calibration from your router's `calibration` MTD / stock firmware)*
- `cal_wlan1.bin` *(per-device 5 GHz calibration from your router's `calibration` MTD / stock firmware)*

> **Note**: Ethernet GPHY firmware is loaded directly from factory NAND partition `mtd3` (`gphyfirmware`) at runtime, so no GPHY blob needs to be placed in `lib/firmware/`.

---

## 2. Configure & Build

```bash
# 1. Update and install feeds
./scripts/feeds update -a
./scripts/feeds install -a

# 2. Select target: Intel/Lantiq GRX350/GRX500 -> ASUS Blue Cave
make menuconfig
#   Target System  -> Intel/Lantiq GRX350/GRX500 (xRX500)
#   Target Profile -> ASUS Blue Cave
#   Target Images  -> [*] ramdisk  (optional, for initramfs TFTP image)
#                     [*] squashfs (for sysupgrade.bin)
#   LuCI -> Collections -> [*] luci (recommended)

# 3. Enable 802.11ac (VHT80) support in wpad-basic-mbedtls
#    (Note: CONFIG_DRIVER_11AC_SUPPORT is a hidden bool in hostapd;
#     ensure it is set to =y in .config before compiling.)
sed -i 's/^# CONFIG_DRIVER_11AC_SUPPORT is not set/CONFIG_DRIVER_11AC_SUPPORT=y/' .config
grep -q '^CONFIG_DRIVER_11AC_SUPPORT=y' .config || echo 'CONFIG_DRIVER_11AC_SUPPORT=y' >> .config

# 4. Build images
make -j$(nproc)
```

### Build Outputs
- **NAND install / upgrade**: `bin/targets/grx500/generic/openwrt-grx500--asus_blue-cave-squashfs-sysupgrade.bin`
- **TFTP RAM-boot (initramfs)**: `bin/targets/grx500/generic/openwrt-grx500--asus_blue-cave-initramfs-kernel.bin`

---

## 3. Flashing to NAND (First-Time Install via U-Boot)

1. Boot the initramfs image via U-Boot TFTP:
   ```sh
   tftp 0x82000000 openwrt-grx500-asus_blue-cave-initramfs.uImage
   bootm 0x82000000
   ```
2. Upload `openwrt-grx500--asus_blue-cave-squashfs-sysupgrade.bin` to `/tmp/sysupgrade.bin` on the router (`192.168.1.1`).
3. Update U-Boot `loadaddr` (required because the uncompressed Linux 6.18 kernel exceeds the 8 MiB gap from stock `0x80800000`):
   ```sh
   fw_setenv loadaddr 0x82000000
   fw_setenv bootcmd "run flash_flash"
   ```
4. Flash to the inactive NAND bank:
   ```sh
   sysupgrade -n /tmp/sysupgrade.bin
   ```
5. After standalone NAND boot succeeds, lock the active bank permanently:
   - If `fw_printenv active_bank` is `B`: `fw_setenv update_chk 2`
   - If `fw_printenv active_bank` is `A`: `fw_setenv update_chk 0`
