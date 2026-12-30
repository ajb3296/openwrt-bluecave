# Building OpenWrt for ASUS Blue Cave (GRX350 / xRX500)

This branch (`asus-bluecave`) adds GPL-2.0 Linux 6.18 support for **ASUS Blue Cave** (Intel/Lantiq GRX350 MIPS32 BE 2C/4T, dual-band WAV514/WAV524 4×4 AC2600), with drivers re-implemented based on Intel/Lantiq/ASUS GPL sources.

---

## 1. Extract Proprietary WAV500 Firmware Blobs

Proprietary Wi-Fi firmware blobs are intentionally excluded from Git (`.gitignore`d under `target/linux/grx500/base-files/lib/firmware/wav500/`).

Extract the following **10 common firmware files** from your ASUS Blue Cave stock firmware (`/lib/firmware/` inside stock squashfs `rootfsA`/`rootfsB` or official ASUS `.trx` image downloadable from the [ASUS Blue Cave Support Page](https://www.asus.com/kr/networking-iot-servers/whole-home-mesh-systems/aimesh-wifi-routers-and-systems/blue-cave/helpdesk_download?model2Name=Blue-Cave)) and place them into:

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

> **Calibration Note**: Per-device `cal_wlan0.bin` and `cal_wlan1.bin` (factory MAC, XTAL, TPC, and RSSI calibration) are **NOT** included in firmware images. They are extracted automatically at boot from each router's factory `calibration` NAND partition (`mtd3`) via `wav500-fwboot` / firmware hotplug — do **not** place `cal_wlan*.bin` under `target/linux/grx500/base-files/lib/firmware/wav500/`.

> **Note**: Ethernet GPHY firmware ships as a build package (`xrx500-phy11g-firmware`, installed to `lib/firmware/lantiq/xrx500-phy-fw.bin`, a proprietary Intel/Lantiq GPHY binary sourced from `src-lantiq/proprietary/` in the vendor GPL package) and is loaded by the switch driver at boot, so no GPHY blob needs to be placed in `lib/firmware/`. The stock `gphyfirmware` NAND partition is no longer used.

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

# 3. Build images (CONFIG_DRIVER_11AC_SUPPORT=y is auto-selected for TARGET_grx500)
make -j$(nproc)
```

> **Regulatory Note**: The WAV500 driver follows standard `cfg80211` + `wireless-regdb` rules (`country 00` world domain by default). Set `option country` in `/etc/config/wireless` (or via LuCI → Network → Wireless → Advanced Settings) to match your region for country-specific TX power and channels.

### Build Outputs
- **NAND install / upgrade**: `bin/targets/grx500/generic/openwrt-grx500--asus_blue-cave-squashfs-sysupgrade.bin`
- **TFTP RAM-boot (initramfs)**: `bin/targets/grx500/generic/openwrt-grx500--asus_blue-cave-initramfs-kernel.bin`

---

## 3. Flashing to NAND

### Option A: No-UART Install (via Stock ASUSWRT SSH)

You can install OpenWrt onto the **inactive** NAND bank directly from stock ASUSWRT over SSH without opening the case (keeping your stock firmware in the other bank as an automatic fallback):

1. In the stock ASUSWRT web UI, enable SSH (`Administration → System → Enable SSH` → LAN only) and log in (`ssh admin@192.168.50.1`).
2. Copy `openwrt-grx500--asus_blue-cave-squashfs-sysupgrade.bin` to `/tmp/sysupgrade.bin` via `scp -O` (legacy SCP protocol for Dropbear/BusyBox) and extract it:
   ```sh
   mkdir -p /tmp/owrt && tar -xf /tmp/sysupgrade.bin -C /tmp/owrt
   ```
3. Verify the extracted image, active bank, and `fw_setenv`/`fw_printenv` **before** deleting any UBI volumes.
   - The script below assumes `active_bank=A` (flashing OpenWrt to inactive **Bank B**; if `active_bank=B`, swap `kernelB`/`rootfsB` → `kernelA`/`rootfsA`, change the guards to `active_bank=B` and `CUR_CHK="2"` instead of `"0"`, and use `update_chk=3` instead of `1`):
   ```sh
   set -e
   KFILE=/tmp/owrt/sysupgrade-asus_blue-cave/kernel
   RFILE=/tmp/owrt/sysupgrade-asus_blue-cave/root

   # Pre-flight checks (abort BEFORE modifying any UBI volume).
   # Keep each check standalone (not on the LHS of &&) so set -e aborts immediately.
   [ -s "$KFILE" ] || { echo "Missing or empty kernel image: $KFILE"; exit 1; }
   [ -s "$RFILE" ] || { echo "Missing or empty rootfs image: $RFILE"; exit 1; }
   ACTIVE_BANK=$(awk '{for(i=1;i<=NF;i++) if($i~/^active_bank=[AB]$/){sub(/^active_bank=/,"",$i); print $i; exit}}' /proc/cmdline)
   [ "$ACTIVE_BANK" = "A" ] || { echo "Expected active_bank=A, got '$ACTIVE_BANK'"; exit 1; }
   command -v fw_setenv >/dev/null 2>&1 || { echo "fw_setenv not found"; exit 1; }
   command -v fw_printenv >/dev/null 2>&1 || { echo "fw_printenv not found"; exit 1; }
   CUR_CHK=$(fw_printenv -n update_chk)
   [ "$CUR_CHK" = "0" ] || { echo "Expected committed Bank A (update_chk=0), got '$CUR_CHK'"; exit 1; }

   # Resolve the UBI device attached to MTD "system_sw"
   SYS_MTD=$(awk -F: '/"system_sw"/{sub(/^mtd/,"",$1); print $1; exit}' /proc/mtd)
   [ -n "$SYS_MTD" ] || { echo "system_sw MTD partition not found"; exit 1; }
   UBIDEV=$(grep -l "^${SYS_MTD}$" /sys/class/ubi/ubi[0-9]*/mtd_num 2>/dev/null | head -n 1 | sed 's|.*/\(ubi[0-9]*\)/mtd_num|\1|')
   [ -n "$UBIDEV" ] || { echo "system_sw UBI device not attached"; exit 1; }
   [ -e "/dev/$UBIDEV" ] || { echo "/dev/$UBIDEV device node missing"; exit 1; }

   # Verify sufficient UBI space (free + reclaimable inactive Bank B volumes) BEFORE deleting anything
   KSIZE=$(wc -c < "$KFILE")
   RSIZE=$(wc -c < "$RFILE")
   LEB=$(cat "/sys/class/ubi/$UBIDEV/eraseblock_size")
   AVAIL=$(cat "/sys/class/ubi/$UBIDEV/avail_eraseblocks")
   RECLAIM=0
   for V in rootfsB rootfs rootfs_data kernelB; do
       VD=$(grep -l "^${V}$" /sys/class/ubi/${UBIDEV}_*/name 2>/dev/null | head -n 1 | sed 's|/name$||')
       [ -n "$VD" ] && RECLAIM=$((RECLAIM + $(cat "$VD/reserved_ebs")))
   done
   NEED=$(( (KSIZE + LEB - 1) / LEB + (RSIZE + LEB - 1) / LEB + 18 ))
   [ $((AVAIL + RECLAIM)) -ge "$NEED" ] || { echo "Not enough UBI space ($((AVAIL + RECLAIM)) < $NEED LEBs)"; exit 1; }

   # Free inactive Bank B volumes (leaves Bank A stock firmware untouched)
   ubirmvol "/dev/$UBIDEV" -N rootfsB 2>/dev/null || true
   ubirmvol "/dev/$UBIDEV" -N rootfs 2>/dev/null || true
   ubirmvol "/dev/$UBIDEV" -N rootfs_data 2>/dev/null || true
   ubirmvol "/dev/$UBIDEV" -N kernelB 2>/dev/null || true

   ubimkvol "/dev/$UBIDEV" -N kernelB -s "$KSIZE"
   KDEV=$(grep -l '^kernelB$' /sys/class/ubi/${UBIDEV}_*/name | sed "s|.*/\(${UBIDEV}_[0-9]*\)/name|\1|")
   [ -n "$KDEV" ] || { echo "Failed to locate kernelB UBI volume"; exit 1; }
   ubiupdatevol "/dev/$KDEV" "$KFILE"

   ubimkvol "/dev/$UBIDEV" -N rootfsB -s "$RSIZE"
   RDEV=$(grep -l '^rootfsB$' /sys/class/ubi/${UBIDEV}_*/name | sed "s|.*/\(${UBIDEV}_[0-9]*\)/name|\1|")
   [ -n "$RDEV" ] || { echo "Failed to locate rootfsB UBI volume"; exit 1; }
   ubiupdatevol "/dev/$RDEV" "$RFILE"

   # Reserve ~20 MiB (160 LEBs) free so future A/B bank upgrades never need to
   # delete rootfs_data; otherwise use -m to allocate all remaining LEBs.
   AVAIL=$(cat "/sys/class/ubi/$UBIDEV/avail_eraseblocks")
   if [ "$AVAIL" -gt 224 ]; then
       ubimkvol "/dev/$UBIDEV" -N rootfs_data -s "$(( (AVAIL - 160) * LEB ))"
   else
       ubimkvol "/dev/$UBIDEV" -N rootfs_data -m
   fi
   ```
4. Set U-Boot `loadaddr=0x82000000` (required because the uncompressed Linux 6.18 kernel exceeds the 8 MiB gap from stock `0x80800000`), arm a **one-shot trial boot** of Bank B, and verify the saved values before rebooting:
   ```sh
   fw_setenv loadaddr 0x82000000 && \
   fw_setenv update_chk 1 && \
   [ "$(fw_printenv -n loadaddr)" = "0x82000000" ] && \
   [ "$(fw_printenv -n update_chk)" = "1" ] && \
   reboot
   ```
   > **Safety note**: `update_chk=1` tries Bank B once and automatically resets to Bank A on failure. If your stock ASUSWRT lacks `fw_setenv`, use **Option B (UART + TFTP)** below to set `loadaddr=0x82000000`.
5. Once OpenWrt boots on `192.168.1.1`, `/etc/init.d/bluecave-bank-commit` automatically commits the active bank in U-Boot (`update_chk=0` for Bank A, `2` for Bank B) so normal reboots never revert to the old kernel. You can optionally verify via SSH:
   ```sh
   ssh root@192.168.1.1 'fw_printenv active_bank update_chk'
   ```

### Option B: First-Time Install / Recovery via U-Boot TFTP + UART

1. Boot the initramfs image via U-Boot TFTP:
   ```sh
   run run_bootcore
   tftpboot 0x82000000 openwrt-grx500--asus_blue-cave-initramfs-kernel.bin
   bootm 0x82000000
   ```
2. Upload `openwrt-grx500--asus_blue-cave-squashfs-sysupgrade.bin` to `/tmp/sysupgrade.bin` on the router (`192.168.1.1`).
3. Update U-Boot `loadaddr` and `bootcmd` and verify the saved values (abort if `fw_setenv` fails; do **not** manually delete standby UBI volumes beforehand — `sysupgrade` validates the image, U-Boot environment, and available UBI space before touching the inactive bank):
   ```sh
   fw_setenv loadaddr 0x82000000 && \
   fw_setenv bootcmd "run flash_flash" && \
   [ "$(fw_printenv -n loadaddr)" = "0x82000000" ] && \
   [ "$(fw_printenv -n bootcmd)" = "run flash_flash" ]
   ```
4. Flash to the inactive NAND bank:
   ```sh
   sysupgrade -n /tmp/sysupgrade.bin
   ```
5. After standalone NAND boot succeeds, `/etc/init.d/bluecave-bank-commit` automatically commits `update_chk` (`0` for Bank A, `2` for Bank B). Verify with `fw_printenv active_bank update_chk`.

### Upgrading from an Existing OpenWrt Install

Upload `openwrt-grx500--asus_blue-cave-squashfs-sysupgrade.bin` via LuCI (`System → Backup / Flash Firmware`) or SSH (`sysupgrade /tmp/sysupgrade.bin`). The A/B bank switch and post-boot `update_chk` commit are handled automatically.
