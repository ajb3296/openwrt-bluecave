# SPDX-License-Identifier: GPL-2.0-only

PART_NAME=firmware
REQUIRE_IMAGE_METADATA=1

RAMFS_COPY_BIN='fw_printenv fw_setenv'
RAMFS_COPY_DATA='/etc/fw_env.config /var/lock/fw_printenv.lock'

bluecave_get_active_bank() {
	local bank

	# 1) Prefer active_bank passed by stock U-Boot on kernel cmdline
	bank=$(sed -n 's/.*active_bank=\([AB]\).*/\1/p' /proc/cmdline)
	[ -n "$bank" ] && { echo "$bank"; return 0; }

	# 2) Fallback to U-Boot environment via fw_printenv
	if command -v fw_printenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
		bank=$(fw_printenv -n active_bank 2>/dev/null)
		case "$bank" in
			A|B) echo "$bank"; return 0 ;;
		esac
	fi

	# 3) Fallback to raw ubootconfigA MTD scan
	local mtd
	mtd=$(find_mtd_part ubootconfigA 2>/dev/null)
	if [ -n "$mtd" ]; then
		bank=$(strings "$mtd" 2>/dev/null | sed -n 's/^active_bank=\([AB]\)$/\1/p' | head -n 1)
		[ -n "$bank" ] && { echo "$bank"; return 0; }
	fi

	echo "A"
}

platform_check_image() {
	local board=$(board_name)

	case "$board" in
	asus,blue-cave)
		nand_do_platform_check "$board" "$1"
		return $?
		;;
	*)
		return 0
		;;
	esac
}

bluecave_attach_ubi() {
	local ubidev mtdnum

	ubidev="$(nand_find_ubi "$CI_UBIPART")"
	[ -n "$ubidev" ] && return 0

	# Stock Blue Cave UBI uses 2048-byte VID header offset; attach explicitly
	# so nand_attach_ubi() never falls through to ubiformat -y (e.g. from initramfs).
	mtdnum="$(find_mtd_index "$CI_UBIPART")"
	[ -n "$mtdnum" ] || return 1
	ubiattach -m "$mtdnum" -O 2048
}

platform_do_upgrade() {
	local board=$(board_name)

	case "$board" in
	asus,blue-cave)
		# Stock U-Boot attaches UBI on MTD "system_sw" with dual A/B
		# kernel volumes (kernelA/kernelB) and switches banks via update_chk:
		#   update_chk=1 -> check_image1 -> switchbankB; update_chk=0; save
		#   update_chk=3 -> check_image3 -> switchbankA; update_chk=2; save
		# Note: OpenWrt auto-mounts the shared "rootfs" UBI volume.
		local bank=$(bluecave_get_active_bank)
		local cmd="$(identify_if_gzip "$1")cat"

		CI_UBIPART="system_sw"
		CI_ROOTPART="rootfs"

		if ! nand_verify_if_gzip_file "$1" "$cmd" ||
		   ! nand_verify_tar_file "$1" "$cmd"; then
			nand_do_upgrade_failed
		fi

		if ! bluecave_attach_ubi; then
			nand_do_upgrade_failed
		fi

		if command -v fw_setenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
			# Write kernel to the INACTIVE bank and arm stock U-Boot
			# to switch ONLY after flashing and volume check succeed.
			local next_chk ubidev kern_ubivol root_ubivol
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelA"
				next_chk=3
			else
				CI_KERNPART="kernelB"
				next_chk=1
			fi

			if nand_upgrade_tar "$1" "$cmd"; then
				ubidev="$(nand_find_ubi "$CI_UBIPART")"
				kern_ubivol="$(nand_find_volume "$ubidev" "$CI_KERNPART")"
				root_ubivol="$(nand_find_volume "$ubidev" "$CI_ROOTPART")"
				if [ -n "$kern_ubivol" ] && [ -n "$root_ubivol" ] &&
				   fw_setenv update_chk "$next_chk"; then
					sync
					nand_do_upgrade_success
				fi
			fi
			nand_do_upgrade_failed
		else
			# Fallback when fw_setenv is unavailable: update active bank in-place.
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelB"
			else
				CI_KERNPART="kernelA"
			fi

			nand_do_upgrade "$1"
		fi
		;;
	*)
		default_do_upgrade "$1"
		;;
	esac
}
