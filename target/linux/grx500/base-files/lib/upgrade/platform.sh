# SPDX-License-Identifier: GPL-2.0-only

PART_NAME=firmware
REQUIRE_IMAGE_METADATA=1

RAMFS_COPY_BIN='fw_printenv fw_setenv'
RAMFS_COPY_DATA='/etc/fw_env.config /var/lock/fw_printenv.lock'

bluecave_get_active_bank() {
	local bank chk

	# 1) Prefer active_bank passed by stock U-Boot on kernel cmdline
	bank=$(sed -n 's/.*active_bank=\([AB]\).*/\1/p' /proc/cmdline)
	[ -n "$bank" ] && { echo "$bank"; return 0; }

	# 2) Fallback to U-Boot environment via fw_printenv (update_chk is authoritative)
	if command -v fw_printenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
		chk=$(fw_printenv -n update_chk 2>/dev/null)
		case "$chk" in
			0) echo "A"; return 0 ;;
			2) echo "B"; return 0 ;;
		esac
		bank=$(fw_printenv -n active_bank 2>/dev/null)
		case "$bank" in
			A|B) echo "$bank"; return 0 ;;
		esac
	fi

	echo "A"
}

platform_check_image() {
	local board=$(board_name)

	case "$board" in
	asus,blue-cave)
		local cmd="$(identify_if_gzip "$1")cat"
		local control_length

		control_length="$( ($cmd < "$1" | tar xOf - "sysupgrade-${board//,/_}/CONTROL" | wc -c) 2>/dev/null )"
		[ -n "$control_length" ] && [ "$control_length" != "0" ] || {
			echo "invalid sysupgrade tar archive"
			return 1
		}
		nand_verify_if_gzip_file "$1" "$cmd" || return 1
		nand_verify_tar_file "$1" "$cmd" || return 1
		return 0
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

bluecave_upgrade_tar() {
	local tar_file="$1"
	local cmd="${2:-cat}"
	local board_dir kernel_length rootfs_length rootfs_type
	local ubidev kern_ubivol root_ubivol

	board_dir="$($cmd < "$tar_file" | tar tf - | grep -m 1 '^sysupgrade-.*/$')"
	board_dir="${board_dir%/}"
	[ -n "$board_dir" ] || return 1

	kernel_length="$( ($cmd < "$tar_file" | tar xOf - "$board_dir/kernel" | wc -c) 2>/dev/null )"
	[ "$kernel_length" != "0" ] || kernel_length=
	rootfs_length="$( ($cmd < "$tar_file" | tar xOf - "$board_dir/root" | wc -c) 2>/dev/null )"
	[ "$rootfs_length" != "0" ] || rootfs_length=
	[ -n "$kernel_length" ] && [ -n "$rootfs_length" ] || return 1

	rootfs_type="$(identify_tar "$tar_file" "$cmd" "$board_dir/root")"

	nand_upgrade_prepare_ubi "$rootfs_length" "$rootfs_type" "$kernel_length" "0" || return 1

	ubidev="$(nand_find_ubi "$CI_UBIPART")"
	[ -n "$ubidev" ] || return 1
	root_ubivol="$(nand_find_volume "$ubidev" "$CI_ROOTPART")"
	kern_ubivol="$(nand_find_volume "$ubidev" "$CI_KERNPART")"
	[ -n "$root_ubivol" ] && [ -n "$kern_ubivol" ] || return 1

	$cmd < "$tar_file" | tar xOf - "$board_dir/root" | \
		ubiupdatevol "/dev/$root_ubivol" -s "$rootfs_length" - || return 1
	$cmd < "$tar_file" | tar xOf - "$board_dir/kernel" | \
		ubiupdatevol "/dev/$kern_ubivol" -s "$kernel_length" - || return 1
	return 0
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
			# to switch ONLY after flashing and volume update succeed.
			local next_chk
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelA"
				next_chk=3
			else
				CI_KERNPART="kernelB"
				next_chk=1
			fi

			if bluecave_upgrade_tar "$1" "$cmd" &&
			   fw_setenv update_chk "$next_chk"; then
				sync
				nand_do_upgrade_success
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
