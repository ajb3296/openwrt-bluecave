# SPDX-License-Identifier: GPL-2.0-only

PART_NAME=firmware
REQUIRE_IMAGE_METADATA=1

RAMFS_COPY_BIN='fw_printenv fw_setenv'
RAMFS_COPY_DATA='/etc/fw_env.config /var/lock/fw_printenv.lock'

bluecave_get_active_bank() {
	local tok bank chk

	# 1) Prefer active_bank passed by stock U-Boot on kernel cmdline
	#    (whitespace-delimited first match, matching kernel patch 969)
	for tok in $(cat /proc/cmdline 2>/dev/null); do
		case "$tok" in
			active_bank=A) echo "A"; return 0 ;;
			active_bank=B) echo "B"; return 0 ;;
		esac
	done

	# 2) Fallback to U-Boot environment via fw_printenv (update_chk is authoritative)
	if command -v fw_printenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
		chk=$(fw_printenv -n update_chk 2>/dev/null)
		case "$chk" in
			0|3) echo "A"; return 0 ;;
			1|2) echo "B"; return 0 ;;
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

bluecave_rm_vol() {
	local ubidev="$1"
	local name="$2"
	local vol

	vol="$(nand_find_volume "$ubidev" "$name")"
	[ -n "$vol" ] || return 0
	nand_remove_ubiblock "$vol" || return 1
	ubirmvol "/dev/$ubidev" -N "$name"
}

bluecave_create_rootfs_data() {
	local ubidev="$1"
	local leb_size avail_lebs target_lebs

	leb_size="$(cat "/sys/class/ubi/$ubidev/eraseblock_size" 2>/dev/null)"
	avail_lebs="$(cat "/sys/class/ubi/$ubidev/avail_eraseblocks" 2>/dev/null)"
	if [ -n "$leb_size" ] && [ -n "$avail_lebs" ] && [ "$avail_lebs" -gt 224 ]; then
		# Reserve ~20 MiB (160 LEBs) free so future inactive-bank
		# upgrades fit without disturbing rootfs_data.
		target_lebs=$((avail_lebs - 160))
		ubimkvol "/dev/$ubidev" -N rootfs_data -s "$((target_lebs * leb_size))" && return 0
	fi
	ubimkvol "/dev/$ubidev" -N rootfs_data -m
}

bluecave_prepare_ubi() {
	local ubidev="$1"
	local rootfs_length="$2"
	local kernel_length="$3"
	local leb_size avail_lebs need_lebs min_data_lebs data_vol data_lebs rootfsa_vol rootfsa_bytes

	bluecave_rm_vol "$ubidev" "$CI_KERNPART" || return 1
	bluecave_rm_vol "$ubidev" "$CI_ROOTPART" || return 1

	# Safe one-time migration from legacy single-"rootfs" layout without ever
	# deleting the currently mounted bank's rootfs:
	# - Bank A -> B: if legacy "rootfs" is present and dead stock "rootfsA"
	#   (>16 MiB) occupies the UBI pool, reclaim "rootfsA" so B fits cleanly.
	# - Bank B -> A: once Bank B uses "rootfsB", reclaim legacy "rootfs".
	if [ "$CI_ROOTPART" = "rootfsB" ] &&
	   [ -n "$(nand_find_volume "$ubidev" rootfs)" ]; then
		rootfsa_vol="$(nand_find_volume "$ubidev" rootfsA)"
		if [ -n "$rootfsa_vol" ]; then
			rootfsa_bytes="$(cat "/sys/class/ubi/$rootfsa_vol/data_bytes" 2>/dev/null)"
			if [ -n "$rootfsa_bytes" ] && [ "$rootfsa_bytes" -gt 16777216 ]; then
				bluecave_rm_vol "$ubidev" rootfsA || return 1
			fi
		fi
	elif [ "$CI_ROOTPART" = "rootfsA" ] &&
	     [ -n "$(nand_find_volume "$ubidev" rootfsB)" ]; then
		bluecave_rm_vol "$ubidev" rootfs || return 1
	fi

	leb_size="$(cat "/sys/class/ubi/$ubidev/eraseblock_size" 2>/dev/null)"
	avail_lebs="$(cat "/sys/class/ubi/$ubidev/avail_eraseblocks" 2>/dev/null)"
	[ -n "$leb_size" ] && [ -n "$avail_lebs" ] || return 1

	need_lebs=$(( (kernel_length + leb_size - 1) / leb_size + \
		      (rootfs_length + leb_size - 1) / leb_size + 2 ))
	# Reserve at least 16 LEBs (~2 MiB) so a usable UBIFS rootfs_data
	# volume can always be created after flashing.
	min_data_lebs=16
	if [ "$avail_lebs" -lt "$((need_lebs + min_data_lebs))" ]; then
		data_vol="$(nand_find_volume "$ubidev" rootfs_data)"
		if [ -z "$data_vol" ]; then
			echo "Not enough UBI space (${avail_lebs} < ${need_lebs}+${min_data_lebs} LEBs)"
			return 1
		fi
		data_lebs="$(cat "/sys/class/ubi/$data_vol/reserved_ebs" 2>/dev/null)"
		[ -n "$data_lebs" ] || data_lebs=0
		if [ "$((avail_lebs + data_lebs))" -lt "$((need_lebs + min_data_lebs))" ]; then
			echo "Not enough UBI space even after reclaiming rootfs_data (${avail_lebs}+${data_lebs} < ${need_lebs}+${min_data_lebs} LEBs)"
			return 1
		fi
		ubirmvol "/dev/$ubidev" -N rootfs_data || return 1
	fi

	ubimkvol "/dev/$ubidev" -N "$CI_KERNPART" -s "$kernel_length" || return 1
	if ! ubimkvol "/dev/$ubidev" -N "$CI_ROOTPART" -s "$rootfs_length"; then
		bluecave_rm_vol "$ubidev" "$CI_KERNPART"
		return 1
	fi
	return 0
}

bluecave_reset_rootfs_data() {
	local ubidev="$1"

	if [ -n "$(nand_find_volume "$ubidev" rootfs_data)" ]; then
		ubirmvol "/dev/$ubidev" -N rootfs_data || return 1
	fi
	bluecave_create_rootfs_data "$ubidev"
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
	[ "$rootfs_type" != "ubifs" ] || return 1

	ubidev="$(nand_find_ubi "$CI_UBIPART")"
	[ -n "$ubidev" ] || return 1

	bluecave_prepare_ubi "$ubidev" "$rootfs_length" "$kernel_length" || return 1

	root_ubivol="$(nand_find_volume "$ubidev" "$CI_ROOTPART")"
	kern_ubivol="$(nand_find_volume "$ubidev" "$CI_KERNPART")"
	[ -n "$root_ubivol" ] && [ -n "$kern_ubivol" ] || return 1

	if ! $cmd < "$tar_file" | tar xOf - "$board_dir/root" | \
		ubiupdatevol "/dev/$root_ubivol" -s "$rootfs_length" - || \
	   ! $cmd < "$tar_file" | tar xOf - "$board_dir/kernel" | \
		ubiupdatevol "/dev/$kern_ubivol" -s "$kernel_length" -; then
		bluecave_rm_vol "$ubidev" "$CI_KERNPART"
		bluecave_rm_vol "$ubidev" "$CI_ROOTPART"
		return 1
	fi
	return 0
}

platform_do_upgrade() {
	local board=$(board_name)

	case "$board" in
	asus,blue-cave)
		# Stock U-Boot attaches UBI on MTD "system_sw" with dual A/B
		# kernel and rootfs volumes (kernelA/rootfsA, kernelB/rootfsB)
		# switched via update_chk:
		#   update_chk=1 -> check_image1 -> switchbankB; update_chk=0; save
		#   update_chk=3 -> check_image3 -> switchbankA; update_chk=2; save
		local bank=$(bluecave_get_active_bank)
		local cmd="$(identify_if_gzip "$1")cat"

		CI_UBIPART="system_sw"

		if ! nand_verify_if_gzip_file "$1" "$cmd" ||
		   ! nand_verify_tar_file "$1" "$cmd"; then
			nand_do_upgrade_failed
		fi

		if ! bluecave_attach_ubi; then
			nand_do_upgrade_failed
		fi

		if ! command -v fw_setenv >/dev/null 2>&1 ||
		   ! command -v fw_printenv >/dev/null 2>&1 ||
		   [ ! -s /etc/fw_env.config ] ||
		   ! fw_printenv >/dev/null 2>&1; then
			echo "Cannot access U-Boot environment; aborting upgrade to protect active bank"
			nand_do_upgrade_failed
		fi

		# Write kernel + rootfs to the INACTIVE bank first, arm stock U-Boot
		# update_chk BEFORE wiping shared rootfs_data so a fw_setenv failure
		# never discards the active bank's overlay, then recreate rootfs_data
		# and restore config. If reset/restore fails, revert update_chk back
		# to the active bank and recover rootfs_data.
		local next_chk old_chk
		old_chk="$(fw_printenv -n update_chk 2>/dev/null)"
		if [ "$bank" = "B" ]; then
			CI_KERNPART="kernelA"
			CI_ROOTPART="rootfsA"
			next_chk=3
			[ -n "$old_chk" ] || old_chk=2
		else
			CI_KERNPART="kernelB"
			CI_ROOTPART="rootfsB"
			next_chk=1
			[ -n "$old_chk" ] || old_chk=0
		fi

		local ubidev="$(nand_find_ubi "$CI_UBIPART")"
		local bank_armed=0 reset_done=0
		if bluecave_upgrade_tar "$1" "$cmd" &&
		   fw_setenv update_chk "$next_chk"; then
			bank_armed=1
			if bluecave_reset_rootfs_data "$ubidev"; then
				reset_done=1
				if nand_do_restore_config && sync; then
					echo "sysupgrade successful"
					umount -a
					reboot -f
				fi
			fi
		fi

		# Upgrade failed: revert bank switch if already armed, drop any
		# partial inactive volumes, and ensure rootfs_data exists with
		# config restored for the active bank.
		if [ "$bank_armed" = "1" ]; then
			fw_setenv update_chk "$old_chk"
		fi
		if [ -n "$ubidev" ]; then
			bluecave_rm_vol "$ubidev" "$CI_KERNPART"
			bluecave_rm_vol "$ubidev" "$CI_ROOTPART"
			if [ -z "$(nand_find_volume "$ubidev" rootfs_data)" ]; then
				bluecave_create_rootfs_data "$ubidev" && \
					nand_do_restore_config
			elif [ "$reset_done" = "1" ]; then
				nand_do_restore_config
			fi
		fi
		nand_do_upgrade_failed
		;;
	*)
		default_do_upgrade "$1"
		;;
	esac
}
