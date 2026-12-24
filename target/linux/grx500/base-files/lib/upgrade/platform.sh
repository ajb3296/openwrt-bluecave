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
	local leb_size avail_lebs need_lebs data_vol rootfsa_vol rootfsa_bytes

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
	if [ "$avail_lebs" -lt "$need_lebs" ]; then
		data_vol="$(nand_find_volume "$ubidev" rootfs_data)"
		if [ -n "$data_vol" ]; then
			ubirmvol "/dev/$ubidev" -N rootfs_data || return 1
		fi
	fi

	ubimkvol "/dev/$ubidev" -N "$CI_KERNPART" -s "$kernel_length" || return 1
	ubimkvol "/dev/$ubidev" -N "$CI_ROOTPART" -s "$rootfs_length" || return 1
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

		if command -v fw_setenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
			# Write kernel + rootfs to the INACTIVE bank and arm stock U-Boot
			# to switch ONLY after flashing and volume update succeed.
			local old_chk next_chk
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelA"
				CI_ROOTPART="rootfsA"
				old_chk=2
				next_chk=3
			else
				CI_KERNPART="kernelB"
				CI_ROOTPART="rootfsB"
				old_chk=0
				next_chk=1
			fi

			local ubidev="$(nand_find_ubi "$CI_UBIPART")"
			if bluecave_upgrade_tar "$1" "$cmd" &&
			   fw_setenv update_chk "$next_chk"; then
				# Always recreate a clean rootfs_data after flashing
				# and bank-switch arming succeed so stale overlay
				# files from the previous firmware never shadow the
				# new squashfs; nand_do_upgrade_success() then
				# restores /tmp/sysupgrade.tgz when preserving config.
				if bluecave_reset_rootfs_data "$ubidev"; then
					sync
					nand_do_upgrade_success
				fi
				# Roll back update_chk so a failed reset never
				# boots the new bank with stale/missing overlay.
				fw_setenv update_chk "$old_chk"
			fi
			# If rootfs_data was reclaimed early for space before an
			# abort, recreate it and restore config for the old bank.
			if [ -n "$ubidev" ] &&
			   [ -z "$(nand_find_volume "$ubidev" rootfs_data)" ]; then
				bluecave_create_rootfs_data "$ubidev" && \
					nand_do_restore_config
			fi
			nand_do_upgrade_failed
		else
			# Fallback when fw_setenv is unavailable: update active bank in-place.
			local ubidev="$(nand_find_ubi "$CI_UBIPART")"
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelB"
				CI_ROOTPART="rootfsB"
			else
				CI_KERNPART="kernelA"
				CI_ROOTPART="rootfsA"
			fi
			if [ -n "$ubidev" ] &&
			   [ -z "$(nand_find_volume "$ubidev" "$CI_ROOTPART")" ] &&
			   [ -n "$(nand_find_volume "$ubidev" rootfs)" ]; then
				CI_ROOTPART="rootfs"
			fi

			nand_do_upgrade "$1"
		fi
		;;
	*)
		default_do_upgrade "$1"
		;;
	esac
}
