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

	# 2) Fallback to U-Boot environment via fw_printenv.
	#    Check active_bank BEFORE update_chk: during a stock U-Boot trial boot
	#    (check_image1 -> active_bank=B, update_chk=0; check_image3 ->
	#    active_bank=A, update_chk=2), update_chk holds the fallback bank so
	#    reading it first would misidentify the running bank and bypass the
	#    committed-bank guard.
	if command -v fw_printenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
		bank=$(fw_printenv -n active_bank 2>/dev/null)
		case "$bank" in
			A|B) echo "$bank"; return 0 ;;
		esac
		chk=$(fw_printenv -n update_chk 2>/dev/null)
		case "$chk" in
			0|3) echo "A"; return 0 ;;
			1|2) echo "B"; return 0 ;;
		esac
	fi

	echo "A"
}

bluecave_board_dir() {
	local b="$1" out=""

	# Pure POSIX parameter expansion (no external 'tr', which is absent in stage2 ramfs)
	while :; do
		case "$b" in
		*,*)
			out="${out}${b%%,*}_"
			b="${b#*,}"
			;;
		*)
			out="${out}${b}"
			break
			;;
		esac
	done
	echo "sysupgrade-${out}"
}

platform_check_image() {
	local board=$(board_name)

	case "$board" in
	asus,blue-cave)
		local cmd="$(identify_if_gzip "$1")cat"
		local board_dir="$(bluecave_board_dir "$board")"
		local control_length kernel_length rootfs_length rootfs_type

		if [ "${USE_CURR_PART:-0}" = "1" ] || [ "${UPGRADE_OPT_USE_CURR_PART:-0}" = "1" ]; then
			echo "Unsupported option -s (use_curr_part): ASUS Blue Cave always flashes the inactive A/B bank"
			return 1
		fi

		control_length="$( ($cmd < "$1" | tar xOf - "$board_dir/CONTROL" | wc -c) 2>/dev/null )"
		[ -n "$control_length" ] && [ "$control_length" != "0" ] || {
			echo "invalid sysupgrade tar archive"
			return 1
		}
		nand_verify_if_gzip_file "$1" "$cmd" || return 1
		nand_verify_tar_file "$1" "$cmd" || return 1

		kernel_length="$( ($cmd < "$1" | tar xOf - "$board_dir/kernel" | wc -c) 2>/dev/null )"
		[ -n "$kernel_length" ] && [ "$kernel_length" != "0" ] || {
			echo "sysupgrade archive missing kernel image"
			return 1
		}
		rootfs_length="$( ($cmd < "$1" | tar xOf - "$board_dir/root" | wc -c) 2>/dev/null )"
		[ -n "$rootfs_length" ] && [ "$rootfs_length" != "0" ] || {
			echo "sysupgrade archive missing rootfs image"
			return 1
		}
		rootfs_type="$(identify_tar "$1" "$cmd" "$board_dir/root")"
		if [ "$rootfs_type" = "ubifs" ]; then
			echo "unsupported ubifs rootfs in sysupgrade archive"
			return 1
		fi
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

bluecave_keeping_config() {
	[ -n "$UPGRADE_BACKUP" ] || [ -f /tmp/sysupgrade.tgz ]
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

bluecave_vol_lebs() {
	local ubidev="$1"
	local name="$2"
	local vol lebs

	vol="$(nand_find_volume "$ubidev" "$name")"
	[ -n "$vol" ] || { echo 0; return 0; }
	lebs="$(cat "/sys/class/ubi/$vol/reserved_ebs" 2>/dev/null)"
	echo "${lebs:-0}"
}

bluecave_vol_is_mounted() {
	local ubidev="$1"
	local vol="$2"
	local ubi_num="${ubidev#ubi}"
	local vol_id="${vol#*_}"
	local vol_name block_dev

	[ -n "$vol" ] || return 1
	vol_name="$(cat "/sys/class/ubi/$vol/name" 2>/dev/null)"

	# Match ubiblock device major:minor against /proc/self/mountinfo so
	# kernel root mounts appearing as /dev/root (/rom or /) are detected.
	if [ -r "/sys/block/ubiblock${vol#ubi}/dev" ]; then
		block_dev="$(cat "/sys/block/ubiblock${vol#ubi}/dev" 2>/dev/null)"
		if [ -n "$block_dev" ] &&
		   awk -v d="$block_dev" '$3 == d { found=1; exit } END { exit !found }' /proc/self/mountinfo 2>/dev/null; then
			return 0
		fi
	fi

	# Also match direct UBI/ubiblock/ubiN:name sources and UBIFS ubi=X,vol=Y options.
	awk -v dev1="/dev/$vol" \
	    -v dev2="/dev/ubiblock${vol#ubi}" \
	    -v dev3="${ubidev}:${vol_name}" \
	    -v dev4="$vol" \
	    -v opt_ubi="ubi=${ubi_num}" \
	    -v opt_vol="vol=${vol_id}" \
	    -v has_name="${vol_name:+1}" '
	    $1 == dev1 || $1 == dev2 || $1 == dev4 || (has_name == "1" && $1 == dev3) { found=1; exit }
	    $3 == "ubifs" {
		n = split($4, opts, ",")
		u = 0; v = 0
		for (i = 1; i <= n; i++) {
		    if (opts[i] == opt_ubi) u = 1
		    else if (opts[i] == opt_vol) v = 1
		}
		if (u && v) { found=1; exit }
	    }
	    END { exit !found }
	' /proc/mounts 2>/dev/null
}

bluecave_prepare_ubi() {
	local ubidev="$1"
	local rootfs_length="$2"
	local kernel_length="$3"
	local leb_size avail_lebs img_lebs need_lebs min_data_lebs
	local reclaim_lebs data_lebs legacy_rootfsa=0 legacy_rootfs=0
	local rootfsa_vol rootfsa_bytes

	leb_size="$(cat "/sys/class/ubi/$ubidev/eraseblock_size" 2>/dev/null)"
	avail_lebs="$(cat "/sys/class/ubi/$ubidev/avail_eraseblocks" 2>/dev/null)"
	[ -n "$leb_size" ] && [ "$leb_size" -gt 0 ] && [ -n "$avail_lebs" ] || return 1

	img_lebs=$(( (kernel_length + leb_size - 1) / leb_size + \
		     (rootfs_length + leb_size - 1) / leb_size ))
	need_lebs=$(( img_lebs + 2 ))
	# Reserve at least 16 LEBs (~2 MiB) so a usable UBIFS rootfs_data
	# volume can always be created after flashing.
	min_data_lebs=16

	# Account for inactive-bank volumes BEFORE modifying anything on UBI, so
	# an oversized image never deletes the existing standby bank.
	reclaim_lebs=$(( $(bluecave_vol_lebs "$ubidev" "$CI_KERNPART") + \
			 $(bluecave_vol_lebs "$ubidev" "$CI_ROOTPART") ))
	data_lebs="$(bluecave_vol_lebs "$ubidev" rootfs_data)"

	# Only consider one-time legacy single-"rootfs" volume reclamation when
	# normal inactive-bank space is actually insufficient, so a stock
	# fallback or custom >16 MiB rootfsA is never deleted gratuitously.
	# Guard against reclaiming any volume currently backing a mounted rootfs.
	if [ "$((avail_lebs + reclaim_lebs + data_lebs))" -lt "$((need_lebs + min_data_lebs))" ]; then
		if [ "$CI_ROOTPART" = "rootfsB" ] &&
		   [ -n "$(nand_find_volume "$ubidev" rootfs)" ]; then
			rootfsa_vol="$(nand_find_volume "$ubidev" rootfsA)"
			if [ -n "$rootfsa_vol" ] &&
			   ! bluecave_vol_is_mounted "$ubidev" "$rootfsa_vol"; then
				rootfsa_bytes="$(cat "/sys/class/ubi/$rootfsa_vol/data_bytes" 2>/dev/null)"
				# Stock ASUSWRT rootfsA is ~40 MiB (>24 MiB)
				if [ -n "$rootfsa_bytes" ] && [ "$rootfsa_bytes" -gt 25165824 ]; then
					legacy_rootfsa=1
					reclaim_lebs=$((reclaim_lebs + $(bluecave_vol_lebs "$ubidev" rootfsA)))
				fi
			fi
		elif [ "$CI_ROOTPART" = "rootfsA" ] &&
		     [ -n "$(nand_find_volume "$ubidev" rootfsB)" ] &&
		     [ -n "$(nand_find_volume "$ubidev" rootfs)" ]; then
			rootfsa_vol="$(nand_find_volume "$ubidev" rootfs)"
			if [ -n "$rootfsa_vol" ] &&
			   ! bluecave_vol_is_mounted "$ubidev" "$rootfsa_vol"; then
				legacy_rootfs=1
				reclaim_lebs=$((reclaim_lebs + $(bluecave_vol_lebs "$ubidev" rootfs)))
			fi
		fi
	fi

	if [ "$((avail_lebs + reclaim_lebs + data_lebs))" -lt "$((need_lebs + min_data_lebs))" ]; then
		echo "Not enough UBI space (${avail_lebs}+${reclaim_lebs}+${data_lebs} < ${need_lebs}+${min_data_lebs} LEBs)"
		return 1
	fi

	# Never destroy existing rootfs_data before fw_setenv when keeping user
	# settings/overlay: abort BEFORE touching inactive volumes if the image
	# itself cannot fit alongside rootfs_data.
	if [ "$((avail_lebs + reclaim_lebs))" -lt "$img_lebs" ] &&
	   bluecave_keeping_config; then
		echo "Not enough free UBI space without deleting rootfs_data first (${avail_lebs}+${reclaim_lebs} < ${img_lebs} LEBs); aborting to preserve user overlay"
		return 1
	fi

	# Now safe to replace the inactive bank volumes.
	vols_touched=1
	bluecave_rm_vol "$ubidev" "$CI_KERNPART" || return 1
	bluecave_rm_vol "$ubidev" "$CI_ROOTPART" || return 1
	if [ "$legacy_rootfsa" = "1" ]; then
		echo "WARNING: reclaiming legacy stock rootfsA volume (>24 MiB) to make room for A/B bank ${CI_ROOTPART}; deletion is irreversible if flashing fails"
		bluecave_rm_vol "$ubidev" rootfsA || return 1
	elif [ "$legacy_rootfs" = "1" ]; then
		echo "WARNING: reclaiming legacy single-bank rootfs volume to make room for A/B bank ${CI_ROOTPART}; deletion is irreversible if flashing fails"
		bluecave_rm_vol "$ubidev" rootfs || return 1
	fi

	avail_lebs="$(cat "/sys/class/ubi/$ubidev/avail_eraseblocks" 2>/dev/null)"
	[ -n "$avail_lebs" ] || return 1

	# Compare actual image size (img_lebs) against avail_lebs so 0-1 LEB
	# headroom never triggers premature rootfs_data deletion. Only allow
	# pre-switch reclamation under sysupgrade -n (no UPGRADE_BACKUP).
	if [ "$avail_lebs" -lt "$img_lebs" ]; then
		if bluecave_keeping_config ||
		   [ -z "$(nand_find_volume "$ubidev" rootfs_data)" ]; then
			echo "Not enough free UBI space (${avail_lebs} < ${img_lebs} LEBs)"
			return 1
		fi
		echo "WARNING: sysupgrade -n reclaiming oversized rootfs_data before flashing (${avail_lebs} < ${img_lebs} LEBs); active overlay will be wiped even if flashing fails"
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
	local expected_dir="$(bluecave_board_dir "$(board_name)")"
	local board_dir kernel_length rootfs_length rootfs_type
	local ubidev kern_ubivol root_ubivol

	board_dir="$($cmd < "$tar_file" | tar tf - | grep -m 1 '^sysupgrade-.*/$')"
	board_dir="${board_dir%/}"
	if [ -z "$board_dir" ] || [ "$board_dir" != "$expected_dir" ]; then
		echo "Unexpected sysupgrade board directory '${board_dir}' (expected '${expected_dir}')"
		return 1
	fi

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

		if [ "${USE_CURR_PART:-0}" = "1" ] || [ "${UPGRADE_OPT_USE_CURR_PART:-0}" = "1" ]; then
			echo "Unsupported option -s (use_curr_part): ASUS Blue Cave always flashes the inactive A/B bank to protect the running firmware"
			nand_do_upgrade_failed
		fi

		if ! nand_verify_if_gzip_file "$1" "$cmd" ||
		   ! nand_verify_tar_file "$1" "$cmd"; then
			nand_do_upgrade_failed
		fi

		if [ -f /tmp/sysupgrade.tgz ]; then
			if ! gzip -t /tmp/sysupgrade.tgz 2>/dev/null ||
			   ! tar tzf /tmp/sysupgrade.tgz >/dev/null 2>&1; then
				echo "Corrupt sysupgrade configuration backup (/tmp/sysupgrade.tgz); aborting upgrade"
				nand_do_upgrade_failed
			fi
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
		# and restore config. Refuse to touch the inactive bank unless the
		# currently running bank is already committed in U-Boot (A->0, B->2),
		# so a trial-booted system can never overwrite U-Boot's fallback bank.
		local next_chk expected_chk old_chk cur_chk
		old_chk="$(fw_printenv -n update_chk 2>/dev/null)"
		if [ "$bank" = "B" ]; then
			CI_KERNPART="kernelA"
			CI_ROOTPART="rootfsA"
			expected_chk=2
			next_chk=3
		else
			CI_KERNPART="kernelB"
			CI_ROOTPART="rootfsB"
			expected_chk=0
			next_chk=1
		fi

		if [ "$old_chk" != "$expected_chk" ]; then
			echo "Active bank $bank is not committed in U-Boot (update_chk='${old_chk}', expected '${expected_chk}'); aborting upgrade to protect fallback bank"
			nand_do_upgrade_failed
		fi

		local ubidev="$(nand_find_ubi "$CI_UBIPART")"
		local bank_armed=0 vols_touched=0 revert_ok=1 reset_done=0 restore_ok=0
		if bluecave_upgrade_tar "$1" "$cmd" &&
		   fw_setenv update_chk "$next_chk" &&
		   [ "$(fw_printenv -n update_chk 2>/dev/null)" = "$next_chk" ]; then
			bank_armed=1
			if bluecave_reset_rootfs_data "$ubidev"; then
				reset_done=1
				local had_backup=0
				[ -f /tmp/sysupgrade.tgz ] && had_backup=1
				local attempt=1
				while [ "$attempt" -le 2 ]; do
					if [ "$had_backup" = "1" ] && [ ! -f /tmp/sysupgrade.tgz ]; then
						# Previous attempt moved /tmp/sysupgrade.tgz into
						# /tmp/new_root but failed umount; finish unmounting
						# instead of calling nand_do_restore_config (which
						# would falsely return 0 when /tmp/sysupgrade.tgz is absent).
						sync
						if umount /tmp/new_root 2>/dev/null; then
							rmdir /tmp/new_root 2>/dev/null || true
							restore_ok=1
							break
						fi
					elif nand_do_restore_config; then
						restore_ok=1
						break
					fi
					echo "WARNING: config restore attempt ${attempt} failed; retrying..."
					sleep 1
					attempt=$((attempt + 1))
				done
				if [ "$restore_ok" = "1" ] && sync; then
					echo "sysupgrade successful"
					umount -a
					reboot -f
				fi
				echo "WARNING: rootfs_data was recreated but config restore or sync failed"
			fi
		fi

		# Upgrade failed: revert bank switch if already armed (or if
		# update_chk no longer matches the active bank), and ONLY remove
		# the newly written inactive volumes if we modified them AND
		# verified that U-Boot update_chk points back to the active bank
		# (never delete volumes of a selectable boot target).
		cur_chk="$(fw_printenv -n update_chk 2>/dev/null)"
		if [ "$bank_armed" = "1" ] || [ "$cur_chk" != "$expected_chk" ]; then
			revert_ok=0
			if fw_setenv update_chk "$expected_chk"; then
				cur_chk="$(fw_printenv -n update_chk 2>/dev/null)"
				[ "$cur_chk" = "$expected_chk" ] && revert_ok=1
			fi
			if [ "$revert_ok" != "1" ]; then
				echo "CRITICAL: failed to revert update_chk to ${expected_chk}; keeping ${CI_KERNPART}/${CI_ROOTPART} intact"
			fi
		fi
		if [ -n "$ubidev" ]; then
			if [ "$vols_touched" = "1" ] && [ "$revert_ok" = "1" ]; then
				bluecave_rm_vol "$ubidev" "$CI_KERNPART"
				bluecave_rm_vol "$ubidev" "$CI_ROOTPART"
			fi
			if [ -z "$(nand_find_volume "$ubidev" rootfs_data)" ]; then
				bluecave_create_rootfs_data "$ubidev" && \
					nand_do_restore_config && sync
			elif [ "$reset_done" = "1" ] && [ "$restore_ok" != "1" ] && [ -f /tmp/sysupgrade.tgz ]; then
				echo "Attempting final config restore into recreated rootfs_data before reboot"
				nand_do_restore_config && sync
			elif [ "$reset_done" = "1" ] && [ "$restore_ok" != "1" ]; then
				sync
				umount /tmp/new_root 2>/dev/null || true
			fi
		fi
		nand_do_upgrade_failed
		;;
	*)
		default_do_upgrade "$1"
		;;
	esac
}
