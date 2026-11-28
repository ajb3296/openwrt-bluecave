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
	return 0
}

platform_do_upgrade() {
	local board=$(board_name)

	case "$board" in
	asus,blue-cave)
		# Stock U-Boot attaches UBI on MTD "system_sw" with dual A/B
		# volumes (kernelA/rootfsA and kernelB/rootfsB) and switches
		# banks via update_chk:
		#   update_chk=1 -> check_image1 -> switchbankB; update_chk=0; save
		#   update_chk=3 -> check_image3 -> switchbankA; update_chk=2; save
		local bank=$(bluecave_get_active_bank)

		CI_UBIPART="system_sw"
		if command -v fw_setenv >/dev/null 2>&1 && [ -s /etc/fw_env.config ]; then
			# Power-loss-safe A/B upgrade: write to the INACTIVE bank,
			# and arm stock U-Boot to switch ONLY after flashing succeeds.
			local next_chk
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelA"
				CI_ROOTPART="rootfsA"
				next_chk=3
			else
				CI_KERNPART="kernelB"
				CI_ROOTPART="rootfsB"
				next_chk=1
			fi

			if nand_upgrade_tar "$1"; then
				fw_setenv update_chk "$next_chk"
				nand_do_upgrade_success
			else
				nand_do_upgrade_failed
			fi
		else
			# Fallback when fw_setenv is unavailable: update active bank in-place.
			if [ "$bank" = "B" ]; then
				CI_KERNPART="kernelB"
				CI_ROOTPART="rootfsB"
			else
				CI_KERNPART="kernelA"
				CI_ROOTPART="rootfsA"
			fi

			nand_do_upgrade "$1"
		fi
		;;
	*)
		default_do_upgrade "$1"
		;;
	esac
}
