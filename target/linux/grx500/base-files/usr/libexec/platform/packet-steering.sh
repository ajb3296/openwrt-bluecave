#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
#
# Platform hook invoked by /etc/init.d/packet_steering on network, firewall,
# and interface reloads so OpenWrt's generic packet-steering.uc never
# overwrites the custom GRX350 cross-core RPS layout.

if [ "$1" = "0" ]; then
	echo 0 > /proc/sys/net/core/rps_default_mask 2>/dev/null
	for q in /sys/class/net/*/queues/rx-*; do
		[ -e "$q/rps_cpus" ] || continue
		dev=${q#/sys/class/net/}
		dev=${dev%%/*}
		[ "$dev" = "lo" ] && continue
		echo 0 > "$q/rps_cpus" 2>/dev/null
	done
else
	echo 8 > /proc/sys/net/core/rps_default_mask 2>/dev/null
	/etc/init.d/grx500-rps apply_now
fi
