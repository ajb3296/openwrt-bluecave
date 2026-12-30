#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
#
# Platform hook invoked by /etc/init.d/packet_steering on network, firewall,
# and interface reloads so OpenWrt's generic packet-steering.uc never
# overwrites the custom GRX350 cross-core RPS layout.

if [ "$1" = "0" ]; then
	mkdir -p /var/lock 2>/dev/null
	(
		flock -x 9 2>/dev/null || true
		echo 0 > /proc/sys/net/core/rps_default_mask 2>/dev/null
		[ -w /proc/sys/net/core/rps_sock_flow_entries ] && \
			echo 0 > /proc/sys/net/core/rps_sock_flow_entries 2>/dev/null
		for q in /sys/class/net/*/queues/rx-*; do
			[ -e "$q/rps_cpus" ] || continue
			dev=${q#/sys/class/net/}
			dev=${dev%%/*}
			[ "$dev" = "lo" ] && continue
			echo 0 > "$q/rps_cpus" 2>/dev/null
			[ -e "$q/rps_flow_cnt" ] && echo 0 > "$q/rps_flow_cnt" 2>/dev/null
		done
	) 9>/var/lock/grx500-rps.lock
else
	/etc/init.d/grx500-rps apply_now
fi
