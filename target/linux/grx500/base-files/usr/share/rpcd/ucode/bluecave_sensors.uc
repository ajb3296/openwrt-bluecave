#!/usr/bin/env ucode
// SPDX-License-Identifier: GPL-2.0-only

'use strict';

import { glob, readfile, writefile } from 'fs';

const CPU_CACHE = '/tmp/.bc_cpu_stat';

function read_trim(path) {
	let v = readfile(path);
	return (v != null) ? trim(v) : null;
}

function get_cpu() {
	let stat = readfile('/proc/stat');
	let total = 0, idle = 0, usage = null;

	if (stat != null) {
		let line = split(stat, '\n')[0];
		let parts = split(trim(line), /\s+/);
		if (parts[0] == 'cpu' && length(parts) >= 5) {
			for (let i = 1; i < length(parts); i++)
				total += +parts[i];
			idle = (+parts[4]) + (+(parts[5] || 0));

			let prev_raw = readfile(CPU_CACHE);
			if (prev_raw != null) {
				let p = split(trim(prev_raw), ' ');
				let pt = +(p[0] || 0);
				let pi = +(p[1] || 0);
				let dt = total - pt;
				let di = idle - pi;
				if (dt > 0 && di >= 0 && di <= dt)
					usage = ((dt - di) * 1000) / dt; /* tenths of % */
			}
			writefile(CPU_CACHE, `${total} ${idle}`);
		}
	}

	let freq_s = read_trim('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq');
	let gov = read_trim('/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor');

	return {
		usage_x10: (usage != null) ? int(usage) : null,
		freq_khz: (freq_s != null) ? +freq_s : null,
		governor: gov
	};
}

function get_sensors() {
	let list = [];
	let dirs = sort(glob('/sys/class/hwmon/hwmon*') || []);

	for (let d in dirs) {
		let name = read_trim(`${d}/name`) || '';
		let label = read_trim(`${d}/temp1_label`) || name;
		let temp_s = read_trim(`${d}/temp1_input`);
		push(list, {
			name: name,
			label: label,
			temp_mc: (temp_s != null && temp_s != '') ? +temp_s : null
		});
	}

	return list;
}

const methods = {
	get: {
		call: function() {
			return {
				cpu: get_cpu(),
				sensors: get_sensors()
			};
		}
	}
};

return { 'luci.bluecave_sensors': methods };
