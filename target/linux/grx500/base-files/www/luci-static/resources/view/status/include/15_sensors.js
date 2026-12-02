'use strict';
'require baseclass';
'require rpc';

var callBlueCaveSensors = rpc.declare({
	object: 'luci.bluecave_sensors',
	method: 'get'
});

function progressbar(pct, title) {
	var pc = Math.max(0, Math.min(100, pct || 0));

	return E('div', {
		'class': 'cbi-progressbar',
		'title': title
	}, E('div', { 'style': 'width:%.1f%%'.format(pc) }));
}

return baseclass.extend({
	title: _('CPU & Thermal Sensors'),

	load: function() {
		return L.resolveDefault(callBlueCaveSensors(), {});
	},

	render: function(data) {
		var cpu = L.isObject(data.cpu) ? data.cpu : {},
		    sensors = Array.isArray(data.sensors) ? data.sensors : [],
		    table = E('table', { 'class': 'table' });

		var usageText = (cpu.usage_x10 != null) ? '%.1f%%'.format(cpu.usage_x10 / 10) : _('Measuring...');
		var freqText = (cpu.freq_khz != null) ? '%d MHz'.format(Math.round(cpu.freq_khz / 1000)) : '';
		var govText = cpu.governor ? cpu.governor : '';
		var cpuDetail = usageText;
		if (freqText && govText)
			cpuDetail += ' (%s, %s)'.format(freqText, govText);
		else if (freqText)
			cpuDetail += ' (%s)'.format(freqText);

		table.appendChild(E('tr', { 'class': 'tr' }, [
			E('td', { 'class': 'td left', 'width': '33%' }, [ _('CPU Usage') ]),
			E('td', { 'class': 'td left' }, [
				progressbar((cpu.usage_x10 != null) ? (cpu.usage_x10 / 10) : 0, cpuDetail)
			])
		]));

		for (var i = 0; i < sensors.length; i++) {
			var s = sensors[i],
			    label = s.label || s.name || ('Sensor ' + i),
			    valNode;

			if (s.temp_mc != null) {
				var c = s.temp_mc / 1000.0;
				valNode = progressbar((c / 105.0) * 100.0, '%.1f °C'.format(c));
			} else {
				valNode = E('em', {}, [ _('Off / Unavailable') ]);
			}

			table.appendChild(E('tr', { 'class': 'tr' }, [
				E('td', { 'class': 'td left', 'width': '33%' }, [ label ]),
				E('td', { 'class': 'td left' }, [ valNode ])
			]));
		}

		return table;
	}
});
