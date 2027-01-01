'use strict';
'require baseclass';
'require fs';

function parsePaeStats(raw) {
	var out = {};
	if (!raw)
		return out;
	raw.split(/\n/).forEach(function(line) {
		var m = line.match(/^\s*([a-z0-9_]+):\s*(\d+)/);
		if (m)
			out[m[1]] = Number(m[2]);
	});
	return out;
}

function parseDcDiag(raw) {
	var out = {};
	if (!raw)
		return out;
	var m;
	if ((m = raw.match(/dc_enabled=(\d+)/))) out.dc_enabled = Number(m[1]);
	if ((m = raw.match(/dc_active=(\d+)/))) out.dc_active = Number(m[1]);
	if ((m = raw.match(/dqpc=(\d+)/))) out.dqpc = Number(m[1]);
	if ((m = raw.match(/bprc=(\d+)/))) out.bprc = Number(m[1]);
	if ((m = raw.match(/tx_drops=(\d+)/))) out.tx_drops = Number(m[1]);
	if ((m = raw.match(/total_pkts=(\d+)/))) out.umt_pkts = Number(m[1]);
	return out;
}

function parseCocState(raw) {
	var out = {};
	if (!raw)
		return out;
	var m;
	if ((m = raw.match(/enabled=(\d+)/))) out.enabled = Number(m[1]);
	if ((m = raw.match(/ant=0x([0-9a-f]+)\/0x([0-9a-f]+)/i))) {
		out.tx_mask = parseInt(m[1], 16);
		out.rx_mask = parseInt(m[2], 16);
	}
	if ((m = raw.match(/pps=(\d+)/))) out.pps = Number(m[1]);
	return out;
}

function popcount4(mask) {
	var n = 0;
	for (var i = 0; i < 4; i++) {
		if (mask & (1 << i))
			n++;
	}
	return n;
}

function formatAntMode(coc) {
	if (coc.tx_mask == null || coc.rx_mask == null)
		return '?';
	var s = '%d×%d'.format(popcount4(coc.tx_mask), popcount4(coc.rx_mask));
	if (coc.enabled === 0)
		s += ' (' + _('CoC off') + ')';
	else if (coc.pps != null)
		s += ' (%u pps)'.format(coc.pps);
	return s;
}

function formatRadioSummary(dc, coc) {
	if (dc.dc_active === 1) {
		var pkts = dc.dqpc != null ? dc.dqpc : (dc.umt_pkts || 0);
		var drops = dc.tx_drops || 0;
		return 'DC_MODE_0 %s · %s · %s pkts%s'.format(
			_('Active'),
			formatAntMode(coc),
			pkts.toLocaleString(),
			drops > 0 ? ' · %u drops'.format(drops) : ''
		);
	}
	if (dc.dc_enabled === 0)
		return '%s · %s'.format(_('Legacy Host DMA'), formatAntMode(coc));
	if (dc.dc_enabled == null && dc.dc_active == null)
		return _('Unavailable');
	return _('Inactive');
}

function progressbar(value, max) {
	var vn = Number(value) || 0;
	var mn = Number(max) || 1;
	var pc = Math.min(100, Math.floor((100 / mn) * vn));
	return E('div', {
		'class': 'cbi-progressbar',
		'title': '%d / %d (%d%%)'.format(vn, mn, pc)
	}, E('div', { 'style': 'width:%.2f%%'.format(pc) }));
}

return baseclass.extend({
	title: _('Hardware Offload (PAE / DirectConnect)'),

	load: function() {
		return Promise.all([
			L.resolveDefault(fs.trimmed('/sys/kernel/debug/gswip_pae/stats'), ''),
			L.resolveDefault(fs.trimmed('/sys/bus/pci/devices/0001:01:00.0/dc_diag'), ''),
			L.resolveDefault(fs.trimmed('/sys/bus/pci/devices/0001:01:00.0/coc_state'), ''),
			L.resolveDefault(fs.trimmed('/sys/bus/pci/devices/0000:01:00.0/dc_diag'), ''),
			L.resolveDefault(fs.trimmed('/sys/bus/pci/devices/0000:01:00.0/coc_state'), ''),
			L.resolveDefault(fs.trimmed('/sys/module/intel_xrx500_bm/parameters/umt_sw_idle_us'), '')
		]);
	},

	render: function(data) {
		var pae = parsePaeStats(data[0]);
		var dc5g = parseDcDiag(data[1]);
		var coc5g = parseCocState(data[2]);
		var dc2g = parseDcDiag(data[3]);
		var coc2g = parseCocState(data[4]);
		var umtIdle = data[5] ? parseInt(data[5], 10) : NaN;

		var table = E('table', { 'class': 'table' });
		var totalSlots = (pae.active != null && pae.free != null)
			? (pae.active + pae.free + (pae.quar_live || 0))
			: 4096;

		var rows = [
			[
				_('GSWIP-R PAE Engine'),
				pae.ready === 1
					? '%s (%s %s · %s hits · %u errors%s)'.format(
						_('Active'),
						String.format('%1024.2mB', pae.hw_bytes || 0),
						_('offloaded'),
						(pae.hw_hits || 0).toLocaleString(),
						pae.add_errs || 0,
						(pae.quar_live || 0) > 0
							? ' · %u quarantined'.format(pae.quar_live)
							: ''
					)
					: _('Inactive')
			],
			[
				_('Active Hardware Flows'),
				pae.ready === 1
					? progressbar(pae.active || 0, totalSlots)
					: '0'
			],
			[
				_('5 GHz Wi-Fi Offload'),
				formatRadioSummary(dc5g, coc5g)
			],
			[
				_('2.4 GHz Wi-Fi Offload'),
				formatRadioSummary(dc2g, coc2g)
			]
		];

		if (!isNaN(umtIdle)) {
			rows.push([
				_('UMT Polling'),
				umtIdle > 200
					? 'Adaptive (200 µs active / %u µs idle)'.format(umtIdle)
					: 'Fixed (200 µs)'
			]);
		}

		rows.forEach(function(r) {
			table.appendChild(E('tr', { 'class': 'tr' }, [
				E('td', { 'class': 'td left', 'width': '33%' }, [ r[0] ]),
				E('td', { 'class': 'td left' }, [ r[1] ])
			]));
		});

		return table;
	}
});
