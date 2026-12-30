'use strict';
'require dom';
'require poll';
'require request';
'require rpc';
'require view';
'require ui';

document.head.append(E('style', {'type': 'text/css'},
`
:root {
	--app-temp-status-temp: #147aff;
	--app-temp-status-hot: orange;
	--app-temp-status-overheat: red;
}
.svg_background {
	width: 100%;
	height: 300px;
	border: 1px solid #000;
	background: #fff;
}
[data-darkmode="true"] .svg_background {
	background-color: var(--background-color-high) !important;
}
.graph_legend {
	border-bottom: 2px solid;
}
.temp {
	border-color: var(--app-temp-status-temp);
}
.hot {
	border-color: var(--app-temp-status-hot);
}
.overheat {
	border-color: var(--app-temp-status-overheat);
}
svg line.grid {
	stroke: black;
	stroke-width: 0.1;
}
[data-darkmode="true"] svg line.grid {
	stroke: #fff !important;
}
svg text {
	fill: #eee;
	font-size: 9pt;
	font-family: sans-serif;
	text-shadow: 1px 1px 1px #000;
}
svg #temp_line {
	fill: var(--app-temp-status-temp);
	fill-opacity: 0.4;
	stroke: var(--app-temp-status-temp);
	stroke-width: 1;
}
svg #hot_line {
	stroke: var(--app-temp-status-hot);
	stroke-width: 1;
}
svg #overheat_line {
	stroke: var(--app-temp-status-overheat);
	stroke-width: 1;
}
`));

Math.log2 = Math.log2 || (x => Math.log(x) * Math.LOG2E);

return view.extend({
	tempHot       : 95,

	tempOverheat  : 105,

	pollInterval  : 3,

	tempBufferSize: 4,

	sensorsData   : null,

	sensorsPath   : [],

	tempSources   : {},

	graphPolls    : [],

	pollCount     : 0,

	rescanInterval: 10,

	lastSensorCount: 0,

	svgTemplate   : null,

	mapEl         : null,

	tabsEl        : null,

	callSensors   : rpc.declare({
		object: 'luci.temp-status',
		method: 'getSensors',
		expect: { '': {} },
	}),

	callTempData  : rpc.declare({
		object: 'luci.temp-status',
		method: 'getTempData',
		params: [ 'tpaths' ],
		expect: { '': {} },
	}),

	formatTemp(mc) {
		return Number((mc / 1000).toFixed(1));
	},

	sortFunc(a, b) {
		return (a.number > b.number) ? 1 : (a.number < b.number) ? -1 : 0;
	},

	getSensorsData() {
		return L.resolveDefault(this.callSensors(), null).then(data => {
			let now = new Date().getTime();
			if(data) {
				let seen = new Set();

				this.lastSuccessTime = now;
				this.pollError = false;
				this.sensorsData = data.sensors;
				let tempData     = data.temp || {};
				if(this.sensorsData) {
					for(let e of Object.values(this.sensorsData)) {
						e.sort(this.sortFunc);

						for(let i of Object.values(e)) {
							let sensor = i.title || i.item;

							if(i.sources === undefined) {
								continue;
							};

							i.sources.sort(this.sortFunc);

							for(let j of i.sources) {
								let path = j.path;
								seen.add(path);
								let temp = tempData[path];
								let name = (j.label !== undefined) ? sensor + " / " + j.label :
									(j.item !== undefined) ? sensor + " / " + j.item.replace(/_input$/, "") : sensor

								if(temp !== undefined && temp !== null) {
									temp = this.formatTemp(temp);
								};

								let temp_hot      = NaN;
								let temp_overheat = NaN;
								let tpoints       = j.tpoints;

								if(tpoints) {
									for(let tp of Object.values(tpoints)) {
										let t = this.formatTemp(tp.temp);
										if(isNaN(t)) {
											continue;
										};
										if(tp.type === 'max' || tp.type === 'critical' || tp.type === 'emergency') {
											if(!(temp_overheat <= t)) {
												temp_overheat = t;
											};
										}
										else if(tp.type === 'hot' || tp.type === 'passive') {
											if(!(temp_hot <= t)) {
												temp_hot = t;
											};
										};
									};
								};

								if(isNaN(temp_hot) && isNaN(temp_overheat)) {
									temp_hot      = this.tempHot;
									temp_overheat = this.tempOverheat;
								};

								if(!(path in this.tempSources)) {
									this.tempSources[path] = {
										name,
										path,
										temp: [ [ now, (temp === undefined || temp === null) ? NaN : temp ] ],
										temp_hot,
										temp_overheat,
										tpoints,
									};
								} else {
									this.tempSources[path].name          = name;
									this.tempSources[path].temp_hot      = temp_hot;
									this.tempSources[path].temp_overheat = temp_overheat;
									this.tempSources[path].tpoints       = tpoints;
									let temp_array = this.tempSources[path].temp;
									temp_array.push([ now, (temp === undefined || temp === null) ? NaN : temp ]);
									if(temp_array.length > this.tempBufferSize) {
										temp_array.shift();
									};
								};
							};
						};
					};
				};

				/* Mark any previously known sensor absent from this rescan as missing (NaN) immediately */
				for(let path of Object.keys(this.tempSources)) {
					if(!seen.has(path)) {
						let temp_array = this.tempSources[path].temp;
						temp_array.push([ now, NaN ]);
						if(temp_array.length > this.tempBufferSize) {
							temp_array.shift();
						};
					};
				};

				this.lastSensorCount = seen.size;
				this.sensorsPath = Array.from(new Set([
					...Object.keys(tempData),
					...Object.keys(this.tempSources),
				]));
			} else {
				this.pollError = true;
				for(let path of Object.keys(this.tempSources)) {
					let temp_array = this.tempSources[path].temp;
					temp_array.push([ now, NaN ]);
					if(temp_array.length > this.tempBufferSize) {
						temp_array.shift();
					};
				};
			};
			return this.tempSources;
		});
	},

	getTempData() {
		return L.resolveDefault(this.callTempData(this.sensorsPath), null).then(data => {
			let now = new Date().getTime();
			if(data && this.sensorsData && data.temp) {
				let tempData = data.temp;
				this.lastSuccessTime = now;
				this.pollError = false;
				for(let path of Object.keys(this.tempSources)) {
					let temp = tempData[path];
					if(temp !== undefined && temp !== null) {
						temp = this.formatTemp(temp);
					};
					let temp_array = this.tempSources[path].temp;
					temp_array.push([ now, (temp === undefined || temp === null) ? NaN : temp ]);
					if(temp_array.length > this.tempBufferSize) {
						temp_array.shift();
					};
				};
			} else {
				this.pollError = true;
				for(let path of Object.keys(this.tempSources)) {
					let temp_array = this.tempSources[path].temp;
					temp_array.push([ now, NaN ]);
					if(temp_array.length > this.tempBufferSize) {
						temp_array.shift();
					};
				};
			};
			return this.tempSources;
		});
	},

	loadSVG(src) {
		return request.get(src).then(response => {
			if(!response.ok) {
				throw new Error(response.statusText);
			};

			return E('div', {
				'class': 'svg_background',
			}, E(response.text()));
		});
	},

	updateGraph(tpath, svg, y_peaks, lines, cb) {
		let G                 = svg.firstElementChild;
		let view              = document.querySelector('#view');
		let width             = (view && view.offsetWidth > 2) ? (view.offsetWidth - 2) : 600;
		let height            = 300 - 2;
		let base_step         = 5;
		let time_interval     = 60;
		let time_interval_min = time_interval / 60
		let step              = base_step * this.pollInterval;
		let data_wanted       = Math.max(2, Math.ceil(width / step));
		let timeline_offset   = width % step;
		let data_values       = [];
		let line_elements     = [];

		for(let i = 0; i < lines.length; i++) {
			if(lines[i] != null) {
				data_values.push([]);
			};
		};

		let info = {
			line_current : [],
			line_average : [],
			line_peak    : [],
			line_min     : [],
			hot_line     : svg.firstElementChild.getElementById('hot_line'),
			overheat_line: svg.firstElementChild.getElementById('overheat_line'),
		};

		/* prefill datasets */
		for(let i = 0; i < data_values.length; i++) {
			for(let j = 0; j < data_wanted; j++) {
				data_values[i][j] = NaN;
			};
		};

		/* plot horizontal time interval lines */
		for(let i = width % (base_step * time_interval); i < width; i += base_step * time_interval) {
			let x    = i - (timeline_offset);
			let line = document.createElementNS('http://www.w3.org/2000/svg', 'line');
				line.setAttribute('x1', x);
				line.setAttribute('y1', 0);
				line.setAttribute('x2', x);
				line.setAttribute('y2', '100%');
				line.setAttribute('class', 'grid');

			let text = document.createElementNS('http://www.w3.org/2000/svg', 'text');
				text.setAttribute('x', x + 5);
				text.setAttribute('y', 15);
				text.append(document.createTextNode(String((width - i) / base_step / time_interval) + 'm'));

			G.append(line);
			G.append(text);
		};

		info.interval  = this.pollInterval;
		info.timeframe = Math.floor(data_wanted / time_interval * this.pollInterval);

		this.graphPolls.push({
			tpath,
			svg,
			y_peaks,
			lines,
			cb,
			info,
			width,
			height,
			step,
			data_wanted,
			values     : data_values,
			timestamp  : 0,
			fill       : 1,
		});
	},

	buildSensorTabs(tsources) {
		if(!this.mapEl || !this.svgTemplate || !tsources) {
			return;
		};

		let known = new Set(this.graphPolls.map(ctx => ctx.tpath));
		let newSources = Object.values(tsources).filter(
			s => s && s.name && s.path && !known.has(s.path));

		if(newSources.length === 0) {
			return;
		};

		if(!this.tabsEl) {
			this.mapEl.innerHTML = '';
			this.tabsEl = E('div');
			this.mapEl.append(this.tabsEl);
		};

		for(let i of newSources) {
			let tsource_name     = i.name;
			let tsource_path     = i.path;
			let tsource_hot      = i.temp_hot;
			let tsource_overheat = i.temp_overheat;
			let tsource_tpoints  = i.tpoints;

			let csvg            = this.svgTemplate.cloneNode(true);
			let tpoints_table   = E('table', { 'class': 'table', 'data-graph': 'tpoints_table' });
			let tpoints_section = E('div', {
				'class': 'cbi-section-node',
				'data-graph': 'tpoints_section',
				'style': 'display:none',
			}, [ tpoints_table ]);

			if(tsource_tpoints) {
				let hasRows = false;
				for(let tp of Object.values(tsource_tpoints)) {
					let t = this.formatTemp(tp.temp);
					if(isNaN(t)) {
						continue;
					};
					hasRows = true;
					tpoints_table.append(
						E('tr', { 'class': 'tr' }, [
							E('td', { 'class': 'td left' }, [ tp.type ]),
							E('td', { 'class': 'td left' }, t + ' °C' ),
						])
					);
				};
				if(hasRows) {
					tpoints_section.style.display = '';
				};
			};

			let safe_tab_title = String(tsource_name).replace(/[&<>]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
			this.tabsEl.append(E('div', { 'class': 'cbi-section', 'data-tab': tsource_path, 'data-tab-title': safe_tab_title }, [
				csvg,
				E('div', { 'class': 'right' }, E('small', { 'data-graph': 'scale' }, '-')),
				E('br'),
				E('table', { 'class': 'table', 'style': 'width:100%;table-layout:fixed' }, [
					E('tr', { 'class': 'tr' }, [
						E('td', { 'class': 'td right top' }, E('strong', { 'class': 'graph_legend temp' }, _('Temperature') + ':')),
						E('td', { 'class': 'td', 'data-graph': 'temp_cur' }, '-'),

						E('td', { 'class': 'td right top' }, E('strong', {}, _('Minimum:'))),
						E('td', { 'class': 'td', 'data-graph': 'temp_min' }, '-'),

						E('td', { 'class': 'td right top' }, E('strong', {}, _('Average:'))),
						E('td', { 'class': 'td', 'data-graph': 'temp_avg' }, '-'),

						E('td', { 'class': 'td right top' }, E('strong', {}, _('Peak:'))),
						E('td', { 'class': 'td', 'data-graph': 'temp_peak' }, '-'),
					]),
					E('tr', {
						'class': 'tr',
						'data-graph': 'temp_hot_row',
						'style': isNaN(tsource_hot) ? 'display:none' : '',
					}, [
						E('td', { 'class': 'td right top' }, E('strong', { 'class': 'graph_legend hot' }, _('Hot:'))),
						E('td', { 'class': 'td', 'data-graph': 'temp_hot' }, !isNaN(tsource_hot) ? (tsource_hot + ' °C') : '-'),

						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
					]),
					E('tr', {
						'class': 'tr',
						'data-graph': 'temp_overheat_row',
						'style': isNaN(tsource_overheat) ? 'display:none' : '',
					}, [
						E('td', { 'class': 'td right top' }, E('strong', { 'class': 'graph_legend overheat' }, _('Overheat:'))),
						E('td', { 'class': 'td', 'data-graph': 'temp_overheat' }, !isNaN(tsource_overheat) ? (tsource_overheat + ' °C') : '-'),

						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
						E('td', { 'class': 'td right top' }),
					]),
				]),
				E('br'),
				tpoints_section || '',
				E('br'),
			]));

			this.updateGraph(
				tsource_path,
				csvg,
				{ 't1': 120, 't2': 180, 'incr': 60 },
				[ { 'line': 'temp_line' } ],
				(svg, info) => {
					let G = svg.firstElementChild, tab = svg.parentNode;

					G.getElementById('label_25').firstChild.data = '%d °C'.format(info.label_25);
					G.getElementById('label_50').firstChild.data = '%d °C'.format(info.label_50);
					G.getElementById('label_75').firstChild.data = '%d °C'.format(info.label_75);

					let scaleText = _('(%d minute window, %d second interval)').format(info.timeframe, info.interval);
					if(this.pollError) {
						let lastStr = this.lastSuccessTime ? new Date(this.lastSuccessTime).toLocaleTimeString() : '-';
						scaleText += ` — ${_('Update error')} (${_('last OK')}: ${lastStr})`;
					};
					tab.querySelector('[data-graph="scale"]').firstChild.data = scaleText;

					dom.content(tab.querySelector('[data-graph="temp_cur"]'), (info.line_current[0] != null && !isNaN(info.line_current[0])) ? (info.line_current[0] + ' °C') : '-');
					dom.content(tab.querySelector('[data-graph="temp_min"]'), !isNaN(info.line_min[0]) ? (info.line_min[0] + ' °C') : '-');
					dom.content(tab.querySelector('[data-graph="temp_avg"]'), !isNaN(info.line_average[0]) ? (info.line_average[0] + ' °C') : '-');
					dom.content(tab.querySelector('[data-graph="temp_peak"]'), !isNaN(info.line_peak[0]) ? (info.line_peak[0] + ' °C') : '-');
					let hotRow = tab.querySelector('[data-graph="temp_hot_row"]');
					let hotEl = tab.querySelector('[data-graph="temp_hot"]');
					if(hotEl) {
						dom.content(hotEl, !isNaN(info.temp_hot) ? (info.temp_hot + ' °C') : '-');
					};
					if(hotRow) {
						hotRow.style.display = isNaN(info.temp_hot) ? 'none' : '';
					};
					let ohRow = tab.querySelector('[data-graph="temp_overheat_row"]');
					let ohEl = tab.querySelector('[data-graph="temp_overheat"]');
					if(ohEl) {
						dom.content(ohEl, !isNaN(info.temp_overheat) ? (info.temp_overheat + ' °C') : '-');
					};
					if(ohRow) {
						ohRow.style.display = isNaN(info.temp_overheat) ? 'none' : '';
					};
					let tpSec = tab.querySelector('[data-graph="tpoints_section"]');
					let tpTbl = tab.querySelector('[data-graph="tpoints_table"]');
					if(tpSec && tpTbl) {
						let rows = [];
						if(info.tpoints) {
							for(let tp of Object.values(info.tpoints)) {
								let t = this.formatTemp(tp.temp);
								if(isNaN(t)) {
									continue;
								};
								rows.push(E('tr', { 'class': 'tr' }, [
									E('td', { 'class': 'td left' }, [ tp.type ]),
									E('td', { 'class': 'td left' }, t + ' °C' ),
								]));
							};
						};
						dom.content(tpTbl, rows);
						tpSec.style.display = rows.length ? '' : 'none';
					};
				}
			);
		};

		let tabNodes = Array.from(this.tabsEl.children).filter(el => el.hasAttribute('data-tab'));
		if(tabNodes.length > 0) {
			if(this.tabsEl.getAttribute('data-initialized') === 'true') {
				let prevMenu = this.tabsEl.previousElementSibling;
				if(prevMenu && prevMenu.classList && prevMenu.classList.contains('cbi-tabmenu')) {
					prevMenu.remove();
				};
				this.tabsEl.removeAttribute('data-initialized');
			};
			ui.tabs.initTabGroup(tabNodes);
		};
	},

	pollData() {
		poll.add(L.bind(function() {
			this.pollCount++;
			let req = (this.lastSensorCount === 0 || this.sensorsPath.length === 0 ||
				   (this.pollCount % this.rescanInterval) === 0) ?
				this.getSensorsData() : this.getTempData();
			return req.then(L.bind(function(datasets) {
				this.buildSensorTabs(datasets);
				for(let gi = 0; gi < this.graphPolls.length; gi++) {
					let ctx = this.graphPolls[gi];

					if(!datasets[ctx.tpath]) {
						continue;
					};

					let data = datasets[ctx.tpath].temp;

					if(!data) {
						continue;
					};

					let values         = ctx.values;
					let lines          = ctx.lines;
					let info           = ctx.info;
					let y_peaks        = ctx.y_peaks;
					let temp_hot       = datasets[ctx.tpath].temp_hot;
					let temp_overheat  = datasets[ctx.tpath].temp_overheat;
					let data_scale     = 0;
					let data_wanted    = ctx.data_wanted;
					let last_timestamp = NaN;

					for(let i = 0, di = 0; di < lines.length; di++) {
						if(lines[di] == null) {
							continue;
						};

						for(let j = 0; j < data.length; j++) {

							/* skip overlapping and empty entries */
							if(data[j][0] <= ctx.timestamp) {
								continue;
							};

							if(i == 0) {
								ctx.fill++;
								last_timestamp = data[j][0];
							};

							info.line_current[i] = data[j][di + 1];
							values[i].push(info.line_current[i]);
						};

						i++;
					};

					/* cut off outdated entries */
					ctx.fill = Math.min(ctx.fill, data_wanted);

					for(let i = 0; i < values.length; i++) {
						let len = values[i].length;
						values[i] = values[i].slice(len - data_wanted, len);

						/* find peaks, averages */
						info.line_peak[i]    = NaN;
						info.line_average[i] = 0;
						info.line_min[i]     = NaN;

						let nonempty = 0;
						for(let j = 0; j < values[i].length; j++) {
							let v = values[i][j];
							if(v == null || isNaN(v)) {
								continue;
							};

							info.line_peak[i] = isNaN(info.line_peak[i]) ? v : Math.max(info.line_peak[i], v);
							info.line_peak[i] = Number(info.line_peak[i].toFixed(1));
							info.line_min[i]  = isNaN(info.line_min[i]) ? v : Math.min(info.line_min[i], v);
							info.line_min[i]  = Number(info.line_min[i].toFixed(1));

							nonempty++;
							info.line_average[i] += v;
						};

						info.line_average[i] = nonempty ? Number((info.line_average[i] / nonempty).toFixed(1)) : NaN;
					};

					info.peak = Math.max.apply(Math, info.line_peak);

					/* remember current timestamp, calculate horizontal scale */
					if(!isNaN(last_timestamp)) {
						ctx.timestamp = last_timestamp;
					};

					if(isNaN(info.peak) || info.peak <= 0) {
						info.peak = y_peaks ? y_peaks.t1 : 100;
					} else if(y_peaks) {
						info.peak = (info.peak > y_peaks.t2) ? y_peaks.t2 + y_peaks.incr :
							((info.peak > y_peaks.t1) ? y_peaks.t1 + y_peaks.incr : y_peaks.t1);
					} else {
						let size  = Math.floor(Math.log2(info.peak));
						let div   = Math.pow(2, size - (size % 10));
						let mult  = info.peak / div;
						    mult  = (mult < 5) ? 2 : ((mult < 50) ? 10 : ((mult < 500) ? 100 : 1000));
						info.peak = info.peak + (mult * div) - (info.peak % (mult * div));
					};

					data_scale = ctx.height / info.peak;

					/* plot data: break path on missing (NaN) samples while keeping 0 °C plotted */
					for(let i = 0, di = 0; di < lines.length; di++) {
						if(lines[di] == null) {
							continue;
						};

						let el = ctx.svg.firstElementChild.getElementById(lines[di].line);
						if(!el) {
							i++;
							continue;
						};

						let vals = values[i];
						let dParts = [];
						let j = 0;
						while(j < vals.length) {
							if(vals[j] == null || isNaN(vals[j])) {
								j++;
								continue;
							};

							let start = j;
							while(j < vals.length && vals[j] != null && !isNaN(vals[j])) {
								j++;
							};
							let end = j - 1;
							let xStart = start * ctx.step;
							let seg = `M ${xStart},${ctx.height}`;
							let lastY = ctx.height;

							for(let k = start; k <= end; k++) {
								let x = k * ctx.step;
								let y = ctx.height - Math.floor(vals[k] * data_scale);
								y = Math.max(0, Math.min(ctx.height, y));
								seg += ` L ${x},${y}`;
								lastY = y;
							};

							let xEnd = (end === vals.length - 1) ? ctx.width :
								((start === end) ? Math.min(ctx.width, xStart + 1) : (end * ctx.step));
							if(xEnd !== end * ctx.step) {
								seg += ` L ${xEnd},${lastY}`;
							};
							seg += ` L ${xEnd},${ctx.height}`;
							dParts.push(seg);
						};

						if(el.tagName && el.tagName.toLowerCase() === 'path') {
							el.setAttribute('d', dParts.join(' '));
						} else {
							let pt = '0,' + ctx.height;
							let y  = ctx.height;
							for(let k = 0; k < vals.length; k++) {
								let x = k * ctx.step;
								if(vals[k] != null && !isNaN(vals[k])) {
									y = Math.max(0, Math.min(ctx.height, ctx.height - Math.floor(vals[k] * data_scale)));
								} else {
									y = ctx.height + 1;
								};
								pt += ` ${x},${y}`;
							};
							pt += ` ${ctx.width},${y} ${ctx.width},${ctx.height}`;
							el.setAttribute('points', pt);
						};

						i++;
					};

					/* hot line y */
					if(info.hot_line) {
						let hy = !isNaN(temp_hot) ? (ctx.height - Math.floor(temp_hot * data_scale)) : -1;
						if(hy < 0 || hy > ctx.height) {
							hy = -1;
						};
						info.hot_line.setAttribute('y1', hy);
						info.hot_line.setAttribute('y2', hy);
					};

					/* overheat line y */
					if(info.overheat_line) {
						let oy = !isNaN(temp_overheat) ? (ctx.height - Math.floor(temp_overheat * data_scale)) : -1;
						if(oy < 0 || oy > ctx.height) {
							oy = -1;
						};
						info.overheat_line.setAttribute('y1', oy);
						info.overheat_line.setAttribute('y2', oy);
					};

					info.temp_hot      = temp_hot;
					info.temp_overheat = temp_overheat;
					info.tpoints       = datasets[ctx.tpath].tpoints;
					info.label_25 = 0.25 * info.peak;
					info.label_50 = 0.50 * info.peak;
					info.label_75 = 0.75 * info.peak;

					if(typeof(ctx.cb) == 'function') {
						ctx.cb(ctx.svg, info);
					};
				};
			}, this));
		}, this), this.pollInterval);
	},

	load() {
		return Promise.all([
			this.loadSVG(L.resource('svg/temperature.svg')),
			this.getSensorsData(),
		]);
	},

	render(data) {
		let svg      = data[0];
		let tsources = data[1];
		let map      = E('div', { 'class': 'cbi-map', 'id': 'map' });

		this.svgTemplate = svg;
		this.mapEl       = map;
		this.tabsEl      = null;

		if(!tsources || Object.keys(tsources).length == 0) {
			map.append(E('div', { 'class': 'cbi-section' },
				E('div', { 'class': 'cbi-section-node' },
					E('div', { 'class': 'cbi-value' },
						E('em', {}, _('No temperature sensors available'))
					)
				)
			));
		} else {
			this.buildSensorTabs(tsources);
		};

		this.pollData();

		return  E([], [
			E('h2', _('Temperature')),
			E('div', {'class': 'cbi-map-descr'}, _('This page displays the temperature sensors data.')),
			map,
		]);
	},

	handleSaveApply: null,
	handleSave     : null,
	handleReset    : null,
});
