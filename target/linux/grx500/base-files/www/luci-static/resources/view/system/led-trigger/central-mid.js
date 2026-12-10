'use strict';
'require baseclass';

return baseclass.extend({
	trigger: _('Central Brightness: Mid (kernel: central-mid)'),
	description: _('Keep the ASUS Blue Cave central LED at medium brightness.'),
	kernel: true,
	addFormOptions: function(s) {}
});
