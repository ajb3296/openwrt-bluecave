'use strict';
'require baseclass';

return baseclass.extend({
	trigger: _('Central Brightness: Low (kernel: central-low)'),
	description: _('Keep the ASUS Blue Cave central LED at low brightness.'),
	kernel: true,
	addFormOptions: function(s) {}
});
