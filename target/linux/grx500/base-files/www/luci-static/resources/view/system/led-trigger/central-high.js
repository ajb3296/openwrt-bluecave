'use strict';
'require baseclass';

return baseclass.extend({
	trigger: _('Central Brightness: High (kernel: central-high)'),
	description: _('Keep the ASUS Blue Cave central LED at high brightness.'),
	kernel: true,
	addFormOptions: function(s) {}
});
