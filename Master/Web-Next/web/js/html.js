(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var entities = { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' };

  // For HTML text and quoted attributes. Missing values render as empty text.
  C.escapeHtml = function (value) {
    return String(value == null ? '' : value).replace(/[&<>"']/g, function (ch) {
      return entities[ch];
    });
  };
})();
