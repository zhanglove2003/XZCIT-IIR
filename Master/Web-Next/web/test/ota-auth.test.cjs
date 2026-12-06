const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

test('an OTA 401 reports its own error without logging out the control page', async () => {
  const elements = {};
  let logoutCalls = 0;
  const document = {
    readyState: 'loading',
    addEventListener() {},
    getElementById(id) { return elements[id] ||= { textContent: '', hidden: false }; },
  };
  const C50C = {
    Store: { getToken() { return 'valid-web-login'; } },
    Auth: { onUnauthorized() { logoutCalls++; } },
  };
  const window = { C50C };
  vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../js/ota.js'), 'utf8'), {
    window, document, fetch: async () => ({ ok: false, status: 401 }),
  });
  C50C.OTA.refresh();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(logoutCalls, 0);
  assert.equal(elements['ota-auth-status'].textContent, '状态请求失败：HTTP 401');
});
