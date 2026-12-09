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
    Auth: { onUnauthorized() { logoutCalls++; } },
  };
  const window = { C50C };
  const context = vm.createContext({
    window, document, Headers, fetch: async () => new Response(null, { status: 401 }),
  });
  for (const script of ['store.js', 'ota.js']) {
    vm.runInContext(fs.readFileSync(path.join(__dirname, '../js', script), 'utf8'), context);
  }
  C50C.Store.setToken('valid-web-login');
  C50C.OTA.refresh();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(logoutCalls, 0);
  assert.equal(C50C.Store.getToken(), 'valid-web-login');
  assert.equal(elements['ota-auth-status'].textContent, '状态请求失败：HTTP 401');
});
