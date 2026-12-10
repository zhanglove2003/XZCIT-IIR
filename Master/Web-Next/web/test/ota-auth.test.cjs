const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function loadOta(fetch) {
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
  let tick;
  const context = vm.createContext({
    window, document, Headers, fetch,
    setInterval(callback) { tick = callback; return 1; },
    clearInterval() { tick = null; },
  });
  for (const script of ['html.js', 'store.js', 'ota.js']) {
    vm.runInContext(fs.readFileSync(path.join(__dirname, '../js', script), 'utf8'), context);
  }
  return { ...C50C, elements, logoutCalls: () => logoutCalls, tick: () => tick() };
}

function deferredStatus() {
  const pending = [];
  const page = loadOta(() => new Promise((resolve, reject) => pending.push({ resolve, reject })));
  page.Store.setToken('valid-web-login');
  return { ...page, pending };
}

const flush = () => new Promise(resolve => setImmediate(resolve));

function status(firmware) {
  return { ok: true, json: async () => ({ versions: { firmware } }) };
}

test('OTA renders lock text with escaped characters and empty missing details', async () => {
  const { OTA, elements, pending } = deferredStatus();
  OTA.refresh();
  pending[0].resolve({ ok: true, json: async () => ({ interlocks: [
    { passed: false, lock_id: '"<&>\'', name: '&amp; <电量>', detail: null },
    { passed: true, lock_id: 0, detail: false },
  ] }) });
  await flush();
  assert.equal(elements['ota-interlocks'].innerHTML,
    '<li class="bad"><b>&quot;&lt;&amp;&gt;&#39; &amp;amp; &lt;电量&gt;</b><span></span></li>' +
    '<li class="ok"><b>0 </b><span>false</span></li>');
});

test('an OTA 401 reports its own error without logging out the control page', async () => {
  const { OTA, Store, elements, logoutCalls } = loadOta(async () => new Response(null, { status: 401 }));
  Store.setToken('valid-web-login');
  OTA.refresh();
  await flush();
  assert.equal(logoutCalls(), 0);
  assert.equal(Store.getToken(), 'valid-web-login');
  assert.equal(elements['ota-auth-status'].textContent, '状态请求失败：HTTP 401');
});

test('OTA ignores a status response from a previous page activation', async () => {
  const { OTA, elements, pending } = deferredStatus();
  OTA.setActive(true);
  OTA.setActive(false);
  OTA.setActive(true);
  pending[0].resolve(status('previous-page'));
  await flush();
  assert.equal(elements['ota-fw-version'], undefined);
  pending[1].resolve(status('current'));
  await flush();
  assert.equal(elements['ota-fw-version'].textContent, 'current');
});

test('an older OTA error cannot replace the current successful status', async () => {
  const { OTA, elements, pending } = deferredStatus();
  OTA.refresh();
  OTA.refresh();
  pending[1].resolve(status('current'));
  await flush();
  pending[0].reject(new Error('stale network failure'));
  await flush();
  assert.equal(elements['ota-auth-status'].textContent, '已认证');
  assert.equal(elements['ota-busy'].textContent, '空闲');
});

test('an older successful response cannot clear a newer status failure', async () => {
  const { OTA, elements, pending } = deferredStatus();
  OTA.refresh();
  OTA.refresh();
  pending[1].reject(new Error('current network failure'));
  await flush();
  pending[0].resolve(status('old'));
  await flush();
  assert.equal(elements['ota-auth-status'].textContent, '状态请求失败：current network failure');
  assert.equal(elements['ota-apply-btn'].disabled, true);
});

test('an OTA reply for a discarded token cannot render authenticated status', async () => {
  const { OTA, Store, elements, pending } = deferredStatus();
  OTA.refresh();
  Store.setToken('');
  OTA.refresh();
  pending[0].resolve(status('previous-login'));
  await flush();
  assert.match(elements['ota-auth-status'].textContent, /^请先登录/);
  assert.equal(elements['ota-apply-btn'].disabled, true);
});

test('a reply for a replaced OTA token is ignored before the next poll', async () => {
  const { OTA, Store, elements, pending } = deferredStatus();
  OTA.refresh();
  Store.setToken('replacement-login');
  pending[0].resolve(status('previous-login'));
  await flush();
  assert.equal(elements['ota-auth-status'], undefined);
  assert.equal(elements['ota-fw-version'], undefined);
});

test('a slow OTA response may render while the next poll is pending', async () => {
  const { OTA, elements, pending, tick } = deferredStatus();
  OTA.setActive(true);
  tick();
  assert.equal(pending.length, 2);
  pending[0].resolve(status('slow'));
  await flush();
  assert.equal(elements['ota-fw-version'].textContent, 'slow');
  pending[1].resolve(status('newer'));
  await flush();
  assert.equal(elements['ota-fw-version'].textContent, 'newer');
});
