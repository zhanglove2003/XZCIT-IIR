const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture(responses) {
  const elements = {};
  const requests = [];
  const messages = [];
  const unauthorized = [];
  function element(id) {
    return elements[id] ||= {
      textContent: '', disabled: false, attrs: {}, handlers: {}, style: {},
      classList: { toggle() {} },
      addEventListener(name, fn) { this.handlers[name] = fn; },
      setAttribute(name, value) { this.attrs[name] = value; },
      click() { this.handlers.click.call(this); },
    };
  }
  const window = { C50C: { Auth: {
    require() { return true; }, onUnauthorized(message) { unauthorized.push(message); },
  }, App: {
    util: { $: element, T(el, text) { el.textContent = text; },
      toast(text) { messages.push(text); } },
  } } };
  function fetch(url, opts) {
    requests.push({ url, method: opts.method, auth: new Headers(opts.headers).get('Authorization') });
    const response = responses.shift();
    return Promise.resolve({ ok: response.ok, status: response.status || 200,
      json: () => Promise.resolve(response.body) });
  }
  const context = vm.createContext({ window, fetch, Headers, setTimeout, clearTimeout, Date });
  for (const script of ['store.js', 'app-nav-map.js']) {
    vm.runInContext(fs.readFileSync(path.join(__dirname, '../js', script), 'utf8'), context);
  }
  const { Store, App } = window.C50C;
  Store.setToken('admin-token');
  Store.state.ui.authed = true;
  App.NavMap.bind();
  return { element, authenticate: () => Store.emit('auth', { ok: true }), requests, messages, unauthorized };
}

async function flush() { await new Promise(resolve => setImmediate(resolve)); }

test('map recording reads service state and toggles start then save', async () => {
  const f = fixture([
    { ok: true, body: { ok: true, state: 'idle' } },
    { ok: true, body: { ok: true, state: 'recording' } },
    { ok: true, body: { ok: true, state: 'idle', map: '/tmp/maps/new/map.yaml' } },
  ]);
  f.authenticate();
  await flush();
  assert.equal(f.element('m-record').textContent, '地图录入');
  f.element('m-record').click();
  await flush();
  assert.equal(f.element('m-record').textContent, '结束录入并保存');
  assert.equal(f.element('m-record').attrs['aria-pressed'], 'true');
  f.element('m-record').click();
  await flush();
  assert.equal(f.element('m-record').textContent, '地图录入');
  assert.match(f.messages.at(-1), /map\.yaml/);
  assert.deepEqual(f.requests, [
    { url: '/api/mapping', method: 'GET', auth: 'Bearer admin-token' },
    { url: '/api/mapping/start', method: 'POST', auth: 'Bearer admin-token' },
    { url: '/api/mapping/stop', method: 'POST', auth: 'Bearer admin-token' },
  ]);
});

test('failed save keeps the button in recording state and reports the error', async () => {
  const f = fixture([
    { ok: true, body: { ok: true, state: 'recording' } },
    { ok: false, status: 500, body: { ok: false, message: '地图保存失败' } },
  ]);
  f.authenticate();
  await flush();
  f.element('m-record').click();
  await flush();
  assert.equal(f.element('m-record').textContent, '结束录入并保存');
  assert.equal(f.messages.at(-1), '地图保存失败');
});

test('a mapping 401 reports the error without invalidating the control login', async () => {
  const f = fixture([{ ok: false, status: 401, body: { message: '地图鉴权失败' } }]);
  f.authenticate();
  await flush();
  assert.equal(f.messages.at(-1), '地图鉴权失败');
  assert.equal(f.element('m-record').disabled, true);
  assert.deepEqual(f.unauthorized, []);
});
