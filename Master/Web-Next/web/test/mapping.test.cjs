const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture(responses) {
  const elements = {};
  const events = {};
  const requests = [];
  const messages = [];
  function element(id) {
    return elements[id] ||= {
      textContent: '', disabled: false, attrs: {}, handlers: {}, style: {},
      classList: { toggle() {} },
      addEventListener(name, fn) { this.handlers[name] = fn; },
      setAttribute(name, value) { this.attrs[name] = value; },
      click() { this.handlers.click.call(this); },
    };
  }
  const store = {
    FLAGS: {}, state: { ui: { authed: true, draft: [] } },
    getToken() { return 'admin-token'; },
    on(name, handler) { (events[name] ||= []).push(handler); },
  };
  const window = { C50C: { Store: store, App: {
    state: { micUi: {} },
    util: { $: element, T(el, text) { el.textContent = text; },
      toast(text) { messages.push(text); }, requireAuth() { return true; } },
  } } };
  function fetch(url, opts) {
    requests.push({ url, method: opts.method, auth: opts.headers.Authorization });
    const response = responses.shift();
    return Promise.resolve({ ok: response.ok, status: response.status || 200,
      json: () => Promise.resolve(response.body) });
  }
  vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../js/app-nav-map.js'), 'utf8'),
    { window, fetch, setTimeout, clearTimeout, Date });
  window.C50C.App.NavMap.bind();
  return { element, events, requests, messages };
}

async function flush() { await new Promise(resolve => setImmediate(resolve)); }

test('map recording reads service state and toggles start then save', async () => {
  const f = fixture([
    { ok: true, body: { ok: true, state: 'idle' } },
    { ok: true, body: { ok: true, state: 'recording' } },
    { ok: true, body: { ok: true, state: 'idle', map: '/tmp/maps/new/map.yaml' } },
  ]);
  f.events.auth[0]({ ok: true });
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
  f.events.auth[0]({ ok: true });
  await flush();
  f.element('m-record').click();
  await flush();
  assert.equal(f.element('m-record').textContent, '结束录入并保存');
  assert.equal(f.messages.at(-1), '地图保存失败');
});
