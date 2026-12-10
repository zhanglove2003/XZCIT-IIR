const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture(responses = []) {
  const elements = {};
  const requests = [];
  const messages = [];
  const toasts = [];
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
  }, Ui: {
    $: element, T(el, text) { el.textContent = text; },
    setB(el, text, tone) { el.textContent = text; el.tone = tone; },
    toast(text, kind) { messages.push(text); toasts.push([text, kind]); },
  } } };
  function fetch(url, opts) {
    requests.push({ url, method: opts.method, auth: new Headers(opts.headers).get('Authorization') });
    const response = responses.shift();
    return Promise.resolve({ ok: response.ok, status: response.status || 200,
      json: () => Promise.resolve(response.body) });
  }
  let ctrl;
  const context = vm.createContext({
    window, fetch, Headers, setTimeout, clearTimeout,
    document: { addEventListener() {} },
    location: { protocol: 'https:', host: 'robot.test' },
    WebSocket: class {
      constructor(url) {
        assert.equal(url, 'wss://robot.test/ws');
        ctrl = this;
      }
    },
  });
  for (const script of ['store.js', 'ws.js', 'app-nav-map.js']) {
    const file = path.join(__dirname, '../js', script);
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, { filename: file });
  }
  const { Store, App, WS } = window.C50C;
  Store.setToken('admin-token');
  Store.state.ui.authed = true;
  App.NavMap.bind();
  WS.boot();
  Store.take();
  return {
    element, requests, messages, toasts, unauthorized, Store,
    authenticate: () => Store.emit('auth', { ok: true }),
    receive: data => ctrl.onmessage({ data: JSON.stringify(data) }),
    renderNavigation: App.NavMap.renderNavigation,
    renderRoute: App.NavMap.renderRoute,
  };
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

test('navigation replies before the first snapshot notify without creating status', () => {
  const f = fixture();
  f.receive({ t: 'nav_status', state: 'active' });
  assert.equal(f.Store.state.status, null);
  assert.equal(f.Store.take(), 0);
  assert.deepEqual(f.toasts, [['导航：导航中', 'ok']]);
});

test('navigation replies update the snapshot and use the same labels in toasts and the panel', () => {
  const f = fixture();
  const { CTRL, ROUTE } = f.Store.FLAGS;
  f.receive({ t: 'status', srv_epoch: 1, nav: { state: 'idle' }, patrol: { status: 'idle' } });
  f.Store.take();
  const status = f.Store.state.status;
  const cases = [
    [{ state: 'sending', goal: { x: 0.001, y: 0 } }, 'sending', null, '0.00, 0.00', '已下发回场导航（0, 0）', 'ok'],
    [{ state: 'sending', goal: { x: 1.25, y: -2 } }, 'sending', null, '1.25, -2.00', '导航目标已下发', 'ok'],
    [{ state: 'active', goal: { x: 1.25, y: -2 } }, '导航中', 'warn', '1.25, -2.00', '导航：导航中', 'ok'],
    [{ state: 'succeeded' }, '已到达', true, '—', '导航：已到达', 'ok'],
    [{ state: 'failed', error: '拒绝' }, '失败', false, '—', '导航：拒绝', 'bad'],
    [{ state: 'idle', result: 'canceled' }, '待命', null, '—', '已取消导航并清除目标', 'ok'],
    [{ state: 'idle' }, '待命', null, '—', '已清除导航目标', 'ok'],
    [{ state: 'canceling' }, '取消中', null, '—'],
    [{ state: 'canceled' }, '已取消', null, '—'],
    [{}, '—', null, '—'],
  ];
  for (const [payload, label, tone, goal, message, kind] of cases) {
    const reply = { t: 'nav_status', ...payload };
    const toastCount = f.toasts.length;
    f.receive(reply);
    assert.equal(f.Store.state.status, status);
    assert.deepEqual(JSON.parse(JSON.stringify(status.nav)), reply);
    assert.equal(f.Store.take(), CTRL | ROUTE);
    f.renderNavigation();
    assert.equal(f.element('nav-state').textContent, label);
    assert.equal(f.element('nav-state').tone, tone);
    assert.equal(f.element('nav-goal').textContent, goal);
    assert.deepEqual(f.toasts.slice(toastCount), message ? [[message, kind]] : []);
  }

  f.receive({ t: 'nav_status', state: 'active', goal: { x: 1, y: 2 } });
  f.Store.take();
  f.receive({ t: 'status', srv_epoch: 1, nav: { state: 'idle' } });
  assert.notEqual(f.Store.state.status, status);
  assert.equal(f.Store.take(), f.Store.FLAGS.STATUS | CTRL | ROUTE);
  f.renderNavigation();
  assert.equal(f.element('nav-state').textContent, '待命');
  assert.equal(f.element('nav-goal').textContent, '—');
});

test('route display follows the waypoint draft and a successful save clears it', () => {
  const f = fixture();
  const { ROUTE } = f.Store.FLAGS;
  f.Store.emit('way_click', { x: 1.23456, y: -2 });
  assert.equal(f.Store.take(), ROUTE);
  f.renderRoute();
  assert.equal(f.element('wp-count').textContent, '1');
  assert.equal(f.element('wp-list').innerHTML, '<li><span>#1</span><span>1.24, -2.00</span></li>');

  f.receive({ t: 'patrol_status', ok: true, route: [{ x: 1.235, y: -2 }] });
  assert.equal(f.Store.take(), ROUTE);
  f.renderRoute();
  assert.equal(f.element('wp-count').textContent, '0');
  assert.equal(f.element('wp-list').innerHTML, '');
});
