const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture({ hash = '', search = '', savedGateway = '', respond }) {
  const elements = new Map();
  const unauthorized = [];
  const actions = [];
  const requests = [];
  const renderTasks = [];
  let logRefreshes = 0;
  const documentListeners = {};
  const noop = () => {};
  function element(id) {
    if (!elements.has(id)) {
      elements.set(id, {
        textContent: '', value: '', hidden: false, disabled: false, handlers: {},
        classList: { toggle: noop },
        focus: noop, removeAttribute: noop, setAttribute: noop,
        addEventListener(event, listener) { this.handlers[event] = listener; },
      });
    }
    return elements.get(id);
  }
  const C = {
    Auth: {
      require: action => { actions.push(action); return C.Store.state.ui.authed; },
      onUnauthorized: message => unauthorized.push(message),
    },
    App: {},
    Ui: {
      $: element,
      T: (el, text) => { el.textContent = text; },
      toast() {},
    },
  };
  const document = {
    readyState: 'loading', body: element('body'), getElementById: element,
    addEventListener(name, listener) { documentListeners[name] = listener; },
    querySelector: element, querySelectorAll: () => [],
  };
  const context = vm.createContext({
    window: { C50C: C, matchMedia: () => ({ matches: false }), addEventListener: noop },
    document,
    location: { origin: 'https://robot.test', search, hash },
    localStorage: { getItem: () => savedGateway },
    URLSearchParams, Headers,
    fetch: async (url, options) => {
      requests.push({ url, options, headers: new Headers(options?.headers) });
      return respond(url);
    },
  });
  function load(name) {
    const file = path.join(__dirname, '../js', name);
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, { filename: file });
  }
  load('html.js');
  load('store.js');
  C.Store.setToken('web-token');
  C.Store.state.ui.authed = true;
  function bootWithSavedToken() {
    C.Store.state.ui.authed = false;
    Object.assign(C, {
      Scheduler: { frame: noop, task: (flag, render) => renderTasks.push({ flag, render }), start: noop },
      Spotlight: { init: noop, refresh: noop },
      WS: { boot: noop, setPage: noop, send: noop },
      Radar: { create: () => ({ frame: noop }) },
      MapView: { init: noop, frame: noop },
    });
    Object.assign(C.App, {
      Audio: { bind: noop, bindDevices: noop, stopAll: noop, startListening: noop, renderDevices() {} },
      Teleop: { bind: noop, releaseAll: noop, syncPadHint: noop },
      NavMap: { bind: noop, watchMap: noop, renderNavigation() {}, renderRoute() {} },
      Status: { watchPose: noop, overviewSkeleton: noop },
      Logs: { bind: noop, render() {}, refresh() { logRefreshes++; } },
      Camera: { bind: noop, frame: noop, receive: noop },
    });
    const homepage = fs.readFileSync(path.join(__dirname, '../index.html'), 'utf8');
    const scripts = [...homepage.matchAll(/<script src="\/js\/([^"]+)">/g)].map(match => match[1]);
    for (const script of scripts.filter(name => ['ui.js', 'app-settings.js', 'app.js'].includes(name))) {
      load(script);
    }
    document.readyState = 'interactive';
    documentListeners.DOMContentLoaded?.();
  }
  return { C, load, element, requests, renderTasks, unauthorized, actions, bootWithSavedToken,
    get logRefreshes() { return logRefreshes; } };
}

const flush = () => new Promise(resolve => setImmediate(resolve));

test('the shell schedules navigation status and waypoint draft rendering by their dirty flags', () => {
  const f = fixture({ respond: () => new Response(null, { status: 401 }) });
  f.C.Store.setToken('');
  f.bootWithSavedToken();
  const { App, Store } = f.C;
  assert.deepEqual(f.renderTasks.filter(task =>
    task.render === App.NavMap.renderNavigation || task.render === App.NavMap.renderRoute), [
    { flag: Store.FLAGS.CTRL, render: App.NavMap.renderNavigation },
    { flag: Store.FLAGS.ROUTE, render: App.NavMap.renderRoute },
  ]);
});

test('the shell schedules audio readouts directly on the control dirty flag', () => {
  const f = fixture({ respond: () => new Response(null, { status: 401 }) });
  f.C.Store.setToken('');
  f.bootWithSavedToken();
  const { App, Store } = f.C;
  assert.deepEqual(f.renderTasks.filter(task => task.render === App.Audio.renderDevices), [
    { flag: Store.FLAGS.CTRL, render: App.Audio.renderDevices },
  ]);
});

test('the shell refreshes logs after login on the legacy logs route and schedules rendering', async () => {
  const f = fixture({ hash: '#/logs', respond: url => url === '/api/auth/verify'
    ? new Response(null, { status: 200 })
    : Response.json({ prefs: {} }) });
  f.bootWithSavedToken();
  const { App, Store } = f.C;
  assert.equal(f.logRefreshes, 0);
  assert.ok(f.renderTasks.some(task => task.flag === Store.FLAGS.LOGS && task.render === App.Logs.render));
  await flush();
  assert.equal(Store.state.ui.ctlTab, 'logs');
  assert.ok(f.logRefreshes > 0);
});

for (const status of [200, 401]) {
  test(`shell loads preferences only after a saved token is accepted (${status})`, async () => {
    let finishVerification;
    const verification = new Promise(resolve => { finishVerification = resolve; });
    const f = fixture({ respond: url => url === '/api/auth/verify'
      ? verification
      : Response.json({ prefs: { web_port: 9443 } }) });
    f.bootWithSavedToken();
    assert.deepEqual(f.requests.map(request => request.url), ['/api/auth/verify']);
    assert.equal(typeof f.element('set-wifi-connect').handlers.click, 'function');
    finishVerification(new Response(null, { status }));
    await flush();

    if (status === 200) {
      f.C.Store.emit('auth', { ok: true });
      await flush();
      assert.deepEqual(f.requests.map(request => request.url), ['/api/auth/verify', '/api/settings/prefs']);
      assert.equal(f.requests[1].headers.get('Authorization'), 'Bearer web-token');
      assert.equal(f.element('set-web-port').value, 9443);
    } else {
      assert.deepEqual(f.requests.map(request => request.url), ['/api/auth/verify']);
      assert.equal(f.C.Store.getToken(), '');
    }
  });
}

for (const name of ['default', 'updated']) {
  test(`settings load the ${name} persisted preferences`, async () => {
    const file = path.join(__dirname, '../../deploy/fixtures/robot-prefs', `${name}.json`);
    const prefs = JSON.parse(fs.readFileSync(file, 'utf8'));
    const f = fixture({ respond: () => Response.json({ ok: true, prefs }) });
    const rotations = [];
    f.C.App.Camera = { setRotation: rotation => rotations.push(rotation) };
    f.load('app-settings.js');
    f.C.App.Settings.load();
    await flush();

    assert.equal(f.requests.length, 1);
    assert.equal(f.requests[0].url, '/api/settings/prefs');
    assert.equal(f.requests[0].options.method, 'GET');
    assert.equal(f.requests[0].headers.get('Authorization'), 'Bearer web-token');
    assert.equal(f.element('set-steer-invert').checked, prefs.manual_steer_invert);
    assert.equal(f.element('set-camera-rotation').value, String(prefs.camera_rotation_deg));
    assert.deepEqual(rotations, [prefs.camera_rotation_deg]);
    assert.equal(f.element('set-web-port').value, prefs.web_port);
    assert.equal(f.element('set-force-https').checked, prefs.force_https);
  });
}

test('authenticated fetch reads the current token and preserves the request and response', async () => {
  const response = Response.json({ detail: 'unauthorized' }, { status: 401 });
  const f = fixture({ respond: () => response });
  const headers = new Headers({ 'Content-Type': 'application/json' });
  const options = { method: 'POST', headers, body: '{}' };

  await f.C.Store.fetchWithAdminToken('/api/first', options);
  f.C.Store.setToken('rotated-token');
  const result = await f.C.Store.fetchWithAdminToken('/api/second', options);

  assert.deepEqual(f.requests.map(request => request.headers.get('Authorization')), [
    'Bearer web-token', 'Bearer rotated-token',
  ]);
  assert.ok(f.requests.every(request => request.headers.get('Content-Type') === 'application/json'));
  assert.ok(f.requests.every(request => request.options.body === '{}'));
  assert.equal(headers.has('Authorization'), false);
  assert.equal(result, response);
  assert.deepEqual(f.unauthorized, []);
});

test('Wi-Fi settings send an authenticated JSON request and invalidate login for a 401', async () => {
  const f = fixture({ respond: () => Response.json({ message: 'Settings login expired' }, { status: 401 }) });
  f.load('app-settings.js');
  f.C.App.Settings.bind();
  f.element('set-wifi-ssid').value = ' robot ';
  f.element('set-wifi-pass').value = 'password';
  f.C.Store.state.ui.authed = false;
  f.element('set-wifi-connect').handlers.click();
  assert.deepEqual(f.requests, []);
  f.C.Store.state.ui.authed = true;
  f.element('set-wifi-connect').handlers.click();
  await flush();

  assert.equal(f.requests.length, 1);
  const [connect] = f.requests;
  assert.equal(connect.url, '/api/settings/wifi/connect');
  assert.equal(connect.options.method, 'POST');
  assert.equal(connect.headers.get('Authorization'), 'Bearer web-token');
  assert.equal(connect.headers.get('Content-Type'), 'application/json');
  assert.deepEqual(JSON.parse(connect.options.body), { ssid: 'robot', password: 'password' });
  assert.deepEqual(f.actions, ['连接 Wi-Fi', '连接 Wi-Fi']);
  assert.deepEqual(f.unauthorized, ['Settings login expired']);
});

test('log refresh sends the session token and invalidates login for a 401', async () => {
  const f = fixture({ respond: () => new Response(null, { status: 401 }) });
  f.load('app-logs.js');
  f.C.App.Logs.refresh();
  await flush();

  assert.equal(f.requests[0].url, '/api/wslog');
  assert.equal(f.requests[0].headers.get('Authorization'), 'Bearer web-token');
  assert.deepEqual(f.unauthorized, ['日志接口未登录或令牌已失效']);
});

test('capture sends the Bearer token to the configured gateway and invalidates login for a 401', async () => {
  const f = fixture({
    search: '?gateway=https%3A%2F%2Fgateway.test%2F',
    savedGateway: 'https://another-gateway.test',
    respond: () => Response.json({ detail: 'ADMIN_AUTH_REQUIRED' }, { status: 401 }),
  });
  f.load('inspection.js');
  f.element('ins-point').value = ' point-1 ';
  f.C.Inspection.capture();
  await flush();

  const [capture] = f.requests;
  assert.equal(capture.url, 'https://gateway.test/api/inspection/capture');
  assert.equal(capture.options.method, 'POST');
  assert.equal(capture.headers.get('Authorization'), 'Bearer web-token');
  assert.equal(capture.headers.get('Content-Type'), 'application/json');
  assert.deepEqual(JSON.parse(capture.options.body), {
    inspection_point: 'point-1', source: 'manual', archive: true,
  });
  assert.deepEqual(f.unauthorized, ['巡检抓拍未登录或令牌已失效']);
  assert.match(f.element('ins-status').textContent, /ADMIN_AUTH_REQUIRED/);
});

test('public inspection GETs use the saved gateway without sending the session token', async () => {
  const f = fixture({
    savedGateway: 'https://gateway.test/',
    respond: url => url.endsWith('/healthz') ? Response.json({ backend: {} }) : Response.json({}),
  });
  f.load('inspection.js');
  f.C.Inspection.refresh();
  await flush();

  assert.deepEqual(f.requests.map(request => request.url), [
    'https://gateway.test/api/inspection/latest',
    'https://gateway.test/api/inspection/history?limit=20',
    'https://gateway.test/healthz',
  ]);
  assert.ok(f.requests.every(request => !request.headers.has('Authorization')));
});
