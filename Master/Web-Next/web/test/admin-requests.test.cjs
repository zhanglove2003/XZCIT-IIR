const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture({ search = '', savedGateway = '', respond }) {
  const elements = new Map();
  const unauthorized = [];
  const requests = [];
  function element(id) {
    if (!elements.has(id)) {
      elements.set(id, {
        textContent: '', value: '', hidden: false, disabled: false, handlers: {},
        addEventListener(event, listener) { this.handlers[event] = listener; },
      });
    }
    return elements.get(id);
  }
  const C = {
    Auth: {
      require: () => C.Store.state.ui.authed,
      onUnauthorized: message => unauthorized.push(message),
    },
    App: { util: {
      $: element,
      T: (el, text) => { el.textContent = text; },
      requireAuth: () => C.Store.state.ui.authed,
      onUnauthorized: message => C.Auth.onUnauthorized(message),
      toast() {},
    } },
  };
  const context = vm.createContext({
    window: { C50C: C },
    document: { readyState: 'loading', addEventListener() {}, getElementById: element },
    location: { origin: 'https://robot.test', search },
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
  return { C, load, element, requests, unauthorized };
}

const flush = () => new Promise(resolve => setImmediate(resolve));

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
  const f = fixture({ respond: url => url === '/api/settings/prefs'
    ? Response.json({ prefs: {} })
    : Response.json({ message: 'Settings login expired' }, { status: 401 }) });
  f.load('app-settings.js');
  f.C.App.Settings.bind();
  f.element('set-wifi-ssid').value = ' robot ';
  f.element('set-wifi-pass').value = 'password';
  f.element('set-wifi-connect').handlers.click();
  await flush();

  const [prefs, connect] = f.requests;
  assert.equal(prefs.url, '/api/settings/prefs');
  assert.equal(prefs.headers.get('Authorization'), 'Bearer web-token');
  assert.equal(connect.url, '/api/settings/wifi/connect');
  assert.equal(connect.options.method, 'POST');
  assert.equal(connect.headers.get('Authorization'), 'Bearer web-token');
  assert.equal(connect.headers.get('Content-Type'), 'application/json');
  assert.deepEqual(JSON.parse(connect.options.body), { ssid: 'robot', password: 'password' });
  assert.deepEqual(f.unauthorized, ['Settings login expired']);
});

test('log refresh sends the session token and invalidates login for a 401', async () => {
  const f = fixture({ respond: () => new Response(null, { status: 401 }) });
  f.load('app-status.js');
  f.C.App.Status.fetchLogs();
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
