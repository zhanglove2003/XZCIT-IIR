const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

test('the console loads camera preview after its store and before shell startup', () => {
  const html = fs.readFileSync(path.resolve(__dirname, '../index.html'), 'utf8');
  const scripts = [...html.matchAll(/<script src="\/js\/([^"]+)">/g)].map(match => match[1]);
  const store = scripts.indexOf('store.js');
  const camera = scripts.indexOf('app-camera.js');
  const shell = scripts.indexOf('app.js');
  assert.ok(store >= 0 && store < camera && camera < shell);
});

function fixture({ loadNavFirst = false } = {}) {
  const elements = new Map();
  const draws = [];
  const writes = [];
  const requests = [];
  const downloads = [];
  const toasts = [];
  const ctx = Object.fromEntries(['drawImage', 'save', 'clearRect', 'translate',
    'rotate', 'restore', 'beginPath', 'moveTo', 'lineTo', 'stroke']
    .map(name => [name, (...args) => draws.push([name, ...args])]));
  function element(id) {
    if (!elements.has(id)) {
      elements.set(id, { value: '', handlers: {},
        addEventListener(name, handler) { this.handlers[name] = handler; } });
    }
    return elements.get(id);
  }
  const canvas = element('cam');
  canvas.getContext = () => ctx;
  canvas.toBlob = (callback, mime) => {
    assert.equal(mime, 'image/png');
    callback(canvas.blob);
  };
  let image;
  const state = { ui: { page: 'overview', authed: true } };
  const Store = {
    state, FLAGS: {}, getToken: () => 'test-token',
    async fetchWithAdminToken(url, options) {
      requests.push([url, options]);
      return { ok: true, json: async () => ({ prefs: { camera_rotation_deg: 90 } }) };
    },
  };
  const App = { util: { $: element, T() {},
    toast: (...args) => toasts.push(args) } };
  const context = vm.createContext({
    window: { C50C: { Store, App, Auth: { require: () => true } }, addEventListener() {} },
    document: { getElementById: element, readyState: 'loading', querySelectorAll: () => [], addEventListener() {},
      createElement: () => ({ click() { downloads.push(this); } }) },
    Image: class { constructor() { image = this; } },
    localStorage: { getItem: () => '270', setItem: (...args) => writes.push(args) },
    URL: { createObjectURL: () => 'blob:test', revokeObjectURL: value => downloads.push(value) },
    setTimeout(callback, delay) { assert.equal(delay, 1000); callback(); },
  });
  const scripts = loadNavFirst ? ['app-nav-map'] : [];
  for (const name of [...scripts, 'app-settings', 'app-camera']) {
    const file = path.resolve(__dirname, '../js', `${name}.js`);
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, { filename: file });
  }
  App.Camera.bind();
  return { App, state, element, canvas, draws, writes, requests, downloads, toasts, image,
    paint: App.Camera.frame, receive: App.Camera.receive };
}

test('camera decodes and draws frames independently of navigation script order', () => {
  const f = fixture({ loadNavFirst: true });
  assert.equal(f.App.state, undefined);
  f.state.img = { d: 'frame-bytes' };
  f.receive();
  assert.equal(f.image.src, 'data:image/png;base64,frame-bytes');
});

test('camera waits for decode on the control page and applies cached and live rotation', async () => {
  const f = fixture();
  f.state.img = { mime: 'image/jpeg', d: 'frame-bytes' };
  f.receive();
  assert.equal(f.image.src, 'data:image/jpeg;base64,frame-bytes');
  f.state.ui.page = 'control';
  f.paint();
  assert.equal(f.draws.length, 0);
  f.state.ui.page = 'overview';
  f.image.onload();
  f.paint();
  assert.equal(f.draws.length, 0);
  Object.assign(f.state.ui, { page: 'control', guide: true });
  f.paint();
  assert.deepEqual([f.canvas.width, f.canvas.height], [480, 640]);
  assert.deepEqual(f.draws.find(([name]) => name === 'rotate'), ['rotate', 3 * Math.PI / 2]);
  assert.equal(f.draws.filter(([name]) => name === 'stroke').length, 6);
  f.draws.length = 0;
  f.paint();
  assert.equal(f.draws.length, 0);

  f.App.Settings.bind();
  f.App.Settings.load();
  await new Promise(resolve => setImmediate(resolve));
  f.paint();
  assert.deepEqual(f.writes, [['iir_cam_rot', '90']]);
  assert.deepEqual(f.draws.find(([name]) => name === 'rotate'), ['rotate', Math.PI / 2]);
  f.draws.length = 0;
  const rotation = f.element('set-camera-rotation');
  rotation.value = '180';
  rotation.handlers.change();
  assert.deepEqual(JSON.parse(f.requests[1][1].body), { camera_rotation_deg: 180 });
  f.paint();
  assert.deepEqual([f.canvas.width, f.canvas.height], [640, 480]);
  assert.deepEqual(f.draws.find(([name]) => name === 'rotate'), ['rotate', Math.PI]);
});

test('camera screenshot reports unavailable frames and downloads a PNG from the canvas', () => {
  const f = fixture();
  const snap = f.element('btn-snap').handlers.click;
  snap();
  assert.deepEqual(f.toasts, [['暂无相机帧', 'bad']]);
  f.state.img = { d: 'frame-bytes' };
  f.receive();
  f.image.complete = true;
  f.image.naturalWidth = 640;
  snap();
  assert.deepEqual(f.toasts.at(-1), ['截图失败', 'bad']);
  f.canvas.blob = {};
  snap();
  assert.match(f.downloads[0].download, /^c50c-\d+\.png$/);
  assert.equal(f.downloads[0].href, 'blob:test');
  assert.equal(f.downloads[1], 'blob:test');
});
