const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const { deflateSync } = require('node:zlib');

const web = path.join(__dirname, '..');
const html = fs.readFileSync(path.join(web, 'index.html'), 'utf8');
const themeKey = 'c50c-color-scheme';
const metaSelector = 'meta[name="color-scheme"]';

function fixture({ saved, dark = false, storageBlocked = false, hidden = false } = {}) {
  const elements = new Map();
  const events = {};
  const frames = [];
  const themeMeta = { content: html.match(/<meta name="color-scheme" content="([^"]+)"/)[1] };
  const media = { matches: dark };
  const location = { hash: '' };
  const storage = new Map(saved === undefined ? [] : [[themeKey, saved]]);
  const noop = () => {};
  const paint = { map: [], radar: [] };
  const textures = [];
  const decodes = [];
  const pendingTransitions = [];

  function element(id) {
    if (!elements.has(id)) {
      const listeners = {};
      elements.set(id, {
        classList: { toggle: noop, contains: () => false },
        removeAttribute: noop, setAttribute: noop, focus: noop,
        addEventListener(name, listener) { listeners[name] = listener; },
        fire(name) { listeners[name](); },
        getContext() {
          let firstFill;
          return {
            setTransform: noop, clearRect() { firstFill = true; }, beginPath: noop, arc: noop, stroke: noop,
            moveTo: noop, lineTo: noop, closePath: noop, fillText: noop, save: noop,
            restore: noop, translate: noop, rotate: noop, drawImage: noop,
            createRadialGradient: () => ({ addColorStop: noop }),
            fillRect() { if (id === 'map') paint.map.push(this.fillStyle); },
            fill() {
              if (id === 'radar' && firstFill) paint.radar.push(this.fillStyle);
              firstFill = false;
            },
          };
        },
      });
    }
    return elements.get(id);
  }

  const document = {
    body: element('body'), hidden, getElementById: element, querySelectorAll: () => [],
    querySelector(selector) { return selector === metaSelector ? themeMeta : element(selector); },
    startViewTransition(callback) { pendingTransitions.push(callback); },
  };
  const store = {
    FLAGS: {}, state: { ui: { draft: [] } },
    getToken: () => '', on: noop, poseUsable: () => false,
    mark: noop,
  };
  const window = {
    matchMedia: () => media,
    addEventListener(name, listener) { events[name] = listener; },
    C50C: {
      Store: store, Scheduler: { frame(fn) { frames.push(fn); }, task: noop, start: noop },
      Spotlight: { init: noop, refresh: noop }, WS: { boot: noop, setPage: noop },
      App: {
        Audio: { bind: noop, bindDevices: noop, stopAll: noop },
        Teleop: { bind: noop, releaseAll: noop }, NavMap: { bind: noop, watchMap: noop },
        Status: { overviewSkeleton: noop, watchPose: noop }, Logs: { bind: noop },
        Camera: { bind: noop, frame: noop, receive: noop },
        Settings: { bind: noop },
      },
    },
  };
  const localStorage = {
    getItem(key) {
      if (storageBlocked) throw new Error('storage blocked');
      return storage.get(key) ?? null;
    },
    setItem(key, value) {
      if (storageBlocked) throw new Error('storage blocked');
      storage.set(key, value);
    },
    removeItem(key) {
      if (storageBlocked) throw new Error('storage blocked');
      storage.delete(key);
    },
  };
  class ResizeObserver {
    constructor(callback) { this.callback = callback; }
    observe() { this.callback([{ contentRect: { width: 200, height: 200 } }]); }
  }
  class OffscreenCanvas {
    getContext() {
      return {
        createImageData: (w, h) => ({ data: new Uint8ClampedArray(w * h * 4) }),
        putImageData: image => textures.push([...image.data]),
      };
    }
  }
  class TrackedResponse extends Response {
    arrayBuffer() {
      const decoded = super.arrayBuffer();
      decodes.push(decoded);
      return decoded;
    }
  }
  const context = vm.createContext({ window, document, localStorage, location, ResizeObserver, OffscreenCanvas,
    Response: TrackedResponse, Blob, DecompressionStream, atob });
  const prepaint = html.match(/<head>[\s\S]*?<script>([\s\S]*?)<\/script>/)[1];
  vm.runInContext(prepaint, context, { filename: 'index.html' });

  return {
    themeMeta, media, storage, paint, textures, decodes, pendingTransitions,
    boot() {
      for (const script of ['ui.js', 'canvas-radar.js', 'canvas-map.js', 'app.js']) {
        const filename = path.join(web, 'js', script);
        vm.runInContext(fs.readFileSync(filename, 'utf8'), context, { filename });
      }
    },
    click() { element('theme-toggle').fire('click'); },
    storageEvent(newValue, key = themeKey) { events.storage({ key, newValue }); },
    show(page) { location.hash = '#/' + page; events.hashchange(); },
    frame() {
      for (const fn of frames) fn(100, 0);
    },
    async finishDecode() {
      await decodes.at(-1);
      await new Promise(resolve => setImmediate(resolve));
    },
    loadGrid(seq = 1, cells = [100]) {
      store.state.map = { seq, w: 1, h: 1, res: 0.1, ox: 0, oy: 0,
        d: deflateSync(Buffer.from(cells)).toString('base64') };
    },
  };
}

test('prepaint restores explicit schemes and defaults to system when storage has no valid override', () => {
  for (const [saved, expected] of [
    ['light', 'light'], ['dark', 'dark'], ['light dark', 'light dark'],
    ['', 'light dark'], ['dark light', 'light dark'], [undefined, 'light dark'],
  ]) {
    assert.equal(fixture({ saved }).themeMeta.content, expected, String(saved));
  }
  assert.equal(fixture({ saved: 'dark', storageBlocked: true }).themeMeta.content, 'light dark');
});

test('theme toggle follows the rendered scheme, persists overrides, and clears a system match', () => {
  const f = fixture({ dark: true });
  f.boot();
  f.click();
  assert.equal(f.themeMeta.content, 'light dark');
  f.pendingTransitions.shift()();
  assert.equal(f.themeMeta.content, 'light');
  assert.equal(f.storage.get(themeKey), 'light');
  f.click();
  f.pendingTransitions.shift()();
  assert.equal(f.themeMeta.content, 'light dark');
  assert.equal(f.storage.has(themeKey), false);
});

test('theme toggle works in a hidden document even when storage is blocked', () => {
  const f = fixture({ hidden: true, storageBlocked: true });
  f.boot();
  f.click();
  assert.equal(f.themeMeta.content, 'dark');
  assert.equal(f.pendingTransitions.length, 0);
});

test('storage sync accepts explicit overrides and treats invalid or removed values as system mode', () => {
  const f = fixture({ dark: true });
  f.boot();
  f.storageEvent('light');
  assert.equal(f.themeMeta.content, 'light');
  f.storageEvent('dark', 'unrelated');
  assert.equal(f.themeMeta.content, 'light');
  f.storageEvent('invalid');
  assert.equal(f.themeMeta.content, 'light dark');
  f.storageEvent('dark');
  assert.equal(f.themeMeta.content, 'dark');
  f.storageEvent(null);
  assert.equal(f.themeMeta.content, 'light dark');
});

test('both canvases track system and explicit schemes without other render updates', () => {
  const f = fixture();
  f.boot();
  f.show('control');
  f.frame();
  assert.deepEqual(f.paint.map, ['#eef1f5']);
  assert.equal(f.paint.radar[0], 'rgba(238,241,246,0.34)');

  f.media.matches = true;
  f.frame();
  assert.deepEqual(f.paint.map, ['#eef1f5', '#101218']);
  assert.equal(f.paint.radar.at(-1), 'rgba(10,12,18,0.30)');
  f.frame();
  assert.equal(f.paint.map.length, 2);

  f.storageEvent('light');
  f.frame();
  assert.equal(f.paint.map.at(-1), '#eef1f5');
  f.media.matches = false;
  f.frame();
  f.media.matches = true;
  f.frame();
  assert.equal(f.paint.map.length, 3);
  assert.equal(f.paint.radar.at(-1), 'rgba(238,241,246,0.34)');
});

test('map texture uses the latest theme during decode and after returning to the control page', async () => {
  const f = fixture();
  f.boot();
  f.show('control');
  f.loadGrid();
  f.frame();
  f.storageEvent('dark');
  f.frame();
  await f.finishDecode();
  assert.deepEqual(f.textures, [[221, 226, 236, 255]]);
  f.frame();

  f.show('overview');
  f.storageEvent('light');
  f.frame();
  f.show('control');
  f.frame();
  await f.finishDecode();
  assert.deepEqual(f.textures[1], [38, 43, 54, 255]);
});

test('map skips repeated decoding of an incomplete grid and recovers on the next sequence', async () => {
  const f = fixture();
  f.boot();
  f.show('control');
  f.loadGrid();
  f.frame();
  await f.finishDecode();
  assert.deepEqual(f.textures, [[38, 43, 54, 255]]);

  f.loadGrid(2, []);
  f.storageEvent('dark');
  f.frame();
  await f.finishDecode();
  f.frame();
  f.storageEvent('light');
  f.frame();
  assert.equal(f.decodes.length, 2);
  assert.equal(f.textures.length, 1);

  f.loadGrid(3);
  f.frame();
  await f.finishDecode();
  assert.deepEqual(f.textures[1], [38, 43, 54, 255]);
  f.storageEvent('dark');
  f.frame();
  await f.finishDecode();
  assert.deepEqual(f.textures[2], [221, 226, 236, 255]);
});

test('map decodes the newest grid when it arrives during an older decode', async () => {
  const f = fixture();
  f.boot();
  f.show('control');
  f.loadGrid();
  f.frame();
  f.loadGrid(2, [0]);
  f.frame();
  await f.finishDecode();
  assert.equal(f.textures.length, 0);

  f.frame();
  await f.finishDecode();
  assert.deepEqual(f.textures, [[231, 235, 241, 255]]);
});
