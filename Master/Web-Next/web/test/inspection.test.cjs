const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const source = fs.readFileSync(path.resolve(__dirname, '..', 'js', 'inspection.js'), 'utf8');
const html = fs.readFileSync(path.resolve(__dirname, '..', 'js', 'html.js'), 'utf8');
const flush = () => new Promise(resolve => setImmediate(resolve));

function loadInspection(context) {
  vm.createContext(context);
  vm.runInContext(html, context, { filename: 'html.js' });
  vm.runInContext(source, context, { filename: 'inspection.js' });
}

test('capture history displays a real image without detections', async () => {
  const elements = {
    'ins-image': { hidden: true, src: '' },
    'ins-empty': { hidden: false },
    'ins-meta': { hidden: true, textContent: '' },
    'ins-history': { innerHTML: '', addEventListener: (type, callback) => { handlers[type] = callback; } },
    'ins-health': { textContent: '' },
  };
  const handlers = {};
  const record = {
    capture_id: 'cap-1', inspection_point: 'waypoint-1',
    created_at: '2026-11-28T12:00:00Z', image_url: '/media/cap-1.jpg',
    annotated_url: '', defects: [], severity: 'none',
  };
  const context = {
    window: {}, location: { search: '', origin: 'https://robot.test' },
    localStorage: { getItem: () => null }, URLSearchParams,
    document: { readyState: 'complete', getElementById: id => elements[id] },
    fetch: url => Promise.resolve({ ok: true, json: () => Promise.resolve(
      url.includes('/latest') || url.includes('/cap-1') ? record
        : url.includes('/history') ? { items: [record] }
          : { backend: { ready: true, backend: 'ros' } }) }),
    setInterval: () => 1, clearInterval: () => {},
  };
  loadInspection(context);
  context.window.C50C.Inspection.refresh();
  await flush();
  assert.equal(elements['ins-image'].src, 'https://robot.test/media/cap-1.jpg');
  assert.equal(elements['ins-image'].hidden, false);
  assert.match(elements['ins-meta'].textContent, /waypoint-1/);
  assert.doesNotMatch(elements['ins-meta'].textContent, /正常|缺陷|识别/);
  assert.match(elements['ins-history'].innerHTML, /waypoint-1/);
  assert.doesNotMatch(elements['ins-history'].innerHTML, /0 项|正常|缺陷|识别/);
  elements['ins-image'].src = '';
  handlers.click({ target: { closest: () => ({ getAttribute: () => 'cap-1' }) } });
  await flush();
  assert.equal(elements['ins-image'].src, 'https://robot.test/media/cap-1.jpg');
});

function socketFixture() {
  const sockets = [];
  const retries = new Map();
  const image = { src: '' };
  class Socket {
    constructor(url) {
      this.url = url;
      sockets.push(this);
    }
    close() { this.closed = true; }
  }
  const context = {
    window: {}, location: { search: '', origin: 'https://robot.test' },
    localStorage: { getItem: () => null }, URLSearchParams,
    document: { readyState: 'complete', getElementById: id => id === 'ins-image' ? image : null },
    fetch: async () => ({ ok: true, json: async () => ({}) }),
    WebSocket: Socket, setInterval: () => 1, clearInterval() {},
    setTimeout(callback, delay) {
      const id = Symbol();
      retries.set(id, { callback, delay });
      return id;
    },
    clearTimeout: id => retries.delete(id),
  };
  loadInspection(context);
  return { inspection: context.window.C50C.Inspection, sockets, retries, image };
}

test('leaving inspection cancels a queued reconnect', () => {
  const { inspection, sockets, retries } = socketFixture();
  inspection.setActive(true);
  sockets[0].onclose();
  assert.equal([...retries.values()][0].delay, 2000);

  inspection.setActive(false);
  assert.equal(retries.size, 0);
  assert.equal(sockets.length, 1);
});

test('a closed inspection socket cannot update or replace the new connection', () => {
  const { inspection, sockets, retries, image } = socketFixture();
  inspection.setActive(true);
  const [first] = sockets;
  inspection.setActive(false);
  assert.equal(first.closed, true);
  inspection.setActive(true);
  const second = sockets[1];
  assert.equal(second.url, 'wss://robot.test/ws/inspection');
  const alert = {
    data: JSON.stringify({ t: 'inspection_alert', record: { capture_id: 'one', image_url: '/one.jpg' } }),
  };

  first.onmessage(alert);
  assert.equal(image.src, '');
  first.onclose();
  assert.equal(retries.size, 0);
  second.onmessage(alert);
  assert.equal(image.src, 'https://robot.test/one.jpg');

  second.onclose();
  assert.equal(retries.size, 1);
  const [id, { callback, delay }] = retries.entries().next().value;
  assert.equal(delay, 2000);
  retries.delete(id);
  callback();
  assert.equal(sockets.length, 3);
});

test('a late snapshot cannot replace an alert from the same inspection connection', () => {
  const { inspection, sockets, image } = socketFixture();
  inspection.setActive(true);
  const [socket] = sockets;
  socket.onmessage({ data: JSON.stringify({ t: 'inspection_alert', record: record('new') }) });
  socket.onmessage({ data: JSON.stringify({ t: 'inspection_snapshot', items: [record('old')] }) });
  assert.match(image.src, /new\.jpg$/);
});

function deferredReads({ withSocket = false } = {}) {
  const pending = new Map();
  const image = { src: '' };
  const health = { textContent: '' };
  const status = { textContent: '' };
  const button = { disabled: false, addEventListener() {} };
  let click;
  const history = { innerHTML: '', addEventListener(type, callback) { click = callback; } };
  const elements = {
    'ins-image': image, 'ins-health': health, 'ins-history': history,
    'ins-status': status, 'ins-capture-btn': button,
  };
  const location = { search: '', origin: 'https://robot.test' };
  const sockets = [];
  let reconnect;
  const context = {
    window: {}, location, localStorage: { getItem: () => null }, URLSearchParams,
    document: { readyState: 'complete', getElementById: id => elements[id] },
    fetch(url) {
      const key = new URL(url).pathname;
      if (!pending.has(key)) pending.set(key, []);
      return new Promise((resolve, reject) => pending.get(key).push({ resolve, reject }));
    },
    setInterval: () => 1, clearInterval() {},
    setTimeout(callback) { reconnect = callback; return 1; },
    clearTimeout() { reconnect = null; },
    WebSocket: withSocket ? class {
      constructor() { sockets.push(this); }
      close() {}
    } : undefined,
  };
  context.window.C50C = {
    Auth: { require: () => true, onUnauthorized() {} },
    Store: { getToken: () => 'token', fetchWithAdminToken: context.fetch },
  };
  loadInspection(context);
  return {
    inspection: context.window.C50C.Inspection, location, image, health, history, pending, status, button,
    reconnect() { sockets.at(-1).onclose(); reconnect(); },
    alert(id) { sockets.at(-1).onmessage({ data: JSON.stringify({ t: 'inspection_alert', record: record(id) }) }); },
    select(id) { click({ target: { closest: () => ({ getAttribute: () => id }) } }); },
    reply(key, index, data) { pending.get(key)[index].resolve({ ok: true, json: async () => data }); },
  };
}

function record(id) {
  return { capture_id: id, inspection_point: id, image_url: '/media/' + id + '.jpg' };
}

test('inspection history encodes capture IDs and point names as text', async () => {
  const f = deferredReads();
  f.inspection.setActive(true);
  f.reply('/api/inspection/history', 0, {
    items: [
      { capture_id: '"<&>\'', inspection_point: '&amp; <点位>' },
      { capture_id: null },
    ],
  });
  await flush();
  assert.ok(f.history.innerHTML.includes('data-id="&quot;&lt;&amp;&gt;&#39;"'));
  assert.ok(f.history.innerHTML.includes('<span>&amp;amp; &lt;点位&gt;</span>'));
  assert.ok(f.history.innerHTML.includes('data-id=""'));
  assert.ok(f.history.innerHTML.includes('<span>未指定点位</span>'));
});

test('inspection reads from a previous activation cannot update the new view', async () => {
  const f = deferredReads();
  f.inspection.setActive(true);
  f.select('old-detail');
  f.inspection.setActive(false);
  f.inspection.setActive(true);

  f.reply('/api/inspection/latest', 0, record('old-latest'));
  f.reply('/api/inspection/history', 0, { items: [record('old-history')] });
  f.reply('/api/inspection/old-detail', 0, record('old-detail'));
  f.pending.get('/healthz')[0].reject(new Error('previous request failed'));
  await flush();
  assert.equal(f.image.src, '');
  assert.equal(f.history.innerHTML, '');
  assert.equal(f.health.textContent, '');

  f.reply('/api/inspection/latest', 1, record('current'));
  f.reply('/api/inspection/history', 1, { items: [record('current')] });
  f.reply('/healthz', 1, { backend: { ready: true, backend: 'ros' } });
  await flush();
  assert.match(f.image.src, /current\.jpg$/);
  assert.match(f.history.innerHTML, /current/);
  assert.equal(f.health.textContent, '网关 在线 · ros');
});

test('outdated inspection polls cannot roll back any displayed results', async () => {
  const f = deferredReads();
  f.inspection.refresh();
  f.inspection.refresh();
  f.reply('/api/inspection/latest', 1, record('current'));
  f.reply('/api/inspection/history', 1, { items: [record('current')] });
  f.reply('/healthz', 1, { backend: { ready: true, backend: 'ros' } });
  await flush();

  f.reply('/api/inspection/latest', 0, record('old'));
  f.reply('/api/inspection/history', 0, { items: [] });
  f.pending.get('/healthz')[0].reject(new Error('old poll failed'));
  await flush();
  assert.match(f.image.src, /current\.jpg$/);
  assert.match(f.history.innerHTML, /current/);
  assert.equal(f.health.textContent, '网关 在线 · ros');
});

test('the last history selection wins over earlier clicks and polls', async () => {
  const f = deferredReads();
  f.inspection.refresh();
  f.select('one');
  f.select('two');
  f.reply('/api/inspection/two', 0, record('two'));
  await flush();
  assert.match(f.image.src, /two\.jpg$/);

  f.reply('/api/inspection/one', 0, record('one'));
  await flush();
  assert.match(f.image.src, /two\.jpg$/);
  f.reply('/api/inspection/latest', 0, record('old-poll'));
  await flush();
  assert.match(f.image.src, /two\.jpg$/);

  f.inspection.refresh();
  f.reply('/api/inspection/latest', 1, record('new-poll'));
  await flush();
  assert.match(f.image.src, /new-poll\.jpg$/);
});

test('an inspection record uses the gateway that returned it', async () => {
  const f = deferredReads();
  f.select('one');
  f.location.search = '?gateway=https://other.test';
  f.reply('/api/inspection/one', 0, record('one'));
  await flush();
  assert.equal(f.image.src, 'https://robot.test/media/one.jpg');
});

test('a capture started before leaving can finish without replacing the current record', async () => {
  const f = deferredReads();
  f.inspection.setActive(true);
  f.inspection.capture();
  assert.equal(f.button.disabled, true);
  f.inspection.setActive(false);
  f.inspection.setActive(true);
  f.reply('/api/inspection/latest', 1, record('current'));
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();

  assert.match(f.image.src, /current\.jpg$/);
  assert.equal(f.pending.get('/api/inspection/history').length, 2);
  assert.equal(f.status.textContent, '抓拍完成');
  assert.equal(f.button.disabled, false);
});

test('a capture can update the record without a WebSocket alert', async () => {
  const f = deferredReads();
  f.inspection.setActive(true);
  f.inspection.capture();
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();
  assert.match(f.image.src, /manual\.jpg$/);
  assert.equal(f.pending.get('/api/inspection/history').length, 2);
  assert.equal(f.button.disabled, false);
});

test('a capture delivered by the socket cannot replace a newer alert when HTTP completes', async () => {
  const f = deferredReads({ withSocket: true });
  f.inspection.setActive(true);
  f.inspection.capture();
  f.alert('manual');
  f.alert('next');
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();

  assert.match(f.image.src, /next\.jpg$/);
  assert.equal(f.status.textContent, '抓拍完成');
  assert.equal(f.button.disabled, false);
});

test('a matching alert from a different gateway cannot consume a capture result', async () => {
  const f = deferredReads({ withSocket: true });
  f.inspection.setActive(true);
  f.location.search = '?gateway=https://other.test';
  f.inspection.capture();
  f.alert('manual');
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();
  assert.equal(f.image.src, 'https://other.test/media/manual.jpg');
});

test('late socket copies of consecutive HTTP captures cannot replace a selected record', async () => {
  const f = deferredReads({ withSocket: true });
  f.inspection.setActive(true);
  for (const [index, id] of ['first', 'second'].entries()) {
    f.inspection.capture();
    f.reply('/api/inspection/capture', index, record(id));
    await flush();
  }
  f.select('selected');
  f.reply('/api/inspection/selected', 0, record('selected'));
  await flush();

  f.alert('first');
  f.alert('second');
  assert.match(f.image.src, /selected\.jpg$/);
  assert.equal(f.pending.get('/api/inspection/history').length, 3);

  f.alert('unsolicited');
  assert.match(f.image.src, /unsolicited\.jpg$/);
});

test('a replacement connection established before HTTP completion can deliver the same capture', async () => {
  const f = deferredReads({ withSocket: true });
  f.inspection.setActive(true);
  f.inspection.capture();
  f.reconnect();
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();
  f.select('selected');
  f.reply('/api/inspection/selected', 0, record('selected'));
  await flush();

  f.alert('manual');
  assert.match(f.image.src, /selected\.jpg$/);
});

test('a connection opened after HTTP completion does not inherit old capture IDs', async () => {
  const f = deferredReads({ withSocket: true });
  f.inspection.setActive(true);
  f.inspection.capture();
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();
  f.reconnect();
  f.select('selected');
  f.reply('/api/inspection/selected', 0, record('selected'));
  await flush();

  f.alert('manual');
  assert.match(f.image.src, /manual\.jpg$/);
});

test('HTTP completion cannot suppress a matching alert from another gateway', async () => {
  const f = deferredReads({ withSocket: true });
  f.inspection.setActive(true);
  f.location.search = '?gateway=https://other.test';
  f.inspection.capture();
  f.reply('/api/inspection/capture', 0, record('manual'));
  await flush();
  assert.equal(f.image.src, 'https://other.test/media/manual.jpg');

  f.alert('manual');
  assert.equal(f.image.src, 'https://robot.test/media/manual.jpg');
});
