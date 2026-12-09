const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const source = fs.readFileSync(path.resolve(__dirname, '..', 'js', 'inspection.js'), 'utf8');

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
  vm.runInNewContext(source, context);
  context.window.C50C.Inspection.refresh();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(elements['ins-image'].src, 'https://robot.test/media/cap-1.jpg');
  assert.equal(elements['ins-image'].hidden, false);
  assert.match(elements['ins-meta'].textContent, /waypoint-1/);
  assert.doesNotMatch(elements['ins-meta'].textContent, /正常|缺陷|识别/);
  assert.match(elements['ins-history'].innerHTML, /waypoint-1/);
  assert.doesNotMatch(elements['ins-history'].innerHTML, /0 项|正常|缺陷|识别/);
  elements['ins-image'].src = '';
  handlers.click({ target: { closest: () => ({ getAttribute: () => 'cap-1' }) } });
  await new Promise(resolve => setImmediate(resolve));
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
  vm.runInNewContext(source, context);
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
