const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const source = fs.readFileSync(path.resolve(__dirname, '../js/ws.js'), 'utf8');

function fixture() {
  const sockets = [];
  const scans = [];
  const timers = new Map();
  let nextTimer = 0;
  const ui = { authed: true };
  const Store = {
    FLAGS: {}, state: { ui }, mark() {}, applyScan: message => scans.push(message.seq),
  };
  const window = { C50C: { Store } };
  let visibilityChange;
  const document = {
    hidden: false,
    addEventListener(type, callback) {
      if (type === 'visibilitychange') visibilityChange = callback;
    },
  };
  class WebSocket {
    constructor(url) {
      assert.equal(url, 'wss://robot.test/ws/video');
      this.closeCount = 0;
      sockets.push(this);
    }
    close() { this.closeCount++; }
    scan(seq) { this.onmessage({ data: JSON.stringify({ t: 'scan', seq }) }); }
  }
  vm.runInNewContext(source, {
    window, document, WebSocket, location: { protocol: 'https:', host: 'robot.test' },
    setTimeout(callback, delay) {
      timers.set(++nextTimer, { callback, delay });
      return nextTimer;
    },
    clearTimeout: id => timers.delete(id),
  });
  return {
    ui, sockets, scans, timers, setPage: window.C50C.WS.setPage,
    setHidden(hidden) {
      document.hidden = hidden;
      visibilityChange();
    },
    retry() {
      assert.equal(timers.size, 1);
      const [id, { callback, delay }] = timers.entries().next().value;
      assert.equal(delay, 1500);
      timers.delete(id);
      callback();
    },
  };
}

test('only the current video connection can update media or schedule a retry', () => {
  const f = fixture();
  f.setPage('control');
  f.setPage('overview');
  f.setPage('control');
  const [old, current] = f.sockets;

  old.scan(1);
  old.onerror();
  old.onclose();
  current.scan(2);

  assert.equal(old.closeCount, 1);
  assert.deepEqual(f.scans, [2]);
  assert.equal(f.timers.size, 0);
  f.ui.authed = false;
  f.setPage('control');
  assert.equal(current.closeCount, 1);
});

test('hiding suspends video until visibility is restored', () => {
  const f = fixture();
  f.setPage('control');
  const [old] = f.sockets;

  f.setHidden(true);
  old.onclose();
  assert.equal(old.closeCount, 1);
  assert.equal(f.timers.size, 0);
  f.setHidden(false);

  assert.equal(f.sockets.length, 2);
  f.sockets[1].scan(3);
  assert.deepEqual(f.scans, [3]);
});

test('a normal disconnect retries once and leaving cancels the next retry', () => {
  const f = fixture();
  f.setPage('control');
  f.sockets[0].onerror();
  assert.equal(f.sockets[0].closeCount, 1);
  f.sockets[0].onclose();
  f.retry();
  assert.equal(f.sockets.length, 2);

  f.sockets[1].onclose();
  assert.equal(f.timers.size, 1);
  f.setPage('overview');
  assert.equal(f.timers.size, 0);
});

test('video remains restricted to an authenticated control page', () => {
  const f = fixture();
  f.setPage('overview');
  f.ui.authed = false;
  f.setPage('control');
  assert.equal(f.sockets.length, 0);
});
