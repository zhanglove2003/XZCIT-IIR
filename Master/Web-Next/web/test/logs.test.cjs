const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture(responses = []) {
  const elements = new Map();
  const requests = [];
  const intervals = [];
  function element(id) {
    if (!elements.has(id)) {
      const events = {};
      elements.set(id, {
        textContent: '', hidden: true, disabled: false,
        addEventListener(event, fn) { events[event] = fn; },
        fire(event, target) { events[event]({ target }); },
      });
    }
    return elements.get(id);
  }
  const error = element('log-err');
  error.firstChild = { firstChild: element('error-message') };
  error.querySelector = () => element('retry');
  const document = { hidden: false, addEventListener() {}, querySelectorAll: () => [] };
  const window = { C50C: { Ui: { $: element, T(el, text) { el.textContent = text; } } } };
  const context = vm.createContext({
    window, document, Headers,
    fetch(url) { requests.push(url); return Promise.resolve(responses.shift()); },
    setInterval: (fn, ms) => intervals.push({ fn, ms }),
  });
  for (const name of ['html.js', 'store.js', 'app-logs.js']) {
    const file = path.join(__dirname, '../js', name);
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, { filename: file });
  }
  const { Store, App } = window.C50C;
  App.Logs.bind();
  Store.setToken('test-token');
  Object.assign(Store.state.ui, { authed: true, page: 'control', ctlTab: 'logs' });
  return { element, document, requests, intervals, Store, panel: App.Logs, error };
}

const flush = () => new Promise(resolve => setImmediate(resolve));

test('log polling follows page, login, visibility and auto-refresh, while refresh still works', async () => {
  const empty = () => Response.json({ items: [] });
  const f = fixture([empty(), empty()]);
  const [{ fn: poll, ms }] = f.intervals;
  assert.equal(ms, 2000);
  const ui = f.Store.state.ui;
  ui.authed = false;
  poll();
  ui.authed = true;
  ui.page = 'overview';
  poll();
  ui.page = 'control';
  ui.ctlTab = 'sensors';
  poll();
  ui.ctlTab = 'logs';
  f.document.hidden = true;
  poll();
  f.document.hidden = false;
  f.element('log-auto').fire('change', { checked: false });
  poll();
  assert.deepEqual(f.requests, []);
  f.element('btn-log-refresh').fire('click');
  await flush();
  f.element('log-auto').fire('change', { checked: true });
  poll();
  await flush();
  assert.deepEqual(f.requests, ['/api/wslog', '/api/wslog']);
  assert.equal(f.Store.take(), f.Store.FLAGS.LOGS);
});

test('a failed log refresh retains the last snapshot and retry clears the error', async () => {
  const detail = { t: "<&>'", sample: 'First' };
  const f = fixture([
    Response.json({ items: [{ kind: 'rx', t: 1, detail }, { kind: 'tx', t: 2 }], last_frame_age: 2 }),
    new Response(null, { status: 503 }),
    Response.json({ items: [] }),
  ]);
  f.panel.refresh();
  assert.equal(f.element('btn-log-refresh').disabled, true);
  await flush();
  assert.equal(f.Store.take(), f.Store.FLAGS.LOGS);
  f.panel.render();
  assert.match(f.element('log-type').innerHTML, /<option value="&lt;&amp;&gt;&#39;">&lt;&amp;&gt;&#39;<\/option>/);
  assert.match(f.element('log-list').innerHTML, /class="log-detail">undefined<\/span>/);
  assert.ok(f.element('log-list').innerHTML.includes('class="log-detail">{&quot;t&quot;:&quot;&lt;&amp;&gt;&#39;&quot;'));
  assert.equal(f.element('log-count').textContent, '2/2');
  assert.equal(f.element('log-age').textContent, '最后帧 2s 前');
  f.element('log-type').fire('change', { value: detail.t });
  const filtered = f.element('log-list').innerHTML;
  assert.equal(f.element('log-count').textContent, '1/2');

  f.panel.refresh();
  await flush();
  assert.equal(f.element('btn-log-refresh').disabled, false);
  assert.equal(f.element('btn-log-refresh').textContent, '刷新');
  assert.equal(f.error.hidden, false);
  assert.match(f.element('error-message').textContent, /HTTP 503/);
  assert.equal(f.Store.take(), 0);
  f.panel.render();
  assert.equal(f.element('log-list').innerHTML, filtered);

  f.element('retry').fire('click');
  await flush();
  assert.equal(f.error.hidden, true);
  assert.equal(f.Store.take(), f.Store.FLAGS.LOGS);
  f.panel.render();
  assert.equal(f.element('log-type').value, '');
  assert.equal(f.element('log-count').textContent, '0/0');
  assert.equal(f.element('log-age').textContent, '无帧');
});
