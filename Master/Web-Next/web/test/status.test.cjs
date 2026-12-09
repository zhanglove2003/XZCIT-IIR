const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture() {
  const elements = {};
  const verdict = { classList: { toggle() {} }, setAttribute() {}, removeAttribute() {} };
  function element(id) {
    return elements[id] ||= {
      textContent: '', innerHTML: '', style: {}, classList: { toggle() {} },
      closest: () => id === 'ov-verdict-list' ? verdict : null,
      setAttribute() {}, removeAttribute() {},
    };
  }
  const ui = { rtt: null, lic: { state: 'idle' }, gear: 0, draft: [] };
  const status = {
    chassis: { state: 'unknown', ultrasonic_m: 0.4 },
    nodes: { camera_node: 'offline', lidar_node: 'offline', chassis_status_node: 'offline' },
    drive_safety: { allowed: false, ultrasonic: { ok: true, latched: false, m: 0.4 } },
    task: { state: 'idle', channel: false }, battery: {}, nav: {}, patrol: {}, network: null,
  };
  const logs = { items: [], lastFrameAge: null };
  const Store = { FLAGS: {}, state: { ui, status, logs }, poseUsable: () => true };
  const util = {
    $: element,
    T: (el, text) => { if (el) el.textContent = text; },
    num: (v, d, u) => typeof v === 'number' ? v.toFixed(d) + u : '—',
    setB: (el, text, tone) => { if (el) { el.textContent = text; el.tone = tone; } },
    led() {}, midEllide: (el, text) => { el.textContent = text; },
  };
  const App = { Audio: { render() {} }, Teleop: { syncPadHint() {} } };
  const window = { C50C: { Store, Ui: util, App } };
  const document = { querySelector: () => null, querySelectorAll: () => [] };
  const scripts = path.resolve(__dirname, '..', 'js');
  const context = vm.createContext({ window, document });
  for (const script of ['html.js', 'app-status.js']) {
    const file = path.join(scripts, script);
    vm.runInContext(fs.readFileSync(file, 'utf8'), context, { filename: file });
  }
  return { elements, element, ui, status, logs, render: App.Status };
}

test('logs encode JSON and filter labels and preserve the missing detail display', () => {
  const f = fixture();
  f.logs.items = [
    { kind: 'rx', t: 0, detail: { t: "<&>'" } },
    { kind: 'tx', t: 0 },
  ];
  f.render.renderLogs();
  assert.ok(f.element('log-type').innerHTML.includes(
    '<option value="&lt;&amp;&gt;&#39;">&lt;&amp;&gt;&#39;</option>',
  ));
  assert.ok(f.element('log-list').innerHTML.includes(
    '<span class="log-detail">{&quot;t&quot;:&quot;&lt;&amp;&gt;&#39;&quot;}</span>',
  ));
  assert.ok(f.element('log-list').innerHTML.includes('<span class="log-detail">undefined</span>'));
});

test('offline chassis displays offline ultrasonic without reporting a sensor fault', () => {
  const f = fixture();
  f.render.renderOverview();
  f.render.renderCtrl();
  assert.equal(f.element('ov-n-cam').textContent, '离线');
  assert.equal(f.element('ov-n-lidar').textContent, '离线');
  assert.equal(f.element('ov-n-us').textContent, '离线');
  assert.equal(f.element('sn-us-st').textContent, '离线');
  assert.equal(f.element('sn-us-dist').textContent, '—');
  assert.doesNotMatch(f.element('ov-verdict-detail').textContent, /超声波故障/);
});

test('online chassis preserves ultrasonic fault, lock and healthy states', () => {
  const f = fixture();
  f.status.chassis.state = 'fresh';
  f.status.drive_safety.ultrasonic = { ok: false, latched: false, m: null };
  f.render.renderOverview();
  assert.equal(f.element('ov-n-us').textContent, '故障');
  assert.match(f.element('ov-verdict-detail').textContent, /超声波故障/);
  f.status.drive_safety.ultrasonic = { ok: false, latched: true, m: 0.04 };
  f.render.renderOverview();
  assert.equal(f.element('ov-n-us').textContent, '锁存');
  f.status.drive_safety.ultrasonic = { ok: true, latched: false, m: 0.5 };
  f.render.renderOverview();
  assert.equal(f.element('ov-n-us').textContent, '正常');
});

test('ultrasonic badges and verdict consistently distinguish missing and stale data', () => {
  const f = fixture();
  const cases = [
    [undefined, { ok: true, latched: true }, '离线', false, '离线', '—', '底盘无新鲜遥测'],
    [{ state: 'stale', ultrasonic_m: 0.18 }, { ok: true }, '离线', false, '离线', '—', '底盘无新鲜遥测'],
    [{ state: 'fresh' }, undefined, '—', null, undefined, '—'],
    [{ state: 'fresh' }, { ok: true, latched: true }, '锁存', false, '锁存', '无回波', '近距障碍'],
    [{ state: 'fresh' }, { ok: false, distance_m: 0.24 }, '故障', false, '故障', '0.24 m', '超声波读数无效'],
    [{ state: 'fresh', ultrasonic_m: 0.15 }, { ok: true, distance_m: 0.24 }, '正常', true, undefined, '0.15 m'],
  ];
  for (const [chassis, sample, text, tone, verdict, distance, explanation] of cases) {
    f.status.chassis = chassis;
    f.status.drive_safety.ultrasonic = sample;
    f.render.renderOverview();
    f.render.renderCtrl();
    for (const id of ['ov-n-us', 'sn-us-st']) {
      assert.equal(f.element(id).textContent, text);
      assert.equal(f.element(id).tone, tone);
    }
    assert.equal(f.element('sn-us-dist').textContent, distance);
    const detail = f.element('ov-verdict-detail').textContent;
    if (verdict) {
      assert.ok(detail.includes('超声波' + verdict));
      assert.ok(f.element('ov-verdict-list').innerHTML.includes(explanation));
    }
    else assert.doesNotMatch(detail, /超声波/);
  }
});

test('network latency displays WebSocket round-trip milliseconds', () => {
  const f = fixture();
  f.ui.rtt = 27;
  f.render.renderConn();
  assert.equal(f.element('ov-net-rtt').textContent, '27 ms');
  f.ui.rtt = null;
  f.render.renderConn();
  assert.equal(f.element('ov-net-rtt').textContent, '—');
});
