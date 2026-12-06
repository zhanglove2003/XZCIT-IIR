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
  const Store = { FLAGS: {}, state: { ui, status }, poseUsable: () => true };
  const util = {
    $: element,
    T: (el, text) => { if (el) el.textContent = text; },
    num: (v, d, u) => typeof v === 'number' ? v.toFixed(d) + u : '—',
    setB: (el, text) => { if (el) el.textContent = text; },
    led() {}, midEllide: (el, text) => { el.textContent = text; },
  };
  const App = { util, Audio: { renderMic() {}, syncSpkFill() {} }, Teleop: { syncPadHint() {} } };
  const window = { C50C: { Store, App } };
  const document = { querySelector: () => null, querySelectorAll: () => [] };
  const file = path.resolve(__dirname, '..', 'js', 'app-status.js');
  vm.runInNewContext(fs.readFileSync(file, 'utf8'), { window, document });
  return { elements, element, ui, status, render: App.Status };
}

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

test('network latency displays WebSocket round-trip milliseconds', () => {
  const f = fixture();
  f.ui.rtt = 27;
  f.render.renderConn();
  assert.equal(f.element('ov-net-rtt').textContent, '27 ms');
  f.ui.rtt = null;
  f.render.renderConn();
  assert.equal(f.element('ov-net-rtt').textContent, '—');
});

test('playback device status follows the detected audio device', () => {
  const f = fixture();
  f.status.audio = { speaker: true, mic_usb: false, volume: 79 };
  f.render.renderCtrl();
  assert.equal(f.element('sn-spk-st').textContent, '在线');
  f.status.audio.speaker = false;
  f.render.renderCtrl();
  assert.equal(f.element('sn-spk-st').textContent, '未检测到');
});
