const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture(micFailure, micStatus) {
  const elements = {};
  const events = {};
  const calls = [];
  function element(id) {
    return elements[id] ||= {
      textContent: '', hidden: id === 'camera-address', muted: false, attrs: {}, handlers: {},
      classList: { toggle() {} },
      addEventListener(name, fn) { this.handlers[name] = fn; },
      setAttribute(name, value) { this.attrs[name] = value; },
      setPointerCapture() {},
      play() { return Promise.resolve(); },
      fire(name, extra = {}) { this.handlers[name].call(this, { button: 0, pointerId: 1, key: '', repeat: false, preventDefault() {}, ...extra }); },
    };
  }
  const interaction = {
    startListen() { calls.push('listen'); return Promise.resolve(); },
    startAudio(mode) { calls.push(mode); return Promise.resolve(); },
    stopAudio() { calls.push('stop'); }, stopAll() { calls.push('stopAll'); },
    setMicrophoneMuted(muted) { calls.push(muted ? 'mute' : 'unmute'); return Promise.resolve({ muted }); },
    microphoneStatus() { return micStatus || (micFailure ? Promise.reject(new Error('音频服务不可用')) : Promise.resolve({ muted: false })); },
  };
  const util = { $: element, T(el, text) { el.textContent = text; }, setB() {}, toast() {}, requireAuth() { return true; } };
  const window = { location: { hostname: '192.168.1.224' }, C50C: {
    Store: { state: { ui: { page: 'control', authed: true } }, on(name, fn) { (events[name] ||= []).push(fn); } },
    App: { util }, Interaction: { create() { return interaction; } },
  } };
  const document = { hidden: false, addEventListener() {} };
  const source = path.resolve(__dirname, '..', 'js', 'app-audio.js');
  vm.runInNewContext(fs.readFileSync(source, 'utf8'), { window, document });
  window.C50C.App.Audio.bind();
  return { element, calls, events, app: window.C50C.App, ui: window.C50C.Store.state.ui };
}

test('talk transmits only while pressed and leaves the vehicle microphone enabled', () => {
  const f = fixture();
  assert.equal(f.element('interaction-audio').muted, false);
  f.element('interaction-talk').fire('pointerdown');
  assert.deepEqual(f.calls, ['remote_announcement']);
  f.element('interaction-talk').fire('pointerup');
  assert.deepEqual(f.calls, ['remote_announcement', 'stop']);
  assert.equal(f.element('interaction-audio').muted, false);
});

test('authenticated control page starts receiving the robot microphone', async () => {
  const f = fixture();
  f.events.auth[0]({ ok: true });
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, ['listen']);
});

test('unavailable audio service shows an error without creating a listening session', async () => {
  const f = fixture(true);
  f.events.auth[0]({ ok: true });
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, []);
  assert.equal(f.element('interaction-audio-status').textContent, '音频服务不可用');
});

test('leaving control while checking the microphone does not start listening', async () => {
  let finish;
  const status = new Promise(resolve => { finish = resolve; });
  const f = fixture(false, status);
  f.events.auth[0]({ ok: true });
  f.ui.page = 'overview';
  finish({ muted: false });
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, []);
  assert.equal(f.element('interaction-mute').disabled, true);
});

test('entering control after login starts receiving the robot microphone', async () => {
  const f = fixture();
  f.ui.page = 'overview';
  f.events.auth[0]({ ok: true });
  assert.deepEqual(f.calls, []);
  f.ui.page = 'control';
  f.app.Audio.startListening();
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, ['listen']);
  assert.equal(f.element('interaction-mute').disabled, false);
});

test('space key transmits only until release', () => {
  const f = fixture();
  f.element('interaction-talk').fire('keydown', { key: ' ' });
  f.element('interaction-talk').fire('keyup', { key: ' ' });
  assert.deepEqual(f.calls, ['remote_announcement', 'stop']);
});

test('microphone switch controls the robot microphone source', async () => {
  const f = fixture();
  f.events.auth[0]({ ok: true });
  await new Promise(resolve => setImmediate(resolve));
  f.element('interaction-mute').fire('click');
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, ['listen', 'mute']);
  assert.equal(f.element('interaction-mute').attrs['aria-pressed'], 'true');
  f.element('interaction-mute').fire('click');
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, ['listen', 'mute', 'unmute']);
  assert.equal(f.element('interaction-mute').attrs['aria-pressed'], 'false');
});

test('camera button reveals independent RTSP address for current host', () => {
  const f = fixture();
  f.element('btn-camera-address').fire('click');
  assert.equal(f.element('camera-address').textContent, 'rtsp://192.168.1.224:8554/camera');
  assert.equal(f.element('camera-address').hidden, false);
});
