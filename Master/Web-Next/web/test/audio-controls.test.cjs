const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function fixture({ micFailure, micStatus } = {}) {
  const elements = {};
  const events = {};
  const calls = [];
  const commands = [];
  const messages = [];
  const actions = [];
  let sendOk = true;
  let authorized = true;
  let now = 0;
  function element(id) {
    return elements[id] ||= {
      textContent: '', hidden: id === 'camera-address', muted: false, attrs: {}, handlers: {},
      style: { setProperty() {} },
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
  const status = { audio: { speaker: true, mic_usb: true, volume: 40 } };
  const util = {
    $: element,
    T(el, text) { el.textContent = text; },
    setB(el, text) { el.textContent = text; },
    toast(text) { messages.push(text); },
  };
  const window = { location: { hostname: '192.168.1.224' }, C50C: {
    Store: { FLAGS: {}, state: { ui: { page: 'control', authed: true }, status },
      on(name, fn) { (events[name] ||= []).push(fn); } },
    WS: { send(command) { commands.push({ ...command }); return sendOk; } },
    Auth: { require(action) { actions.push(action); return authorized; } },
    Ui: util, App: {},
    Interaction: { create() { return interaction; } },
  } };
  const document = { hidden: false, addEventListener() {} };
  const context = vm.createContext({ window, document, Date: { now: () => now } });
  const app = window.C50C.App;
  function load(script) {
    const source = path.resolve(__dirname, '..', 'js', script);
    vm.runInContext(fs.readFileSync(source, 'utf8'), context, { filename: source });
  }
  load('app-audio.js');
  app.Audio.bind();
  app.Audio.bindDevices();
  return {
    element, calls, events, app, ui: window.C50C.Store.state.ui, commands, messages, actions,
    emit(name, frame) { for (const listener of events[name] || []) listener(frame); },
    render(overrides) {
      Object.assign(status.audio, overrides);
      app.Audio.renderDevices();
    },
    renderSnapshot(snapshot) {
      window.C50C.Store.state.status = snapshot;
      app.Audio.renderDevices();
    },
    failSend() { sendOk = false; },
    revokeAuthorization() { authorized = false; },
    advance(ms) { now += ms; },
  };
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
  const f = fixture({ micFailure: true });
  f.events.auth[0]({ ok: true });
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls, []);
  assert.equal(f.element('interaction-audio-status').textContent, '音频服务不可用');
});

test('leaving control while checking the microphone does not start listening', async () => {
  let finish;
  const status = new Promise(resolve => { finish = resolve; });
  const f = fixture({ micStatus: status });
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

test('recording and playback reconcile stale snapshots with matching transitions', () => {
  const f = fixture();
  const record = f.element('btn-mic-rec');
  const playback = f.element('btn-mic-play');
  f.render({ mic: { phase: 'idle' } });
  assert.equal(record.textContent, '开始录音');
  record.fire('click');
  f.render({ mic: { phase: 'idle' } });
  assert.equal(record.textContent, '启动中…');
  assert.equal(record.disabled, true);

  f.render({ mic: { phase: 'recording', recording: true, elapsed_s: 2.2 } });
  assert.equal(record.textContent, '结束录音');
  assert.equal(record.attrs['aria-pressed'], 'true');
  record.fire('click');
  assert.equal(record.textContent, '保存中…');

  f.emit('mic_reply', { mic: { phase: 'idle', has_recording: true, duration_s: 2.2 } });
  assert.equal(f.element('sn-mic-rec').textContent, '已录 2.2s');
  assert.equal(playback.disabled, false);
  playback.fire('click');
  assert.equal(playback.textContent, '播放中…');
  f.emit('ws_close');
  assert.equal(playback.textContent, '播放录音');
  assert.deepEqual(f.commands, [{ t: 'mic_record_start' }, { t: 'mic_record_stop' }, { t: 'mic_play' }]);
  assert.deepEqual(f.actions, ['麦克风录音', '结束录音', '播放录音']);
});

test('playback device status follows the detected audio device', () => {
  const f = fixture();
  f.render({ speaker: true, mic_usb: false, volume: 79 });
  assert.equal(f.element('sn-spk-st').textContent, '在线');
  f.render({ speaker: false });
  assert.equal(f.element('sn-spk-st').textContent, '未检测到');
});

test('audio readouts wait for the first status snapshot and handle absent audio telemetry', () => {
  const f = fixture();
  const speaker = f.element('sn-spk-st');
  const mic = f.element('sn-mic-st');
  const volume = f.element('spk-vol');
  f.renderSnapshot(null);
  assert.equal(speaker.textContent, '');
  assert.equal(mic.textContent, '');

  f.renderSnapshot({ audio: { speaker: true, mic_usb: true, volume: 53 } });
  assert.equal(speaker.textContent, '在线');
  assert.equal(mic.textContent, '在线');
  assert.equal(volume.value, 53);
  assert.equal(volume.disabled, false);

  f.renderSnapshot({});
  assert.equal(speaker.textContent, '无数据');
  assert.equal(mic.textContent, '无数据');
  assert.equal(f.element('spk-vol-v').textContent, '—');
  assert.equal(volume.disabled, true);
});

test('failed recording and playback sends restore controls and report the failure', () => {
  const f = fixture();
  f.render({ mic: { phase: 'idle', has_recording: true, duration_s: 2.2 } });
  f.failSend();
  const record = f.element('btn-mic-rec');
  const playback = f.element('btn-mic-play');
  record.fire('click');
  playback.fire('click');
  assert.equal(record.textContent, '开始录音');
  assert.equal(playback.textContent, '播放录音');
  assert.equal(record.disabled, false);
  assert.equal(playback.disabled, false);
  assert.deepEqual(f.messages, ['控制通道未连接，无法操作麦克风', '控制通道未连接，无法播放录音']);

  f.revokeAuthorization();
  record.fire('click');
  playback.fire('click');
  f.element('btn-spk-test').fire('click');
  assert.deepEqual(f.commands, [{ t: 'mic_record_start' }, { t: 'mic_play' }]);
});

test('speaker keeps a pending value until the board acknowledges or catches up', () => {
  const f = fixture();
  const volume = f.element('spk-vol');
  const label = f.element('spk-vol-v');
  f.render({ volume: 40 });
  assert.equal(volume.value, 40);
  assert.equal(label.textContent, '40%');
  volume.value = '52';
  volume.fire('input');
  volume.fire('change');
  f.render({ volume: 40 });
  assert.equal(label.textContent, '52%');

  f.emit('sensor_reply', { ok: true, volume: 51 });
  assert.equal(volume.value, 51);
  assert.equal(volume.attrs['aria-valuetext'], '51%');
  f.render({ volume: 40 });
  assert.equal(label.textContent, '51%');
  f.render({ volume: 51 });
  f.render({ volume: 48 });
  assert.equal(label.textContent, '48%');
  f.element('btn-spk-test').fire('click');
  assert.deepEqual(f.commands, [{ t: 'speaker_volume', volume: 52 }, { t: 'speaker_test' }]);
});

test('obsolete speaker acknowledgements leave new unsent edits in place until timeout', () => {
  const f = fixture();
  const volume = f.element('spk-vol');
  f.render({ volume: 40 });
  volume.value = '52';
  volume.fire('input');
  volume.fire('change');
  volume.value = '56';
  volume.fire('input');
  f.emit('sensor_reply', { ok: true, volume: 51 });
  f.render({ volume: 40 });
  assert.equal(volume.value, '56');
  f.advance(8001);
  f.render({ volume: 40 });
  assert.equal(volume.value, 40);

  volume.value = '63';
  volume.fire('input');
  volume.fire('change');
  f.emit('sensor_reply', { ok: false, volume: null });
  f.render({ volume: 40 });
  assert.equal(volume.value, 40);
});
