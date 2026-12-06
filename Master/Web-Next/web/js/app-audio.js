/* =====================================================================
 * app-audio.js — 音频域：喇叭音量条 / 矩阵麦克风状态 / 对讲与实时媒体
 * Audio domain: speaker volume meter, matrix-mic state, intercom & live media.
 * 零构建原生 IIFE：注册到 window.C50C.App.Audio，由 app.js 启动时 bind()。
 * ===================================================================== */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};
  var Store = C.Store;
  var state = A.state = A.state || {};

  function $(id) { return A.util.$(id); }
  function T(el, text) { return A.util.T(el, text); }
  function setB(el, text, q) { return A.util.setB(el, text, q); }
  function toast(m, k) { return A.util.toast(m, k); }
  function requireAuth(a) { return A.util.requireAuth(a); }

  /* ================= 音量条 ================= */

  /** 音量条填充层同步：--spk-ratio（0..1）驱动 #spk-vol-fill 的加粗活动段。
   *  变量同时写到 input 与外层 box——填充层是 box 的子元素，只认 box 上的值。 */
  function syncSpkFill(el) {
    var min = Number(el.min) || 0;
    var max = Number(el.max) || 100;
    var ratio = max > min ? (Number(el.value) - min) / (max - min) : 0;
    var s = String(ratio);
    el.style.setProperty('--spk-ratio', s);
    var box = el.parentElement;
    if (box) box.style.setProperty('--spk-ratio', s);
  }

  /* ================= 麦克风状态 ================= */

  function applyMicSnapshot(m) {
    var micUi = state.micUi;
    if (!micUi) return;
    if (!m || typeof m !== 'object') return;
    micUi.phase = typeof m.phase === 'string' ? m.phase : 'idle';
    micUi.recording = !!m.recording;
    micUi.playing = !!m.playing;
    micUi.has_recording = !!m.has_recording;
    micUi.duration_s = typeof m.duration_s === 'number' ? m.duration_s : null;
    micUi.elapsed_s = typeof m.elapsed_s === 'number' ? m.elapsed_s : 0;
    if (micUi.pending) {
      var reached =
        (micUi.pending === 'start' && (micUi.recording || micUi.phase === 'recording')) ||
        (micUi.pending === 'stop' && micUi.phase === 'idle' && !micUi.recording) ||
        (micUi.pending === 'play' && (micUi.playing || micUi.phase === 'playing'));
      if (reached || Date.now() - micUi.pendingAt > 10000) {
        micUi.pending = null;
      }
    }
  }

  function renderMic(audio) {
    var micUi = state.micUi;
    if (!micUi) return;
    var recEl = $('sn-mic-rec');
    var recBtn = $('btn-mic-rec');
    var playBtn = $('btn-mic-play');
    var micOn = !!(audio && typeof audio === 'object' && audio.mic_usb);
    var spkOn = !!(audio && typeof audio === 'object' && audio.speaker);

    if (recEl) {
      if (!micOn && !micUi.recording && !micUi.has_recording) {
        setB(recEl, '—', null);
      } else if (micUi.pending === 'start' || micUi.phase === 'starting') {
        setB(recEl, '启动中…', 'warn');
      } else if (micUi.pending === 'stop' || micUi.phase === 'stopping') {
        setB(recEl, '保存中…', 'warn');
      } else if (micUi.recording) {
        setB(recEl, '录音中 ' + Math.floor(micUi.elapsed_s || 0) + 's', false);
      } else if (micUi.playing || micUi.pending === 'play') {
        setB(recEl, '播放中…', 'warn');
      } else if (micUi.has_recording && typeof micUi.duration_s === 'number') {
        setB(recEl, '已录 ' + micUi.duration_s.toFixed(1) + 's', true);
      } else {
        setB(recEl, '未录音', null);
      }
    }

    var busy = micUi.pending !== null || micUi.phase === 'starting' || micUi.phase === 'stopping';
    if (recBtn) {
      var recText = (micUi.pending === 'start' || micUi.phase === 'starting') ? '启动中…'
        : (micUi.pending === 'stop' || micUi.phase === 'stopping') ? '保存中…'
        : micUi.recording ? '结束录音' : '开始录音';
      T(recBtn, recText);
      recBtn.disabled = !micOn || micUi.playing || busy;
      recBtn.classList.toggle('rec-on', !!(micUi.recording && micUi.pending !== 'stop'));
      recBtn.setAttribute('aria-pressed', micUi.recording ? 'true' : 'false');
    }
    if (playBtn) {
      var playingNow = micUi.playing || micUi.pending === 'play';
      T(playBtn, playingNow ? '播放中…' : '播放录音');
      playBtn.disabled = !spkOn || !micUi.has_recording || micUi.recording || micUi.playing || busy;
    }
  }

  /* ================= 对讲 / 实时媒体 ================= */

  function bindInteraction() {
    state.interaction = C.Interaction.create({
      onState: function (kind, message) {
        if (kind === 'error') { toast(message, 'bad'); return; }
        if (kind === 'audio' || kind === 'listen' || kind === 'publish' || kind === 'microphone') {
          $('interaction-audio-status').textContent = message;
          if (kind === 'listen' && message === '已结束') $('interaction-audio').srcObject = null;
        }
        if (kind === 'video' || kind === 'camera') {
          $('interaction-video-status').textContent = message;
          if (kind === 'camera' && message === '媒体已连接') {
            $('cam').hidden = true;
            $('interaction-video').hidden = false;
          }
          if (kind === 'video' && message === '已结束') {
            $('interaction-video').srcObject = null;
            $('interaction-video').hidden = true;
            $('cam').hidden = false;
          }
        }
      },
      onTrack: function (kind, stream) {
        var element = $(kind === 'camera' ? 'interaction-video' : 'interaction-audio');
        element.srcObject = stream;
        element.play().catch(function (error) { toast(error.message, 'bad'); });
      },
    });
    var talk = $('interaction-talk');
    var held = false;
    function pressTalk() {
      if (held || !requireAuth('对讲')) return;
      held = true;
      talk.classList.toggle('active', true);
      T(talk, '松开停止');
      state.interaction.startAudio('remote_announcement').catch(function (error) { releaseTalk(); toast(error.message, 'bad'); });
    }
    function releaseTalk() {
      if (!held) return;
      held = false;
      talk.classList.toggle('active', false);
      T(talk, '按住对讲');
      state.interaction.stopAudio();
    }
    talk.addEventListener('pointerdown', function (event) {
      if (event.button !== 0) return;
      event.preventDefault();
      talk.setPointerCapture(event.pointerId);
      pressTalk();
    });
    talk.addEventListener('pointerup', releaseTalk);
    talk.addEventListener('pointercancel', releaseTalk);
    talk.addEventListener('lostpointercapture', releaseTalk);
    talk.addEventListener('keydown', function (event) {
      if ((event.key === ' ' || event.key === 'Enter') && !event.repeat) { event.preventDefault(); pressTalk(); }
    });
    talk.addEventListener('keyup', function (event) {
      if (event.key === ' ' || event.key === 'Enter') { event.preventDefault(); releaseTalk(); }
    });
    talk.addEventListener('blur', releaseTalk);

    var mute = $('interaction-mute');
    Store.on('auth', function (result) {
      state.microphoneMuted = null;
      mute.disabled = true;
      if (result.ok && Store.state.ui.page === 'control') startListening();
    });
    Store.on('ws_close', function () { state.microphoneMuted = null; mute.disabled = true; });
    mute.addEventListener('click', function () {
      if (!requireAuth('小车麦克风')) return;
      mute.disabled = true;
      state.interaction.setMicrophoneMuted(!state.microphoneMuted).then(showMicrophone).catch(function (error) {
        toast(error.message, 'bad');
        state.microphoneMuted = null;
      });
    });

    $('btn-camera-address').addEventListener('click', function () {
      var el = $('camera-address');
      el.hidden = !el.hidden;
      T(el, 'rtsp://' + window.location.hostname + ':8554/camera');
      this.setAttribute('aria-expanded', el.hidden ? 'false' : 'true');
    });
    document.addEventListener('visibilitychange', function () {
      if (document.hidden) { releaseTalk(); state.interaction.stopAll(); }
      else if (Store.state.ui.authed && Store.state.ui.page === 'control') startListening();
    });
  }

  function showMicrophone(result) {
    state.microphoneMuted = result.muted;
    var mute = $('interaction-mute');
    mute.setAttribute('aria-pressed', result.muted ? 'true' : 'false');
    T(mute, result.muted ? '开启小车麦克风' : '静音小车麦克风');
    mute.disabled = false;
  }

  function startListening() {
    state.interaction.microphoneStatus().then(function (result) {
      if (Store.state.ui.page !== 'control' || !Store.state.ui.authed || document.hidden) return;
      showMicrophone(result);
      return state.interaction.startListen();
    }).catch(function (error) { T($('interaction-audio-status'), error.message); });
  }

  A.Audio = {
    syncSpkFill: syncSpkFill,
    applyMicSnapshot: applyMicSnapshot,
    renderMic: renderMic,
    startListening: startListening,
    bind: bindInteraction,
  };
})();
