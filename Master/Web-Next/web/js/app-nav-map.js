/* =====================================================================
 * app-nav-map.js — 导航/地图域：地图模式、选点导航/航点、巡航、重定位、
 *                    传感器重启、喇叭/麦克风控制（控制页绑定）
 * Nav/map domain: map modes, click-to-goal/waypoints, patrol, relocalize,
 *                 sensor restart, speaker/mic controls (control-page bindings).
 * 零构建原生 IIFE：注册到 window.C50C.App.NavMap，由 app.js 启动时 bind()。
 * ===================================================================== */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};
  var Store = C.Store;
  var F = Store.FLAGS;
  var ui = Store.state.ui;
  var state = A.state = A.state || {};

  function $(id) { return A.util.$(id); }
  function T(el, text) { return A.util.T(el, text); }
  function toast(m, k) { return A.util.toast(m, k); }
  function ui_confirm(el, t, ok) { return A.util.ui_confirm(el, t, ok); }
  function requireAuth(a) { return A.util.requireAuth(a); }
  /* cross-domain forwarders (resolved at call time after app.js loads A.util). */
  function isManualLocked() { return A.Teleop.isManualLocked(); }
  function applyMicSnapshot(m) { return A.Audio.applyMicSnapshot(m); }
  function renderMic(a) { return A.Audio.renderMic(a); }
  function syncSpkFill(e) { return A.Audio.syncSpkFill(e); }
  function navStateText(s) { return A.Status.navStateText(s); }

  /* ================= 地图页控件 ================= */

  function setMapMode(mode) {
    ui.mapMode = mode;
    $('m-nav').classList.toggle('active', mode === 'nav');
    $('m-way').classList.toggle('active', mode === 'way');
    T($('map-hint'), mode === 'nav' ? '点击地图下发导航目标' : mode === 'way' ? '点击地图记录航点' : '');
    $('map').classList.toggle('cross', mode !== 'pan');
  }

  /** 地图就绪与新鲜度：栅格断流超过阈值时在画布下方给一行时间提示。
   *  只在翻转时改 DOM，不随 rAF 空转。 */
  function watchMap() {
    var age = Store.mapAgeSec();   // 秒
    var stale = age !== null && age * 1000 > Store.MAP_STALE_MS;
    var el = $('map-age');
    if (!el) return;
    if (stale !== state.mapStaleWas) {
      state.mapStaleWas = stale;
      el.hidden = !stale;
      if (!stale) state.mapAgeShown = -1;
    }
    if (!stale) return;
    var sec = Math.round(age);
    if (sec === state.mapAgeShown) return;
    state.mapAgeShown = sec;
    // Static map /map publishes once via transient_local QoS; label it clearly as loaded age.
    // 静态底图由 map_server 持久化单次发布，提示为静态栅格已加载时长而非错误断流。
    T(el, '静态底图已就绪（' + sec + ' 秒前加载）');
  }

  /** 没有栅格时选点只会算出无意义的世界坐标：按钮不禁用（禁用后连原因都
   *  点不出来），点一下就明白为什么。 */
  function mapReadyOrExplain() {
    if (C.MapView.ready()) return true;
    toast('地图还没加载，无法选点');
    return false;
  }

  function bindMap() {
    var record = $('m-record');
    var recording = false;
    function recordState(value) {
      recording = value === 'recording';
      T(record, recording ? '结束录入并保存' : '地图录入');
      record.setAttribute('aria-pressed', recording ? 'true' : 'false');
    }
    function mappingRequest(method, path) {
      return fetch(path, { method: method, headers: {
        Authorization: 'Bearer ' + Store.getToken(),
      } }).then(function (response) {
        return response.json().then(function (body) {
          if (!response.ok) throw new Error(body.message || body.error || '地图录入请求失败');
          return body;
        });
      });
    }
    Store.on('auth', function (result) {
      record.disabled = true;
      if (!result.ok) return;
      mappingRequest('GET', '/api/mapping').then(function (body) {
        recordState(body.state);
        record.disabled = false;
      }).catch(function (error) { toast(error.message, 'bad'); });
    });
    record.addEventListener('click', function () {
      if (!requireAuth('地图录入')) return;
      record.disabled = true;
      mappingRequest('POST', recording ? '/api/mapping/stop' : '/api/mapping/start')
        .then(function (body) {
          recordState(body.state);
          toast(body.map ? '地图已保存：' + body.map : '地图录入已开始', 'ok');
        }).catch(function (error) { toast(error.message, 'bad'); })
        .finally(function () { record.disabled = false; });
    });
    $('m-nav').addEventListener('click', function () {
      if (!requireAuth('导航选点')) return;
      if (!mapReadyOrExplain()) return;
      setMapMode(ui.mapMode === 'nav' ? 'pan' : 'nav');
    });
    $('m-way').addEventListener('click', function () {
      if (!requireAuth('录入航点')) return;
      if (!mapReadyOrExplain()) return;
      setMapMode(ui.mapMode === 'way' ? 'pan' : 'way');
    });
    $('m-clear').addEventListener('click', function () {
      if (!requireAuth('清空航点')) return;
      if (!ui.draft.length) return;
      ui_confirm($('m-clear'), '再点确认清空', function () {
        ui.draft.length = 0;
        Store.mark(F.ROUTE);
      });
    });
    $('m-zin').addEventListener('click', function () { C.MapView.zoom(1.3); });
    $('m-zout').addEventListener('click', function () { C.MapView.zoom(1 / 1.3); });
    $('m-fit').addEventListener('click', function () { C.MapView.fit(); });

    Store.on('way_click', function (p) {
      if (!requireAuth('录入航点')) return;
      ui.draft.push({ x: Math.round(p.x * 1000) / 1000, y: Math.round(p.y * 1000) / 1000 });
      Store.mark(F.ROUTE);
    });

    Store.on('nav_click', function (p) {
      if (!requireAuth('导航')) return;
      if (isManualLocked()) {
        toast('当前已锁停，请先点击「恢复」解锁后再导航', 'bad');
        return;
      }
      if (!C.WS.send({ t: 'nav_goal', x: Math.round(p.x * 1000) / 1000, y: Math.round(p.y * 1000) / 1000 })) {
        toast('控制通道未连接，无法导航', 'bad');
      }
    });

    var relocBtn = $('btn-reloc');
    var relocBusyTimer = 0;
    function setRelocBusy(busy) {
      clearTimeout(relocBusyTimer);
      relocBusyTimer = 0;
      if (!relocBtn) return;
      relocBtn.disabled = !!busy;
      relocBtn.textContent = busy ? '重定位中…' : '重定位';
      if (busy) {
        relocBusyTimer = setTimeout(function () { setRelocBusy(false); }, 36000);
      }
    }
    Store.on('relocalize_reply', function () { setRelocBusy(false); });
    Store.on('manual_error', function () { setRelocBusy(false); });
    Store.on('ws_close', function () { setRelocBusy(false); });
    relocBtn.addEventListener('click', function () {
      if (!requireAuth('重定位')) return;
      // 全局扫描-地图匹配重定位（旧栈 relocalize.py 同款）：垫片用 /map 栅格
      // + 最近 /scan 做 360° 三阶段匹配求真实位姿，不依赖当前位姿——这正是
      // AMCL 漂移/丢失时的自救手段。画面若有位姿则附带（后端仅校验记录）。
      var p = Store.poseUsable() ? Store.state.pose : null;
      var msg = { t: 'relocalize' };
      if (p && typeof p.x === 'number' && typeof p.y === 'number' && typeof p.th === 'number') {
        msg.x = Math.round(p.x * 1000) / 1000;
        msg.y = Math.round(p.y * 1000) / 1000;
        msg.yaw = Math.round(p.th * 10000) / 10000;
      }
      if (C.WS.send(msg)) {
        setRelocBusy(true);
        toast('重定位执行中，请稍候…');
      } else {
        toast('控制通道未连接，无法重定位', 'bad');
      }
    });
    $('btn-us-rearm').addEventListener('click', function () {
      if (!requireAuth('重启超声波')) return;
      C.WS.send({ t: 'ultrasonic_rearm' });
    });
    // 传感器重启：服务端白名单映射 systemd --user 单元（相机/雷达同属
    // opi-robot 进程组，底盘独立单元）；回执走 sensor_status → toast
    [['btn-sn-cam', 'camera', '重启相机'], ['btn-sn-lidar', 'lidar', '重启雷达'],
     ['btn-sn-chassis', 'chassis', '重启底盘']].forEach(function (p) {
      $(p[0]).addEventListener('click', function () {
        if (!requireAuth(p[2])) return;
        if (C.WS.send({ t: 'sensor_restart', sensor: p[1] })) {
          toast(p[2] + '指令已下发，恢复需十几秒', 'ok');
        }
      });
    });
    // 喇叭：测试三声 + 音量条（松手才下发，拖动过程只更新读数，避免
    // 每个像素一条命令）。音量持久化在 es8388 的 PCM 控件里，刷新后
    // 由 status.audio.volume 回填。
    $('btn-spk-test').addEventListener('click', function () {
      if (!requireAuth('测试喇叭')) return;
      C.WS.send({ t: 'speaker_test' });
    });
    // 矩阵麦克风：按下录音，再按结束；录制完成可经车体喇叭回放。
    var micUi = state.micUi;
    var micRecBtn = $('btn-mic-rec');
    var micPlayBtn = $('btn-mic-play');
    if (micRecBtn) {
      micRecBtn.addEventListener('click', function () {
        if (micUi.pending || micUi.phase === 'starting' || micUi.phase === 'stopping' || micUi.playing) return;
        var stopping = micUi.recording;
        if (!requireAuth(stopping ? '结束录音' : '麦克风录音')) return;
        var cmd = stopping ? 'mic_record_stop' : 'mic_record_start';
        micUi.pending = stopping ? 'stop' : 'start';
        micUi.pendingAt = Date.now();
        if (!C.WS.send({ t: cmd })) {
          micUi.pending = null;
          toast('控制通道未连接，无法操作麦克风', 'bad');
        }
        renderMic(Store.state.status && Store.state.status.audio);
      });
    }
    if (micPlayBtn) {
      micPlayBtn.addEventListener('click', function () {
        if (!micUi.has_recording || micUi.recording || micUi.playing || micUi.pending) return;
        if (!requireAuth('播放录音')) return;
        micUi.pending = 'play';
        micUi.pendingAt = Date.now();
        if (!C.WS.send({ t: 'mic_play' })) {
          micUi.pending = null;
          toast('控制通道未连接，无法播放录音', 'bad');
        }
        renderMic(Store.state.status && Store.state.status.audio);
      });
    }
    function clearMicPending() {
      if (!micUi.pending) return;
      micUi.pending = null;
      renderMic(Store.state.status && Store.state.status.audio);
    }
    Store.on('mic_reply', function (m) {
      micUi.pending = null;
      if (m && m.mic) applyMicSnapshot(m.mic);
      renderMic(Store.state.status && Store.state.status.audio);
    });
    Store.on('manual_error', clearMicPending);
    Store.on('ws_close', clearMicPending);
    var vol = $('spk-vol');
    vol.addEventListener('input', function () {
      state.spkPend = { v: Number(vol.value), t: Date.now() };
      T($('spk-vol-v'), vol.value + '%');
      vol.setAttribute('aria-valuetext', vol.value + '%');
      syncSpkFill(vol);
    });
    vol.addEventListener('change', function () {
      if (!requireAuth('调节音量')) return;
      state.spkPend = { v: Number(vol.value), t: Date.now(), sent: true };
      C.WS.send({ t: 'speaker_volume', volume: Number(vol.value) });
    });
    Store.on('sensor_reply', function (m) {
      // 音量命令的回执带板端回读真值（amixer 会取整到原始刻度），
      // 到手立刻定值，不等 5 s 快照；只认最近一次已发送的调整，
      // 拖动中途（sent 已被 input 刷掉）的旧回执不抢。
      // 失败回执 volume 为 null，也要清 pending 让状态帧恢复板端真值
      if (!m) return;
      if (!m.ok) {
        if (state.spkPend && state.spkPend.sent) state.spkPend = null;
        return;
      }
      if (typeof m.volume !== 'number') return;
      if (!state.spkPend || !state.spkPend.sent) return;
      state.spkPend = { v: m.volume, t: Date.now() };
      vol.value = m.volume;
      vol.setAttribute('aria-valuetext', m.volume + '%');
      T($('spk-vol-v'), m.volume + '%');
      syncSpkFill(vol);
    });
    $('btn-nav-home').addEventListener('click', function () {
      if (!requireAuth('回场')) return;
      if (isManualLocked()) {
        toast('当前已锁停，请先点击「恢复」解锁后再回场', 'bad');
        return;
      }
      if (!C.MapView.ready()) {
        toast('未加载地图，检测红外信号尝试直接回充…');
      }
      if (!C.WS.send({ t: 'nav_goal', x: 0, y: 0, th: 0 })) {
        toast('控制通道未连接，无法回场', 'bad');
      }
    });
    $('btn-nav-cancel').addEventListener('click', function () {
      if (!requireAuth('取消导航')) return;
      C.WS.send({ t: 'nav_cancel' });
    });
    $('btn-patrol-save').addEventListener('click', function () {
      if (!requireAuth('保存路线')) return;
      if (!ui.draft.length) { toast('请先用「录入航点」点选航点', 'bad'); return; }
      C.WS.send({ t: 'patrol_save', points: ui.draft.slice() });
    });
    $('btn-patrol-start').addEventListener('click', function () {
      if (!requireAuth('开始巡航')) return;
      // 巡航一旦启动车会自己动：走二次确认（第一次点击只切确认态）
      ui_confirm($('btn-patrol-start'), '再点确认发车', function () {
        C.WS.send({ t: 'patrol_start' });
      });
    });
    $('btn-motion-stop').addEventListener('click', function () {
      // Allow global stop even without login as an emergency safety fallback.
      // 安全兜底：未登录状态下仍可直接触发全局停止。
      ui_confirm($('btn-motion-stop'), '再点确认全局停止', function () {
        if (!C.WS.send({ t: 'motion_stop' })) {
          toast('控制通道未连接，无法发送全局停止指令', 'bad');
        }
      });
    });
    $('btn-motion-rearm').addEventListener('click', function () {
      if (!requireAuth('恢复')) return;
      C.WS.send({ t: 'motion_rearm' });
    });

    Store.on('patrol_reply', function (m) {
      var ok = !!m.ok;
      var msg = m.message || (ok ? '已执行' : '失败');
      T($('patrol-msg'), msg);
      $('patrol-msg').style.color = ok ? '' : 'var(--bad)';
      toast(msg, ok ? 'ok' : 'bad');
      if (ok && Array.isArray(m.route) && m.route.length && ui.draft.length) {
        ui.draft.length = 0;           // 已保存：交由服务端路线展示
        Store.mark(F.ROUTE);
      }
    });
    Store.on('nav_reply', function (m) {
      if (Store.state.status && m && typeof m === 'object') {
        Store.state.status.nav = m;
        Store.mark(F.CTRL | F.ROUTE);
      }
      if (m.error) { toast('导航：' + m.error, 'bad'); return; }
      var st = m.state || '';
      if (st === 'sending') {
        var isHome = m.goal && Math.abs(m.goal.x) < 0.01 && Math.abs(m.goal.y) < 0.01;
        toast(isHome ? '已下发回场导航（0, 0）' : '导航目标已下发', 'ok');
      } else if (st === 'active' || st === 'succeeded') {
        toast('导航：' + navStateText(st), 'ok');
      } else if (st === 'idle') {
        toast(m.result === 'canceled' ? '已取消导航并清除目标' : '已清除导航目标', 'ok');
      }
    });
  }

  A.NavMap = {
    bind: bindMap,
    watchMap: watchMap,
    setMapMode: setMapMode,
  };
})();
