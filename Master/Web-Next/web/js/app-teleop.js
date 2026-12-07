/* =====================================================================
 * app-teleop.js — 遥控与接管域：WASD/方向键、三档、急停、心跳、相机辅助线
 * Teleop domain: WASD/arrow keys, gears, e-stop, heartbeat, camera guides.
 * 零构建原生 IIFE：注册到 window.C50C.App.Teleop；并初始化共享 App.state。
 * ===================================================================== */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};
  var Store = C.Store;
  var ui = Store.state.ui;

  /* Shared mutable domain state (initialized once here; other domain files load after). */
  A.state = A.state || {
    spkPend: null,
    micUi: { phase: 'idle', recording: false, playing: false, has_recording: false, duration_s: null, elapsed_s: 0, pending: null, pendingAt: 0 },
    pressed: [],
    hbTimer: 0,
    camImg: (function () { var im = new Image(); im.onload = function () { A.state.camDirty = true; }; return im; })(),
    camDirty: false,
    camRotationDeg: (function () { try { return Number(localStorage.getItem('iir_cam_rot')) || 0; } catch (e) { return 0; } })(),
    mapStaleWas: null,
    mapAgeShown: -1,
    logFilter: { time: 'all', type: '', dir: '', q: '' },
    logErr: '',
    poseWasUsable: null,
    interaction: null,
  };
  var state = A.state;

  function $(id) { return A.util.$(id); }
  function T(el, text) { return A.util.T(el, text); }
  function toast(m, k) { return A.util.toast(m, k); }
  function requireAuth(a) { return A.util.requireAuth(a); }

  /* 手动控制：WASD + 方向键 = 同一批机械方向键（键码拆一套，方向共用） */
  var DIR_BTN = { fwd: null, left: null, right: null, rev: null };
  var DIR_NAME = { fwd: 'forward', left: 'right', right: 'left', rev: 'backward' };
  var KEYBIND = { KeyW: 'fwd', KeyA: 'left', KeyD: 'right', KeyS: 'rev',
                  ArrowUp: 'fwd', ArrowDown: 'rev', ArrowLeft: 'left', ArrowRight: 'right',
                  w: 'fwd', W: 'fwd', a: 'left', A: 'left', d: 'right', D: 'right', s: 'rev', S: 'rev' };

  function isManualLocked() {
    var st = Store.state.status;
    if (st && st.patrol && typeof st.patrol.locked === 'boolean') return st.patrol.locked;
    return !!ui.lockSeen;
  }

  function syncPadHint() {
    var el = $('pad-hint');
    if (!el) return;
    if (!ui.authed) {
      T(el, '当前为只读模式：请先登录以启用遥控（停止 / 全局停止可直接触发）');
    } else if (isManualLocked()) {
      T(el, '已锁停：请先点击「恢复」，再挂挡操作');
    } else if (!(ui.gear > 0)) {
      T(el, '当前空档：请先挂入巡航档或运动档');
    } else {
      T(el, 'WASD / 方向键移动 · 空格急停');
    }
  }

  function setGear(v) {
    ui.gear = v;
    var gears = document.querySelectorAll('.gear');
    for (var i = 0; i < gears.length; i++) {
      var gv = parseFloat(gears[i].getAttribute('data-v'));
      gears[i].classList.toggle('active', Math.abs(gv - v) < 1e-9);
    }
    if (!(v > 0)) releaseAll();
    else if (state.pressed.length) syncManual();
    syncPadHint();
  }

  function press(id) {
    if (!ui.authed) {
      requireAuth('手动控制');
      return;
    }
    if (DIR_BTN[id].disabled || state.pressed.indexOf(id) >= 0) return;
    if (isManualLocked()) {
      toast('请先点击「恢复」解除锁停', 'bad');
      return;
    }
    if (!(ui.gear > 0)) {
      toast('当前为空档，请先挂入巡航档或运动档', 'bad');
      return;
    }
    state.pressed.push(id);
    DIR_BTN[id].classList.add('pressed');
    syncManual();
  }

  function release(id) {
    var i = state.pressed.indexOf(id);
    if (i < 0) return;
    state.pressed.splice(i, 1);
    DIR_BTN[id].classList.remove('pressed');
    syncManual();
  }

  function releaseAll() {
    while (state.pressed.length) release(state.pressed[state.pressed.length - 1]);
  }

  /** Trigger emergency stop unconditionally even when unauthenticated (safety fallback).
   *  立即急停：安全兜底设计，未登录状态下仍可直接触发生效。 */
  function estop() {
    releaseAll();
    if (ui.gear !== 0) setGear(0);
    if (!C.WS.send({ t: 'motion_stop' })) {
      toast('控制通道未连接，无法发送停止指令', 'bad');
    }
  }

  /** 按键集合变化 → manual_start / 心跳 / stop（蓝图 §4.3(1) 手动协议） */
  function syncManual() {
    if (!ui.authed) return;
    if (!state.pressed.length) {
      if (state.hbTimer) { clearInterval(state.hbTimer); state.hbTimer = 0; }
      C.WS.send({ t: 'manual_stop' });
      return;
    }
    var dir = DIR_NAME[state.pressed[state.pressed.length - 1]];
    // 持续模式即唯一驱动方式（定时/巡航 UI 已裁撤）；hold 不得携带 duration（带值即被拒）
    C.WS.send({ t: 'manual_start', id: 1, speed: ui.gear, mode: 'hold', direction: dir });
    if (!state.hbTimer) state.hbTimer = setInterval(function () { C.WS.send({ t: 'manual_heartbeat' }); }, 150);
  }

  function bindManual() {
    DIR_BTN.fwd = $('pad-fwd');
    DIR_BTN.left = $('pad-left');
    DIR_BTN.right = $('pad-right');
    DIR_BTN.rev = $('pad-rev');
    Object.keys(DIR_BTN).forEach(function (id) {
      var btn = DIR_BTN[id];
      btn.addEventListener('pointerdown', function (e) { e.preventDefault(); press(id); });
      btn.addEventListener('pointerup', function () { release(id); });
      btn.addEventListener('pointerleave', function () { release(id); });
      btn.addEventListener('pointercancel', function () { release(id); });
    });

    // 输入框/可编辑区里打字不触发方向键；Ctrl/Alt/Meta 修饰键一律不处理；
    // 只在控制页响应（对齐旧 console_page.html 的 `curPage !== 'control'` 门控：
    // authed 跨页持久，地图/概览页误按方向键不能让底盘动、空格也不能急停/弹噪音）
    function keyTargetIsEditable(e) {
      var t = e.target;
      if (!t || (t.closest && t.closest('[hidden]'))) return false;
      return t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.isContentEditable;
    }
    function keyHasModifier(e) {
      return e.ctrlKey || e.altKey || e.metaKey;
    }

    window.addEventListener('keydown', function (e) {
      if (keyHasModifier(e) || keyTargetIsEditable(e) || ui.page !== 'control') return;
      if (e.code === 'Space' || e.key === ' ') {
        e.preventDefault();            // 防滚页
        if (!e.repeat) estop();        // 等同 btn-estop（未登录走 requireAuth 提示）
        return;
      }
      var id = KEYBIND[e.code] || KEYBIND[e.key];
      if (!id || e.repeat) return;
      e.preventDefault();
      press(id);
    });
    window.addEventListener('keyup', function (e) {
      if (keyHasModifier(e) || keyTargetIsEditable(e) || ui.page !== 'control') return;
      var id = KEYBIND[e.code] || KEYBIND[e.key];
      if (id) release(id);
    });
    window.addEventListener('blur', releaseAll);

    // 页面隐藏时若在手动驾驶立刻停车（走现有 stop 路径）
    document.addEventListener('visibilitychange', function () {
      if (document.hidden) releaseAll();
    });

    $('btn-estop').addEventListener('click', estop);

    // 速度档（滑条已撤：三档预设即速度输入，避免双入口；锁停时禁止挂入非空档）
    var gears = document.querySelectorAll('.gear');
    for (var i = 0; i < gears.length; i++) {
      gears[i].addEventListener('click', function (e) {
        var v = parseFloat(e.currentTarget.getAttribute('data-v'));
        if (v > 0 && !requireAuth('切换档位')) return;
        if (v > 0 && isManualLocked()) {
          toast('请先点击「恢复」解除锁停，再挂挡', 'bad');
          return;
        }
        setGear(v);
      });
    }
    syncPadHint();

    // 定时/巡航控件已裁撤：手动驾驶 = 方向键 + 三档 + 急停

    $('btn-snap').addEventListener('click', function () {
      var cv = $('cam');
      if (!state.camImg.src || !state.camImg.complete || !state.camImg.naturalWidth) { toast('暂无相机帧', 'bad'); return; }
      cv.toBlob(function (blob) {
        if (!blob) { toast('截图失败', 'bad'); return; }
        var a = document.createElement('a');
        a.href = URL.createObjectURL(blob);
        a.download = 'c50c-' + Date.now() + '.png';
        a.click();
        setTimeout(function () { URL.revokeObjectURL(a.href); }, 1000);
      }, 'image/png');
    });
  }

  A.Teleop = {
    bind: bindManual,
    estop: estop,
    releaseAll: releaseAll,
    setGear: setGear,
    syncPadHint: syncPadHint,
    isManualLocked: isManualLocked,
    syncManual: syncManual,
    press: press,
    release: release,
  };
})();