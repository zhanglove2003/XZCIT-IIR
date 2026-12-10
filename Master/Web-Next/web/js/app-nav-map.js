/* =====================================================================
 * app-nav-map.js — 导航/地图域：地图模式、选点导航/航点、巡航、重定位、
 *                    传感器重启（控制页绑定）
 * Nav/map domain: map modes, click-to-goal/waypoints, patrol, relocalize,
 *                 sensor restart (control-page bindings).
 * 零构建原生 IIFE：注册到 window.C50C.App.NavMap，由 app.js 启动时 bind()。
 * ===================================================================== */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};
  var Store = C.Store;
  var F = Store.FLAGS;
  var ui = Store.state.ui;
  var mapStaleWas = null;
  var mapAgeShown = -1;

  var { $, T, setB, toast, ui_confirm } = C.Ui;
  /* Cross-domain calls are resolved when handled. */
  function isManualLocked() { return A.Teleop.isManualLocked(); }

  var NAV_TEXT = { idle: '待命', active: '导航中', succeeded: '已到达', failed: '失败', canceling: '取消中', canceled: '已取消' };
  function navStateText(s) { return NAV_TEXT[s] || s || '—'; }

  function renderNavigation() {
    var st = Store.state.status;
    if (!st) return;
    var nav = st.nav || {};
    setB($('nav-state'), navStateText(nav.state),
      nav.state === 'succeeded' ? true : nav.state === 'failed' ? false
        : nav.state === 'active' ? 'warn' : null);
    T($('nav-goal'), nav.goal
      ? nav.goal.x.toFixed(2) + ', ' + nav.goal.y.toFixed(2)
      : '—');
  }

  function renderRoute() {
    T($('wp-count'), String(ui.draft.length));
    var html = '';
    for (var i = 0; i < ui.draft.length; i++) {
      html += '<li><span>#' + (i + 1) + '</span><span>' + ui.draft[i].x.toFixed(2) + ', ' + ui.draft[i].y.toFixed(2) + '</span></li>';
    }
    var list = $('wp-list');
    if (list._lastHtml !== html) { list._lastHtml = html; list.innerHTML = html; }
  }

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
    if (stale !== mapStaleWas) {
      mapStaleWas = stale;
      el.hidden = !stale;
      if (!stale) mapAgeShown = -1;
    }
    if (!stale) return;
    var sec = Math.round(age);
    if (sec === mapAgeShown) return;
    mapAgeShown = sec;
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
      return Store.fetchWithAdminToken(path, { method: method }).then(function (response) {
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
      if (!C.Auth.require('地图录入')) return;
      record.disabled = true;
      mappingRequest('POST', recording ? '/api/mapping/stop' : '/api/mapping/start')
        .then(function (body) {
          recordState(body.state);
          toast(body.map ? '地图已保存：' + body.map : '地图录入已开始', 'ok');
        }).catch(function (error) { toast(error.message, 'bad'); })
        .finally(function () { record.disabled = false; });
    });
    $('m-nav').addEventListener('click', function () {
      if (!C.Auth.require('导航选点')) return;
      if (!mapReadyOrExplain()) return;
      setMapMode(ui.mapMode === 'nav' ? 'pan' : 'nav');
    });
    $('m-way').addEventListener('click', function () {
      if (!C.Auth.require('录入航点')) return;
      if (!mapReadyOrExplain()) return;
      setMapMode(ui.mapMode === 'way' ? 'pan' : 'way');
    });
    $('m-clear').addEventListener('click', function () {
      if (!C.Auth.require('清空航点')) return;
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
      if (!C.Auth.require('录入航点')) return;
      ui.draft.push({ x: Math.round(p.x * 1000) / 1000, y: Math.round(p.y * 1000) / 1000 });
      Store.mark(F.ROUTE);
    });

    Store.on('nav_click', function (p) {
      if (!C.Auth.require('导航')) return;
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
      if (!C.Auth.require('重定位')) return;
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
      if (!C.Auth.require('重启超声波')) return;
      C.WS.send({ t: 'ultrasonic_rearm' });
    });
    // 传感器重启：服务端白名单映射 systemd --user 单元（相机/雷达同属
    // opi-robot 进程组，底盘独立单元）；回执走 sensor_status → toast
    [['btn-sn-cam', 'camera', '重启相机'], ['btn-sn-lidar', 'lidar', '重启雷达'],
     ['btn-sn-chassis', 'chassis', '重启底盘']].forEach(function (p) {
      $(p[0]).addEventListener('click', function () {
        if (!C.Auth.require(p[2])) return;
        if (C.WS.send({ t: 'sensor_restart', sensor: p[1] })) {
          toast(p[2] + '指令已下发，恢复需十几秒', 'ok');
        }
      });
    });
    $('btn-nav-home').addEventListener('click', function () {
      if (!C.Auth.require('回场')) return;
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
      if (!C.Auth.require('取消导航')) return;
      C.WS.send({ t: 'nav_cancel' });
    });
    $('btn-patrol-save').addEventListener('click', function () {
      if (!C.Auth.require('保存路线')) return;
      if (!ui.draft.length) { toast('请先用「录入航点」点选航点', 'bad'); return; }
      C.WS.send({ t: 'patrol_save', points: ui.draft.slice() });
    });
    $('btn-patrol-start').addEventListener('click', function () {
      if (!C.Auth.require('开始巡航')) return;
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
      if (!C.Auth.require('恢复')) return;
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
    renderNavigation: renderNavigation,
    renderRoute: renderRoute,
    watchMap: watchMap,
    setMapMode: setMapMode,
  };
})();
