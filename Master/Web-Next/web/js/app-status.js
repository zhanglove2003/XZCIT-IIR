/* =====================================================================
 * app-status.js — 系统状态域：日志页、相机帧、概览/连接/控制/位姿/路线渲染
 * Status domain: logs page, camera frames, overview/conn/ctrl/pose/route renderers.
 * 零构建原生 IIFE：注册到 window.C50C.App.Status，由 app.js 启动时注册脏位渲染。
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
  function num(v, d, u) { return A.util.num(v, d, u); }
  function esc(s) { return A.util.esc(s); }
  function led(el, st) { return A.util.led(el, st); }
  function setB(el, t, q) { return A.util.setB(el, t, q); }
  function midEllide(el, t) { return A.util.midEllide(el, t); }
  function toast(m, k) { return A.util.toast(m, k); }
  function onUnauthorized(m) { return A.util.onUnauthorized(m); }
  /* cross-domain forwarders. */
  function setGear(v) { return A.Teleop.setGear(v); }
  function syncPadHint() { return A.Teleop.syncPadHint(); }
  function applyMicSnapshot(m) { return A.Audio.applyMicSnapshot(m); }
  function renderMic(a) { return A.Audio.renderMic(a); }
  function syncSpkFill(e) { return A.Audio.syncSpkFill(e); }

  /* ================= 日志页 ================= */

  // 筛选状态：时间 / 类型 / 方向 / 关键字。服务端环形缓冲 ≤50 条（<500），
  // 全部在前端即时过滤渲染——无分页、无加载动画。
  var logFilter = state.logFilter = state.logFilter || { time: 'all', type: '', dir: '', q: '' };
  // 日志抓取：失败不再静默吞掉——页顶挂一行错误 + 「重试」，成功自动撤掉。
  // 失败时不覆盖上一次的数据，避免界面闪空。
  function fetchLogs() {
    if (!ui.authed) return;
    var token = Store.getToken();
    if (!token) return;
    var btn = $('btn-log-refresh');
    if (btn) { btn.disabled = true; T(btn, '刷新中…'); }
    function done() {
      if (btn) { btn.disabled = false; T(btn, '刷新'); }
    }
    fetch('/api/wslog', {
      headers: { 'Authorization': 'Bearer ' + token },
    })
      .then(function (r) {
        if (r.status === 401) onUnauthorized('日志接口未登录或令牌已失效');
        if (!r.ok) throw new Error('HTTP ' + r.status);
        return r.json();
      })
      .then(function (d) {
        state.logErr = '';
        Store.applyLogs(d);
        renderLogErr();
      })
      .catch(function (e) {
        state.logErr = '控制帧读取失败（' + (e && e.message ? e.message : '网络不可达') + '）';
        renderLogErr();
      })
      .then(done, done);
  }

  function renderLogErr() {
    var box = $('log-err');
    if (!box) return;
    if (!state.logErr) { box.hidden = true; box.innerHTML = ''; return; }
    box.hidden = false;
    box.innerHTML = '<div class="err-row"><span></span><button class="btn ghost" type="button">重试</button></div>';
    box.firstChild.firstChild.textContent = state.logErr;
    box.querySelector('button').addEventListener('click', fetchLogs);
  }

  function hhmmss(unixSec) {
    var d = new Date(unixSec * 1000);
    var p = function (n) { return (n < 10 ? '0' : '') + n; };
    return p(d.getHours()) + ':' + p(d.getMinutes()) + ':' + p(d.getSeconds());
  }

  function logTypeName(it) {
    return (it.detail && it.detail.t) || '(其他)';
  }

  function logMinT() {
    if (logFilter.time === 'today') {
      var d = new Date(); d.setHours(0, 0, 0, 0);
      return d.getTime() / 1000;
    }
    var now = Date.now() / 1000;
    if (logFilter.time === '7d') return now - 7 * 86400;
    if (logFilter.time === '30d') return now - 30 * 86400;
    return 0;
  }

  function syncLogTypes(items) {
    var sel = $('log-type');
    var seen = {};
    for (var i = items.length - 1; i >= 0; i--) seen[logTypeName(items[i])] = true;
    var names = Object.keys(seen).sort();
    var html = '<option value="">全部类型</option>';
    for (i = 0; i < names.length; i++) html += '<option value="' + esc(names[i]) + '">' + esc(names[i]) + '</option>';
    if (sel._lastHtml !== html) {
      sel._lastHtml = html;
      sel.innerHTML = html;
      if (names.indexOf(logFilter.type) < 0) { sel.value = ''; logFilter.type = ''; }
      else sel.value = logFilter.type;
    }
  }

  function renderLogs() {
    var data = Store.state.logs;
    syncLogTypes(data.items);
    var minT = logMinT();
    var q = logFilter.q;
    var shown = 0;
    var html = '';
    for (var i = data.items.length - 1; i >= 0; i--) {
      var it = data.items[i];
      if (minT && it.t < minT) continue;
      if (logFilter.dir && it.kind !== logFilter.dir) continue;
      if (logFilter.type && logTypeName(it) !== logFilter.type) continue;
      if (q && JSON.stringify(it.detail).toLowerCase().indexOf(q) < 0) continue;
      shown++;
      html += '<li><span class="log-t">' + hhmmss(it.t) + '</span>' +
        '<span class="log-kind ' + (it.kind === 'tx' ? 'tx' : 'rx') + '">' + it.kind + '</span>' +
        '<span class="log-detail">' + esc(JSON.stringify(it.detail)) + '</span></li>';
    }
    T($('log-count'), shown + '/' + data.items.length);
    T($('log-age'), data.lastFrameAge == null ? '无帧' : '最后帧 ' + data.lastFrameAge + 's 前');
    var list = $('log-list');
    // 有帧但筛掉光了 ≠ 没有帧：前者提示改条件，后者提示桥没在跑
    if (!shown) {
      html = '<li class="empty-state">' +
        (data.items.length ? '没有符合条件的记录' : '还没有控制帧，检查垫片服务 c50c-web-bridge') +
        '</li>';
    }
    if (list._lastHtml !== html) { list._lastHtml = html; list.innerHTML = html; }
  }

  function bindLogs() {
    $('btn-log-refresh').addEventListener('click', fetchLogs);
    $('log-auto').addEventListener('change', function (e) { ui.autoLog = e.target.checked; });
    document.querySelectorAll('[data-logt]').forEach(function (btn) {
      btn.addEventListener('click', function () {
        document.querySelectorAll('[data-logt]').forEach(function (b) {
          b.classList.toggle('active', b === btn);
        });
        logFilter.time = btn.getAttribute('data-logt');
        renderLogs();
      });
    });
    $('log-type').addEventListener('change', function (e) {
      logFilter.type = e.target.value; renderLogs();
    });
    $('log-search').addEventListener('input', function (e) {
      logFilter.q = e.target.value.trim().toLowerCase(); renderLogs();
    });
    // 更多筛选 popover：外点 / Esc 关闭，关闭后焦点回填触发按钮
    // （键盘用户不能“打开后焦点掉进虚空”）
    function closeMore() {
      var pop = $('log-more-pop');
      if (pop.hidden) return;
      pop.hidden = true;
      $('btn-log-more').setAttribute('aria-expanded', 'false');
    }
    $('btn-log-more').addEventListener('click', function (e) {
      e.stopPropagation();
      var pop = $('log-more-pop');
      var opening = pop.hidden;
      pop.hidden = !opening;
      $('btn-log-more').setAttribute('aria-expanded', String(opening));
      // 打开后把焦点送进 popover（第一个单选项），Esc 才有“回到按钮”的落点
      if (opening) {
        var first = pop.querySelector('input[name="log-dir"]');
        if (first) first.focus();
      } else {
        $('btn-log-more').focus();
      }
    });
    document.addEventListener('click', function (e) {
      var pop = $('log-more-pop');
      if (!pop.hidden && !pop.contains(e.target) && e.target !== $('btn-log-more')) closeMore();
    });
    document.addEventListener('keydown', function (e) {
      if (e.key !== 'Escape') return;
      if ($('log-more-pop').hidden) return;
      e.stopPropagation();
      closeMore();
      $('btn-log-more').focus();
    });
    document.querySelectorAll('input[name="log-dir"]').forEach(function (r) {
      r.addEventListener('change', function (e) {
        logFilter.dir = e.target.value; renderLogs();
      });
    });
    setInterval(function () {
      if (ui.authed && ui.page === 'control' && ui.ctlTab === 'logs' && ui.autoLog && !document.hidden) fetchLogs();
    }, 2000);
  }

  /* ================= 相机 ================= */

  function onImgFrame() {
    var img = Store.state.img;
    if (!img || !img.d) return;
    state.camImg.src = 'data:' + (img.mime || 'image/png') + ';base64,' + img.d;
  }

  function camFrame() {
    if (!state.camDirty || ui.page !== 'control') return;
    state.camDirty = false;
    var cv = $('cam');
    var cx = cv.getContext('2d');
    var deg = ((Number(state.camRotationDeg) || 0) % 360 + 360) % 360;
    var swap = (deg === 90 || deg === 270);
    var tw = swap ? 480 : 640;
    var th = swap ? 640 : 480;
    if (cv.width !== tw || cv.height !== th) {
      cv.width = tw;
      cv.height = th;
    }
    if (deg === 0) {
      cx.drawImage(state.camImg, 0, 0, tw, th);
    } else {
      cx.save();
      cx.clearRect(0, 0, tw, th);
      cx.translate(tw / 2, th / 2);
      cx.rotate(deg * Math.PI / 180);
      var dw = swap ? th : tw;
      var dh = swap ? tw : th;
      cx.drawImage(state.camImg, -dw / 2, -dh / 2, dw, dh);
      cx.restore();
    }
    // 辅助线（九宫格 + 十字细线）叠在视频上，默认关；只在开启时画
    if (ui.guide) {
      cx.strokeStyle = 'rgba(231,233,239,0.5)';
      cx.lineWidth = 1;
      for (var i = 1; i < 3; i++) {
        var x = cv.width * i / 3, y = cv.height * i / 3;
        cx.beginPath(); cx.moveTo(x, 0); cx.lineTo(x, cv.height); cx.stroke();
        cx.beginPath(); cx.moveTo(0, y); cx.lineTo(cv.width, y); cx.stroke();
      }
      // 中心十字：比网格线淡一档，不抢视觉
      cx.strokeStyle = 'rgba(231,233,239,0.35)';
      cx.beginPath(); cx.moveTo(cv.width / 2, 0); cx.lineTo(cv.width / 2, cv.height); cx.stroke();
      cx.beginPath(); cx.moveTo(0, cv.height / 2); cx.lineTo(cv.width, cv.height / 2); cx.stroke();
    }
  }

  /* ================= DOM 渲染器（rAF 里按脏位批量执行） ================= */

  var NAV_TEXT = { idle: '待命', active: '导航中', succeeded: '已到达', failed: '失败', canceling: '取消中', canceled: '已取消' };
  function navStateText(s) { return NAV_TEXT[s] || s || '—'; }

  var PATROL_TEXT = { idle: '空闲', running: '巡逻中', paused: '暂停', stopped: '已停止', error: '异常' };

  /* 设备节点全中文：键名→中文标签（概览卡与判读条共用），状态值→在线/离线 */
  var NODE_CN = {
    camera_node: '相机', lidar_node: '激光雷达', c50c_uart3_node: 'ROS 通讯',
    chassis_status_node: '底盘', web_bridge: 'Web 服务'
  };
  var NODE_STATE_TEXT = { online: '在线', offline: '离线' };

  /* 许可/会话状态全中文（服务端枚举 → 操作用语） */
  var LIC_TEXT = {
    ok: '正常', up: '握手中', idle: '待连接', down: '断开',
    session_mismatch: '会话被占用', license_lost: '许可丢失',
    lock_stop: '锁停', unlicensed: '未许可', session_dead: '会话失效',
    license_expired: '许可过期', licensed: '已许可'
  };
  function licText(s) { return LIC_TEXT[s] || s || '—'; }

  /* 巡逻停止/锁停原因（patrol.py::LOCK_REASON_TEXT 的移植；未知原因原样显示） */
  var STOP_CAUSE_TEXT = {
    global_stop: '用户全局停车',
    no_safe_path: '规划连续 3 秒无安全路径',
    nav_failed: '导航失败',
    nav_rejected: '导航目标被拒绝',
    dispatch_failed: '目标发送失败',
    goal_timeout: '目标迟迟未被接受',
    web_disconnected: '网页断线',
    license_lost: '网页许可中断',
    manual_takeover: '手动接管',
    map_changed: '地图已更换，请重新保存路线',
    /* 锁停原因可携带许可侧枚举（patrol.py:821 session_dead），许可表里已有译名 */
    session_dead: '会话失效',
  };
  function causeText(s) { return STOP_CAUSE_TEXT[s] || s; }

  /* 安全门拒绝原因（fusion_node / drive_safety）：弹窗一目了然指向真实来源 */
  var GATE_REASON_TEXT = {
    raw_frames_stalled: '雷达帧中断',
    evidence_stale: '雷达数据过期',
    lidar_connecting: '雷达重连中',
    front_no_points: '前方雷达无回波',
    ultrasonic_latched: '超声波触发锁存',
    obstacle_too_close: '障碍物过近',
  };
  function gateReasonText(s) { return GATE_REASON_TEXT[s] || s; }

  /** 概览卡片首帧前的占位：值位换成微光条，别让一屏「—」看着像坏了。
   * 一旦 status 到达就整卡还原成正常内容（次数由 _skelDone 保证只做一次）。 */
  function overviewSkeleton() {
    document.querySelectorAll('.page[data-page="overview"] .card .kv b').forEach(function (b) {
      if (b._skel) return;
      b._skel = 1;
      b._skelText = b.textContent;
      b.innerHTML = '<span class="skeleton"></span>';
    });
  }

  function renderOverview() {
    var st = Store.state.status;
    if (!st) return;
    // 首帧到达：把骨架占位撤掉（值由下面的 T() 覆盖）
    if (document.querySelector('.page[data-page="overview"] .skeleton')) {
      document.querySelectorAll('.page[data-page="overview"] .kv b').forEach(function (b) {
        if (!b._skel) return;
        b._skel = 0;
        if (b.firstChild && b.firstChild.classList && b.firstChild.classList.contains('skeleton')) {
          b.textContent = b._skelText || '—';
        }
      });
    }

    // 底盘
    var ch = st.chassis || {};
    T($('ov-ch-state'), ch.state === 'fresh' ? '在线' : ch.state === 'stale' ? '超时' : '未知');
    T($('ov-ch-vx'), num(ch.vx_m_s, 1, ' m/s'));
    T($('ov-ch-mileage'), num(ch.mileage_m, 1, ' m'));

    // Display both real-time pack voltage and calibrated SOC percentage (e.g. "24.0 V · 100%").
    // 同时展示实时电池电压与标定电量百分比（如“24.0 V · 100%”）。
    var bat = st.battery || {};
    var batVText = typeof bat.voltage_v === 'number' ? bat.voltage_v.toFixed(1) + ' V' : '';
    var batPctText = typeof bat.percent === 'number' ? bat.percent + '%' : '';
    var batNumText = (batVText && batPctText) ? (batVText + ' · ' + batPctText) : (batPctText || batVText || '—');
    T($('ov-bat-num'), batNumText);
    T($('ov-bat-text'), bat.text || '无数据');
    var bar = $('ov-bat-pct');
    if (typeof bat.percent === 'number' && (bar._lastPct !== bat.percent || bar._lastCharging !== bat.charging)) {
      bar._lastPct = bat.percent;
      bar._lastCharging = bat.charging;
      bar.style.width = bat.percent + '%';
      bar.style.background = bat.charging ? 'var(--accent)'
        : bat.percent < 25 ? 'var(--bad)'
        : bat.percent < 40 ? 'var(--warn)' : 'var(--ok)';
    }

    // 超声波读数不上概览（只作安全门）；设备节点卡只显其健康状态（见下）

    // 系统卡 2×2 圆形仪表：CPU/GPU/内存（环弧=占用，环内百分比）+ 温度
    // （环弧按 0-100℃ 线性、环内 0.1℃ 精度）；≥85% 或 ≥85℃ 整环变红。
    // 磁盘占用已从界面撤除（用户定版，sysinfo 仍采集）。
    var sys = st.sys;
    var SYS_CIRC = 188.4956;
    if (sys && typeof sys === 'object') {
      [['ov-sys-cpu', 'cpu'], ['ov-sys-gpu', 'gpu'],
       ['ov-sys-mem', 'mem']].forEach(function (p) {
        var v = sys[p[1]];
        var ok = typeof v === 'number';
        var b = $(p[0]);
        T(b, ok ? Math.round(v) + '%' : '—');
        var wrap = b.closest('.sys-donut');
        if (!wrap) return;
        var val = wrap.querySelector('.val');
        if (val && val._lastOff !== (ok ? v : null)) {
          val._lastOff = ok ? v : null;
          val.style.strokeDashoffset = (ok ? SYS_CIRC * (1 - Math.min(1, Math.max(0, v / 100))) : SYS_CIRC) + 'px';
        }
        setB(b, b.textContent, ok && v >= 85 ? 'warn' : null);
        wrap.classList.toggle('warn', ok && v >= 85);
      });
      // SoC 温度环（thermal_zone0，0.1℃ 精度；≥75℃ 环变黄、≥85℃ 整环红）
      var temp = sys.temp;
      var tOk = typeof temp === 'number';
      var tb = $('ov-sys-temp');
      T(tb, tOk ? temp.toFixed(1) + '°' : '—');
      var twrap = tb.closest('.sys-donut');
      if (twrap) {
        var tval = twrap.querySelector('.val');
        var frac = tOk ? Math.min(1, Math.max(0, temp / 100)) : 0;
        if (tval && tval._lastOff !== (tOk ? temp : null)) {
          tval._lastOff = tOk ? temp : null;
          tval.style.strokeDashoffset = (SYS_CIRC * (1 - frac)) + 'px';
        }
        twrap.classList.toggle('warn', tOk && temp >= 85);
        twrap.classList.toggle('hot', tOk && temp >= 75 && temp < 85);
      }
      setB(tb, tb.textContent, tOk && temp >= 85 ? false : tOk && temp >= 75 ? 'warn' : null);
    } else {
      ['ov-sys-cpu', 'ov-sys-gpu', 'ov-sys-mem', 'ov-sys-temp'].forEach(function (id) {
        var b = $(id);
        T(b, '—');
        var wrap = b.closest('.sys-donut');
        if (wrap) {
          var val = wrap.querySelector('.val');
          if (val) val.style.strokeDashoffset = SYS_CIRC + 'px';
          wrap.classList.remove('warn', 'hot');
        }
      });
    }

    // 任务（命令行已撤：与底盘卡速度重复）
    var task = st.task || {};
    T($('ov-task-text'), task.state === 'idle' ? '空闲' : (task.text || '—'));
    setB($('ov-task-ch'), task.channel ? '就绪' : '断开', !!task.channel);

    // 设备节点（全中文提示）。Web 服务是页面本身，不单独展示——挂了整个页面
    // 都不可能有数据；ovIssues 仍监控它，异常照报。
    var nodes = st.nodes || {};
    [['ov-n-cam', 'camera_node'], ['ov-n-lidar', 'lidar_node'],
     ['ov-n-chassis', 'chassis_status_node'], ['ov-n-uart3', 'c50c_uart3_node']].forEach(function (pair) {
      var v = nodes[pair[1]];
      setB($(pair[0]), NODE_STATE_TEXT[v] || '离线', v === 'online');
    });
    // 底盘无新鲜状态时，不能将缺失的测距判为传感器故障。
    var usd = st.drive_safety && st.drive_safety.ultrasonic;
    var usOffline = ch.state !== 'fresh';
    var usBad = !!usd && (usd.latched || !usd.ok);
    setB($('ov-n-us'), usOffline ? '离线' : !usd ? '—' : usd.latched ? '锁存' : usd.ok ? '正常' : '故障',
      usOffline ? false : !usd ? null : !usBad);

    // 主机/网络原始转储卡已撤（调试信息不上操作界面）

    // Refresh unavailable-pose reason banner when TF/chassis status transitions.
    // 当底层底盘或桥接状态变化且位姿不可用时，同步刷新位姿卡片提示文案。
    if (!Store.poseUsable()) renderPose();
    renderVerdict(st);
  }

  /* ---- 问题聚合判读：一眼看到"哪张卡有问题"，不逐卡扫。
   * 每条带 detail（点开判读条时显示的具体原因），数据全部来自 status ---- */
  function ovIssues(st) {
    var out = [];
    var ch = st.chassis || {};
    if (ch.state && ch.state !== 'fresh') {
      out.push({ ov: 'ch', text: '底盘' + (ch.state === 'stale' ? '数据超时' : '无数据'),
        detail: ch.state === 'stale'
          ? '底盘遥测 ' + (typeof ch.age === 'number' ? ch.age.toFixed(1) + 's ' : '') + '未更新（阈值 3s）'
          : '未收到底盘遥测帧' });
    }
    var bat = st.battery || {};
    if (bat.state === 'warn' || bat.state === 'bad') {
      out.push({ ov: 'bat', text: (bat.state === 'bad' ? '电池异常' : '低电量') +
        (typeof bat.percent === 'number' ? ' ' + bat.percent + '%' : ''),
        detail: bat.text || '' });
    }
    var usd = st.drive_safety && st.drive_safety.ultrasonic;
    if (ch.state !== 'fresh') {
      out.push({ ov: 'nodes', text: '超声波离线', detail: '底盘无新鲜遥测，无法获取超声波状态' });
    } else if (usd && (usd.latched || !usd.ok)) {
      // 超声波已并入设备节点卡，异常时高亮该卡
      out.push({ ov: 'nodes', text: usd.latched ? '超声波锁存' : '超声波故障',
        detail: usd.latched ? '近距障碍触发安全门闩，需「重启超声波」恢复'
                            : '超声波读数无效，安全门拒绝行驶' });
    }
    if ((st.task || {}).state === 'error') {
      out.push({ ov: 'task', text: '任务异常', detail: (st.task || {}).text || '巡航任务进入异常状态' });
    }
    // SoC 高温（≥75℃ 预警 / ≥85℃ 过热）：正常不报，异常才上判读条
    var temp = (st.sys || {}).temp;
    if (typeof temp === 'number' && temp >= 75) {
      out.push({ ov: 'sys', text: temp >= 85 ? '系统过热 ' + Math.round(temp) + '°C' : '系统高温 ' + Math.round(temp) + '°C',
        detail: 'SoC 温度 ' + temp.toFixed(1) + ' °C，检查散热与舱内通风' });
    }
    // 许可无独立卡片：只报文案，ov 留空（无对应卡可高亮）
    if (ui.lockSeen) {
      var patrol = st.patrol || {};
      var why = patrol.lock_reason || patrol.stop_reason || patrol.stop_cause;
      out.push({ text: '已锁停',
        detail: '锁停原因：' + (why ? causeText(why) : '未知') });
    }
    if (ui.lic && ui.lic.state && ui.lic.state !== 'ok' && ui.lic.state !== 'idle' && ui.lic.state !== 'up') {
      out.push({ text: '许可异常 ' + licText(ui.lic.state),
        detail: '许可' + licText(ui.lic.state) });
    }
    var nodes = st.nodes || {};
    var off = [];
    Object.keys(NODE_CN).forEach(function (k) {
      if (nodes[k] && nodes[k] !== 'online') off.push(NODE_CN[k]);
    });
    if (off.length) out.push({ ov: 'nodes', text: '节点离线 ' + off.join('/'),
      detail: '离线节点：' + off.join('、') });
    return out;
  }

  function renderVerdict(st) {
    var issues = ovIssues(st || {});
    var bad = issues.length > 0;
    var alarmed = {};
    issues.forEach(function (i) { if (i.ov) alarmed[i.ov] = true; });
    T($('ov-verdict-text'), bad ? issues.length + ' 项异常' : '一切正常');
    T($('ov-verdict-detail'), bad ? issues.map(function (i) { return i.text; }).join(' · ')
                                  : '遥测与节点全部在线');
    document.querySelectorAll('#page-overview .card').forEach(function (c) {
      var k = c.getAttribute('data-ov');
      c.classList.toggle('alarming', !!(k && alarmed[k]));
    });
    // 展开区：有异常才可点开（chevron + 可点）；异常清零强制收起。
    // 可展开时才是可聚焦按钮（role=button + tabindex=0），否则不进 Tab 序
    // 也不告诉读屏“可点”。
    var card = $('ov-verdict-list').closest('.verdict');
    card.classList.toggle('expandable', bad);
    if (bad) {
      card.setAttribute('role', 'button');
      card.setAttribute('tabindex', '0');
    } else {
      card.removeAttribute('role');
      card.removeAttribute('tabindex');
    }
    if (!bad) ui.verdictOpen = false;
    card.classList.toggle('expanded', bad && !!ui.verdictOpen);
    card.setAttribute('aria-expanded', String(bad && !!ui.verdictOpen));
    var sig = issues.map(function (i) { return i.text + '|' + i.detail; }).join(';');
    var list = $('ov-verdict-list');
    if (list._lastSig !== sig) {
      list._lastSig = sig;
      list.innerHTML = issues.map(function (i) {
        return '<div class="verdict-item"><b>' + i.text + '</b><span>' + i.detail + '</span></div>';
      }).join('');
    }
    list.hidden = !(bad && !!ui.verdictOpen);
  }

  function renderConn() {
    // 连接 LED：ping RTT 存在即认为 /ws 在线
    var lic = ui.lic;
    var online = ui.rtt != null;
    led($('led-conn'), online ? (lic.state === 'ok' ? 'on' : 'warn') : 'bad');
    var licLabel;
    if (lic.state === 'ok') licLabel = '许可 正常';
    else licLabel = '许可 ' + licText(lic.state);
    T($('chip-lic'), licLabel);
    // 许可不再占概览卡：状态在顶栏 chip，异常/锁停只走判读条文案与登录后的控制页提示
    // 网络卡：控制链路与延迟是客户端实测值；WiFi 行等实车 iw 采集器接入
    var netOn = ui.rtt != null;
    setB($('ov-net-conn'), netOn ? '在线' : '离线', netOn);
    T($('ov-net-rtt'), netOn ? ui.rtt + ' ms' : '—');
    var net = (Store.state.status || {}).network;
    var hasWifi = net && typeof net === 'object' && net.ssid;
    midEllide($('ov-net-wifi'), hasWifi ? net.ssid : '无数据');
    renderVerdict(Store.state.status);
  }

  function renderCtrl() {
    var st = Store.state.status;
    if (!st) return;

    // 安全门（状态行已撤）：仅在处于非驻车档/正在导航/正在巡逻/有实际运动意图时弹跳变提醒，
    // 静止驻车时不因雷达偶发抖动频繁弹窗刷屏。
    var ds = st.drive_safety || {};
    var gate = ds.allowed === true ? true : ds.allowed === false ? false : null;
    var motionActive = ui.gear !== 0
      || !!(st.nav && st.nav.state === 'active')
      || !!(st.patrol && st.patrol.status === 'running')
      || !!(ds.motion && ds.motion.active);
    if (gate !== ui.gateSeen) {
      if (ui.gateSeen !== undefined && motionActive) {
        if (gate === false) toast('控制被拒' + (ds.reason ? '：' + gateReasonText(ds.reason) : ''), 'bad');
        else if (gate === true) toast('控制已放行', 'ok');
      }
      ui.gateSeen = gate;
    }

    // Show live camera FPS in both read-only and authenticated modes.
    // 只读与已登录模式下均显示实时相机帧率。
    T($('cam-fps'), st.image_fps > 0 ? num(st.image_fps, 1, ' fps') : '');

    // 传感器设置卡（全部按「状态」行同格式：可重启的看健康/在线性，
    // 喇叭/矩阵麦克风按 status.audio 看设备在位性，无后台服务不提供重启；
    // 超声波不再显示米数，距离只在安全门内部生效）
    var usd = ds.ultrasonic;
    var usOffline = !st.chassis || st.chassis.state !== 'fresh';
    setB($('sn-us-st'), usOffline ? '离线' : !usd ? '—' : usd.latched ? '锁存' : usd.ok ? '正常' : '故障',
      usOffline ? false : !usd ? null : (usd.latched || !usd.ok) ? false : true);
    var usDist = (st.chassis && typeof st.chassis.ultrasonic_m === 'number')
      ? st.chassis.ultrasonic_m
      : (usd && typeof usd.distance_m === 'number' ? usd.distance_m : null);
    T($('sn-us-dist'), usOffline ? '—' : usDist !== null ? num(usDist, 2, ' m') : (!usd ? '—' : usd.ok ? '无回波' : '—'));
    [['sn-cam-st', 'camera_node'], ['sn-lidar-st', 'lidar_node'],
     ['sn-ch-st', 'chassis_status_node']].forEach(function (pair) {
      var v = (st.nodes || {})[pair[1]];
      setB($(pair[0]), NODE_STATE_TEXT[v] || '离线', v === 'online');
    });
    var audio = st.audio;
    var spkOn = !!(audio && typeof audio === 'object' && audio.speaker);
    if (audio && typeof audio === 'object') {
      setB($('sn-spk-st'), audio.speaker ? '在线' : '未检测到', !!audio.speaker);
      setB($('sn-mic-st'), audio.mic_usb ? '在线' : '未检测到', !!audio.mic_usb);
    } else {
      setB($('sn-spk-st'), '无数据', null);
      setB($('sn-mic-st'), '无数据', null);
    }
    // 喇叭音量：没检测到喇叭就置灰，避免对着空设备调音量自我安慰；
    // 用户正在拖动的这半秒不回写，防止状态帧把滑块弹回去。
    // audio.volume 是板端 5 s 一轮的快照，刚调完音量时还是旧值——
    // spkPend 未清（回执定值 / 状态帧追上 / 8 s 超时）前整块不回写，
    // 否则数字会被旧值压住「等一会儿才变」。
    var spkVol = $('spk-vol');
    var spkBtn = $('btn-spk-test');
    if (spkVol) {
      spkVol.disabled = !spkOn;
      if (spkBtn) spkBtn.disabled = !spkOn;
      var volVal = audio && typeof audio === 'object' ? audio.volume : null;
      if (typeof volVal === 'number') {
        if (state.spkPend && (volVal === state.spkPend.v || Date.now() - state.spkPend.t > 8000)) state.spkPend = null;
        if (!state.spkPend) {
          if (document.activeElement !== spkVol) spkVol.value = volVal;
          spkVol.setAttribute('aria-valuetext', volVal + '%');
          syncSpkFill(spkVol);
          T($('spk-vol-v'), volVal + '%');
        }
      } else {
        state.spkPend = null;
        spkVol.setAttribute('aria-valuetext', '不可用');
        T($('spk-vol-v'), '—');
      }
    }
    if (audio && typeof audio === 'object' && audio.mic && typeof audio.mic === 'object') {
      applyMicSnapshot(audio.mic);
    }
    renderMic(audio);

    var nav = st.nav || {};
    T($('nav-state'), navStateText(nav.state));
    setB($('nav-state'), $('nav-state').textContent,
      nav.state === 'succeeded' ? true : nav.state === 'failed' ? false
        : nav.state === 'active' ? 'warn' : null);
    T($('nav-goal'), nav.goal
      ? nav.goal.x.toFixed(2) + ', ' + nav.goal.y.toFixed(2)
      : '—');

    var patrol = st.patrol || {};
    if (patrol.locked && ui.gear !== 0) setGear(0);
    syncPadHint();
    var pState = patrol.locked ? '已锁停' : (PATROL_TEXT[patrol.status] || patrol.status || '未启动');
    T($('patrol-state'), pState);
    setB($('patrol-state'), pState, patrol.locked ? false : patrol.status === 'running' ? 'warn' : null);

    // 异常详情：当前航点 i/n、停止原因、锁停原因（字段缺失显示「—」）
    var n = typeof patrol.waypoints === 'number' ? patrol.waypoints
      : Array.isArray(patrol.route) ? patrol.route.length : null;
    var i = typeof patrol.index === 'number' ? patrol.index : null;
    T($('patrol-wp'), i != null && n ? (i + 1) + ' / ' + n : '—');
    var stopReason = patrol.stop_reason || patrol.stop_cause;
    T($('patrol-stop'), stopReason ? causeText(stopReason) : '—');
    var lockReason = patrol.lock_reason;
    T($('patrol-lock'), lockReason ? causeText(lockReason) : '—');
  }

  function renderPose() {
    // 过期位姿当没有：垫片 TF 断流后不再发帧，卡片留旧值会让人以为车没动
    var usable = Store.poseUsable();
    var pose = usable ? Store.state.pose : null;
    T($('mp-x'), pose ? num(pose.x, 1, ' m') : '—');
    T($('mp-y'), pose ? num(pose.y, 1, ' m') : '—');
    T($('mp-th'), pose && typeof pose.th === 'number'
      ? (pose.th * 180 / Math.PI).toFixed(1) + '°' : '—');
    var note = $('mp-note');
    if (note) {
      note.hidden = usable;
      if (!usable) {
        // Distinguish base TF disconnect (chassis/bridge offline) from awaiting AMCL convergence.
        // 区分底层 TF 断开（底盘或定位桥接未在线）与等待 AMCL 重定位收敛。
        var st = Store.state.status || {};
        var chassisFresh = st.chassis && st.chassis.state === 'fresh';
        var bridgeOnline = st.nodes && st.nodes.web_bridge === 'online';
        var hasMap = !!Store.state.map;
        var reasonText = (!bridgeOnline || !chassisFresh)
          ? '底层 TF 断开：底盘或桥接未在线（请检查底盘与定位服务）'
          : (hasMap
            ? '等待重定位：AMCL 尚未收敛，可点击下方「重定位」或等待初始化'
            : '位姿不可用：等待地图与 TF 数据');
        T(note, reasonText);
      }
    }
  }

  /** 位姿新鲜度不在脏位上（断流是「没有新帧」），每帧 rAF 比对一次状态，
   *  只在新鲜↔过期翻转时补一次卡片与画布重绘。 */
  function watchPose() {
    var now = Store.poseUsable();
    if (now === state.poseWasUsable) return;
    state.poseWasUsable = now;
    renderPose();
    C.MapView.invalidate();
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

  A.Status = {
    bind: bindLogs,
    fetchLogs: fetchLogs,
    renderOverview: renderOverview,
    renderCtrl: renderCtrl,
    renderConn: renderConn,
    renderPose: renderPose,
    renderRoute: renderRoute,
    renderLogs: renderLogs,
    onImgFrame: onImgFrame,
    camFrame: camFrame,
    watchPose: watchPose,
    overviewSkeleton: overviewSkeleton,
    navStateText: navStateText,
  };
})();
