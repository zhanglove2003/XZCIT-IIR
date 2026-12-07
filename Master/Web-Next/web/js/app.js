/* =====================================================================
 * C50C app.js — 入口/shell：通用工具、哈希路由、主题切换、统一鉴权、启动编排
 * Entry/shell: shared util, hash routing, theme, unified auth, boot orchestration.
 * 蓝图 §5：
 *  - 4 页路由 #/overview #/control #/map #/logs（扁平一级导航）；
 *  - 非活跃页 content-visibility:hidden + inert（layout.css + 此处切换）；
 *  - 主题切换只改 meta[name=color-scheme]，startViewTransition 包裹；
 *  - DOM 文本更新全部经 Scheduler.task(脏位) 在唯一 rAF 里执行，
 *    先比对 el._lastText 再写 textContent（§5.2.4）。
 *
 * 功能域经 window.C50C.App 命名空间装配（零构建原生 IIFE，单向状态流
 * store.js → scheduler.js(rAF) → app-status.js）：
 *   C50C.App.Teleop  = app-teleop.js  （遥控与接管）
 *   C50C.App.NavMap  = app-nav-map.js （导航/地图控制）
 *   C50C.App.Audio   = app-audio.js   （音频/对讲）
 *   C50C.App.Status  = app-status.js  （系统状态渲染）
 * 本文件只保留 shell 职责：C50C.App.util（跨域工具）+ 鉴权 + 路由 + 启动。
 * ===================================================================== */
(function () {
  'use strict';
  var C = (window.C50C = window.C50C || {});
  var Store = C.Store;
  var F = Store.FLAGS;
  var Scheduler = C.Scheduler;
  var ui = Store.state.ui;
  var A = (C.App = C.App || {});

  function $(id) { return document.getElementById(id); }

  /* ================= 通用工具 ================= */

  /** 写文本：与上次相同则跳过 DOM 写入（蓝图 §5.2.4） */
  function T(el, text) {
    if (!el) return;
    if (el._lastText !== text) {
      el._lastText = text;
      el.textContent = text;
      // 值被省略号截断时给出完整值（hover 才能看到）；没截断就不挂
      // title，免得每个数字都弹出同文案的 tooltip。
      if (el.scrollWidth > el.clientWidth + 1) el.title = text;
      else el.removeAttribute('title');
    }
  }

  function num(v, digits, unit) {
    if (typeof v !== 'number' || !isFinite(v)) return '—';
    var s = v.toFixed(digits);
    if (parseFloat(s) === 0) s = (0).toFixed(digits); // 微小负值别显示成 "-0.0"
    return s + (unit || '');
  }

  function esc(s) {
    return String(s).replace(/[&<>"']/g, function (ch) {
      return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch];
    });
  }

  function led(el, state) {
    if (!el) return;
    var cls = 'led' + (state === 'on' ? ' on' : state === 'warn' ? ' warn' : state === 'bad' ? ' bad' : '');
    if (el._lastLedCls !== cls) { el._lastLedCls = cls; el.className = cls; }
  }

  function setB(el, text, quality) {
    if (!el) return;
    T(el, text);
    var cls = quality === true ? 'ok-t' : quality === false ? 'bad-t' : quality === 'warn' ? 'warn-t' : '';
    if (el._lastMono === undefined) el._lastMono = el.classList.contains('mono');
    if (el._lastBCls !== cls) {
      el._lastBCls = cls;
      el.className = (el._lastMono ? 'mono ' : '') + cls;
    }
  }

  /**
   * 中间省略：文本超宽时保头保尾（尾段常含频段后缀 _5G 这类关键信息），
   * CSS text-overflow 只会截尾所以这里用 JS 拼 head…tail。按 scrollWidth
   * 估平均字宽得出字符预算，比例字体估算有偏差，超宽时逐字符回退兜底。
   */
  function midEllide(el, text) {
    T(el, text);
    if (el.scrollWidth <= el.clientWidth) return;
    var cw = el.scrollWidth / text.length;
    var n = Math.max(3, Math.floor(el.clientWidth / cw) - 1);
    var head = Math.ceil((n - 1) / 2), tail = n - 1 - head;
    var s2 = text.slice(0, head) + '…' + text.slice(text.length - tail);
    T(el, s2);
    var tries = 3;
    while (el.scrollWidth > el.clientWidth && tries-- > 0 && s2.length > 4) {
      head = Math.max(1, head - 1);
      s2 = text.slice(0, head) + '…' + text.slice(text.length - tail);
      T(el, s2);
    }
  }

  /**
   * 危险按钮的二次确认：第一次点击只把按钮切成「确认态」（文案换成确认
   * 语 + warn 描边），3 秒内再点才执行；超时或失焦自动还原。不弹窗——
   * 极简裁决下危险操作原地确认即可；急停（btn-estop）不走这里，必须一击
   * 生效。返回 true 表示「已执行」，调用方好决定要不要续做。
   */
  function ui_confirm(el, text, onOk) {
    if (!el) return false;
    var armed = el._cfm;
    if (armed) {
      clearTimeout(armed.timer);
      el._cfm = null;
      el.textContent = armed.orig;
      el.classList.remove('cfm');
      el.removeEventListener('blur', armed.reset);
      onOk();
      return true;
    }
    var orig = el.textContent;
    function reset() {
      if (!el._cfm) return;
      clearTimeout(el._cfm.timer);
      el._cfm = null;
      el.textContent = orig;
      el.classList.remove('cfm');
      el.removeEventListener('blur', reset);
    }
    el._cfm = { orig: orig, timer: setTimeout(reset, 3000), reset: reset };
    el.textContent = text;
    el.classList.add('cfm');
    el.addEventListener('blur', reset);
    return false;
  }

  function toast(message, kind) {
    if (!message) return;
    var wrap = $('toasts');
    var el = document.createElement('div');
    el.className = 'toast' + (kind ? ' ' + kind : '');
    el.textContent = message;
    wrap.appendChild(el);
    while (wrap.children.length > 4) wrap.removeChild(wrap.firstChild);
    requestAnimationFrame(function () { el.classList.add('show'); });
    setTimeout(function () {
      el.classList.remove('show');
      setTimeout(function () { if (el.parentNode) el.parentNode.removeChild(el); }, 300);
    }, 3800);
  }

  /* ================= 路由（#/overview /control） ================= */

  var PAGE_TITLES = { overview: '概览', control: '控制' };
  var CTL_TABS = ['manual', 'sensors', 'map', 'inspection', 'ota', 'logs'];

  function syncSubModuleTimers() {
    var onControl = !!ui.authed && ui.page === 'control';
    if (C.Inspection && C.Inspection.setActive) {
      C.Inspection.setActive(onControl && ui.ctlTab === 'inspection');
    }
    if (C.OTA && C.OTA.setActive) {
      C.OTA.setActive(onControl && ui.ctlTab === 'ota');
    }
    if (onControl && ui.ctlTab === 'logs') {
      A.Status.fetchLogs();
    }
  }

  function pageFromHash() {
    var h = location.hash.replace(/^#\/?/, '');
    if (h === 'inspection' || h === 'ota' || h === 'map' || h === 'logs') {
      // Redirect legacy hashes directly into the matching control sub-tab.
      // 将旧版哈希路径平滑映射到「控制」页对应的子标签页。
      ui.ctlTab = h;
      return 'control';
    }
    return PAGE_TITLES[h] ? h : 'overview';
  }

  function applyRoute(page, first) {
    var prev = ui.page;
    ui.page = page;
    if ((page !== 'control' || !ui.authed) && A.state.interaction) A.state.interaction.stopAll();

    var swap = function () {
      for (var key in PAGE_TITLES) {
        var el = $('page-' + key);
        var on = key === page;
        // 蓝图 §5.2.3：非活跃页 content-visibility:hidden（CSS）+ inert（此处）
        el.classList.toggle('active', on);
        if (on) el.removeAttribute('inert'); else el.setAttribute('inert', '');
        var link = document.querySelector('.nav-item[data-page="' + key + '"]');
        if (link) {
          if (on) link.setAttribute('aria-current', 'page'); else link.removeAttribute('aria-current');
        }
      }
      T($('page-title'), PAGE_TITLES[page]);
    };

    var focusTitle = function () { $('page-title').focus({ preventScroll: true }); };

    swap();
    if (page === 'control' && ui.authed) setCtlTab(ui.ctlTab || 'manual');
    focusTitle();

    C.Spotlight.refresh();
    C.WS.setPage(page);
    if (page === 'control' && ui.authed) A.Audio.startListening();
    syncSubModuleTimers();
    if (page === 'control' && !ui.authed && (!first || !Store.getToken())) {
      // Entering Control while unauthenticated opens the login modal and masks panels.
      // 未登录状态进入「控制」页时立即弹出登录框，并保持内部操作面板遮蔽。
      openAuthDialog('进入控制中心');
    }
    if (prev !== page && prev === 'control') A.Teleop.releaseAll();
    Store.mark(F.CTRL | F.CONN);
  }

  /* ================= 主题（dark-mode-toggle 规范两态切换） ================= */

  var THEME_KEY = 'c50c-color-scheme';
  var themeMeta = document.querySelector('meta[name="color-scheme"]');

  function systemScheme() {
    return window.matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
  }

  function renderedScheme() {
    var c = themeMeta.content;
    return (c === 'light dark') ? systemScheme() : c;
  }

  function applyTheme(value) {
    themeMeta.content = value;
    Store.mark(F.THEME);
  }

  function bindTheme() {
    $('theme-toggle').addEventListener('click', function () {
      // 目标 = 当前「渲染值」的反面；与系统一致时不落存储（可被系统拉回）
      var target = renderedScheme() === 'dark' ? 'light' : 'dark';
      var apply = function () {
        try {
          if (target === systemScheme()) localStorage.removeItem(THEME_KEY);
          else localStorage.setItem(THEME_KEY, target);
        } catch (e) { /* 存储被禁仍即时生效 */ }
        applyTheme(target === systemScheme() ? 'light dark' : target);
      };
      // 同路由 swap：隐藏页签回调被推迟会导致 meta color-scheme 与渲染脱节
      if (document.startViewTransition && !document.hidden) document.startViewTransition(apply);
      else apply();
    });
    // 其他标签页改动时同步
    window.addEventListener('storage', function (e) {
      if (e.key === THEME_KEY) applyTheme(e.newValue || 'light dark');
    });
  }

  /* ================= 登录与统一鉴权弹窗 ================= */

  var DEFAULT_AUTH_HINT = '输入管理员口令或令牌以进入控制中心（手动控制、传感器、地图、巡检、系统升级与日志）；未登录时仅可只读查看概览及触发顶栏全局停止。';

  function syncAuthButton() {
    var btn = $('btn-auth');
    if (!btn) return;
    btn.classList.toggle('authed', !!ui.authed);
    T(btn, ui.authed ? '已登录（退出）' : '登录');
    btn.setAttribute('aria-label', ui.authed ? '已登录，点击退出登录' : '管理员登录');
  }

  function openAuthDialog(reason) {
    var dlg = $('auth-dialog');
    var input = $('auth-token-input');
    var err = $('auth-dialog-err');
    var hint = $('auth-dialog-hint');
    if (!dlg || typeof dlg.showModal !== 'function') return;
    if (hint) {
      T(hint, reason ? ('执行「' + reason + '」需先登录管理员口令或令牌。') : DEFAULT_AUTH_HINT);
    }
    if (err) T(err, '');
    if (input) input.value = '';
    if (!dlg.open) dlg.showModal();
    if (input) input.focus();
  }

  function requireAuth(action) {
    if (ui.authed) return true;
    toast((action ? action + '：' : '') + '请先登录', 'bad');
    openAuthDialog(action);
    return false;
  }

  function setAuthed(on) {
    var changed = ui.authed !== on;
    ui.authed = !!on;
    if (on && changed && A.Settings && typeof A.Settings.load === 'function') {
      A.Settings.load();
    }
    var lockedHint = $('ctl-locked-hint');
    var ctlMain = $('ctl-main');
    // Mask and inert the entire Control body when unauthenticated; only Overview stays open.
    // 未登录时遮蔽并禁用整个「控制」主体面板，仅放行「概览」只读浏览。
    if (lockedHint) lockedHint.hidden = !!on;
    if (ctlMain) {
      ctlMain.hidden = !on;
      if (on) ctlMain.removeAttribute('inert');
      else ctlMain.setAttribute('inert', '');
    }
    syncAuthButton();
    A.Teleop.syncPadHint();
    if (!on) {
      if (A.state.interaction) A.state.interaction.stopAll();
      A.Teleop.releaseAll();
      if (ui.gear !== 0) A.Teleop.setGear(0);
    }
    if (changed) {
      if (on && ui.page === 'control') setCtlTab(ui.ctlTab || 'manual');
      C.WS.setPage(ui.page);
      syncSubModuleTimers();
      C.Spotlight.refresh();
      Store.mark(F.CTRL);
    }
  }

  function logout() {
    Store.setToken('');
    C.WS.send({ t: 'manual_logout' });
    setAuthed(false);
    toast('已退出登录', 'ok');
  }

  function onUnauthorized(message) {
    Store.setToken('');
    setAuthed(false);
    toast(message || '登录已失效，请重新登录', 'bad');
    openAuthDialog();
  }

  C.Auth = {
    openDialog: openAuthDialog,
    require: requireAuth,
    logout: logout,
    onUnauthorized: onUnauthorized,
    getToken: function () { return Store.getToken(); },
  };

  function verifyToken(token) {
    return fetch('/api/auth/verify', {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        'Authorization': 'Bearer ' + token,
      },
      body: JSON.stringify({ token: token }),
    }).then(function (r) {
      return r.ok;
    });
  }

  /* Switch sub-tabs inside #page-control (manual / sensors / map / inspection / ota).
   * 切换控制页子标签栏（手动控制 / 传感器设置 / 地图 / 巡检 / 系统升级）。 */
  function setCtlTab(name) {
    if (CTL_TABS.indexOf(name) < 0) name = 'manual';
    ui.ctlTab = name;
    CTL_TABS.forEach(function (n) {
      var tab = $('ctl-tab-' + n);
      var pane = $('ctl-pane-' + n);
      var active = n === name;
      if (tab) {
        tab.classList.toggle('active', active);
        tab.setAttribute('aria-selected', String(active));
        tab.tabIndex = active ? 0 : -1;
        if (active && typeof tab.scrollIntoView === 'function') {
          try { tab.scrollIntoView({ block: 'nearest', inline: 'nearest' }); } catch (e) { /* ignore */ }
        }
      }
      if (pane) pane.hidden = !active;
    });
    if (name === 'map') Store.mark(F.MAPTEX);
    syncSubModuleTimers();
    C.Spotlight.refresh();
  }

    /* 侧栏收起/展开：顶栏 #btn-side 切 body.side-collapsed（图标列形态），
   * localStorage 记忆，刷新后保持 */
  function bindSideToggle() {
    var KEY = 'c50c-side-collapsed';
    var apply = function (c) {
      document.body.classList.toggle('side-collapsed', c);
      var b = $('btn-side');
      b.setAttribute('aria-expanded', String(!c));
      b.setAttribute('aria-label', c ? '展开侧栏' : '收起侧栏');
    };
    var saved = null;
    try { saved = localStorage.getItem(KEY); } catch (e) { /* 被禁时默认展开 */ }
    apply(saved === '1');
    $('btn-side').addEventListener('click', function () {
      var c = !document.body.classList.contains('side-collapsed');
      apply(c);
      try { localStorage.setItem(KEY, c ? '1' : '0'); } catch (e) {}
    });
  }

  /* 判读条展开/收起：有异常时整卡可点，展开逐条原因；再点收起。
   * 展开状态 ui.verdictOpen 只存内存（每帧 renderVerdict 重放） */
  function bindVerdictToggle() {
    var card = document.querySelector('#page-overview .card.verdict');
    function toggle() {
      if (!card.classList.contains('expandable')) return;
      ui.verdictOpen = !ui.verdictOpen;
      card.classList.toggle('expanded', ui.verdictOpen);
      card.setAttribute('aria-expanded', String(ui.verdictOpen));
      $('ov-verdict-list').hidden = !ui.verdictOpen;
    }
    card.addEventListener('click', toggle);
    // 键盘可达：Enter / Space 等价于点（role/tabindex 由 renderVerdict 按
    // 是否可展开动态设置，不可展开时不进 Tab 序）。
    // 时序对齐原生 button：Enter 走 keydown（可重复），Space 走 keyup
    // （keydown 只拦滚动），否则按住空格会连发展开/收起。
    card.addEventListener('keydown', function (e) {
      if (e.key === 'Enter') { e.preventDefault(); toggle(); }
      else if (e.key === ' ') e.preventDefault();
    });
    card.addEventListener('keyup', function (e) {
      if (e.key === ' ') toggle();
    });
  }

  function bindCtlTabs() {
    var tabs = CTL_TABS.map(function (n) { return $('ctl-tab-' + n); });
    tabs.forEach(function (btn, i) {
      if (!btn) return;
      btn.addEventListener('click', function () { setCtlTab(CTL_TABS[i]); });
      btn.addEventListener('keydown', function (e) {
        var d = e.key === 'ArrowRight' ? 1 : e.key === 'ArrowLeft' ? -1 : 0;
        if (!d) return;
        e.preventDefault();
        var n = (i + d + CTL_TABS.length) % CTL_TABS.length;
        tabs[n].focus();
        setCtlTab(CTL_TABS[n]);
      });
    });
  }

  function bindAuth() {
    var btnAuth = $('btn-auth');
    if (btnAuth) {
      btnAuth.addEventListener('click', function () {
        if (ui.authed) logout();
        else openAuthDialog();
      });
    }
    var btnCtlOpen = $('btn-ctl-open-login');
    if (btnCtlOpen) {
      btnCtlOpen.addEventListener('click', function () {
        openAuthDialog('进入控制中心');
      });
    }
    var btnTopStop = $('btn-topbar-stop');
    if (btnTopStop) {
      btnTopStop.addEventListener('click', A.Teleop.estop);
    }

    var dlg = $('auth-dialog');
    var form = $('auth-dialog-form');
    var input = $('auth-token-input');
    var err = $('auth-dialog-err');
    var cancel = $('auth-dialog-cancel');
    var submitBtn = $('auth-dialog-submit');

    if (cancel && dlg) {
      cancel.addEventListener('click', function () { dlg.close(); });
    }
    if (dlg) {
      // Light-dismiss fallback when clicking outside the modal card.
      // 点击模态框外部遮罩时关闭登录弹窗（保留文本拖拽选择不误触）。
      var pressedOutside = false;
      var isOutside = function (e) {
        var r = dlg.getBoundingClientRect();
        return e.clientX < r.left || e.clientX > r.right || e.clientY < r.top || e.clientY > r.bottom;
      };
      dlg.addEventListener('pointerdown', function (e) { pressedOutside = isOutside(e); });
      dlg.addEventListener('pointerup', function (e) {
        if (pressedOutside && isOutside(e)) dlg.close();
        pressedOutside = false;
      });
    }

    if (form) {
      form.addEventListener('submit', function (e) {
        e.preventDefault();
        var token = input ? input.value.trim() : '';
        if (!token) {
          T(err, '请输入管理员口令或令牌');
          return;
        }
        if (submitBtn) submitBtn.disabled = true;
        T(err, '');
        verifyToken(token).then(function (ok) {
          if (!ok) {
            T(err, '口令或令牌无效（或服务端未配置令牌）');
            if (input) input.focus();
            return;
          }
          Store.setToken(token);
          if (input) input.value = '';
          if (dlg && dlg.open) dlg.close();
          setAuthed(true);
          C.WS.send({ t: 'manual_login', token: token });
          toast('已登录', 'ok');
        }).catch(function () {
          T(err, '校验请求失败，请检查网络连接');
        }).then(function () {
          if (submitBtn) submitBtn.disabled = false;
        });
      });
    }

    Store.on('auth', function (d) {
      if (d && d.ok) {
        setAuthed(true);
      } else if (ui.authed) {
        Store.setToken('');
        setAuthed(false);
        toast('登录验证未通过，请重新登录', 'bad');
      }
    });
    Store.on('manual_error', function (m) {
      var msg = (m && m.message) || '操作被拒';
      if (/请先登录/.test(msg)) {
        Store.setToken('');
        setAuthed(false);
        toast('请先登录', 'bad');
        openAuthDialog();
        return;
      }
      toast(msg, 'bad');
    });
    syncAuthButton();
  }

  /* ================= 跨域共享工具出口 ================= */

  A.util = {
    $: $, T: T, num: num, esc: esc, led: led, setB: setB, midEllide: midEllide,
    ui_confirm: ui_confirm, toast: toast,
    requireAuth: requireAuth, openAuthDialog: openAuthDialog, onUnauthorized: onUnauthorized,
  };

  /* ================= 启动 ================= */

  function boot() {
    C.Spotlight.init();
    // Stagger card entrance indices per page/sub-pane for smooth animation delays.
    // 按页面与控制子面板分组写入卡片序号（card-in 消费 --i）。
    document.querySelectorAll('.page:not(#page-control), .ctl-pane').forEach(function (group) {
      group.querySelectorAll('.card').forEach(function (el, i) {
        el.style.setProperty('--i', Math.min(i, 8));
      });
    });
    bindTheme();
    bindSideToggle();
    bindVerdictToggle();
    bindAuth();
    A.Audio.bind();
    bindCtlTabs();
    A.Teleop.bind();
    A.NavMap.bind();
    A.Status.bind();

    Scheduler.frame(A.Status.camFrame);
    Scheduler.frame(C.Radar.create($('radar'), ['control']).frame);
    Scheduler.frame(A.Status.watchPose);
    Scheduler.frame(A.NavMap.watchMap);
    C.MapView.init($('map'));
    Scheduler.frame(C.MapView.frame);

    Scheduler.task(F.STATUS, A.Status.renderOverview);
    Scheduler.task(F.CTRL, A.Status.renderCtrl);
    Scheduler.task(F.POSE, A.Status.renderPose);
    Scheduler.task(F.CONN, A.Status.renderConn);
    Scheduler.task(F.ROUTE, A.Status.renderRoute);
    Scheduler.task(F.LOGS, A.Status.renderLogs);
    Scheduler.task(F.IMG, A.Status.onImgFrame);

    Store.on('toast', function (d) { toast(d.message, d.kind); });
    Store.on('manual_started', function () { toast('手动控制已接管', 'ok'); });

    window.addEventListener('hashchange', function () { applyRoute(pageFromHash(), false); });
    applyRoute(pageFromHash(), true);
    A.Status.overviewSkeleton();

    C.WS.boot();
    // Restore tab-scoped login state from sessionStorage after verifying against server.
    // 页面加载或刷新时校验 sessionStorage 中保存的令牌，恢复当前标签页登录态。
    var savedToken = Store.getToken();
    if (savedToken) {
      verifyToken(savedToken).then(function (ok) {
        if (ok) {
          setAuthed(true);
          C.WS.send({ t: 'manual_login', token: savedToken });
        } else {
          Store.setToken('');
          setAuthed(false);
          if (ui.page === 'control') openAuthDialog('进入控制中心');
        }
      }).catch(function () {
        if (ui.page === 'control') openAuthDialog('进入控制中心');
      });
    }
    Scheduler.start();
  }

  boot();
})();
