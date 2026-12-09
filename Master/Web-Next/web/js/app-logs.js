/* Control-frame log panel: fetch, refresh, filter, and render recent frames. */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};
  var Store = C.Store;
  var ui = Store.state.ui;
  var escapeHtml = C.escapeHtml;
  var { $, T } = C.Ui;

  // 筛选状态：时间 / 类型 / 方向 / 关键字。服务端环形缓冲 ≤50 条（<500），
  // 全部在前端即时过滤渲染——无分页、无加载动画。
  var logFilter = { time: 'all', type: '', dir: '', q: '' };
  var logErr = '';
  var autoRefresh = true;
  var data = { items: [], lastFrameAge: null };
  // 日志抓取：失败不再静默吞掉——页顶挂一行错误 + 「重试」，成功自动撤掉。
  // 失败时不覆盖上一次的数据，避免界面闪空。
  function fetchLogs() {
    if (!ui.authed) return;
    if (!Store.getToken()) return;
    var btn = $('btn-log-refresh');
    if (btn) { btn.disabled = true; T(btn, '刷新中…'); }
    function done() {
      if (btn) { btn.disabled = false; T(btn, '刷新'); }
    }
    Store.fetchWithAdminToken('/api/wslog')
      .then(function (r) {
        if (r.status === 401) C.Auth.onUnauthorized('日志接口未登录或令牌已失效');
        if (!r.ok) throw new Error('HTTP ' + r.status);
        return r.json();
      })
      .then(function (payload) {
        logErr = '';
        data = {
          items: (payload && payload.items) || [],
          lastFrameAge: payload ? payload.last_frame_age : null,
        };
        Store.mark(Store.FLAGS.LOGS);
        renderLogErr();
      })
      .catch(function (e) {
        logErr = '控制帧读取失败（' + (e && e.message ? e.message : '网络不可达') + '）';
        renderLogErr();
      })
      .then(done, done);
  }

  function renderLogErr() {
    var box = $('log-err');
    if (!box) return;
    if (!logErr) { box.hidden = true; box.innerHTML = ''; return; }
    box.hidden = false;
    box.innerHTML = '<div class="err-row"><span></span><button class="btn ghost" type="button">重试</button></div>';
    box.firstChild.firstChild.textContent = logErr;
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
    for (i = 0; i < names.length; i++) {
      var name = escapeHtml(names[i]);
      html += '<option value="' + name + '">' + name + '</option>';
    }
    if (sel._lastHtml !== html) {
      sel._lastHtml = html;
      sel.innerHTML = html;
      if (names.indexOf(logFilter.type) < 0) { sel.value = ''; logFilter.type = ''; }
      else sel.value = logFilter.type;
    }
  }

  function renderLogs() {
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
        '<span class="log-detail">' + escapeHtml(String(JSON.stringify(it.detail))) + '</span></li>';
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
    $('log-auto').addEventListener('change', function (e) { autoRefresh = e.target.checked; });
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
      if (ui.authed && ui.page === 'control' && ui.ctlTab === 'logs' && autoRefresh && !document.hidden) fetchLogs();
    }, 2000);
  }

  A.Logs = { bind: bindLogs, refresh: fetchLogs, render: renderLogs };
})();
