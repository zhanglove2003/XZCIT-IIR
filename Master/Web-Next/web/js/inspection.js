/* =====================================================================
 * C50C inspection.js - WP4 inspection centre: capture and history.
 * C50C inspection.js - WP4 巡检中心：抓拍与历史回看。
 * The module is independent from the chassis control loop; it only talks
 * to the standalone inspection gateway on port 8089.
 * 本模块独立于底盘控制链路，仅访问 8089 端口上的独立巡检业务网关。
 * ===================================================================== */
(function () {
  'use strict';
  var C = (window.C50C = window.C50C || {});
  var MAX_UNMATCHED_CAPTURES = 32;
  var state = { active: false, ws: null, wsRetry: null, timer: 0, capture: null };
  var viewEpoch = 0;
  var requestSequence = 0;
  var displayed = { record: 0, history: 0, health: 0 };
  var historySelection = 0;

  function $(id) { return document.getElementById(id); }

  function esc(value) {
    return String(value == null ? '' : value).replace(/[&<>"']/g, function (ch) {
      return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch];
    });
  }

  /** Resolve the gateway origin while keeping deployment override options.
   *  解析网关来源地址，同时保留部署时的覆盖选项。 */
  function gatewayBase() {
    var param = null;
    try { param = new URLSearchParams(location.search).get('gateway'); } catch (e) { /* ignore */ }
    if (param) return param.replace(/\/+$/, '');
    try {
      var saved = localStorage.getItem('iir-gateway');
      if (saved) return saved.replace(/\/+$/, '');
    } catch (e) { /* storage disabled */ }
    return location.origin;
  }

  function fmtTime(value) {
    if (!value) return '—';
    var moment = new Date(value);
    return isNaN(moment.getTime()) ? String(value) : moment.toLocaleString();
  }

  function setStatus(text, kind) {
    var el = $('ins-status');
    if (!el) return;
    el.textContent = text;
    el.className = 'st' + (kind === 'ok' ? ' ok-t' : kind === 'bad' ? ' bad-t'
      : kind === 'warn' ? ' warn-t' : '');
  }

  function setText(id, text) { var el = $(id); if (el) el.textContent = text; }

  // The image, history and health each advance independently while the view is open.
  function viewUpdate(field) {
    var epoch = viewEpoch;
    var sequence = ++requestSequence;
    return function (render) {
      if (epoch !== viewEpoch || sequence < displayed[field]) return;
      displayed[field] = sequence;
      render();
    };
  }

  function showRecord(update, record, base) {
    if (record && record.capture_id) update(function () { renderRecord(record, base); });
  }

  function renderRecord(record, base) {
    var image = $('ins-image');
    var empty = $('ins-empty');
    var meta = $('ins-meta');
    var url = record.image_url;
    if (image && url) {
      image.src = base + url;
      image.hidden = false;
      if (empty) empty.hidden = true;
    }
    if (meta) {
      meta.hidden = false;
      meta.textContent = fmtTime(record.created_at) + ' · '
        + (record.inspection_point || '未指定点位');
    }
  }

  function renderHistory(items) {
    var list = $('ins-history');
    if (!list) return;
    if (!items.length) {
      list.innerHTML = '<li class="st">暂无记录</li>';
      return;
    }
    list.innerHTML = items.map(function (item) {
      return '<li data-id="' + esc(item.capture_id) + '">'
        + '<b class="mono">' + esc(fmtTime(item.created_at)) + '</b>'
        + '<span>' + esc(item.inspection_point || '未指定点位') + '</span></li>';
    }).join('');
  }

  function refreshHistory(base) {
    var update = viewUpdate('history');
    return fetch(base + '/api/inspection/history?limit=20')
      .then(function (response) { return response.ok ? response.json() : { items: [] }; })
      .then(function (data) {
        update(function () { renderHistory((data && data.items) || []); });
      })
      .catch(function () { /* keep the previous history on transient errors */ });
  }

  function refreshHealth(base) {
    var update = viewUpdate('health');
    return fetch(base + '/healthz')
      .then(function (response) { return response.ok ? response.json() : {}; })
      .then(function (data) {
        var backend = (data && data.backend) || {};
        update(function () {
          setText('ins-health', '网关 ' + (backend.ready ? '在线' : '离线')
            + ' · ' + (backend.backend || '—'));
        });
      })
      .catch(function () { update(function () { setText('ins-health', '网关离线'); }); });
  }

  function refresh() {
    var base = gatewayBase();
    var update = viewUpdate('record');
    fetch(base + '/api/inspection/latest')
      .then(function (response) { return response.ok ? response.json() : {}; })
      .then(function (data) { showRecord(update, data, base); })
      .catch(function () { /* keep the last card while offline */ });
    refreshHistory(base);
    refreshHealth(base);
  }

  function capture() {
    if (state.capture) return;
    // Require administrator login before triggering inspection capture writes.
    // 触发巡检抓拍写操作前校验管理员登录态，未登录时引导打开登录弹窗。
    if (C.Auth && !C.Auth.require('巡检抓拍')) {
      setStatus('请先登录', 'bad');
      return;
    }
    var store = C.Store;
    if (!store || !store.getToken()) {
      setStatus('请先登录', 'bad');
      return;
    }
    var button = $('ins-capture-btn');
    var point = $('ins-point');
    var base = gatewayBase();
    var epoch = viewEpoch;
    var operation = { base: base, alerts: new Set() };
    state.capture = operation;
    if (button) button.disabled = true;
    setStatus('抓拍中…', 'warn');
    // An explicit Gateway override can use a different origin for authenticated writes.
    // 显式指定 Gateway 时，带鉴权的抓拍写请求可以发往不同来源。
    store.fetchWithAdminToken(base + '/api/inspection/capture', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        inspection_point: point ? point.value.trim() : '',
        source: 'manual',
        archive: true,
      }),
    }).then(function (response) {
      if (response.status === 401 && C.Auth && C.Auth.onUnauthorized) {
        C.Auth.onUnauthorized('巡检抓拍未登录或令牌已失效');
      }
      return response.json().then(function (body) {
        if (!response.ok) throw new Error((body && body.detail) || ('HTTP ' + response.status));
        return body;
      });
    }).then(function (record) {
      setStatus('抓拍完成', 'ok');
      if (epoch !== viewEpoch) return;
      if (record && record.capture_id && !operation.alerts.has(record.capture_id)) {
        var connection = state.ws;
        if (connection && connection.base === base) {
          var awaiting = connection.httpCaptures;
          awaiting.add(record.capture_id);
          if (awaiting.size > MAX_UNMATCHED_CAPTURES) awaiting.delete(awaiting.values().next().value);
        }
        showRecord(viewUpdate('record'), record, base);
      }
      refreshHistory(base);
    }).catch(function (error) {
      setStatus('抓拍失败：' + error.message, 'bad');
    }).then(function () {
      state.capture = null;
      if (button) button.disabled = false;
    });
  }

  function connectWs() {
    if (!state.active || state.ws) return;
    var base = gatewayBase();
    var snapshot = viewUpdate('record');
    var socket;
    try { socket = new WebSocket(base.replace(/^http/, 'ws') + '/ws/inspection'); } catch (e) { return; }
    var connection = { socket: socket, base: base, httpCaptures: new Set() };
    state.ws = connection;
    socket.onmessage = function (event) {
      if (state.ws !== connection) return;
      var message;
      try { message = JSON.parse(event.data); } catch (e) { return; }
      if (message.t === 'inspection_snapshot') {
        if (message.items) showRecord(snapshot, message.items[0], base);
      } else if (message.t === 'inspection_alert') {
        var record = message.record;
        if (record && connection.httpCaptures.delete(record.capture_id)) return;
        var operation = state.capture;
        // The browser can consume either delivery of the same capture first.
        if (operation && operation.base === base && record && record.capture_id) {
          operation.alerts.add(record.capture_id);
        }
        showRecord(viewUpdate('record'), record, base);
        refreshHistory(base);
      }
    };
    socket.onclose = function () {
      if (state.ws !== connection) return;
      state.ws = null;
      state.wsRetry = setTimeout(function () {
        state.wsRetry = null;
        connectWs();
      }, 2000);
    };
    socket.onerror = function () {
      if (state.ws !== connection) return;
      try { socket.close(); } catch (e) { /* ignore */ }
    };
  }

  function closeWs() {
    clearTimeout(state.wsRetry);
    state.wsRetry = null;
    var connection = state.ws;
    state.ws = null;
    if (connection) {
      try { connection.socket.close(); } catch (e) { /* ignore */ }
    }
  }

  /** Start or stop Gateway polling and alert WebSocket based on sub-tab visibility.
   *  根据巡检子标签页激活状态启停网关轮询与告警 WebSocket。 */
  function setActive(active) {
    var on = !!active;
    if (on === state.active) return;
    state.active = on;
    if (on) {
      refresh();
      connectWs();
      state.timer = setInterval(refresh, 5000);
    } else {
      viewEpoch++;
      clearInterval(state.timer);
      state.timer = 0;
      closeWs();
    }
  }

  function setPage(page) {
    setActive(page === 'inspection');
  }

  function bind() {
    var button = $('ins-capture-btn');
    if (button) button.addEventListener('click', capture);
    var point = $('ins-point');
    if (point) point.addEventListener('keydown', function (event) {
      if (event.key === 'Enter') { event.preventDefault(); capture(); }
    });
    var history = $('ins-history');
    if (history) history.addEventListener('click', function (event) {
      var target = event.target.closest('li[data-id]');
      if (!target) return;
      var id = target.getAttribute('data-id');
      var base = gatewayBase();
      var epoch = viewEpoch;
      var selection = ++historySelection;
      fetch(base + '/api/inspection/' + encodeURIComponent(id))
        .then(function (response) { return response.ok ? response.json() : null; })
        .then(function (record) {
          if (epoch !== viewEpoch || selection !== historySelection) return;
          showRecord(viewUpdate('record'), record, base);
        })
        .catch(function () { /* ignore one failed detail request */ });
    });
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', bind);
  } else {
    bind();
  }

  C.Inspection = { setActive: setActive, setPage: setPage, refresh: refresh, capture: capture };
})();
