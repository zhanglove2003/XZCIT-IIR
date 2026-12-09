/* =====================================================================
 * C50C ota.js - WP6 management UI for offline OTA packages and rollback.
 * C50C ota.js - WP6 离线上传升级包与回滚管理界面逻辑。
 * ===================================================================== */
(function () {
  'use strict';
  var C = (window.C50C = window.C50C || {});
  var Store = C.Store;
  var state = { active: false, timer: 0, packageId: '', busy: false };
  var statusSequence = 0;
  var lastStatusUpdate = 0;

  function $(id) { return document.getElementById(id); }
  function esc(value) {
    return String(value == null ? '' : value).replace(/[&<>"']/g, function (ch) {
      return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch];
    });
  }
  function setText(id, value) { var el = $(id); if (el) el.textContent = value; }
  function percentText(value) { return String(Math.max(0, Math.min(100, Number(value) || 0))) + '%'; }

  function syncAuthUi(authed) {
    var loginBtn = $('ota-login-btn');
    if (loginBtn) loginBtn.hidden = !!authed;
  }

  function requireAuth(action) {
    if (C.Auth && typeof C.Auth.require === 'function') return C.Auth.require(action || '系统升级');
    return !!Store.getToken();
  }

  function request(url, options) {
    if (!Store.getToken()) {
      syncAuthUi(false);
      setText('ota-auth-status', '请先登录以查看升级状态并执行系统升级');
      return Promise.reject(new Error('请先登录'));
    }
    return Store.fetchWithAdminToken(url, options);
  }

  function renderStatus(data) {
    var versions = data.versions || {};
    setText('ota-fw-version', versions.firmware || '—');
    setText('ota-master-version', versions.master || '—');
    setText('ota-model-version', versions.model || '—');
    var list = $('ota-interlocks');
    if (list) {
      list.innerHTML = (data.interlocks || []).map(function (item) {
        return '<li class="' + (item.passed ? 'ok' : 'bad') + '"><b>' + esc(item.lock_id) +
          ' ' + esc(item.name) + '</b><span>' + esc(item.detail) + '</span></li>';
      }).join('');
    }
    var allGreen = (data.interlocks || []).length === 5 && data.interlocks.every(function (i) { return i.passed; });
    var apply = $('ota-apply-btn');
    if (apply) { apply.disabled = !allGreen || state.busy || !state.packageId; }
    setText('ota-busy', data.busy ? '升级进行中' : '空闲');
    if (data.percent != null) {
      setText('ota-progress', percentText(data.percent));
      var bar = $('ota-progress-bar'); if (bar) bar.style.width = percentText(data.percent);
    }
    if (data.stage != null) setText('ota-stage', data.stage);
    if (data.last_job) setText('ota-log', JSON.stringify(data.last_job, null, 2));
  }

  function refresh() {
    var token = Store.getToken();
    var sequence = ++statusSequence;
    if (!token) {
      lastStatusUpdate = sequence;
      syncAuthUi(false);
      setText('ota-auth-status', '请先登录以查看升级状态并执行系统升级');
      var list = $('ota-interlocks');
      if (list) list.innerHTML = '<li class="st">请先登录…</li>';
      var apply = $('ota-apply-btn');
      if (apply) apply.disabled = true;
      return;
    }
    syncAuthUi(true);
    request('/api/ota/status').then(function (r) {
      if (!r.ok) throw new Error('HTTP ' + r.status);
      return r.json();
    }).then(function (data) {
      if (!acceptStatus(sequence, token)) return;
      setText('ota-auth-status', '已认证');
      renderStatus(data);
    }).catch(function (error) {
      if (!acceptStatus(sequence, token)) return;
      var apply = $('ota-apply-btn'); if (apply) apply.disabled = true;
      setText('ota-auth-status', '状态请求失败：' + error.message);
      setText('ota-busy', 'OTA 状态不可用');
    });
  }

  // A pending poll can finish while another is running, but results only move forward.
  function acceptStatus(sequence, token) {
    if (sequence < lastStatusUpdate || token !== Store.getToken()) return false;
    lastStatusUpdate = sequence;
    return true;
  }

  function upload(file) {
    if (!requireAuth('上传升级包')) return;
    if (!file || !/\.tar\.gz$/i.test(file.name)) { setText('ota-upload-result', '请选择 .tar.gz 离线包'); return; }
    var form = new FormData(); form.append('file', file);
    setText('ota-upload-result', '正在预检…');
    request('/api/ota/upload', { method: 'POST', body: form })
      .then(function (r) { return r.json().then(function (b) { if (!r.ok) throw new Error(b.detail || r.status); return b; }); })
      .then(function (preview) {
        state.packageId = preview.package_id;
        setText('ota-upload-result', '预检通过：' + preview.release_version + ' / ' + Object.keys(preview.artifacts || {}).join(', '));
        refresh();
      }).catch(function (error) { setText('ota-upload-result', '预检失败：' + error.message); });
  }

  function apply() {
    if (!requireAuth('开始系统升级')) return;
    if (!state.packageId || state.busy) return;
    if (!window.confirm('确认开始 OTA 升级？升级期间请勿断电。')) return;
    state.busy = true;
    request('/api/ota/apply', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ package_id: state.packageId, scope: 'all' }) })
      .then(function (r) { return r.json().then(function (b) { if (!r.ok) throw new Error(b.detail && b.detail.message ? b.detail.message : (b.detail || r.status)); return b; }); })
      .then(function (job) { setText('ota-log', JSON.stringify(job, null, 2)); state.busy = false; refresh(); })
      .catch(function (error) { setText('ota-log', '升级失败：' + error.message); state.busy = false; refresh(); });
  }

  function rollback() {
    if (!requireAuth('回滚系统版本')) return;
    if (!window.confirm('确认回滚到上一版本？')) return;
    request('/api/ota/rollback', { method: 'POST' }).then(function (r) {
      return r.json().then(function (body) { if (!r.ok) throw new Error(body.detail || r.status); return body; });
    })
      .then(function (job) { setText('ota-log', JSON.stringify(job, null, 2)); refresh(); })
      .catch(function (error) { setText('ota-log', '回滚失败：' + error.message); });
  }

  function bind() {
    var loginBtn = $('ota-login-btn');
    if (loginBtn) loginBtn.addEventListener('click', function () {
      if (C.Auth && typeof C.Auth.openDialog === 'function') C.Auth.openDialog('系统升级');
    });
    var input = $('ota-file'); if (input) input.addEventListener('change', function () {
      if (input.files && input.files[0]) upload(input.files[0]);
      input.value = '';
    });
    var applyBtn = $('ota-apply-btn'); if (applyBtn) applyBtn.addEventListener('click', apply);
    var rollbackBtn = $('ota-rollback-btn'); if (rollbackBtn) rollbackBtn.addEventListener('click', rollback);
    var drop = $('ota-drop'); if (drop) {
      drop.addEventListener('dragover', function (e) { e.preventDefault(); });
      drop.addEventListener('drop', function (e) { e.preventDefault(); if (e.dataTransfer.files.length) upload(e.dataTransfer.files[0]); });
    }
  }

  /** Start or stop 5 s OTA status polling based on sub-tab visibility.
   *  根据系统升级子标签页激活状态启停 5 秒轮询。 */
  function setActive(active) {
    var on = !!active;
    if (on === state.active) return;
    state.active = on;
    if (on) { refresh(); state.timer = setInterval(refresh, 5000); }
    else {
      lastStatusUpdate = ++statusSequence;
      clearInterval(state.timer);
      state.timer = 0;
    }
  }

  function setPage(page) {
    setActive(page === 'ota');
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', bind); else bind();
  C.OTA = { setActive: setActive, setPage: setPage, refresh: refresh, upload: upload, apply: apply, rollback: rollback };
})();
