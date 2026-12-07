/* =====================================================================
 * app-settings.js — 设置域：偏好开关 / 摄像头旋转 / Web 端口 / Wi-Fi
 * Settings domain: preference switches, camera rotation, web port, Wi-Fi.
 * 零构建原生 IIFE：注册到 window.C50C.App.Settings，由外壳启动时 bind()。
 * ===================================================================== */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};

  function $(id) { return (A.util && A.util.$) ? A.util.$(id) : document.getElementById(id); }
  function toast(m, k) { return A.util ? A.util.toast(m, k) : undefined; }
  function requireAuth(a) { return A.util ? A.util.requireAuth(a) : false; }

  /* ================= 鉴权与请求 ================= */

  /** Read the tab-scoped admin token from the shell's auth helper.
   *  从外壳鉴权辅助读取当前标签页管理员令牌。 */
  function getToken() {
    if (C.Auth && typeof C.Auth.getToken === 'function') return C.Auth.getToken();
    if (C.Store && typeof C.Store.getToken === 'function') return C.Store.getToken();
    return '';
  }

  /** JSON request helper: injects Bearer token and normalizes errors.
   *  JSON 请求辅助：注入 Bearer 令牌并归一化错误。 */
  function api(method, url, payload) {
    var opts = { method: method, headers: {} };
    var token = getToken();
    if (token) opts.headers['Authorization'] = 'Bearer ' + token;
    if (payload !== undefined) {
      opts.headers['Content-Type'] = 'application/json';
      opts.body = JSON.stringify(payload);
    }
    return fetch(url, opts).then(function (r) {
      return r.json().catch(function () { return {}; }).then(function (j) {
        if (r.status === 401) {
          if (A.util && A.util.onUnauthorized) A.util.onUnauthorized(j.message);
          throw new Error('unauthorized');
        }
        if (!r.ok) throw new Error(j.message || j.error || '请求失败');
        return j;
      });
    });
  }

  /* ================= 偏好与 Web 设置 ================= */

  function savePrefs(patch) {
    if (!requireAuth('保存设置')) return;
    api('PUT', '/api/settings/prefs', patch)
      .then(function () { toast('设置已保存', 'ok'); })
      .catch(function (e) { toast(e.message || '保存失败', 'bad'); });
  }

  function saveWeb() {
    if (!requireAuth('保存设置')) return;
    var portEl = $('set-web-port');
    var forceEl = $('set-force-https');
    var port = Number(portEl && portEl.value);
    var force = !!(forceEl && forceEl.checked);
    api('PUT', '/api/settings/web', { web_port: port, force_https: force })
      .then(function () { toast('Web 设置已保存', 'ok'); })
      .catch(function (e) { toast(e.message || '保存失败', 'bad'); });
  }

  /* ================= Wi-Fi ================= */

  function renderWifiList(listEl, networks) {
    if (!listEl) return;
    listEl.textContent = '';
    if (!networks.length) {
      var empty = document.createElement('li');
      empty.className = 'st';
      empty.textContent = '未发现网络';
      listEl.appendChild(empty);
      return;
    }
    networks.forEach(function (net) {
      var li = document.createElement('li');
      li.className = 'wifi-item';
      var name = document.createElement('b');
      name.textContent = net.ssid;
      var meta = document.createElement('span');
      meta.className = 'st';
      meta.textContent = (net.security || '开放') + ' · ' + net.signal + '%' + (net.in_use ? ' · 已连接' : '');
      li.appendChild(name);
      li.appendChild(meta);
      li.addEventListener('click', function () {
        var ssidEl = $('set-wifi-ssid');
        if (ssidEl) ssidEl.value = net.ssid;
      });
      listEl.appendChild(li);
    });
  }

  function scanWifi() {
    if (!requireAuth('扫描 Wi-Fi')) return;
    var btn = $('set-wifi-scan');
    var listEl = $('set-wifi-list');
    if (btn) { btn.disabled = true; btn.textContent = '扫描中…'; }
    api('GET', '/api/settings/wifi/scan')
      .then(function (j) { renderWifiList(listEl, j.networks || []); })
      .catch(function (e) { toast(e.message || '扫描失败', 'bad'); })
      .then(function () {
        if (btn) { btn.disabled = false; btn.textContent = '扫描附近 Wi-Fi'; }
      });
  }

  function connectWifi() {
    if (!requireAuth('连接 Wi-Fi')) return;
    var ssidEl = $('set-wifi-ssid');
    var passEl = $('set-wifi-pass');
    var ssid = ssidEl ? ssidEl.value.trim() : '';
    var password = passEl ? passEl.value : '';
    if (!ssid) { toast('请输入 SSID', 'bad'); return; }
    api('POST', '/api/settings/wifi/connect', { ssid: ssid, password: password })
      .then(function () {
        toast('连接已发起', 'ok');
        if (passEl) passEl.value = '';
      })
      .catch(function (e) { toast(e.message || '连接失败', 'bad'); });
  }

  /* ================= 装载与绑定 ================= */

  /** Populate the settings controls from the current preference snapshot.
   *  用当前偏好快照填充设置控件。 */
  function applyCamRotation(deg) {
    var d = Number(deg);
    if (d !== 0 && d !== 90 && d !== 180 && d !== 270) d = 0;
    if (A.state) {
      A.state.camRotationDeg = d;
      A.state.camDirty = true;
    }
    try { localStorage.setItem('iir_cam_rot', String(d)); } catch (e) { /* ignore */ }
  }

  function load() {
    if (!getToken()) return;
    api('GET', '/api/settings/prefs')
      .then(function (j) {
        var p = j.prefs || {};
        var steerEl = $('set-steer-invert');
        var camEl = $('set-camera-rotation');
        var portEl = $('set-web-port');
        var forceEl = $('set-force-https');
        if (steerEl) steerEl.checked = !!p.manual_steer_invert;
        if (camEl) camEl.value = String(p.camera_rotation_deg);
        if (p.camera_rotation_deg !== undefined) applyCamRotation(p.camera_rotation_deg);
        if (portEl) portEl.value = p.web_port;
        if (forceEl) forceEl.checked = !!p.force_https;
      })
      .catch(function () { /* not logged in or transient failure: keep defaults */ });
  }

  var bound = false;

  /** Bind the settings panel controls (idempotent).
   *  绑定设置面板控件（幂等）。 */
  function bind() {
    if (bound) return;
    var panel = $('settings-panel');
    if (!panel) return;
    bound = true;

    var steerEl = $('set-steer-invert');
    if (steerEl) {
      steerEl.addEventListener('change', function () {
        savePrefs({ manual_steer_invert: !!steerEl.checked });
      });
    }
    var camEl = $('set-camera-rotation');
    if (camEl) {
      camEl.addEventListener('change', function () {
        var deg = Number(camEl.value);
        applyCamRotation(deg);
        savePrefs({ camera_rotation_deg: deg });
      });
    }
    var portEl = $('set-web-port');
    if (portEl) portEl.addEventListener('change', saveWeb);
    var forceEl = $('set-force-https');
    if (forceEl) forceEl.addEventListener('change', saveWeb);

    var scanBtn = $('set-wifi-scan');
    if (scanBtn) scanBtn.addEventListener('click', scanWifi);
    var connectBtn = $('set-wifi-connect');
    if (connectBtn) connectBtn.addEventListener('click', connectWifi);

    load();
  }

  A.Settings = { bind: bind, load: load };

  // Auto-init on DOM ready so the panel works regardless of shell call order.
  // 在 DOM 就绪时自动初始化，使面板不依赖外壳调用顺序。
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', bind);
  } else {
    bind();
  }
})();