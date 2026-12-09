const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const OTA_JS = path.resolve(__dirname, '..', 'js', 'ota.js');
const OTA_CSS = path.resolve(__dirname, '..', 'styles', 'ota.css');
const INDEX_HTML = path.resolve(__dirname, '..', 'index.html');
const APP_JS = path.resolve(__dirname, '..', 'js', 'app.js');
const INSPECTION_JS = path.resolve(__dirname, '..', 'js', 'inspection.js');

test('the console loads HTML encoding before its rendering modules', () => {
  const html = fs.readFileSync(INDEX_HTML, 'utf8');
  const scripts = [...html.matchAll(/<script src="\/js\/([^"]+)">/g)].map(match => match[1]);
  const encoder = scripts.indexOf('html.js');
  assert.notEqual(encoder, -1);
  for (const name of ['inspection.js', 'ota.js', 'app-status.js']) {
    assert.ok(scripts.indexOf(name) > encoder, `${name} must load after html.js`);
  }
});

test('ota.js exposes management page hooks', () => {
  const source = fs.readFileSync(OTA_JS, 'utf8');
  assert.match(source, /C\.OTA/);
  assert.match(source, /setActive/);
  assert.match(source, /\/api\/ota\/upload/);
  assert.match(source, /\/api\/ota\/apply/);
  assert.doesNotMatch(source, /new WebSocket/);
  assert.doesNotMatch(source, /X-IIR-Role/);
  assert.match(source, /ota-rollback-btn/);
});

test('OTA requests use unified session token without X-IIR-Role header', async () => {
  const elements = {
    'ota-login-btn': { hidden: false, addEventListener: () => {} },
    'ota-auth-status': { textContent: '' },
    'ota-interlocks': { innerHTML: '' },
    'ota-apply-btn': { disabled: true, addEventListener: () => {} },
  };
  const requests = [];
  const context = {
    window: { confirm: () => true },
    document: { readyState: 'complete', getElementById: id => elements[id] },
    fetch: (url, options) => {
      requests.push({ url, options });
      return Promise.resolve({ ok: true, status: 200, json: () => Promise.resolve({ interlocks: [] }) });
    },
    setInterval: () => 1, clearInterval: () => {},
    FormData, Headers,
  };
  vm.createContext(context);
  vm.runInContext(fs.readFileSync(path.join(__dirname, '../js/html.js'), 'utf8'), context);
  vm.runInContext(fs.readFileSync(path.join(__dirname, '../js/store.js'), 'utf8'), context);
  const { Store } = context.window.C50C;
  const authActions = [];
  context.window.C50C.Auth = {
    require(action) { authActions.push(action); return Store.state.ui.authed; },
  };
  vm.runInContext(fs.readFileSync(OTA_JS, 'utf8'), context);

  // Without an authenticated session, uploads and rollbacks go through the shell.
  context.window.C50C.OTA.refresh();
  const archive = new File(['archive'], 'test.tar.gz');
  Store.setToken('secret-token');
  context.window.C50C.OTA.upload(archive);
  context.window.C50C.OTA.rollback();
  assert.equal(requests.length, 0);
  assert.deepEqual(authActions, ['上传升级包', '回滚系统版本']);

  // With unified token: requests carry Authorization: Bearer <token> and no X-IIR-Role.
  // 登录后所有 OTA 请求自动携带 Bearer 令牌，不再附带旧版 X-IIR-Role 头。
  Store.state.ui.authed = true;
  context.window.C50C.OTA.refresh();
  assert.equal(requests.length, 1);
  assert.equal(requests[0].url, '/api/ota/status');
  assert.equal(requests[0].options.headers.get('Authorization'), 'Bearer secret-token');
  assert.equal(requests[0].options.headers.has('X-IIR-Role'), false);
  await new Promise(resolve => setImmediate(resolve));
  context.window.C50C.OTA.upload(archive);
  context.window.C50C.OTA.rollback();
  assert.deepEqual(requests.slice(1).map(request => request.url), ['/api/ota/upload', '/api/ota/rollback']);
  assert.equal(requests[1].options.body.get('file'), archive);
  assert.equal(requests[1].options.headers.has('Content-Type'), false);
  for (const request of requests) {
    assert.equal(request.options.headers.get('Authorization'), 'Bearer secret-token');
    assert.equal(request.options.headers.has('X-IIR-Role'), false);
    assert.doesNotMatch(request.url, /secret-token/);
  }
  await new Promise(resolve => setImmediate(resolve));
});

test('standalone student page files are removed and unified console layout is enforced', () => {
  assert.equal(fs.existsSync(path.resolve(__dirname, '..', 'student.html')), false);
  assert.equal(fs.existsSync(path.resolve(__dirname, '..', 'js', 'student.js')), false);
  assert.equal(fs.existsSync(path.resolve(__dirname, '..', 'styles', 'student.css')), false);

  const html = fs.readFileSync(INDEX_HTML, 'utf8');
  // Sidebar has 2 top-level entries (overview, control); logs moved into control sub-tabs.
  // 侧边栏精简为 2 项（概览、控制）；日志已并入控制子标签页。
  const navMatches = [...html.matchAll(/class="nav-item" data-page="([^"]+)"/g)].map(m => m[1]);
  assert.deepEqual(navMatches, ['overview', 'control']);
  assert.doesNotMatch(html, /id="page-logs"/);

  // Control page has 6 sub-tabs and matching panels, masked behind #ctl-locked-hint when unauthenticated.
  // 控制页顶部扩展为 6 个子标签页与对应面板，未登录时由 #ctl-locked-hint 遮蔽 #ctl-main。
  for (const tab of ['manual', 'sensors', 'map', 'inspection', 'ota', 'logs']) {
    assert.match(html, new RegExp(`id="ctl-tab-${tab}"`));
    assert.match(html, new RegExp(`id="ctl-pane-${tab}"`));
  }
  assert.match(html, /id="ctl-locked-hint"/);
  assert.match(html, /<div class="ctl-main" id="ctl-main" hidden inert>/);

  // Topbar login button, unauthenticated emergency stop, and native modal dialog exist.
  // 顶栏登录按钮、免登录全局停止兜底按钮与原生模态登录弹窗存在。
  assert.match(html, /id="btn-auth"/);
  assert.match(html, /id="btn-topbar-stop"/);
  assert.match(html, /<dialog id="auth-dialog"/);
  assert.match(html, /<button id="btn-estop" class="btn estop wide" type="button">停止<\/button>/);
  assert.doesNotMatch(html, /\/student/);

  // Inspection captures present the scene without person detection claims.
  // 巡检抓拍展示现场画面，不显示人员识别文案。
  assert.match(html, /巡检抓拍/);
  assert.doesNotMatch(html, /人员识别|电力缺陷|缺陷研判|缺陷模型/);

  const insJs = fs.readFileSync(INSPECTION_JS, 'utf8');
  assert.doesNotMatch(insJs, /人员识别|未检测到人员/);

  const appJs = fs.readFileSync(APP_JS, 'utf8');
  assert.match(appJs, /\/api\/auth\/verify/);
  assert.match(appJs, /setActive/);
});

test('ota page includes upload and version cards', () => {
  const source = fs.readFileSync(OTA_JS, 'utf8');
  assert.match(source, /ota-fw-version/);
  assert.match(source, /ota-master-version/);
  assert.match(source, /ota-model-version/);
  assert.match(source, /ota-interlocks/);
});

test('ota.css keeps responsive layout', () => {
  const source = fs.readFileSync(OTA_CSS, 'utf8');
  assert.match(source, /@media/);
  assert.match(source, /ota-progress-bar/);
});
