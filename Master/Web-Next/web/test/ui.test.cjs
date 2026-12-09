const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const web = path.join(__dirname, '..');

test('the console loads shared UI before its consumers', () => {
  const html = fs.readFileSync(path.join(web, 'index.html'), 'utf8');
  const scripts = [...html.matchAll(/<script src="\/js\/([^"]+)">/g)].map(match => match[1]);
  const ui = scripts.indexOf('ui.js');
  assert.ok(ui >= 0);
  for (const consumer of ['app.js', 'app-audio.js', 'app-camera.js', 'app-logs.js', 'app-nav-map.js',
    'app-settings.js', 'app-status.js', 'app-teleop.js']) {
    assert.ok(scripts.indexOf(consumer) > ui, `${consumer} must load after ui.js`);
  }
});

test('shared text rendering caches writes and keeps a title only for overflow', () => {
  const window = {};
  const writes = [];
  const element = {
    scrollWidth: 120, clientWidth: 100,
    set textContent(value) { writes.push(value); },
    removeAttribute(name) { delete this[name]; },
  };
  vm.runInNewContext(fs.readFileSync(path.join(web, 'js/ui.js'), 'utf8'), { window });
  const { T } = window.C50C.Ui;
  T(element, 'long label');
  T(element, 'long label');
  assert.equal(element.title, 'long label');
  element.scrollWidth = 100;
  T(element, 'short label');
  assert.equal(element.title, undefined);
  assert.deepEqual(writes, ['long label', 'short label']);
});

test('inline confirmation executes once and restores the button on click, blur or timeout', () => {
  const window = {};
  const timers = new Map();
  const listeners = new Map();
  const classes = new Set();
  let nextTimer = 0;
  let calls = 0;
  const button = {
    textContent: 'Original',
    classList: { add: value => classes.add(value), remove: value => classes.delete(value) },
    addEventListener: (name, fn) => listeners.set(name, fn),
    removeEventListener(name, fn) {
      assert.equal(listeners.get(name), fn);
      listeners.delete(name);
    },
  };
  vm.runInNewContext(fs.readFileSync(path.join(web, 'js/ui.js'), 'utf8'), {
    window,
    setTimeout(fn, delay) {
      assert.equal(delay, 3000);
      timers.set(++nextTimer, fn);
      return nextTimer;
    },
    clearTimeout: id => timers.delete(id),
  });
  const click = () => window.C50C.Ui.ui_confirm(button, 'Confirm', () => calls++);
  function assertRestored() {
    assert.equal(button.textContent, 'Original');
    assert.equal(classes.has('cfm'), false);
    assert.equal(timers.size, 0);
    assert.equal(listeners.size, 0);
  }
  assert.equal(click(), false);
  assert.equal(button.textContent, 'Confirm');
  assert.equal(classes.has('cfm'), true);
  assert.equal(calls, 0);
  assert.equal(click(), true);
  assert.equal(calls, 1);
  assertRestored();

  assert.equal(click(), false);
  listeners.get('blur')();
  assertRestored();

  assert.equal(click(), false);
  timers.get(nextTimer)();
  assertRestored();
  assert.equal(calls, 1);
});
