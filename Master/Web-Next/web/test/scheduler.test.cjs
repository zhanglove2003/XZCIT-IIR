const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../js/scheduler.js'), 'utf8');

function fixture() {
  const tasks = [];
  const timers = [];
  const frames = [];
  let pendingFlags = 0;
  const window = { C50C: { Store: { take() {
    const flags = pendingFlags;
    pendingFlags = 0;
    return flags;
  } } } };
  vm.runInNewContext(source, {
    window,
    console,
    performance: { now: () => 101 },
    requestAnimationFrame: (cb) => frames.push(cb),
    setTimeout: (cb, delay) => timers.push({ cb, delay }),
  });
  const scheduler = window.C50C.Scheduler;
  scheduler.frame((now, flags) => tasks.push(['frame', now, flags]));
  scheduler.task(1, (now, flags) => tasks.push(['dirty', now, flags]));
  return { scheduler, tasks, timers, frames, mark(value) { pendingFlags |= value; } };
}

test('a first animation frame keeps the scheduler on one animation loop', () => {
  const f = fixture();
  f.scheduler.start();
  f.scheduler.start();
  assert.equal(f.frames.length, 1);
  assert.equal(f.timers.length, 1);
  f.mark(1);
  f.frames.shift()(10);
  f.timers.shift().cb();
  assert.equal(f.timers.length, 0);
  assert.equal(f.frames.length, 1);
  f.frames.shift()(20);
  assert.deepEqual(f.tasks, [['frame', 10, 1], ['dirty', 10, 1], ['frame', 20, 0]]);
});

test('after fallback takes over, late animation frames cannot consume updates', () => {
  const f = fixture();
  f.scheduler.start();
  f.timers.shift().cb();
  assert.equal(f.frames.length, 1);
  assert.equal(f.timers.length, 1);
  assert.equal(f.timers[0].delay, 16);

  f.mark(1);
  f.frames.shift()(102);
  assert.deepEqual(f.tasks, [['frame', 101, 0]]);
  assert.equal(f.frames.length, 0);

  f.timers.shift().cb();
  assert.deepEqual(f.tasks, [['frame', 101, 0], ['frame', 101, 1], ['dirty', 101, 1]]);
  assert.equal(f.timers.length, 1);
});
