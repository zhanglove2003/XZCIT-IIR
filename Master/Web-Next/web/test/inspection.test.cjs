const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

test('capture history displays a real image without detections', async () => {
  const elements = {
    'ins-image': { hidden: true, src: '' },
    'ins-empty': { hidden: false },
    'ins-meta': { hidden: true, textContent: '' },
    'ins-history': { innerHTML: '', addEventListener: (type, callback) => { handlers[type] = callback; } },
    'ins-health': { textContent: '' },
  };
  const handlers = {};
  const record = {
    capture_id: 'cap-1', inspection_point: 'waypoint-1',
    created_at: '2026-11-28T12:00:00Z', image_url: '/media/cap-1.jpg',
    annotated_url: '', defects: [], severity: 'none',
  };
  const context = {
    window: {}, location: { search: '', origin: 'https://robot.test' },
    localStorage: { getItem: () => null }, URLSearchParams,
    document: { readyState: 'complete', getElementById: id => elements[id] },
    fetch: url => Promise.resolve({ ok: true, json: () => Promise.resolve(
      url.includes('/latest') || url.includes('/cap-1') ? record
        : url.includes('/history') ? { items: [record] }
          : { backend: { ready: true, backend: 'ros' } }) }),
    setInterval: () => 1, clearInterval: () => {},
  };
  const file = path.resolve(__dirname, '..', 'js', 'inspection.js');
  vm.runInNewContext(fs.readFileSync(file, 'utf8'), context);
  context.window.C50C.Inspection.refresh();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(elements['ins-image'].src, 'https://robot.test/media/cap-1.jpg');
  assert.equal(elements['ins-image'].hidden, false);
  assert.match(elements['ins-meta'].textContent, /waypoint-1/);
  assert.doesNotMatch(elements['ins-meta'].textContent, /正常|缺陷|识别/);
  assert.match(elements['ins-history'].innerHTML, /waypoint-1/);
  assert.doesNotMatch(elements['ins-history'].innerHTML, /0 项|正常|缺陷|识别/);
  elements['ins-image'].src = '';
  handlers.click({ target: { closest: () => ({ getAttribute: () => 'cap-1' }) } });
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(elements['ins-image'].src, 'https://robot.test/media/cap-1.jpg');
});
