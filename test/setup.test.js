const test = require('node:test');
const assert = require('node:assert/strict');
const path = require('node:path');
const { spawnSync } = require('node:child_process');
const P = require('../src/index.js');

const layout = [{ id: 'a', x: 0, y: 0 }, { id: 'b', x: 20, y: 0 }, { id: 'c', x: 21, y: 15 }, { id: 'd', x: 1, y: 14 }, { id: 'e', x: 10, y: 16 }];
const pairs = (skip = []) => layout.flatMap((a, i) => layout.slice(i + 1).map((b) => ({ a: a.id, b: b.id, d: Math.hypot(a.x - b.x, a.y - b.y) })))
  .filter((p) => !skip.includes(p.a + p.b));
const worst = (got, want) => Math.max(...want.map((w) => { const g = got.find((a) => a.id === w.id); return Math.hypot(g.x - w.x, g.y - w.y); }));

test('survey recovers the layout from distances', () => {
  const r = P.surveyAnchors({ pairs: pairs(['ac']) });
  assert.ok(worst(r.anchors, layout) < 1e-3 && r.residual < 1e-4 && !r.ambiguous);
});

test('survey accounts for anchor heights', () => {
  const z = { a: 3, b: 2, c: 3, d: 1, e: 2.5 };
  const slanted = pairs().map((p) => ({ ...p, d: Math.hypot(p.d, z[p.a] - z[p.b]) }));
  const r = P.surveyAnchors({ pairs: slanted, heights: z });
  assert.ok(worst(r.anchors, layout) < 1e-3);
  assert.equal(r.anchors.find((a) => a.id === 'b').z, 2);
});

test('survey places the layout on the map from known anchors', () => {
  const map = layout.map((a) => ({ id: a.id, x: 5 - a.y, y: 3 - a.x }));   // rotated and mirrored
  assert.ok(worst(P.surveyAnchors({ pairs: pairs(), known: map.slice(0, 3) }).anchors, map) < 1e-3);
  const two = { pairs: pairs(), known: map.slice(0, 2) };
  const either = [false, true].map((mirror) => worst(P.surveyAnchors({ ...two, mirror }).anchors, map));
  assert.ok(Math.min(...either) < 1e-3 && Math.max(...either) > 5);
});

test('survey says when the distances do not pin the layout down', () => {
  // e is only tied to a and b, so it could be on either side of that line
  assert.equal(P.surveyAnchors({ pairs: pairs(['ce', 'de']) }).ambiguous, true);
});

test('fitTransform averages over more than two points', () => {
  const cal = P.makeCalibration({ x: 0, y: 0 }, { x: 4, y: -2 }, { x: 1, y: 0 }, { x: 4.6, y: -1.2 });
  const f = P.fitTransform(layout, layout.map(cal.forward));
  const p = f.forward({ x: 3, y: 7 }), q = cal.forward({ x: 3, y: 7 }), back = f.inverse(p);
  assert.ok(Math.hypot(p.x - q.x, p.y - q.y) < 1e-9);
  assert.ok(Math.hypot(back.x - 3, back.y - 7) < 1e-9);
});

test('range calibration finds each anchor offset despite a blocked reading', () => {
  const offset = { a: 0.3, b: -0.1, c: 0.05, d: 0.6, e: 0 };
  const samples = [[3, 3], [10, 8], [15, 4], [6, 12], [18, 11]].map(([x, y], k) => ({
    x, y, ranges: layout.map((a, i) => ({ id: a.id, d: Math.hypot(a.x - x, a.y - y) + offset[a.id] + (i === k ? 1.2 : 0) })),
  }));
  const cal = P.calibrateRanges(layout, samples);
  for (const a of layout) assert.ok(Math.abs(cal[a.id].offset - offset[a.id]) < 1e-6);
});

test('serial lines from both firmware versions', () => {
  const withIds = P.parseLine('AT+RANGE=tid:2,mask:0B,seq:12,range:(231,412,0,518,0,0,0,0),ancid:(4,1,-1,3,-1,-1,-1,-1)\r\n');
  assert.deepEqual(withIds, { tag: 2, t: null, ranges: [{ id: 4, d: 2.31 }, { id: 1, d: 4.12 }, { id: 3, d: 5.18 }] });
  const slots = P.parseLine('12.50 AT+RANGE=tid:0,mask:05,seq:1,range:(100,0,300,0,0,0,0,0),rssi:(-70.1,0,-80,0,0,0,0,0)');
  assert.deepEqual(slots, { tag: 0, t: 12.5, ranges: [{ id: 0, d: 1 }, { id: 2, d: 3 }] });
});

test('JSON lines, and lines that are not ranges', () => {
  assert.deepEqual(P.parseLine('{"t":1.5,"tag":"x","ranges":[{"id":1,"d":2},{"id":2,"d":-1},null]}'), { tag: 'x', t: 1.5, ranges: [{ id: 1, d: 2 }] });
  for (const bad of ['', 'ESP-ROM:esp32s3', '{"broken', '{"a":1}', 'AT+RANGE=tid:0,mask:0F,seq:1,range:(231,41']) assert.equal(P.parseLine(bad), null);
});

test('command line turns the example log into positions', () => {
  const root = path.join(__dirname, '..');
  const run = (...args) => spawnSync(process.execPath, [path.join(root, 'bin/uwb.js'), ...args], { encoding: 'utf8' });
  const r = run('track', path.join(root, 'examples/site.json'), path.join(root, 'examples/walk.log'));
  assert.equal(r.status, 0, r.stderr);
  const last = JSON.parse(r.stdout.trim().split('\n').pop());
  assert.ok(Math.hypot(last.x - 19, last.z - 3.1) < 0.4);
  assert.equal(run('nonsense').status, 2);
  assert.equal(run('track', 'missing.json').status, 1);
});
