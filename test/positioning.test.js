const test = require('node:test');
const assert = require('node:assert/strict');
const P = require('../src/positioning.js');

const anchors = [{ id: 1, x: 0, y: 0 }, { id: 2, x: 22, y: 0 }, { id: 3, x: 0, y: 16 }, { id: 4, x: 22, y: 16 }];
const dist = (a, p) => Math.hypot(a.x - p.x, a.y - p.y);

test('exact ranges give the exact position', () => {
  for (const p of [{ x: 5, y: 4 }, { x: 11, y: 8 }, { x: 20.5, y: 15 }]) {
    const s = P.multilaterate(anchors, anchors.map((a) => dist(a, p)));
    assert.ok(s.ok);
    assert.ok(Math.abs(s.x - p.x) < 1e-6 && Math.abs(s.y - p.y) < 1e-6);
    assert.ok(s.residual < 1e-6);
  }
});

test('three anchors are enough for a fix', () => {
  const p = { x: 7, y: 9 };
  const s = P.multilaterate(anchors.slice(0, 3), anchors.slice(0, 3).map((a) => dist(a, p)));
  assert.ok(s.ok && Math.hypot(s.x - p.x, s.y - p.y) < 1e-6);
});

test('two anchors use the previous fix to pick the right intersection', () => {
  const p = { x: 6, y: 5 };
  const two = anchors.slice(0, 2);
  const s = P.multilaterate(two, two.map((a) => dist(a, p)), { hint: { x: 6, y: 4 } });
  assert.ok(s.ok && Math.hypot(s.x - p.x, s.y - p.y) < 1e-6);
  const mirrored = P.multilaterate(two, two.map((a) => dist(a, p)), { hint: { x: 6, y: -4 } });
  assert.ok(Math.abs(mirrored.y + 5) < 1e-6);
});

test('one anchor is refused', () => {
  assert.equal(P.multilaterate(anchors.slice(0, 1), [3]).ok, false);
});

test('GDOP is low inside the anchors and high along a line of anchors', () => {
  const inside = P.multilaterate(anchors, anchors.map((a) => dist(a, { x: 11, y: 8 })));
  assert.ok(inside.gdop < 1.2);
  const line = [{ id: 1, x: 0, y: 8 }, { id: 2, x: 7, y: 8.05 }, { id: 3, x: 15, y: 7.95 }];
  const onLine = P.multilaterate(line, line.map((a) => dist(a, { x: 10, y: 8.0 })));
  assert.ok(onLine.gdop > 5);
});

test('two-point calibration maps the anchor frame onto the map', () => {
  // map frame = anchor frame rotated 90 degrees and shifted by (10, 2)
  const cal = P.makeCalibration({ x: 0, y: 0 }, { x: 10, y: 2 }, { x: 1, y: 0 }, { x: 10, y: 3 });
  const w = cal.forward({ x: 3, y: 1 });
  assert.ok(Math.abs(w.x - 9) < 1e-9 && Math.abs(w.y - 5) < 1e-9);
});

test('noisy ranges: median error stays under the ranging noise', () => {
  let seed = 1; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const g = () => Math.sqrt(-2 * Math.log(rnd())) * Math.cos(2 * Math.PI * rnd());
  const err = [];
  for (let k = 0; k < 2000; k++) {
    const p = { x: 1 + rnd() * 20, y: 1 + rnd() * 14 };
    const s = P.multilaterate(anchors, anchors.map((a) => dist(a, p) + 0.10 * g()));
    err.push(Math.hypot(s.x - p.x, s.y - p.y));
  }
  err.sort((a, b) => a - b);
  assert.ok(err[1000] < 0.10, 'median ' + err[1000]);
});

for (const filter of ['ema', 'oneeuro', 'kalman', 'none']) {
  test(`pipeline with ${filter} filter converges on a still tag`, () => {
    const pos = new P.Pipeline({ anchors, filter });
    const p = { x: 8, y: 6 };
    let out;
    for (let i = 0; i < 50; i++) out = pos.update(anchors.map((a) => ({ id: a.id, d: dist(a, p) })), i / 10);
    assert.ok(out.ok && Math.hypot(out.x - p.x, out.z - p.y) < 0.02);
    assert.ok(out.accuracy > 0);
  });
}

test('pipeline ignores readings from unknown anchors', () => {
  const pos = new P.Pipeline({ anchors, filter: 'none' });
  const p = { x: 4, y: 12 };
  const out = pos.update([...anchors.map((a) => ({ id: a.id, d: dist(a, p) })), { id: 99, d: 1 }], 0);
  assert.ok(Math.hypot(out.x - p.x, out.z - p.y) < 1e-6);
});
