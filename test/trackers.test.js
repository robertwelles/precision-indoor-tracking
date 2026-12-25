const test = require('node:test');
const assert = require('node:assert/strict');
const P = require('../src/index.js');
const World = require('../sim/world.js');

const anchors = World.ANCHORS4;
const TAG = 1.0;
const slant = (a, p) => Math.hypot(a.x - p.x, a.y - p.y, (a.z == null ? TAG : a.z) - TAG);
const read = (list, p, late = {}) => list.map((a) => ({ id: a.id, d: slant(a, p) + (late[a.id] || 0) }));
const off = (o, p) => Math.hypot(o.x - p.x, o.z - p.y);

test('robust solve finds the one range that is too long', () => {
  const p = { x: 7, y: 9 };
  for (const a of anchors) {
    const list = anchors.map((b) => ({ x: b.x, y: b.y, dz: b.z - TAG }));
    const s = P.robustLocate(list, read(anchors, p, { [a.id]: 1.5 }).map((r) => r.d));
    assert.ok(Math.hypot(s.x - p.x, s.y - p.y) < 0.01);
    assert.deepEqual(s.rejected.map((i) => anchors[i].id), [a.id]);
    assert.equal(s.consistent, true);
  }
});

test('pipeline corrects for anchor height and offset', () => {
  const p = { x: 1.5, y: 2 };
  const shifted = anchors.map((a) => ({ ...a, offset: 0.4 }));
  const ranges = read(anchors, p).map((r) => ({ ...r, d: r.d + 0.4 }));
  for (const solver of ['ls', 'robust']) {
    const o = new P.Pipeline({ anchors: shifted, tagHeight: TAG, filter: 'none', solver }).update(ranges, 0);
    assert.ok(off(o, p) < 1e-3, solver);
  }
});

const TRACKERS = {
  RangeTracker: (c) => new P.RangeTracker({ anchors, tagHeight: TAG, ...c }),
  MapTracker: (c) => new P.MapTracker({ anchors, tagHeight: TAG, ...c }),
};
for (const [name, make] of Object.entries(TRACKERS)) {
  test(`${name} follows a walk when ranges arrive one at a time`, () => {
    const tr = make(), ranger = new World.Ranger({ seed: 3, sigma: 0.05, loss: 0 });
    let worst = 0;
    for (let i = 0; i < 800; i++) {
      const p = { x: 3 + 0.02 * i, y: 8 }, a = anchors[i % 4];
      const o = tr.update(ranger.measure(p, [a], []), i / 50);   // 50 single ranges a second
      if (i > 100) { assert.ok(o.ok); worst = Math.max(worst, off(o, p)); }
    }
    assert.ok(worst < 0.4, `worst ${worst}`);
  });

  test(`${name} carries on through a gap, then drops the fix`, () => {
    const tr = make({ maxCoast: 2 });
    let t = 0;
    for (; t < 5; t += 0.1) tr.update(read(anchors, { x: 3 + t, y: 8 }), t);
    const early = tr.update([], t), later = tr.update([], t + 1);
    assert.ok(early.ok && early.coasting);
    assert.ok(later.accuracy > early.accuracy);
    assert.ok(off(later, { x: 4 + t, y: 8 }) < 0.6);
    assert.equal(tr.update([], t + 3).ok, false);
    assert.ok(off(tr.update(read(anchors, { x: 15, y: 4 }), t + 4), { x: 15, y: 4 }) < 0.5);
  });

  test(`${name} finds the tag again after it jumps`, () => {
    const tr = make();
    let o;
    for (let i = 0; i < 30; i++) tr.update(read(anchors, { x: 3, y: 3 }), i / 10);
    for (let i = 30; i < 70; i++) o = tr.update(read(anchors, { x: 18, y: 12 }), i / 10);
    assert.ok(off(o, { x: 18, y: 12 }) < 0.2);
  });

  test(`${name} ignores bad readings and applies the calibration`, () => {
    const calibration = P.makeCalibration({ x: 0, y: 0 }, { x: 10, y: 2 }, { x: 1, y: 0 }, { x: 10, y: 3 });
    const tr = make({ calibration });
    let o;
    for (let i = 0; i < 30; i++) {
      o = tr.update([...read(anchors, { x: 6, y: 5 }), { id: 99, d: 1 }, { id: 1, d: NaN }, { id: 2, d: -1 }], i / 10);
    }
    const want = calibration.forward({ x: 6, y: 5 });
    assert.ok(off(o, want) < 0.1);
  });
}

test('a path is blocked by a shelf in the way, not by a low one far off', () => {
  const shelf = { x0: 5, x1: 6, y0: 0, y1: 10, h: 2 }, a = { x: 10, y: 5, z: 2.8 };
  assert.equal(P.pathBlocked(4, 5, 1, a, [shelf]), true);
  assert.equal(P.pathBlocked(7, 5, 1, a, [shelf]), false);
  assert.equal(P.pathBlocked(4, 11, 1, { x: 10, y: 11, z: 2.8 }, [shelf]), false);
  assert.equal(P.pathBlocked(-15, 5, 1, a, [shelf]), false);              // passes over the top
  assert.equal(P.pathBlocked(-15, 5, 1, a, [{ ...shelf, h: undefined }]), true);
});

test('with shelves in the way the trackers beat the plain pipeline', () => {
  const list = World.ANCHORS6, truth = World.walk(World.WAYPOINTS, 1.2, 10);
  const cfg = { anchors: list, tagHeight: TAG, fixtures: World.SHELVES };
  const median = (make) => {
    const err = [];
    for (let seed = 1; seed <= 5; seed++) {
      const tr = make(), ranger = new World.Ranger({ seed, people: true });
      for (const p of truth) {
        const o = tr.update(ranger.measure(p, list), p.t);
        if (o.ok) err.push(off(o, p));
      }
    }
    return err.sort((a, b) => a - b)[err.length >> 1];
  };
  const plain = median(() => new P.Pipeline({ ...cfg, filter: 'kalman' }));
  const range = median(() => new P.RangeTracker(cfg));
  const map = median(() => new P.MapTracker(cfg));
  assert.ok(range < plain / 2, `range ${range} plain ${plain}`);
  assert.ok(map < plain / 3, `map ${map} plain ${plain}`);
});

test('the map tracker never reports a position inside a shelf', () => {
  const tr = new P.MapTracker({ anchors, tagHeight: TAG, fixtures: World.SHELVES });
  const ranger = new World.Ranger({ seed: 8, people: true });
  for (const p of World.walk(World.WAYPOINTS, 1.2, 10)) {
    const o = tr.update(ranger.measure(p, anchors), p.t);
    if (o.ok) assert.ok(!World.SHELVES.some((s) => o.x > s.x0 && o.x < s.x1 && o.z > s.y0 && o.z < s.y1));
  }
});
