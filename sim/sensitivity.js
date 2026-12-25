// How the trackers hold up when the simulation breaks their assumptions:
// shelves out of place, unusual delays, more noise than they were told.
//   node sim/sensitivity.js
const P = require('../src/index.js');
const World = require('./world.js');

const WALKS = 20, truth = World.walk(World.WAYPOINTS, 1.2, 10);
const TRACKERS = {
  'least squares + Kalman': (c) => new P.Pipeline({ ...c, filter: 'kalman' }),
  'range tracker': (c) => new P.RangeTracker(c),
  'map tracker': (c) => new P.MapTracker(c),
};
const CASES = [
  ['baseline (shelves 10 cm off, delay 0.3-1.2 m)', {}, 0.1],
  ['shelves 30 cm off', {}, 0.3],
  ['delay 0.3-2.5 m', { biasMax: 2.5 }, 0.1],
  ['delay 0.1-0.4 m', { biasMin: 0.1, biasMax: 0.4 }, 0.1],
  ['noise 20 cm, trackers told 10 cm', { sigma: 0.2 }, 0.1],
];

for (const [label, ranging, shift] of CASES) {
  console.log(`\n${label}`);
  for (const [name, make] of Object.entries(TRACKERS)) {
    const err = [];
    let inside = 0;
    for (let seed = 1; seed <= WALKS; seed++) {
      const ranger = new World.Ranger({ seed: 9000 + seed, people: true, ...ranging }), { normal } = World.makeRandom(seed);
      const fixtures = World.SHELVES.map((s) => {
        const dx = shift * normal(), dy = shift * normal();
        return { ...s, x0: s.x0 + dx, x1: s.x1 + dx, y0: s.y0 + dy, y1: s.y1 + dy };
      });
      const tracker = make({ anchors: World.ANCHORS6, tagHeight: World.TAG_HEIGHT, fixtures });
      for (const p of truth) {
        const o = tracker.update(ranger.measure(p, World.ANCHORS6), p.t);
        if (!o.ok) continue;
        const e = Math.hypot(o.x - p.x, o.z - p.y);
        err.push(e);
        if (e <= o.accuracy) inside++;
      }
    }
    err.sort((a, b) => a - b);
    const cm = (q) => (err[Math.floor(err.length * q)] * 100).toFixed(0).padStart(4);
    console.log(`  ${name.padEnd(24)} median ${cm(0.5)} cm   95% ${cm(0.95)} cm   inside accuracy radius ${(inside / err.length * 100).toFixed(0)}%`);
  }
}
