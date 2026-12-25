// Walks the aisles with shelves blocking some radio paths, and compares the
// plain pipeline with the robust solver, the range tracker and the map tracker.
// The map tracker is given a floor plan with every shelf 10 cm (1 sigma) out of
// place, since real plans are never exact, and it does not know about people.
//   node sim/blocked.js [walks] [first seed]     writes sim/blocked.json
const fs = require('fs'), path = require('path');
const P = Object.assign({}, require('../src/positioning.js'), require('../src/tracker.js'), require('../src/maptracker.js'));
const World = require('./world.js');

const HZ = 10, WALKS = Number(process.argv[2]) || 100, FIRST_SEED = Number(process.argv[3]) || 1000;
const truth = World.walk(World.WAYPOINTS, 1.2, HZ);
const pct = (sorted, q) => sorted[Math.min(sorted.length - 1, Math.floor(sorted.length * q))];

const METHODS = {
  'Least squares': (c) => new P.Pipeline({ ...c, filter: 'none' }),
  'Least squares + Kalman': (c) => new P.Pipeline({ ...c, filter: 'kalman' }),
  'Robust solve + Kalman': (c) => new P.Pipeline({ ...c, solver: 'robust', filter: 'kalman' }),
  'Range tracker': (c) => new P.RangeTracker(c),
  'Map tracker': (c) => new P.MapTracker(c),
};

function run(anchors, shelves, make, seed) {
  const ranger = new World.Ranger({ seed, people: shelves.length > 0 });
  const { normal } = World.makeRandom(seed + 500000);
  const fixtures = shelves.map((s) => {
    const dx = 0.1 * normal(), dy = 0.1 * normal();
    return { ...s, x0: s.x0 + dx, x1: s.x1 + dx, y0: s.y0 + dy, y1: s.y1 + dy };
  });
  const tracker = make({ anchors, fixtures, tagHeight: World.TAG_HEIGHT });
  return truth.map((p) => {
    const o = tracker.update(ranger.measure(p, anchors, shelves), p.t);
    return o.ok ? { x: o.x, y: o.z, err: Math.hypot(o.x - p.x, o.z - p.y), acc: o.accuracy } : null;
  });
}

const SCENES = [
  { name: 'open floor, 4 anchors', anchors: World.ANCHORS4, shelves: [] },
  { name: 'shelves, 4 anchors', anchors: World.ANCHORS4, shelves: World.SHELVES },
  { name: 'shelves, 6 anchors', anchors: World.ANCHORS6, shelves: World.SHELVES },
];

const results = [];
for (const scene of SCENES) {
  let blocked = 0;
  for (const p of truth) for (const a of scene.anchors) if (World.isBlocked(p, a, scene.shelves)) blocked++;
  blocked /= truth.length * scene.anchors.length;
  console.log(`\n${scene.name} (${Math.round(blocked * 100)}% of paths blocked by shelves)`);
  const row = { name: scene.name, blocked, methods: {} };
  for (const [name, make] of Object.entries(METHODS)) {
    const all = [];
    for (let k = 0; k < WALKS; k++) all.push(...run(scene.anchors, scene.shelves, make, FIRST_SEED + k));
    const fixes = all.filter(Boolean), err = fixes.map((f) => f.err).sort((a, b) => a - b);
    const m = {
      p50: pct(err, 0.5), p95: pct(err, 0.95), max: err[err.length - 1], fixRate: fixes.length / all.length,
      inside: fixes.filter((f) => f.err <= f.acc).length / fixes.length,
      radius: fixes.reduce((s, f) => s + f.acc, 0) / fixes.length,
      cdf: Array.from({ length: 101 }, (_, i) => pct(err, i / 100)),
      track: run(scene.anchors, scene.shelves, make, FIRST_SEED).map((f) => f && [f.x, f.y]),
    };
    row.methods[name] = m;
    console.log(`  ${name.padEnd(24)} median ${(m.p50 * 100).toFixed(1).padStart(5)} cm   95% ${(m.p95 * 100).toFixed(1).padStart(6)} cm`
      + `   worst ${m.max.toFixed(2)} m   fixes ${(m.fixRate * 100).toFixed(1)}%   inside accuracy radius ${(m.inside * 100).toFixed(0)}% (mean ${(m.radius * 100).toFixed(0)} cm)`);
  }
  results.push(row);
}
fs.writeFileSync(path.join(__dirname, 'blocked.json'), JSON.stringify({
  world: { W: World.W, H: World.H, shelves: World.SHELVES, anchors: World.ANCHORS6 },
  truth: truth.map((p) => [p.x, p.y]), results,
}));
