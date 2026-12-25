/* Simulated floor shared by the scripts here and by demo/index.html.
 * 22 x 16 m, three shelving runs, anchors high on the walls. A range whose
 * straight line passes through a shelf is treated as blocked. */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('../src/maptracker.js'));
  else root.SimWorld = factory(root.IndoorPositioning);
})(typeof self !== 'undefined' ? self : this, function (P) {
  'use strict';
  const W = 22, H = 16, TAG_HEIGHT = 1.0, SHELF_HEIGHT = 2.0, ANCHOR_HEIGHT = 2.8;
  const SHELVES = [5.5, 10.5, 16].map((x) => ({ x0: x - 0.5, x1: x + 0.5, y0: 4.5, y1: 11.5, h: SHELF_HEIGHT }));
  const at = (id, x, y) => ({ id, x, y, z: ANCHOR_HEIGHT });
  const ANCHORS4 = [at(1, 0, 0), at(2, W, 0), at(3, 0, H), at(4, W, H)];
  const ANCHORS6 = [...ANCHORS4, at(5, W / 2, 0), at(6, W / 2, H)];
  const WAYPOINTS = [[3, 3], [3, 13], [8, 13], [8, 3], [13, 3], [13, 13], [19, 13], [19, 3]];

  // Walk between waypoints at a steady speed: [{t, x, y}]
  function walk(points, speed, hz) {
    const out = [];
    for (let i = 0; i < points.length - 1; i++) {
      const [x0, y0] = points[i], [x1, y1] = points[i + 1];
      const n = Math.round(Math.hypot(x1 - x0, y1 - y0) / speed * hz);
      for (let k = 0; k < n; k++) out.push({ t: out.length / hz, x: x0 + (x1 - x0) * k / n, y: y0 + (y1 - y0) * k / n });
    }
    return out;
  }

  const isBlocked = (p, a, shelves) => P.pathBlocked(p.x, p.y, TAG_HEIGHT, a, shelves || SHELVES);

  function makeRandom(seed) {
    let s = seed >>> 0;
    const uniform = () => {   // mulberry32
      s = (s + 0x6D2B79F5) >>> 0;
      let r = Math.imul(s ^ (s >>> 15), 1 | s);
      r = (r + Math.imul(r ^ (r >>> 7), 61 | r)) ^ r;
      return ((r ^ (r >>> 14)) >>> 0) / 4294967296;
    };
    const normal = () => Math.sqrt(-2 * Math.log(1 - uniform())) * Math.cos(2 * Math.PI * uniform());
    return { uniform, normal };
  }

  /* Range model. Clear path: gaussian noise, 5% lost. Blocked path: a delay
   * drawn once each time the path becomes blocked and held until it clears,
   * twice the noise, 25% lost. Passers-by also block each path about 9% of the
   * time for a second or so if `people` is on; no map can predict those. These are assumptions, not measurements. */
  class Ranger {
    constructor(opts) {
      this.o = Object.assign({ seed: 1, sigma: 0.10, biasMin: 0.3, biasMax: 1.2, loss: 0.05, blockedLoss: 0.25, people: false }, opts);
      this.rand = makeRandom(this.o.seed);
      this.bias = new Map();
      this.person = new Set();
    }
    measure(p, anchors, shelves) {
      const { uniform, normal } = this.rand, o = this.o, out = [];
      for (const a of anchors) {
        if (o.people && uniform() < (this.person.has(a.id) ? 0.1 : 0.01)) {   // per reading, at 10 Hz
          if (!this.person.delete(a.id)) this.person.add(a.id);
        }
        const blocked = this.person.has(a.id) || isBlocked(p, a, shelves);
        if (!blocked) this.bias.delete(a.id);
        else if (!this.bias.has(a.id)) this.bias.set(a.id, o.biasMin + (o.biasMax - o.biasMin) * uniform());
        const e = o.sigma * normal() * (blocked ? 2 : 1), lost = uniform() < (blocked ? o.blockedLoss : o.loss);
        if (!lost) out.push({ id: a.id, d: Math.max(0.01, Math.hypot(p.x - a.x, p.y - a.y, a.z - TAG_HEIGHT) + (this.bias.get(a.id) || 0) + e), blocked });
      }
      return out;
    }
  }

  return { W, H, TAG_HEIGHT, SHELF_HEIGHT, ANCHOR_HEIGHT, SHELVES, ANCHORS4, ANCHORS6, WAYPOINTS, walk, isBlocked, makeRandom, Ranger };
});
