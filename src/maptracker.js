/* =============================================================================
 * maptracker.js  —  tracks a tag using the floor plan as well as the ranges
 *
 * A shelf does two useful things: it blocks radio paths in a predictable place,
 * and nobody can walk through it. MapTracker is a particle filter that uses
 * both. Each particle is a guess at position and velocity. For every guess the
 * floor plan says which anchors should be blocked; a long range is expected
 * from those and unlikely from the rest. Guesses that walk into a fixture are
 * mostly dropped.
 *
 * fixtures: [{x0, y0, x1, y1, h}] rectangles in the anchor frame, h = height in
 * metres (leave it out for full height). Same input and output shape as
 * Pipeline.update(). No dependencies.
 * ========================================================================== */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./positioning.js'));
  else Object.assign(root.IndoorPositioning, factory(root.IndoorPositioning));
})(typeof self !== 'undefined' ? self : this, function (P) {
  'use strict';

  const DEFAULTS = {
    fixtures: [],
    tagHeight: 1.0,     // m, also decides whether a path clears a low fixture
    sigma: 0.10,        // m, range noise with a clear path (anchor.sigma overrides it)
    particles: 600,
    q: 0.6,             // m^2/s^3, how readily the tag changes velocity
    velocityTau: 4,     // s, velocity fades with this time constant
    maxDelay: 1.5,      // m, extra length a blocked path commonly has
    surprise: 0.08,     // chance that a path the map calls clear is blocked (people)
    mapMiss: 0.15,      // chance that a path the map calls blocked is clear
    maxCoast: 3,        // s without ranges before the fix is dropped
    window: 0.6,        // s, how long a range counts when starting
    margin: 3,          // m searched around the anchors when starting
    reacquireAfter: 10, // updates a rival fix must win before the track jumps to it
    seed: 1,
  };

  // Does the straight path from the tag at (x, y) to anchor a hit fixture f?
  // The path climbs towards the anchor, so it can pass over a fixture.
  function pathHits(x, y, tagHeight, a, f) {
    const dx = a.x - x, dy = a.y - y;
    let lo = 0, hi = 1;
    if (Math.abs(dx) < 1e-9) { if (x < f.x0 || x > f.x1) return false; }
    else {
      const u = (f.x0 - x) / dx, v = (f.x1 - x) / dx;
      lo = Math.max(lo, Math.min(u, v)); hi = Math.min(hi, Math.max(u, v));
    }
    if (Math.abs(dy) < 1e-9) { if (y < f.y0 || y > f.y1) return false; }
    else {
      const u = (f.y0 - y) / dy, v = (f.y1 - y) / dy;
      lo = Math.max(lo, Math.min(u, v)); hi = Math.min(hi, Math.max(u, v));
    }
    if (lo >= hi) return false;
    if (f.h == null) return true;
    const za = a.z == null ? tagHeight : a.z;
    return Math.min(tagHeight + lo * (za - tagHeight), tagHeight + hi * (za - tagHeight)) < f.h;
  }
  const pathBlocked = (x, y, tagHeight, a, fixtures) => fixtures.some((f) => pathHits(x, y, tagHeight, a, f));
  const inside = (x, y, fixtures) => fixtures.some((f) => x > f.x0 && x < f.x1 && y > f.y0 && y < f.y1);

  class MapTracker {
    constructor(cfg) {
      this.cfg = Object.assign({}, DEFAULTS, cfg);
      this.calibration = this.cfg.calibration || P.identityCalibration;
      this.setAnchors(this.cfg.anchors || []);
      this.reset();
    }

    setAnchors(list) {
      this.anchorById = new Map(list.map((a) => [a.id, {
        id: a.id, x: a.x, y: a.y, z: a.z, dz: a.z == null ? 0 : a.z - this.cfg.tagHeight,
        offset: a.offset || 0, sigma: a.sigma || this.cfg.sigma,
      }]));
    }

    reset() {
      this.parts = null;         // [{x, y, vx, vy, w}], w sums to 1
      this.t = null; this.tUsed = null;
      this.recent = new Map();   // latest range per anchor
      this.rival = 0;
      this.seed = this.cfg.seed >>> 0;
    }

    update(rangeList, tSeconds) {
      const t = tSeconds == null ? Date.now() / 1000 : tSeconds;
      const obs = [];
      for (const r of rangeList || []) {
        const a = this.anchorById.get(r.id), d = a ? r.d - a.offset : NaN;
        if (Number.isFinite(d) && d > 0) { obs.push({ a, d }); this.recent.set(a.id, { a, d, t }); }
      }
      for (const [id, r] of this.recent) if (t - r.t > this.cfg.window) this.recent.delete(id);

      if (this.parts && t - this.tUsed > this.cfg.maxCoast) this.parts = null;
      if (!this.parts) {
        if (this.recent.size < 3) return { ok: false, reason: 'need 3 ranges to start', nAnchors: obs.length };
        this._start([...this.recent.values()], t);
        return this._output(obs);
      }

      this._move(Math.max(0, t - this.t));
      this.t = Math.max(t, this.t);
      if (obs.length) {
        this._weigh(obs, 1);
        this.tUsed = t;
        const out = this._output(obs);
        if (this._rivalWins(obs, out)) { this._start([...this.recent.values()], t); return this._output(obs); }
        this._resample();
        return out;
      }
      return this._output(obs);
    }

    // log-likelihood of one range for a tag at (x, y); `blur` widens the noise
    _score({ a, d }, x, y, blur) {
      const c = this.cfg, s = a.sigma * blur;
      const e = d - Math.hypot(x - a.x, y - a.y, a.dz);
      const clear = Math.exp(-0.5 * (e / s) ** 2) / (2.5066 * s);
      // delayed: flat from 0 to maxDelay, with soft edges
      const ramp = 1 / (1 + Math.exp(-1.7 * e / s));
      const tail = e > c.maxDelay ? Math.exp(-(e - c.maxDelay) / 0.5) : 1;
      const late = ramp * tail / c.maxDelay;
      const pLate = pathBlocked(x, y, c.tagHeight, a, c.fixtures) ? 1 - c.mapMiss : c.surprise;
      return Math.log((1 - pLate) * clear + pLate * late + 1e-4);
    }
    _scoreAll(obs, x, y, blur) { let l = 0; for (const o of obs) l += this._score(o, x, y, blur); return l; }

    // Search the whole floor plus the points where pairs of ranges cross.
    _start(obs, t) {
      const c = this.cfg, as = [...this.anchorById.values()], m = c.margin, seeds = [];
      const xs = as.map((a) => a.x), ys = as.map((a) => a.y);
      const x0 = Math.min(...xs) - m, x1 = Math.max(...xs) + m, y0 = Math.min(...ys) - m, y1 = Math.max(...ys) + m;
      const add = (x, y) => { if (!inside(x, y, c.fixtures)) seeds.push({ x, y, l: this._scoreAll(obs, x, y, 3) }); };
      for (let i = 0; i < 3000; i++) add(x0 + (x1 - x0) * this._rand(), y0 + (y1 - y0) * this._rand());
      for (let i = 0; i < obs.length; i++) for (let j = i + 1; j < obs.length; j++) {
        const flat = [obs[i], obs[j]].map((o) => P.floorRange(o.d, o.a.dz));
        const s = P.multilaterate([obs[i].a, obs[j].a], flat);
        if (!s.ok) continue;
        for (const p of [s, s.alt]) {
          if (p.x < x0 || p.x > x1 || p.y < y0 || p.y > y1) continue;
          for (let k = 0; k < 20; k++) add(p.x + 0.2 * this._normal(), p.y + 0.2 * this._normal());
        }
      }
      const top = seeds.reduce((b, s) => Math.max(b, s.l), -Infinity);
      this.parts = seeds.map((s) => ({ x: s.x, y: s.y, vx: 0, vy: 0, w: Math.exp(s.l - top) }));
      this._normalise();
      this._resample(true);
      for (const p of this.parts) {
        const x = p.x + 0.1 * this._normal(), y = p.y + 0.1 * this._normal();
        if (!inside(x, y, c.fixtures)) { p.x = x; p.y = y; }
        p.vx = 0.6 * this._normal(); p.vy = 0.6 * this._normal();
      }
      this.t = this.tUsed = t; this.rival = 0;
    }

    _move(dt) {
      if (dt === 0) return;
      const c = this.cfg, keep = Math.exp(-dt / c.velocityTau), kick = Math.sqrt(c.q * dt);
      for (const p of this.parts) {
        const vx = p.vx * keep + kick * this._normal(), vy = p.vy * keep + kick * this._normal();
        const x = p.x + (p.vx + vx) / 2 * dt, y = p.y + (p.vy + vy) / 2 * dt;
        const hit = c.fixtures.some((f) => pathHits(p.x, p.y, 0, { x, y }, f));
        if (hit) { p.vx = 0.3 * this._normal(); p.vy = 0.3 * this._normal(); p.w *= 0.2; }
        else { p.x = x; p.y = y; p.vx = vx; p.vy = vy; }
      }
      this._normalise();
    }

    _weigh(obs, blur) {
      const l = this.parts.map((p) => this._scoreAll(obs, p.x, p.y, blur));
      const top = l.reduce((a, b) => Math.max(a, b), -Infinity);
      this.parts.forEach((p, i) => { p.w *= Math.exp(l[i] - top); });
      this._normalise();
    }

    // If a fresh solve keeps explaining the ranges much better than the track
    // does, the track is lost.
    _rivalWins(obs, out) {
      const r = [...this.recent.values()];
      if (r.length < 3) return false;
      const fix = P.robustLocate(r.map((o) => o.a), r.map((o) => o.d), { sigma: this.cfg.sigma });
      const here = this.est;
      const better = fix.ok && fix.consistent && Math.hypot(fix.x - here.x, fix.y - here.y) > 0.5
        && !inside(fix.x, fix.y, this.cfg.fixtures)
        && this._scoreAll(obs, fix.x, fix.y, 1) > this._scoreAll(obs, here.x, here.y, 1) + 4;
      this.rival = better ? this.rival + 1 : 0;
      return this.rival >= this.cfg.reacquireAfter;
    }

    _normalise() {
      let s = 0; for (const p of this.parts) s += p.w;
      const n = this.parts.length;
      for (const p of this.parts) p.w = s > 0 ? p.w / s : 1 / n;
    }

    // Systematic resampling, only when few particles carry most of the weight.
    _resample(force) {
      const N = this.cfg.particles;
      let ss = 0; for (const p of this.parts) ss += p.w * p.w;
      if (!force && 1 / ss > N / 2) return;
      const out = [], step = 1 / N;
      let u = this._rand() * step, acc = this.parts[0].w, i = 0;
      for (let k = 0; k < N; k++, u += step) {
        while (u > acc && i < this.parts.length - 1) acc += this.parts[++i].w;
        const p = this.parts[i];
        out.push({ x: p.x, y: p.y, vx: p.vx, vy: p.vy, w: step });
      }
      this.parts = out;
    }

    _output(obs) {
      let x = 0, y = 0, vx = 0, vy = 0;
      for (const p of this.parts) { x += p.w * p.x; y += p.w * p.y; vx += p.w * p.vx; vy += p.w * p.vy; }
      // Guesses on both sides of a shelf average to a point inside it.
      if (inside(x, y, this.cfg.fixtures)) {
        let best = Infinity, at = null;
        for (const p of this.parts) {
          const d = Math.hypot(p.x - x, p.y - y) / Math.sqrt(p.w + 1e-9);
          if (d < best) { best = d; at = p; }
        }
        x = at.x; y = at.y;
      }
      this.est = { x, y };
      const byDist = this.parts.map((p) => [Math.hypot(p.x - x, p.y - y), p.w]).sort((a, b) => a[0] - b[0]);
      let acc = 0, r95 = 0;
      for (const [d, w] of byDist) { acc += w; r95 = d; if (acc >= 0.95) break; }

      const used = [], rejected = [], blocked = [];
      let ss = 0;
      for (const o of obs) {
        const e = o.d - Math.hypot(x - o.a.x, y - o.a.y, o.a.dz);
        if (Math.abs(e) < 3 * o.a.sigma) { used.push(o.a); ss += e * e; } else rejected.push(o.a.id);
        if (pathBlocked(x, y, this.cfg.tagHeight, o.a, this.cfg.fixtures)) blocked.push(o.a.id);
      }
      const p = this.calibration.forward({ x, y }), q = this.calibration.forward({ x: x + vx, y: y + vy });
      return {
        ok: true, x: p.x, z: p.y, vx: q.x - p.x, vz: q.y - p.y,
        accuracy: r95 * (this.calibration.params.scale || 1),
        residual: used.length ? Math.sqrt(ss / used.length) : NaN,
        gdop: P.gdop(used, { x, y }),
        nAnchors: obs.length, used: used.map((a) => a.id), rejected, blocked, coasting: obs.length === 0,
      };
    }

    _rand() {   // mulberry32: repeatable runs for the same seed
      const s = this.seed = (this.seed + 0x6D2B79F5) >>> 0;
      let r = Math.imul(s ^ (s >>> 15), 1 | s);
      r = (r + Math.imul(r ^ (r >>> 7), 61 | r)) ^ r;
      return ((r ^ (r >>> 14)) >>> 0) / 4294967296;
    }
    _normal() { return Math.sqrt(-2 * Math.log(1 - this._rand())) * Math.cos(2 * Math.PI * this._rand()); }
  }

  return { MapTracker, pathBlocked };
});
