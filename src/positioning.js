/* =============================================================================
 * positioning.js  —  UWB indoor positioning core
 *
 * Pure, dependency-free math. Runs identically in Node (server) and the browser
 * (the single-file app can inline this). No imports, no globals leaked except
 * the single export object.
 *
 * Pipeline:  anchor ranges  ->  multilaterate (u,v in anchor frame)
 *                            ->  calibrate     (x,z in map frame)
 *                            ->  filter        (smoothed x,z)
 *
 * Map frame convention (matches the app): x = horizontal, z = depth,
 * meters, origin at the receiving point. UWB solves a 2D (u,v); calibration
 * maps that plane onto (x,z). If you measure anchor positions directly in
 * map metres, calibration is identity and this step is a no-op.
 *
 * Tested by test/positioning.test.js (node --test).
 * ========================================================================== */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.IndoorPositioning = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  /* ---- tiny matrix helpers (only what Kalman + solves need) ------------- */
  const M = {
    zeros: (r, c) => Array.from({ length: r }, () => new Array(c).fill(0)),
    eye: (n) => { const m = M.zeros(n, n); for (let i = 0; i < n; i++) m[i][i] = 1; return m; },
    T: (A) => A[0].map((_, j) => A.map((row) => row[j])),
    mul: (A, B) => {
      const r = A.length, c = B[0].length, k = B.length, out = M.zeros(r, c);
      for (let i = 0; i < r; i++) for (let j = 0; j < c; j++) {
        let s = 0; for (let t = 0; t < k; t++) s += A[i][t] * B[t][j]; out[i][j] = s;
      }
      return out;
    },
    add: (A, B) => A.map((row, i) => row.map((v, j) => v + B[i][j])),
    sub: (A, B) => A.map((row, i) => row.map((v, j) => v - B[i][j])),
    // Gauss-Jordan inverse with partial pivoting (used for <=4x4).
    inv: (A) => {
      const n = A.length;
      const aug = A.map((row, i) => row.concat(M.eye(n)[i]));
      for (let col = 0; col < n; col++) {
        let piv = col;
        for (let r = col + 1; r < n; r++) if (Math.abs(aug[r][col]) > Math.abs(aug[piv][col])) piv = r;
        if (Math.abs(aug[piv][col]) < 1e-12) return null; // singular
        [aug[col], aug[piv]] = [aug[piv], aug[col]];
        const d = aug[col][col];
        for (let j = 0; j < 2 * n; j++) aug[col][j] /= d;
        for (let r = 0; r < n; r++) {
          if (r === col) continue;
          const f = aug[r][col];
          for (let j = 0; j < 2 * n; j++) aug[r][j] -= f * aug[col][j];
        }
      }
      return aug.map((row) => row.slice(n));
    },
  };

  /* ---- 2x2 linear solve (direct, for the multilateration front-end) ----- */
  function solve2x2(a, b, c, d, e, f) {
    // [a b][x]=[e]
    // [c d][y] [f]
    const det = a * d - b * c;
    if (Math.abs(det) < 1e-12) return null;
    return { x: (e * d - b * f) / det, y: (a * f - e * c) / det };
  }

  /* =======================================================================
   * MULTILATERATION
   * anchors: [{x, y}], ranges: [number] (same order). Returns {x,y,ok,...}.
   * Linear least-squares initial guess, then Gauss-Newton refinement on the
   * true nonlinear residual r_i = ||p - a_i|| - d_i.
   * Handles the exactly-2-anchor case via circle intersection + a hint.
   * ==================================================================== */
  function multilaterate(anchors, ranges, opts) {
    opts = opts || {};
    const hint = opts.hint || null;      // {x,y} previous estimate, disambiguates 2-anchor
    const maxIter = opts.maxIter || 12;

    const pts = [], ds = [];
    for (let i = 0; i < anchors.length; i++) {
      if (anchors[i] && Number.isFinite(ranges[i]) && ranges[i] >= 0) {
        pts.push(anchors[i]); ds.push(ranges[i]);
      }
    }
    const n = pts.length;
    if (n < 2) return { ok: false, reason: 'need >=2 ranges', nAnchors: n };
    if (n === 2) return twoAnchor(pts, ds, hint);

    // --- linear init: subtract anchor-0 equation from the rest ---
    const x0 = pts[0].x, y0 = pts[0].y, d0 = ds[0];
    // Normal equations A^T A [x,y] = A^T b, accumulated directly (A is (n-1)x2).
    let Saa = 0, Sab = 0, Sbb = 0, Sae = 0, Sbe = 0;
    for (let i = 1; i < n; i++) {
      const ax = 2 * (pts[i].x - x0), ay = 2 * (pts[i].y - y0);
      const be = (pts[i].x * pts[i].x + pts[i].y * pts[i].y - x0 * x0 - y0 * y0)
               - (ds[i] * ds[i] - d0 * d0);
      Saa += ax * ax; Sab += ax * ay; Sbb += ay * ay; Sae += ax * be; Sbe += ay * be;
    }
    let sol = solve2x2(Saa, Sab, Sab, Sbb, Sae, Sbe);
    let p = sol ? { x: sol.x, y: sol.y } : (hint || { x: x0, y: y0 });

    // --- Gauss-Newton refinement on the nonlinear residual ---
    for (let it = 0; it < maxIter; it++) {
      let JTJ00 = 0, JTJ01 = 0, JTJ11 = 0, JTr0 = 0, JTr1 = 0, cost = 0;
      for (let i = 0; i < n; i++) {
        const dx = p.x - pts[i].x, dy = p.y - pts[i].y;
        const rng = Math.hypot(dx, dy) || 1e-9;
        const r = rng - ds[i];
        const jx = dx / rng, jy = dy / rng;
        JTJ00 += jx * jx; JTJ01 += jx * jy; JTJ11 += jy * jy;
        JTr0 += jx * r; JTr1 += jy * r; cost += r * r;
      }
      // Levenberg-ish damping keeps it stable with noisy / near-collinear anchors.
      const lambda = 1e-9 * (JTJ00 + JTJ11);
      const step = solve2x2(JTJ00 + lambda, JTJ01, JTJ01, JTJ11 + lambda, JTr0, JTr1);
      if (!step) break;
      p = { x: p.x - step.x, y: p.y - step.y };
      if (Math.abs(step.x) < 1e-6 && Math.abs(step.y) < 1e-6) break;
    }

    // residual RMS = how well the solved point agrees with the measured ranges
    let ss = 0;
    for (let i = 0; i < n; i++) {
      const r = Math.hypot(p.x - pts[i].x, p.y - pts[i].y) - ds[i];
      ss += r * r;
    }
    const residual = Math.sqrt(ss / n);
    return { ok: true, x: p.x, y: p.y, residual, nAnchors: n, gdop: gdop(pts, p) };
  }

  // Two-range fallback: intersect the two circles; pick the root nearer the hint.
  function twoAnchor(pts, ds, hint) {
    const [A, B] = pts, [r0, r1] = ds;
    const dx = B.x - A.x, dy = B.y - A.y, D = Math.hypot(dx, dy);
    if (D < 1e-9) return { ok: false, reason: 'coincident anchors', nAnchors: 2 };
    let a = (r0 * r0 - r1 * r1 + D * D) / (2 * D);
    const h2 = r0 * r0 - a * a;
    const h = Math.sqrt(Math.max(0, h2)); // clamp: noisy ranges may not quite meet
    const mx = A.x + a * dx / D, my = A.y + a * dy / D;
    const ox = -dy / D * h, oy = dx / D * h;
    const c1 = { x: mx + ox, y: my + oy }, c2 = { x: mx - ox, y: my - oy };
    let p = c1;
    if (hint) {
      const d1 = Math.hypot(c1.x - hint.x, c1.y - hint.y);
      const d2 = Math.hypot(c2.x - hint.x, c2.y - hint.y);
      p = d2 < d1 ? c2 : c1;
    }
    return { ok: true, x: p.x, y: p.y, residual: Math.max(0, -h2 > 0 ? Math.sqrt(-h2) : 0),
             nAnchors: 2, gdop: NaN, ambiguous: !hint, alt: (p === c1 ? c2 : c1) };
  }

  // Geometric dilution of precision: how much range noise blows up into position
  // noise given the anchor geometry. Lower is better; >6 is poor.
  function gdop(pts, p) {
    let JTJ00 = 0, JTJ01 = 0, JTJ11 = 0;
    for (let i = 0; i < pts.length; i++) {
      const dx = p.x - pts[i].x, dy = p.y - pts[i].y, rng = Math.hypot(dx, dy) || 1e-9;
      const jx = dx / rng, jy = dy / rng;
      JTJ00 += jx * jx; JTJ01 += jx * jy; JTJ11 += jy * jy;
    }
    const inv = M.inv([[JTJ00, JTJ01], [JTJ01, JTJ11]]);
    if (!inv) return Infinity;
    return Math.sqrt(inv[0][0] + inv[1][1]);
  }

  /* =======================================================================
   * ROBUST SOLVE  —  same job as multilaterate(), but survives blocked paths.
   *
   * When a shelf or a person blocks the direct path, the radio times a longer
   * path, so the range comes out too long, never too short. Plain least squares
   * spreads that error into the fix. Here every pair of ranges proposes
   * candidate points, each candidate is scored against all ranges with a cost
   * that stops growing for outliers, and the winner is refined on the ranges
   * that agree with it. One bad range needs three good ones to be found out.
   *
   * anchors: [{x, y, dz}], dz = anchor height minus tag height (default 0).
   * ranges are straight-line distances; heights are handled in the model.
   * Returns multilaterate()'s fields plus used / rejected (indices into the
   * input) and consistent (false when no three ranges agree).
   * ==================================================================== */
  function robustLocate(anchors, ranges, opts) {
    opts = opts || {};
    const sigma = opts.sigma || 0.10, hint = opts.hint || null;
    const obs = [];
    for (let i = 0; i < anchors.length; i++) {
      const a = anchors[i], d = ranges[i];
      if (a && Number.isFinite(d) && d >= 0) obs.push({ i, x: a.x, y: a.y, dz: a.dz || 0, d, flat: floorRange(d, a.dz) });
    }
    const n = obs.length;
    const excess = (o, p) => (o.d - Math.hypot(p.x - o.x, p.y - o.y, o.dz)) / sigma;
    const plain = multilaterate(obs, obs.map((o) => o.flat), { hint });
    if (!plain.ok || n < 3) return Object.assign(plain, { used: obs.map((o) => o.i), rejected: [], consistent: plain.ok });

    // Too long is cheap (blocked path), too short is expensive (not physical).
    const cost = (p) => {
      let c = 0;
      for (const o of obs) { const e = excess(o, p); c += Math.min(e * e, e > 0 ? 9 : 25); }
      if (hint) c += Math.min(1, ((p.x - hint.x) ** 2 + (p.y - hint.y) ** 2) / 4);
      return c;
    };
    let best = plain, bestCost = cost(plain);
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
      const s = twoAnchor([obs[i], obs[j]], [obs[i].flat, obs[j].flat], null);
      if (!s.ok) continue;
      for (const p of [s, s.alt]) { const c = cost(p); if (c < bestCost) { best = p; bestCost = c; } }
    }

    // Refine on the ranges that agree, then re-check which ones those are.
    let p = { x: best.x, y: best.y }, used = [];
    for (let round = 0; round < 4; round++) {
      const next = obs.filter((o) => Math.abs(excess(o, p)) < 3);
      if (next.length < 3 || (round && next.length === used.length && next.every((o, k) => o === used[k]))) break;
      used = next;
      p = refine(used, p);
    }
    const consistent = used.length >= 3;
    if (!consistent) { used = obs; p = { x: plain.x, y: plain.y }; }
    let ss = 0;
    for (const o of used) ss += (excess(o, p) * sigma) ** 2;
    return { ok: true, x: p.x, y: p.y, residual: Math.sqrt(ss / used.length), nAnchors: n, gdop: gdop(used, p),
             used: used.map((o) => o.i), rejected: obs.filter((o) => !used.includes(o)).map((o) => o.i), consistent };
  }

  // Gauss-Newton on straight-line ranges with known height differences.
  function refine(obs, p) {
    for (let it = 0; it < 12; it++) {
      let a = 0, b = 0, c = 0, g0 = 0, g1 = 0;
      for (const o of obs) {
        const dx = p.x - o.x, dy = p.y - o.y, rng = Math.hypot(dx, dy, o.dz) || 1e-9;
        const jx = dx / rng, jy = dy / rng, r = rng - o.d;
        a += jx * jx; b += jx * jy; c += jy * jy; g0 += jx * r; g1 += jy * r;
      }
      const lambda = 1e-6 * (a + c);
      const s = solve2x2(a + lambda, b, b, c + lambda, g0, g1);
      if (!s) break;
      p = { x: p.x - s.x, y: p.y - s.y };
      if (Math.hypot(s.x, s.y) < 1e-6) break;
    }
    return p;
  }

  // Straight-line range to distance along the floor, for an anchor dz higher.
  function floorRange(d, dz) { return dz ? Math.sqrt(Math.max(0, d * d - dz * dz)) : d; }

  /* =======================================================================
   * CALIBRATION  —  2-point similarity (rotation + translation [+ scale])
   * mapping the anchor/UWB frame onto map metres.
   *
   * You stand a tag at two surveyed spots whose map (x,z) you know, read
   * the raw UWB (u,v) the solver reports at each, and pass both pairs here.
   *   src = UWB frame points, tgt = Map frame points.
   * allowScale=true also absorbs a small uniform range bias; keep false if you
   * trust the metric scale and only need to rotate/translate.
   * ==================================================================== */
  function makeCalibration(src1, tgt1, src2, tgt2, allowScale) {
    const sVx = src2.x - src1.x, sVy = src2.y - src1.y;
    const tVx = tgt2.x - tgt1.x, tVy = tgt2.y - tgt1.y;
    const sLen = Math.hypot(sVx, sVy) || 1e-9;
    const tLen = Math.hypot(tVx, tVy) || 1e-9;
    const scale = allowScale ? tLen / sLen : 1;
    const ang = Math.atan2(tVy, tVx) - Math.atan2(sVy, sVx);
    const c = Math.cos(ang), s = Math.sin(ang);
    const forward = (p) => {
      const dx = p.x - src1.x, dy = p.y - src1.y;
      return {
        x: tgt1.x + scale * (c * dx - s * dy),
        y: tgt1.y + scale * (s * dx + c * dy),
      };
    };
    const inverse = (q) => {
      const dx = (q.x - tgt1.x) / scale, dy = (q.y - tgt1.y) / scale;
      return { x: src1.x + (c * dx + s * dy), y: src1.y + (-s * dx + c * dy) };
    };
    return { forward, inverse, params: { scale, angleDeg: ang * 180 / Math.PI } };
  }
  const identityCalibration = { forward: (p) => ({ x: p.x, y: p.y }),
                                inverse: (q) => ({ x: q.x, y: q.y }),
                                params: { scale: 1, angleDeg: 0 } };

  /* =======================================================================
   * FILTERS  —  kill UWB jitter without adding lag you can feel.
   * ==================================================================== */

  // Exponential moving average. Simplest; fixed smoothing, some lag.
  class EMA {
    constructor(alpha) { this.a = alpha == null ? 0.35 : alpha; this.y = null; }
    update(p) {
      if (!this.y) { this.y = { x: p.x, y: p.y }; return this.y; }
      this.y = { x: this.a * p.x + (1 - this.a) * this.y.x,
                 y: this.a * p.y + (1 - this.a) * this.y.y };
      return this.y;
    }
    reset() { this.y = null; }
  }

  // One-Euro filter (Casiez et al.). Adaptive: smooths hard when still, opens up
  // when moving, so it removes jitter without the lag a fixed low-pass adds.
  // Excellent default for a "you are here" dot.
  class OneEuroAxis {
    constructor(minCutoff, beta, dCutoff) {
      this.minCutoff = minCutoff; this.beta = beta; this.dCutoff = dCutoff;
      this.xPrev = null; this.dxPrev = 0; this.tPrev = null;
    }
    static alpha(cutoff, dt) { const tau = 1 / (2 * Math.PI * cutoff); return 1 / (1 + tau / dt); }
    update(x, t) {
      if (this.xPrev == null) { this.xPrev = x; this.tPrev = t; return x; }
      const dt = Math.max(1e-3, t - this.tPrev);
      const dx = (x - this.xPrev) / dt;
      const aD = OneEuroAxis.alpha(this.dCutoff, dt);
      const dxHat = aD * dx + (1 - aD) * this.dxPrev;
      const cutoff = this.minCutoff + this.beta * Math.abs(dxHat);
      const a = OneEuroAxis.alpha(cutoff, dt);
      const xHat = a * x + (1 - a) * this.xPrev;
      this.xPrev = xHat; this.dxPrev = dxHat; this.tPrev = t;
      return xHat;
    }
  }
  class OneEuro {
    constructor(cfg) {
      cfg = cfg || {};
      const mk = () => new OneEuroAxis(cfg.minCutoff == null ? 1.0 : cfg.minCutoff,
                                       cfg.beta == null ? 0.15 : cfg.beta,
                                       cfg.dCutoff == null ? 1.0 : cfg.dCutoff);
      this.fx = mk(); this.fy = mk();
    }
    update(p, t) { return { x: this.fx.update(p.x, t), y: this.fy.update(p.y, t) }; }
    reset() { const c = { minCutoff: this.fx.minCutoff, beta: this.fx.beta, dCutoff: this.fx.dCutoff };
              this.fx = new OneEuroAxis(c.minCutoff, c.beta, c.dCutoff);
              this.fy = new OneEuroAxis(c.minCutoff, c.beta, c.dCutoff); }
  }

  // Constant-velocity Kalman filter, state [x, y, vx, vy]. Predicts through
  // dropped/late samples, which OneEuro/EMA can't. Tune q (process/agility) up
  // for a quick worker, r (measurement noise, ~UWB sigma^2) up for jitterier rigs.
  class KalmanCV {
    constructor(cfg) {
      cfg = cfg || {};
      this.q = cfg.q == null ? 0.5 : cfg.q;          // process noise density
      this.r = cfg.r == null ? 0.05 : cfg.r;          // meas variance (m^2), ~sigma^2
      this.x = null;                                  // state vector 4x1
      this.P = null;                                  // covariance 4x4
      this.tPrev = null;
    }
    update(p, t) {
      if (!this.x) {
        this.x = [[p.x], [p.y], [0], [0]];
        this.P = M.mul(M.eye(4), [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]).map(r=>r.slice());
        for (let i = 0; i < 4; i++) this.P[i][i] = 1;
        this.tPrev = t;
        return { x: p.x, y: p.y };
      }
      const dt = Math.max(1e-3, t - this.tPrev); this.tPrev = t;
      const F = [[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]];
      // Q for constant-velocity (white-noise acceleration) model.
      const q = this.q, dt2 = dt*dt, dt3 = dt2*dt/2, dt4 = dt2*dt2/4;
      const Q = [[dt4*q,0,dt3*q,0],[0,dt4*q,0,dt3*q],[dt3*q,0,dt2*q,0],[0,dt3*q,0,dt2*q]];
      // predict
      this.x = M.mul(F, this.x);
      this.P = M.add(M.mul(M.mul(F, this.P), M.T(F)), Q);
      // update with position measurement H = [[1,0,0,0],[0,1,0,0]]
      const H = [[1,0,0,0],[0,1,0,0]];
      const R = [[this.r,0],[0,this.r]];
      const z = [[p.x],[p.y]];
      const y = M.sub(z, M.mul(H, this.x));
      const S = M.add(M.mul(M.mul(H, this.P), M.T(H)), R);
      const K = M.mul(M.mul(this.P, M.T(H)), M.inv(S));
      this.x = M.add(this.x, M.mul(K, y));
      this.P = M.mul(M.sub(M.eye(4), M.mul(K, H)), this.P);
      return { x: this.x[0][0], y: this.x[1][0] };
    }
    reset() { this.x = null; this.P = null; this.tPrev = null; }
  }

  function makeFilter(kind, cfg) {
    switch ((kind || 'oneeuro').toLowerCase()) {
      case 'none':    return { update: (p) => p, reset: () => {} };
      case 'ema':     return new EMA(cfg && cfg.alpha);
      case 'kalman':  return new KalmanCV(cfg);
      case 'oneeuro':
      default:        return new OneEuro(cfg);
    }
  }

  /* =======================================================================
   * PIPELINE  —  the object the server (and optionally the browser) drives.
   *
   *   const pos = new IndoorPositioning.Pipeline({
   *     anchors: [{id:1,x:0,y:0},{id:2,x:22,y:0},{id:3,x:0,y:16},{id:4,x:22,y:16}],
   *     calibration: null,               // or makeCalibration(...) result
   *     filter: 'oneeuro',               // 'oneeuro' | 'kalman' | 'ema' | 'none'
   *     filterCfg: {},
   *     solver: 'ls',                    // 'ls' | 'robust' (rejects blocked paths)
   *     tagHeight: 1.0                   // used with an anchor's z, if it has one
   *   });
   *   Anchors may also carry z (height, m) and offset (m, subtracted from its
   *   ranges; see survey.js). For the best tracking use RangeTracker (tracker.js).
   *   const out = pos.update([{id:1,d:9.2},{id:3,d:7.1},{id:4,d:15.0}], tSeconds);
   *   // out = { ok, x, z, raw:{x,z}, residual, gdop, nAnchors, accuracy }
   * ==================================================================== */
  class Pipeline {
    constructor(cfg) {
      cfg = cfg || {};
      this.tagHeight = cfg.tagHeight || 0;
      this.solver = cfg.solver || 'ls';
      this.sigma = cfg.sigma || 0.10;      // range noise the robust solver expects, m
      this.setAnchors(cfg.anchors || []);
      this.calibration = cfg.calibration || identityCalibration;
      this.filter = makeFilter(cfg.filter, cfg.filterCfg);
      this.last = null;                    // last raw solve, used as GN/2-anchor hint
      this.accBase = cfg.accuracyBase == null ? 0.10 : cfg.accuracyBase; // m
      this.accK = cfg.accuracyK == null ? 1.5 : cfg.accuracyK;
    }
    setAnchors(list) {
      this.anchorById = {};
      for (const a of list) {
        this.anchorById[a.id] = { x: a.x, y: a.y, offset: a.offset || 0,
                                  dz: a.z == null ? 0 : a.z - this.tagHeight };
      }
    }
    setCalibration(cal) { this.calibration = cal || identityCalibration; }

    update(rangeList, tSeconds) {
      const t = tSeconds == null ? Date.now() / 1000 : tSeconds;
      const anchors = [], ds = [];
      for (const r of rangeList || []) {
        const a = this.anchorById[r.id];
        if (a) { anchors.push(a); ds.push(r.d - a.offset); }
      }
      const sol = this.solver === 'robust'
        ? robustLocate(anchors, ds, { hint: this.last, sigma: this.sigma })
        : multilaterate(anchors, ds.map((d, i) => floorRange(d, anchors[i].dz)), { hint: this.last });
      if (!sol.ok) return { ok: false, reason: sol.reason, nAnchors: sol.nAnchors };
      this.last = { x: sol.x, y: sol.y };

      const w = this.calibration.forward({ x: sol.x, y: sol.y }); // -> map (x,z)
      const f = this.filter.update({ x: w.x, y: w.y }, t);

      // accuracy radius for the app's "accuracy circle" — heuristic from the
      // solve residual, inflated when geometry (GDOP) is poor.
      const g = Number.isFinite(sol.gdop) ? Math.min(sol.gdop, 8) : 3;
      const accuracy = this.accBase + this.accK * (sol.residual || 0) * (g / 2);

      return {
        ok: true,
        x: f.x, z: f.y,                 // the map uses z for the second axis
        raw: { x: w.x, z: w.y },
        residual: sol.residual, gdop: sol.gdop, nAnchors: sol.nAnchors,
        accuracy,
      };
    }
    reset() { this.filter.reset(); this.last = null; }
  }

  return {
    multilaterate, robustLocate, floorRange, gdop, makeCalibration, identityCalibration,
    EMA, OneEuro, KalmanCV, makeFilter, Pipeline, _M: M, _solve2x2: solve2x2,
  };
});
