/* =============================================================================
 * survey.js  —  setting up an installation
 *
 *   surveyAnchors    anchor positions from the distances between anchors
 *   fitTransform     best rotation + shift between two sets of matched points
 *   calibrateRanges  each anchor's constant offset and noise, from readings
 *                    taken at known spots
 *
 * No dependencies.
 * ========================================================================== */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./positioning.js'));
  else Object.assign(root.IndoorPositioning, factory(root.IndoorPositioning));
})(typeof self !== 'undefined' ? self : this, function (P) {
  'use strict';

  /* Least-squares similarity transform taking src[i] onto tgt[i], for two or
   * more points. The returned object works as a Pipeline/tracker calibration.
   * allowMirror also tries flipping the points over; that needs three or more
   * points that are not in a line, otherwise both ways fit equally well. */
  function fitTransform(src, tgt, opts) {
    opts = opts || {};
    const n = src.length;
    if (n < 2 || n !== tgt.length) throw new Error('fitTransform needs at least 2 matched points');
    const mean = (ps) => ({ x: ps.reduce((s, p) => s + p.x, 0) / n, y: ps.reduce((s, p) => s + p.y, 0) / n });
    const ms = mean(src), mt = mean(tgt);
    const fit = (m) => {   // m = -1 flips y first
      let a = 0, b = 0, ss = 0;
      for (let i = 0; i < n; i++) {
        const sx = src[i].x - ms.x, sy = m * (src[i].y - ms.y), tx = tgt[i].x - mt.x, ty = tgt[i].y - mt.y;
        a += sx * tx + sy * ty; b += sx * ty - sy * tx; ss += sx * sx + sy * sy;
      }
      if (ss < 1e-12) throw new Error('fitTransform: the points are all in one place');
      const ang = Math.atan2(b, a), c = Math.cos(ang), s = Math.sin(ang);
      const scale = opts.allowScale ? Math.hypot(a, b) / ss : 1;
      const forward = (p) => {
        const dx = p.x - ms.x, dy = m * (p.y - ms.y);
        return { x: mt.x + scale * (c * dx - s * dy), y: mt.y + scale * (s * dx + c * dy) };
      };
      const inverse = (q) => {
        const dx = (q.x - mt.x) / scale, dy = (q.y - mt.y) / scale;
        return { x: ms.x + c * dx + s * dy, y: ms.y + m * (-s * dx + c * dy) };
      };
      let e = 0;
      for (let i = 0; i < n; i++) { const p = forward(src[i]); e += (p.x - tgt[i].x) ** 2 + (p.y - tgt[i].y) ** 2; }
      return { forward, inverse, params: { scale, angleDeg: ang * 180 / Math.PI, mirrored: m < 0 }, residual: Math.sqrt(e / n) };
    };
    const straight = fit(1);
    if (!opts.allowMirror) return straight;
    const flipped = fit(-1);
    return flipped.residual < straight.residual - 1e-9 ? flipped : straight;
  }

  /* Anchor positions from anchor-to-anchor distances.
   *   pairs:   [{a, b, d}]  ids and straight-line distance in metres. Repeated
   *            readings of a pair are averaged; some pairs may be missing.
   *   heights: {id: z}      optional
   *   known:   [{id, x, y}] optional, two or more anchors whose place on the map
   *            is known. With exactly two, the layout could be mirrored across
   *            the line between them: pass mirror: true if it comes out flipped.
   * Without `known`, the first anchor is the origin, the second lies along +x
   * and the third has y >= 0.
   * Returns {anchors, residual, ambiguous, placementResidual}. ambiguous means a
   * clearly different layout fits the distances about as well: measure more pairs. */
  function surveyAnchors({ pairs, heights, known, mirror }) {
    heights = heights || {};
    const ids = [...new Set(pairs.flatMap((p) => [p.a, p.b]))], n = ids.length;
    if (n < 3) throw new Error('surveyAnchors needs at least 3 anchors');
    const index = new Map(ids.map((id, i) => [id, i]));
    const sums = new Map();
    for (const { a, b, d } of pairs) {
      if (a === b || !(d > 0)) throw new Error(`bad distance between ${a} and ${b}`);
      const i = Math.min(index.get(a), index.get(b)), j = Math.max(index.get(a), index.get(b));
      const s = sums.get(i * n + j) || { i, j, sum: 0, count: 0 };
      s.sum += P.floorRange(d, (heights[a] || 0) - (heights[b] || 0)); s.count++;
      sums.set(i * n + j, s);
    }
    const links = [...sums.values()].map((s) => ({ i: s.i, j: s.j, d: s.sum / s.count }));
    const near = ids.map(() => []);
    for (const l of links) { near[l.i].push({ k: l.j, d: l.d }); near[l.j].push({ k: l.i, d: l.d }); }

    const rms = (p) => Math.sqrt(links.reduce((s, l) => s + (Math.hypot(p[l.i].x - p[l.j].x, p[l.i].y - p[l.j].y) - l.d) ** 2, 0) / links.length);
    const size = Math.max(...links.map((l) => l.d)), rand = random(1), found = [];
    for (let start = 0; start < 60; start++) {
      const p = ids.map(() => ({ x: size * rand(), y: size * rand() }));
      // Move each anchor to where its neighbours, on average, say it should be.
      // Every step lowers the misfit; random starts avoid folded layouts.
      for (let it = 0; it < 3000; it++) {
        let moved = 0;
        for (let i = 0; i < n; i++) {
          let x = 0, y = 0;
          for (const { k, d } of near[i]) {
            const dx = p[i].x - p[k].x, dy = p[i].y - p[k].y, r = Math.hypot(dx, dy) || 1e-9;
            x += p[k].x + d * dx / r; y += p[k].y + d * dy / r;
          }
          x /= near[i].length; y /= near[i].length;
          moved = Math.max(moved, Math.hypot(x - p[i].x, y - p[i].y));
          p[i] = { x, y };
        }
        if (moved < 1e-7) break;
      }
      found.push({ p, rms: rms(p) });
    }
    found.sort((a, b) => a.rms - b.rms);
    const best = found[0];
    // Same distances, different shape? Compare every pair, measured or not.
    const differs = (q) => {
      for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
        const d1 = Math.hypot(best.p[i].x - best.p[j].x, best.p[i].y - best.p[j].y);
        if (Math.abs(d1 - Math.hypot(q[i].x - q[j].x, q[i].y - q[j].y)) > 0.5) return true;
      }
      return false;
    };
    const ambiguous = found.some((f) => f.rms < Math.max(2 * best.rms, 0.05) && differs(f.p));

    let place, placementResidual = 0;
    if (known && known.length) {
      const k = known.filter((a) => index.has(a.id));
      if (k.length < 2) throw new Error('need at least 2 known anchors, or none');
      const src = k.map((a) => best.p[index.get(a.id)]);
      let fit = fitTransform(src, k, { allowMirror: k.length > 2 });
      if (mirror) {
        const flip = (p) => ({ x: p.x, y: -p.y }), f = fitTransform(src.map(flip), k);
        fit = { forward: (p) => f.forward(flip(p)), residual: f.residual };
      }
      place = fit.forward; placementResidual = fit.residual;
    } else {
      const [o, u, v] = best.p, r = Math.hypot(u.x - o.x, u.y - o.y) || 1e-9;
      const c = (u.x - o.x) / r, s = (u.y - o.y) / r;
      const side = (v.y - o.y) * c - (v.x - o.x) * s < 0 ? -1 : 1;
      place = (p) => ({ x: (p.x - o.x) * c + (p.y - o.y) * s, y: side * ((p.y - o.y) * c - (p.x - o.x) * s) });
    }
    const anchors = ids.map((id, i) => {
      const q = place(best.p[i]);
      return heights[id] == null ? { id, x: q.x, y: q.y } : { id, x: q.x, y: q.y, z: heights[id] };
    });
    return { anchors, residual: best.rms, ambiguous, placementResidual };
  }

  /* Each anchor's constant range offset and noise.
   *   samples: [{x, y, ranges: [{id, d}]}]  readings with the tag at known spots
   * Uses medians, so the odd blocked reading does little harm; take most of the
   * readings with a clear view. Returns {id: {offset, sigma, n}}. Copy offset and
   * sigma onto the anchors and the trackers will use them. */
  function calibrateRanges(anchors, samples, opts) {
    const tagHeight = (opts && opts.tagHeight) || 0, errs = new Map(anchors.map((a) => [a.id, []]));
    for (const s of samples) for (const r of s.ranges) {
      const a = anchors.find((b) => b.id === r.id);
      if (a) errs.get(a.id).push(r.d - Math.hypot(s.x - a.x, s.y - a.y, a.z == null ? 0 : a.z - tagHeight));
    }
    const median = (v) => { const s = v.slice().sort((a, b) => a - b), m = s.length >> 1; return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; };
    const out = {};
    for (const [id, e] of errs) {
      if (!e.length) continue;
      const offset = median(e);
      // 1.4826 turns a median deviation into a gaussian sigma; 2 cm floor
      out[id] = { offset, sigma: Math.max(0.02, 1.4826 * median(e.map((v) => Math.abs(v - offset)))), n: e.length };
    }
    return out;
  }

  function random(seed) { let s = seed; return () => (s = (s * 16807) % 2147483647) / 2147483647; }

  return { fitTransform, surveyAnchors, calibrateRanges };
});
