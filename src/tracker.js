/* =============================================================================
 * tracker.js  —  tracks a tag directly from its ranges
 *
 * Pipeline (positioning.js) solves a position first and smooths it afterwards,
 * so it needs two or more ranges at once and one blocked anchor pulls the whole
 * fix. RangeTracker is an extended Kalman filter over [x, y, vx, vy] that takes
 * each range on its own:
 *
 *   - any number of ranges per update works, including one
 *   - a range is checked against where the tag should be before it is used, so a
 *     blocked path (range too long) is down-weighted or skipped
 *   - with no usable ranges it carries on along the last heading for a while,
 *     with a growing accuracy radius
 *
 * Same input and output shape as Pipeline.update(). No dependencies.
 * ========================================================================== */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./positioning.js'));
  else Object.assign(root.IndoorPositioning, factory(root.IndoorPositioning));
})(typeof self !== 'undefined' ? self : this, function (P) {
  'use strict';

  const DEFAULTS = {
    tagHeight: 0,      // m; only matters for anchors that have a z
    sigma: 0.10,       // m, range noise with a clear path (anchor.sigma overrides it)
    q: 0.6,            // m^2/s^3, how readily the tag changes velocity
    velocityTau: 4,    // s, velocity fades with this time constant
    maxCoast: 3,       // s without a usable range before the fix is dropped
    window: 0.6,       // s, how long a range counts when looking for a fresh fix
    reacquireAfter: 5, // updates that must disagree with the track before it jumps
  };

  class RangeTracker {
    constructor(cfg) {
      this.cfg = Object.assign({}, DEFAULTS, cfg);
      this.calibration = this.cfg.calibration || P.identityCalibration;
      this.setAnchors(this.cfg.anchors || []);
      this.reset();
    }

    setAnchors(list) {
      this.anchorById = new Map();
      for (const a of list) {
        this.anchorById.set(a.id, {
          id: a.id, x: a.x, y: a.y, dz: a.z == null ? 0 : a.z - this.cfg.tagHeight,
          offset: a.offset || 0, sigma: a.sigma || this.cfg.sigma,
        });
      }
    }

    reset() {
      this.s = null;             // state [x, y, vx, vy]
      this.C = null;             // covariance, 4x4
      this.t = null;             // time of the state
      this.tUsed = null;         // time of the last range that was used
      this.recent = new Map();   // latest range per anchor, for (re)acquiring
      this.disagree = 0;
      this.fit = 1;              // running mean of normalised innovation squared
    }

    update(rangeList, tSeconds) {
      const t = tSeconds == null ? Date.now() / 1000 : tSeconds;
      const obs = [];
      for (const r of rangeList || []) {
        const a = this.anchorById.get(r.id), d = a ? r.d - a.offset : NaN;
        if (Number.isFinite(d) && d > 0) { obs.push({ a, d }); this.recent.set(a.id, { a, d, t }); }
      }
      for (const [id, r] of this.recent) if (t - r.t > this.cfg.window) this.recent.delete(id);

      if (this.s && t - this.tUsed > this.cfg.maxCoast) this.s = null;
      if (!this.s) {
        const fix = this._solveRecent();
        if (!fix) return { ok: false, reason: 'need 3 ranges that agree to start', nAnchors: obs.length };
        this._start(fix, t);
        return this._output(obs, fix.usedIds, fix.rejectedIds);
      }

      this._predict(Math.max(0, t - this.t));
      this.t = Math.max(t, this.t);

      // Best-fitting range first, so good ranges sharpen the state before the
      // doubtful ones are judged against it.
      const used = [], rejected = [], queue = obs.slice();
      while (queue.length) {
        let k = 0, bestZ = Infinity;
        queue.forEach((o, i) => { const z = Math.abs(this._innovation(o).z); if (z < bestZ) { bestZ = z; k = i; } });
        const o = queue.splice(k, 1)[0];
        (this._correct(o) ? used : rejected).push(o.a.id);
      }
      if (used.length) this.tUsed = t;

      // Most ranges disagreeing for several updates means the track is wrong,
      // not the ranges: start again from a fresh solve if one is consistent.
      if (rejected.length && rejected.length >= used.length) {
        const fix = this._solveRecent();
        const off = fix ? Math.hypot(fix.x - this.s[0], fix.y - this.s[1]) : 0;
        this.disagree = off > 0.5 ? this.disagree + 1 : 0;
        if (this.disagree >= this.cfg.reacquireAfter) {
          this._start(fix, t);
          return this._output(obs, fix.usedIds, fix.rejectedIds);
        }
      } else if (used.length) this.disagree = 0;
      return this._output(obs, used, rejected);
    }

    _solveRecent() {
      const r = [...this.recent.values()];
      if (r.length < 3) return null;
      const fix = P.robustLocate(r.map((o) => o.a), r.map((o) => o.d),
        { sigma: this.cfg.sigma, hint: this.s ? { x: this.s[0], y: this.s[1] } : this.cfg.start });
      if (!fix.ok || !fix.consistent || !(fix.gdop < 10)) return null;
      fix.usedIds = fix.used.map((i) => r[i].a.id);
      fix.rejectedIds = fix.rejected.map((i) => r[i].a.id);
      return fix;
    }

    _start(fix, t) {
      const v = (2 * this.cfg.sigma * fix.gdop) ** 2;
      this.s = [fix.x, fix.y, 0, 0];
      this.C = [[v, 0, 0, 0], [0, v, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
      this.t = this.tUsed = t;
      this.disagree = 0; this.fit = 1;
    }

    _predict(dt) {
      if (dt === 0) return;
      const { _M: M } = P, tau = this.cfg.velocityTau;
      const e = Math.exp(-dt / tau), g = tau * (1 - e);
      const F = [[1, 0, g, 0], [0, 1, 0, g], [0, 0, e, 0], [0, 0, 0, e]];
      const q = this.cfg.q, a = q * dt ** 3 / 3, b = q * dt * dt / 2, c = q * dt;
      const Q = [[a, 0, b, 0], [0, a, 0, b], [b, 0, c, 0], [0, b, 0, c]];
      const [x, y, vx, vy] = this.s;
      this.s = [x + g * vx, y + g * vy, e * vx, e * vy];
      this.C = M.add(M.mul(M.mul(F, this.C), M.T(F)), Q);
    }

    // How far a range is from the predicted one, in standard deviations.
    // Positive means longer than expected.
    _innovation({ a, d }) {
      const dx = this.s[0] - a.x, dy = this.s[1] - a.y, rng = Math.hypot(dx, dy, a.dz) || 1e-9;
      const hx = dx / rng, hy = dy / rng, C = this.C;
      const CH = C.map((row) => row[0] * hx + row[1] * hy);
      const S0 = hx * CH[0] + hy * CH[1], R = a.sigma * a.sigma, nu = d - rng;
      return { nu, CH, S0, R, z: nu / Math.sqrt(S0 + R) };
    }

    _correct(o) {
      const { nu, CH, S0, R, z } = this._innovation(o);
      // Blocked paths only ever lengthen a range, so be stricter on that side.
      const soft = z > 0 ? 1.5 : 2.5, hard = z > 0 ? 4 : 6, az = Math.abs(z);
      if (az > hard) return false;
      const S = S0 + R * (az > soft ? (az / soft) ** 2 : 1);
      const K = CH.map((v) => v / S);
      this.s = this.s.map((v, i) => v + K[i] * nu);
      this.C = this.C.map((row, i) => row.map((v, j) => v - (K[i] * CH[j] + K[j] * CH[i]) / 2));
      this.fit += 0.05 * (z * z - this.fit);
      return true;
    }

    _output(obs, used, rejected) {
      const [x, y, vx, vy] = this.s, C = this.C;
      const p = this.calibration.forward({ x, y });
      const q = this.calibration.forward({ x: x + vx, y: y + vy });
      const mid = (C[0][0] + C[1][1]) / 2, half = Math.hypot((C[0][0] - C[1][1]) / 2, C[0][1]);
      // 95% radius: 2.45 sigma for a round error, 1.96 along the long axis of a
      // thin one, widened when the ranges fit worse than their stated noise.
      const r95 = Math.max(2.45 * Math.sqrt(mid), 1.96 * Math.sqrt(mid + half)) * Math.sqrt(Math.max(1, this.fit));
      let ss = 0;
      const ok = obs.filter((o) => used.includes(o.a.id));
      for (const o of ok) ss += (o.d - Math.hypot(x - o.a.x, y - o.a.y, o.a.dz)) ** 2;
      return {
        ok: true, x: p.x, z: p.y, vx: q.x - p.x, vz: q.y - p.y,
        accuracy: r95 * (this.calibration.params.scale || 1),
        residual: ok.length ? Math.sqrt(ss / ok.length) : NaN,
        gdop: P.gdop(ok.map((o) => o.a), { x, y }),
        nAnchors: obs.length, used, rejected, coasting: used.length === 0,
      };
    }
  }

  return { RangeTracker };
});
