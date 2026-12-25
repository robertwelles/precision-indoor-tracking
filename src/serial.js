/* =============================================================================
 * serial.js  —  reads range reports from text lines
 *
 * Two formats:
 *   AT+RANGE=tid:0,mask:0F,seq:12,range:(231,412,0,518,0,0,0,0),ancid:(0,1,-1,3,-1,-1,-1,-1)
 *     from ESP32-S3 + DW3000 boards. Centimetres; 0 or ancid -1 means no reading.
 *     Older firmware leaves ancid out, and then the slot number is the anchor id.
 *   {"t": 12.3, "tag": 0, "ranges": [{"id": 1, "d": 2.31}]}
 *     metres and seconds, one JSON object per line.
 * A line may start with a time in seconds ("12.30 AT+RANGE=..."), as in a log.
 * ========================================================================== */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else Object.assign(root.IndoorPositioning, factory());
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const AT = /^(?:(\d+(?:\.\d+)?)\s+)?.*?AT\+RANGE=tid:(\d+)\b.*?\brange:\(([^)]*)\)(?:.*?\bancid:\(([^)]*)\))?/;

  // Returns {tag, t, ranges: [{id, d}]}, or null for anything else (boot
  // messages, cut-off lines). t is null when the line carries no time.
  function parseLine(line) {
    line = line.trim();
    if (line[0] === '{') {
      let m; try { m = JSON.parse(line); } catch (e) { return null; }
      if (!Array.isArray(m.ranges)) return null;
      return { tag: m.tag == null ? 0 : m.tag, t: Number.isFinite(m.t) ? m.t : null,
               ranges: m.ranges.filter((r) => r && Number.isFinite(r.d) && r.d > 0).map((r) => ({ id: r.id, d: r.d })) };
    }
    const m = AT.exec(line);
    if (!m) return null;
    const cm = m[3].split(',').map(Number), ids = m[4] == null ? cm.map((_, i) => i) : m[4].split(',').map(Number);
    const ranges = [];
    cm.forEach((v, i) => { if (v > 0 && ids[i] >= 0) ranges.push({ id: ids[i], d: v / 100 }); });
    return { tag: Number(m[2]), t: m[1] == null ? null : Number(m[1]), ranges };
  }

  return { parseLine };
});
