#!/usr/bin/env node
// Command line for the positioning code.
//   node bin/uwb.js track site.json [log]        ranges in, positions out
//   node bin/uwb.js survey distances.json        anchor positions from anchor distances
//   node bin/uwb.js offsets site.json spots.json range offset and noise per anchor
const fs = require('fs'), readline = require('readline');
const P = require('../src/index.js');

const USAGE = `usage:
  node bin/uwb.js track site.json [log]          reads the log, or stdin without one
  node bin/uwb.js survey distances.json
  node bin/uwb.js offsets site.json spots.json`;
const TRACKERS = {
  map: (c) => new P.MapTracker(c),
  range: (c) => new P.RangeTracker(c),
  pipeline: (c) => new P.Pipeline(c),
};
const round = (v, n = 3) => (Number.isFinite(v) ? Number(v.toFixed(n)) : null);
const readJson = (file) => JSON.parse(fs.readFileSync(file, 'utf8'));
const readSite = (file) => {
  const site = readJson(file);
  if (!Array.isArray(site.anchors) || !site.anchors.length) throw new Error(`${file}: no anchors`);
  return site;
};

async function track(siteFile, logFile) {
  const site = readSite(siteFile);
  const kind = site.tracker || (site.fixtures && site.fixtures.length ? 'map' : 'range');
  if (!Object.hasOwn(TRACKERS, kind)) throw new Error(`unknown tracker "${kind}" (use ${Object.keys(TRACKERS).join(', ')})`);
  const known = new Set(site.anchors.map((a) => a.id)), strangers = new Set(), tags = new Map();
  const started = Date.now();
  let read = 0, understood = 0, fixes = 0;
  const input = logFile ? fs.createReadStream(logFile) : process.stdin;
  const failed = new Promise((_, reject) => input.on('error', reject));
  const work = (async () => {
    for await (const line of readline.createInterface({ input })) {
      if (!line.trim()) continue;
      read++;
      const m = P.parseLine(line);
      if (!m) continue;
      understood++;
      for (const r of m.ranges) if (!known.has(r.id)) strangers.add(r.id);
      if (!tags.has(m.tag)) tags.set(m.tag, TRACKERS[kind](site));
      const t = m.t == null ? (Date.now() - started) / 1000 : m.t;
      const o = tags.get(m.tag).update(m.ranges, t);
      if (!o.ok) continue;
      fixes++;
      console.log(JSON.stringify({ t: round(t), tag: m.tag, x: round(o.x), z: round(o.z), accuracy: round(o.accuracy), ranges: o.nAnchors, rejected: o.rejected || [] }));
    }
  })();
  await Promise.race([work, failed]);
  console.error(`${read} lines, ${understood} range reports, ${fixes} positions, ${tags.size} tag(s)`);
  if (strangers.size) console.error(`ignored ranges from anchors missing in ${siteFile}: ${[...strangers].join(', ')}`);
}

function survey(file) {
  const r = P.surveyAnchors(readJson(file));
  console.log(JSON.stringify({ anchors: r.anchors.map((a) => ({ ...a, x: round(a.x), y: round(a.y) })) }, null, 2));
  console.error(`distances fit to ${(r.residual * 100).toFixed(1)} cm, known anchors to ${(r.placementResidual * 100).toFixed(1)} cm`);
  if (r.ambiguous) console.error('warning: another layout fits these distances too. Measure more pairs.');
}

function offsets(siteFile, spotsFile) {
  const site = readSite(siteFile), cal = P.calibrateRanges(site.anchors, readJson(spotsFile), site);
  const anchors = site.anchors.map((a) => (cal[a.id] ? { ...a, offset: round(cal[a.id].offset), sigma: round(cal[a.id].sigma) } : a));
  console.log(JSON.stringify({ ...site, anchors }, null, 2));
  for (const a of site.anchors) if (!cal[a.id]) console.error(`warning: no readings for anchor ${a.id}`);
}

const [command, ...args] = process.argv.slice(2);
const commands = { track: [track, 1], survey: [survey, 1], offsets: [offsets, 2] };
if (!Object.hasOwn(commands, command || '') || args.length < commands[command][1]) { console.error(USAGE); process.exit(2); }
process.stdout.on('error', (e) => { if (e.code === 'EPIPE') process.exit(0); throw e; });
Promise.resolve().then(() => commands[command][0](...args)).catch((e) => { console.error(e.message); process.exit(1); });
