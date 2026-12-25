// Writes examples/: a site file and a simulated walk in the boards' serial
// format, for trying bin/uwb.js without hardware.
const fs = require('fs'), path = require('path');
const World = require('./world.js');
const dir = path.join(__dirname, '..', 'examples');
const round = (v) => Number(v.toFixed(3));

fs.writeFileSync(path.join(dir, 'site.json'), JSON.stringify({
  tagHeight: World.TAG_HEIGHT, anchors: World.ANCHORS6, fixtures: World.SHELVES,
}, null, 2) + '\n');

const ranger = new World.Ranger({ seed: 42, people: true });
const lines = World.walk(World.WAYPOINTS, 1.2, 10).map((p, i) => {
  const got = ranger.measure(p, World.ANCHORS6, World.SHELVES), cm = [], ids = [];
  let mask = 0;
  for (let k = 0; k < 8; k++) {
    const r = got[k];
    cm.push(r ? Math.round(r.d * 100) : 0); ids.push(r ? r.id : -1);
    if (r) mask |= 1 << k;
  }
  return `${p.t.toFixed(2)} AT+RANGE=tid:0,mask:${mask.toString(16).toUpperCase().padStart(2, '0')},seq:${i % 256},range:(${cm}),ancid:(${ids})`;
});
fs.writeFileSync(path.join(dir, 'walk.log'), lines.join('\n') + '\n');

// Tape-measure style distances: 2 cm noise, one diagonal missing.
const { normal } = World.makeRandom(5), pairs = [];
World.ANCHORS6.forEach((a, i) => World.ANCHORS6.slice(i + 1).forEach((b) => {
  if (a.id === 1 && b.id === 4) return;
  pairs.push({ a: a.id, b: b.id, d: round(Math.hypot(a.x - b.x, a.y - b.y) + 0.02 * normal()) });
}));
fs.writeFileSync(path.join(dir, 'distances.json'), '{\n  "known": [{"id": 1, "x": 0, "y": 0}, {"id": 2, "x": 22, "y": 0}, {"id": 3, "x": 0, "y": 16}],\n  "pairs": [\n'
  + pairs.map((p) => '    ' + JSON.stringify(p)).join(',\n') + '\n  ]\n}\n');
