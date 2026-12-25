[![tests](../../actions/workflows/tests.yml/badge.svg)](../../actions/workflows/tests.yml)

# Precision Indoor Tracking

Indoor positioning with ultra-wideband (UWB) radios. UWB anchors on the walls
measure their distance to a phone or tag, and this code turns those distances into
a position on a map of the building. In simulation with six anchors the median
error is 8 cm, in aisles where shelves block almost half of the radio paths.

![Live map: people's positions on a 3D model of a store, with what each one is doing](docs/screenshots/floor-live.webp)

## How it works

There are three ways to turn ranges into a position. All take the same input and
return the same kind of output.

| | Uses | Good for |
|---|---|---|
| `Pipeline` | solve, then smooth | open rooms, simplest to follow |
| `RangeTracker` | each range on its own, in an extended Kalman filter | ranges that arrive one at a time or drop out |
| `MapTracker` | ranges and the floor plan, in a particle filter | aisles and rooms with shelves in the way |

**Pipeline.** Subtracting one anchor's circle equation from the others makes the
problem linear, which gives a least-squares starting point. Gauss-Newton then
minimises the real residual `‖p − aᵢ‖ − dᵢ`. With only two anchors it intersects the
circles and keeps the point nearer the last fix. The result is smoothed with EMA,
One-Euro or a constant-velocity Kalman filter.

**Blocked paths.** A shelf or a person in the way makes the radio time a longer
path, so the range comes out too long, never too short. Least squares spreads that
error into the position.

- `Pipeline` with `solver: 'robust'` tries the crossing points of every pair of
  ranges and keeps the one most ranges agree with. It can drop one bad range out of
  four.
- `RangeTracker` checks each range against where the tag should be, and
  down-weights or skips the ones that are too long.
- `MapTracker` keeps 600 guesses at the position. For each one the floor plan says
  which anchors should be blocked, so a long range from behind a shelf is expected
  and becomes evidence. Guesses that walk through a shelf are mostly dropped.

**Accuracy.** Every fix has an accuracy radius. For the two trackers it is meant to
contain the true position 95% of the time; the table below shows how often it does.

```js
const { MapTracker } = require('./src/index.js');

const tracker = new MapTracker({
  tagHeight: 1.0,
  anchors: [{ id: 1, x: 0, y: 0, z: 2.8 }, { id: 2, x: 22, y: 0, z: 2.8 },
            { id: 3, x: 0, y: 16, z: 2.8 }, { id: 4, x: 22, y: 16, z: 2.8 }],
  fixtures: [{ x0: 10, y0: 4.5, x1: 11, y1: 11.5, h: 2.0 }],   // shelves, in metres
});
tracker.update([{ id: 1, d: 9.2 }, { id: 3, d: 7.1 }, { id: 4, d: 15.0 }], t);
// → { ok, x, z, vx, vz, accuracy, used, rejected, blocked, coasting, ... }
```

The code has no dependencies and runs the same in Node and the browser.

## Try it

Open `demo/index.html` in a browser. Drag the tag or the anchors and compare the
three trackers.

![Simulator: floor plan with shelves, blocked radio paths and the three trackers](docs/screenshots/simulator.webp)

## Results

All from simulation (`sim/`) on a 22 × 16 m floor, not from measurements on real
hardware.

### Aisles with blocked paths

100 walks through the aisles at 10 Hz with 10 cm range noise. Blocked ranges read
0.3 to 1.2 m too long, with twice the noise and 25% of them lost, and passers-by
block paths at random. The map tracker gets a floor plan with each shelf about 10 cm
out of place.

| | 4 anchors: median | 95% | 6 anchors: median | 95% | True position inside radius (6) |
|---|---|---|---|---|---|
| Least squares + Kalman | 63 cm | 124 cm | 47 cm | 97 cm | 29% |
| Robust solve + Kalman | 61 cm | 126 cm | 26 cm | 92 cm | 37% |
| Range tracker | 55 cm | 139 cm | 12 cm | 105 cm | 69% |
| **Map tracker** | **12 cm** | **66 cm** | **8 cm** | **28 cm** | **91%** |

![The same walk with each tracker, six anchors](docs/figures/blocked_tracks.webp)

![Share of fixes within a given error](docs/figures/blocked_error.webp)

- With half the paths blocked and no floor plan, the range tracker's worst cases are
  no better than least squares. It needs at least three clear anchors.
- `sim/sensitivity.js` breaks the assumptions on purpose. With shelves 30 cm out of
  place, or blocked ranges up to 2.5 m too long, the map tracker's median stays at
  8 cm. If the range noise is really 20 cm and it is told 10 cm, the median goes to
  17 cm and the radius is right only 56% of the time, so measure the noise (below).

### Open floor

Four anchors, nothing in the way.

![GDOP maps: anchors in the corners vs. anchors nearly in a line](docs/figures/gdop.webp)

Anchor placement matters more than anchor count. Anchors in the corners keep
GDOP near 1 everywhere; the same four anchors in a near-line make the error blow
up along that line.

| Range noise (1σ) | Median error | 95th percentile |
|---|---|---|
| 2 cm | 1.7 cm | 3.7 cm |
| 5 cm | 4.3 cm | 9.0 cm |
| 10 cm | 8.6 cm | 18.2 cm |
| 20 cm | 17.2 cm | 36.9 cm |
| 30 cm | 25.9 cm | 54.7 cm |

![Simulated walk through the aisles: raw solve, One-Euro and Kalman](docs/figures/tracks.webp)

A walk through the aisles at 10 Hz with 10 cm noise and 5% of readings dropped.
The Kalman filter cuts the median error from 9 cm to 5 cm, with some overshoot at
sharp turns. On the same kind of open-floor walk the range tracker's median is 6 cm,
and its 95th percentile is 13 cm against 36 cm for the Kalman pipeline.

## Setting up a site

**Anchor positions.** Measure the distances between anchors, by tape or by UWB, and
let the code work out the layout. Missing pairs are fine as long as the rest pin the
shape down; it warns if they don't.

```
node bin/uwb.js survey examples/distances.json
```

**Range offset and noise.** Each board has a constant offset from antenna delay.
Hold the tag at a few known spots with a clear view, save the readings as
`[{"x": 3, "y": 4, "ranges": [{"id": 1, "d": 5.2}, ...]}, ...]`, and this adds an
`offset` and `sigma` to every anchor in the site file:

```
node bin/uwb.js offsets site.json spots.json
```

**Map frame.** If the anchors have their own coordinate frame,
`makeCalibration` (two matched points) or `fitTransform` (any number) maps it onto
the building plan.

**Tracking.** Feed it the boards' serial output, from a log or piped in live. It
prints one JSON position per line. `examples/walk.log` is a simulated log:

```
node bin/uwb.js track examples/site.json examples/walk.log
```

It reads `AT+RANGE=tid:..,range:(..),ancid:(..)` lines, or JSON lines such as
`{"t": 1.2, "tag": 0, "ranges": [{"id": 1, "d": 5.2}]}`.

## Hardware

- **Anchors:** Qorvo DWM3001CDK boards (nRF52833 + DW3110), and ESP32-S3 + DW3000
  boards that report `AT+RANGE` lines over USB serial.
- **Tag:** an iPhone's UWB chip, ranging to each anchor through Apple's Nearby
  Interaction framework, or a UWB board worn by the person.
- **Mounts:** `hardware/esp32s3-uwb-mount.scad`, a wall mount for the ESP32-S3 UWB
  board in OpenSCAD. Prints flat with no supports.

Anchors sit high on walls and the tag is worn at the hip, so ranges are projected
onto the floor before solving: `d_floor = √(d² − Δh²)`. Give each anchor a `z` and
set `tagHeight` to turn this on.

## The map app

I built the positioning into a store map app: a 3D model of the store, people's
live positions, and routes to the exact shelf on their phone. The app itself is
not in this repo.

<table>
  <tr>
    <td width="62%"><img src="docs/screenshots/store-3d.webp" alt="3D model of a store with shelving runs and people's positions"></td>
    <td width="38%"><img src="docs/screenshots/phone-route.webp" alt="Phone view: 3D store map and a 10-stop route"></td>
  </tr>
  <tr>
    <td align="center"><sub>3D store model, 86 fixtures and about 20,000 product units</sub></td>
    <td align="center"><sub>Route on the phone</sub></td>
  </tr>
</table>

![Task list: each stop gives aisle, bay and shelf, and walking distance](docs/screenshots/tasks.webp)

## Run it

```bash
npm test                      # unit tests (Node 18+)
node sim/simulate.js          # open floor, writes sim/results.json
node sim/blocked.js           # aisles with blocked paths, about a minute
node sim/sensitivity.js       # broken assumptions
python sim/plot.py            # redraws docs/figures (needs numpy, matplotlib)
```

## Layout

```
src/positioning.js     solving, calibration, smoothing filters, Pipeline
src/tracker.js         RangeTracker
src/maptracker.js      MapTracker
src/survey.js          anchor survey, range offsets, frame fitting
src/serial.js          reads the boards' serial lines
bin/uwb.js             command line: track, survey, offsets
demo/                  simulator page
examples/              site file, simulated log, anchor distances
test/                  unit tests
sim/                   simulation and plots
hardware/              OpenSCAD anchor mount
docs/                  figures and screenshots
```
