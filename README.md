[![tests](../../actions/workflows/tests.yml/badge.svg)](../../actions/workflows/tests.yml)

# Precision Indoor Tracking

Indoor positioning with ultra-wideband (UWB) radios, accurate to about 10 cm.
UWB anchors on the walls measure their distance to a phone or tag, and this
code turns those distances into a smoothed position on a map of the building.

![Live map: people's positions on a 3D model of a store, with what each one is doing](docs/screenshots/floor-live.webp)

## How it works

```
UWB anchors ──ranges──► multilateration ──► calibration ──► filter ──► position + accuracy
(4+ on walls)           least squares +     anchor frame    Kalman /
                        Gauss-Newton        to map frame    One-Euro / EMA
```

1. **Multilateration.** Subtracting one anchor's circle equation from the others
   makes the problem linear, which gives a least-squares starting point.
   Gauss-Newton then minimises the real residual `‖p − aᵢ‖ − dᵢ`, with a little
   damping so it stays stable when anchors are close to a straight line. With only
   two anchors in range it intersects the two circles and keeps the point nearer
   the last fix.
2. **Calibration.** A two-point similarity transform (rotation, translation,
   optional scale) maps the anchor frame onto the map. If the anchors are placed
   on the map directly, this step does nothing.
3. **Filtering.** EMA, One-Euro (smooths hard when still, opens up when moving),
   or a constant-velocity Kalman filter over `[x, y, vx, vy]` that predicts
   through missed readings.
4. **Accuracy.** Each fix reports its residual and GDOP (how much the anchor
   geometry amplifies range noise), combined into an accuracy radius.

```js
const { Pipeline } = require('./src/positioning.js');

const pos = new Pipeline({
  anchors: [{ id: 1, x: 0, y: 0 }, { id: 2, x: 22, y: 0 }, { id: 3, x: 0, y: 16 }, { id: 4, x: 22, y: 16 }],
  filter: 'kalman',
});
pos.update([{ id: 1, d: 9.2 }, { id: 3, d: 7.1 }, { id: 4, d: 15.0 }], t);
// → { ok, x, z, raw: { x, z }, residual, gdop, nAnchors, accuracy }
```

`src/positioning.js` has no dependencies and runs the same in Node and the browser.

## Results

From a simulation (`sim/`) that runs the code above on a 22 × 16 m floor with
four anchors, random range noise and dropped readings.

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
sharp turns.

## Hardware

- **Anchors:** Qorvo DWM3001CDK boards (nRF52833 + DW3110), and ESP32-S3 + DW3000
  boards that report `AT+RANGE` lines over USB serial.
- **Tag:** an iPhone's UWB chip, ranging to each anchor through Apple's Nearby
  Interaction framework, or a UWB board worn by the person.
- **Mounts:** `hardware/esp32s3-uwb-mount.scad`, a wall mount for the ESP32-S3 UWB
  board in OpenSCAD. Prints flat with no supports.

Anchors sit high on walls and the tag is worn at the hip, so ranges are projected
onto the floor before solving: `d_floor = √(d² − Δh²)`.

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
node sim/simulate.js          # Monte-Carlo run, writes sim/results.json
python sim/plot.py            # redraws docs/figures (needs numpy, matplotlib)
```

## Layout

```
src/positioning.js     positioning core (multilateration, calibration, filters, pipeline)
test/                  unit tests
sim/                   simulation and plots
hardware/              OpenSCAD anchor mount
docs/                  figures and screenshots
```

## Author

[robertwelles](https://github.com/robertwelles)
