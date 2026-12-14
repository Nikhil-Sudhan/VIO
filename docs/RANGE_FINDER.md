# Downward range finder (TFmini-S) fused into VIO

Hardware: Benewake TFmini-S on the Pi 5 40-pin UART `/dev/ttyAMA0`, 115200 baud,
standard 9-byte output in centimetres, about 98 Hz. It points **down**. The software
only reads; no commands are sent to the device.

## What it adds and what it does not

Each camera-time state can receive one EKF update `r = (p_lidar.z - z_f) / cos(tilt)`.
`z_f` is the height of the surface under the beam. It is one extra filter variable,
created from the first usable reading, with its covariance and pose correlation
kept by OpenVINS (`StateHelper::initialize_invertible`).

- **Constrains:** height above the surface, vertical velocity and scale drift, and
  roll/pitch weakly through the tilt term.
- **Does not constrain:** horizontal x/y position or yaw. Plain-wall loss of visual
  corrections still ends tracking. The supervisor deliberately does not count
  range updates as visual constraints.
- **Surfaces:** after 10 consecutive chi-square rejections (99%, 1 DOF) the old plane
  is marginalized and a new one starts, for example when the beam moves onto a table
  or a step. The pose is not bent to fit the new surface. Within one epoch, heights
  above different surfaces are not comparable.
- A tracking reset (new epoch) starts a new filter and therefore a new plane.

## Timing

The device has no hardware clock. A frame's time is the host `CLOCK_BOOTTIME` when the
read containing its last byte returned, minus nominal UART time (781 us). Only
`direct` frames are fused: frames whose last byte the reader was actually waiting for.
Backlogged frames stay in `range.csv` but are never fused. Internal ranging latency
is **unmeasured** (`time_offset_s: 0`). Each state uses the nearest direct sample
within 15 ms. Height-change uncertainty `|v|*dt` is added to the measurement noise.

## Files

| File | Content |
|---|---|
| `tools/rangefinder.py` | decoder, reader thread, `python tools/rangefinder.py` quick check |
| `adapter/range_update.h` | measurement model, Jacobians, gating, plane re-initialization |
| `config/rangefinder-tfmini-s.yaml` | mounting, noise, gates. **Mounting is nominal, not measured.** |
| session `range.csv` | every decoded frame: receipt time, direct flag, distance, strength, validity |
| `vio/range.csv` | per camera state: chosen sample, prediction, residual, chi², tilt, status |
| `vio/run.txt` | totals: updates, rejections, surface changes |

Transport: `PIVIO002` = `PIVIO001` plus kind 4 records (four float64 values: range m,
strength, temperature °C, direct flag). `PIVIO001` input is accepted unchanged.

```bash
source tools/env.sh
# live (the native app adds these automatically when /dev/ttyAMA0 exists;
# VIO_NO_RANGE_FINDER=1 disables):
python tools/record.py ... --range-finder /dev/ttyAMA0 --range-config config/rangefinder-tfmini-s.yaml
# replay: prepare_hardware_replay.py now also writes ranges.csv when present
build/adapter/vio_replay CONFIG images.csv imu.csv NEW_OUT 0 ranges.csv config/rangefinder-tfmini-s.yaml
```

## Validation so far (2026-12-04)

- Without range input, three reference replays (short, short-natural, room2) are
  **byte-identical** to the saved October results for poses, covariance, tracking,
  landmarks and epochs.
- C++ test: Jacobians match finite differences using OpenVINS' own JPL error
  perturbation; yaw is unobservable as expected; plane initialization, correction,
  table-step surface change, tilt gate and reset all behave as designed.
- Python: decoder, resync, checksum, timestamp quality, validity, packet layout,
  reader never writes to the device (10 tests). Full suite: 57 pass.
- Live hardware path: 12 s capture delivered 240 frames, 2746 IMU groups and 1178
  direct range samples to the estimator over PIVIO002. The estimator did **not**
  initialize: only 9 image features, below the 15 needed. All lidar readings were
  2–3 cm (`below_minimum`). The rig was not set up for a VIO test, so **no physical
  fusion result exists yet.**
- Synthetic fixture (**not evidence of accuracy**): the real room2 camera/IMU take
  with ranges generated from that run's own heights (σ 2 cm) and a 4 s, 0.75 m table
  pass. Result: 1247 updates and the two expected surface changes. Post-update
  residual RMS was 2.0 cm, equal to the injected noise. Height stayed within 1.8 cm of
  the original. One later loss at 78.4 s was traced to horizontal speed crossing the
  0.1 m/s ZUPT gate in a section with no visual corrections. The original run survived
  that section only through ZUPTs. Evidence: `evidence/rangefinder-20261204/`.

## Still required

1. Measure the lidar lens position relative to the IMU (calipers) and its beam
   direction. Replace `offset_in_imu_m` and set `extrinsics_status`.
2. Physical take: rig upright, beam on open floor (>0.2 m), textured scene in view;
   a slow vertical raise/lower of a known amount (for example a measured 30 cm)
   checks height scale and lets `time_offset_s` be estimated.
3. Independent accuracy (tape-measured path or reference) remains unvalidated.
