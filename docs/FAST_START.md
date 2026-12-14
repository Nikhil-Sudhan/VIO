# Fast start and flow/range aiding (downward case) — 2026-12-14

## Why starting was slow

In the 2026-12-10 takes the rig rested on the floor, was picked up and carried. Two of
three never produced a valid pose in 5 minutes; the third took 94 s. Causes, from replay:

1. The upstream static initializer proves "still" with image tracks. On the floor the
   downward lens sees nothing, so the 10 s of perfect rest were unusable.
2. In the air it then needed under 1.5 px of image motion for 1.5 s, about 3 mm at
   1.2 m height. A hand cannot do that; waits were 74 s, 75 s and 267 s.
3. A start from the floor without images dead-reckons blind for about 2 s. Its speed
   error set a wrong scale (floor triangulated at 1.3 m, lidar 0.75 m) and it diverged.
4. A filter held steady in the air got no parallax, no zero-velocity update (hand
   jitter above 1 px) and was discarded by the 4 s depth timer.

## What is measured instead

| Quantity | Source | File |
|---|---|---|
| Gravity direction, gyro bias | IMU averages over a detected rest (0.5–3 s) | `adapter/fast_init.h` |
| Orientation after pickup | that rest carried forward by the bias-corrected gyro | `adapter/flow_init.h` |
| Velocity | image tracks between two frames, intersected with the floor plane at the lidar range; median over tracks | `adapter/flow_init.h` |
| Vertical velocity | line fit to 0.3 s of lidar heights | `adapter/supervised_vio.h` |

The filter starts when orientation is known and two consecutive flow velocities agree
within 0.3 m/s, moving or not. After a healthy run the filter's own orientation and
biases are kept and carried by the gyro, so a restart after a loss is equally fast.
With no rest and no earlier filter, a coarse gravity direction is taken from 0.5 s of
gentle holding (wide uncertainty, gyro bias unknown).

`flow_range_update: true` also fuses the same flow as a horizontal displacement
measurement between the two newest camera states (2 DOF, 99.9 % chi-square gate,
σ = max(1 cm, 5 % of the step) + track spread). It gives metric horizontal motion
without parallax (hover) and through fast turns. The supervisor counts the agreeing
tracks of an accepted flow update as visual constraints.

Nothing is assumed when the measurement is missing: under 15 agreeing tracks, under
60 % agreement, no settled lidar reading (0.25 s without a jump), or tilt beyond 37°
means no start and no update. Every decision is logged in `vio/fast-start.csv` and
`vio/flow-update.csv`.

## Settings

`calibration/downward-case-20261204/supervised-downward-v2/estimator_config.yaml` =
v1 (identical `imu.yaml`, `imucam.yaml`) plus `fast_static_init: true` and
`flow_range_update: true`. Without those keys the estimator behaves as before
(v1 on the new binary: same states, poses within 2.3e-6 m).

## Results on the recorded takes

See `evidence/fast-start-20261214/summary.json`. Replay of the three 5-minute takes:

| Take | Valid poses before | after | First valid pose before | after | after the floor is seen |
|---|---|---|---|---|---|
| 170622 | 0 % | 86 % | never | 10.9 s | 0.85 s |
| 171407 | 69 % | 89 % | 93.7 s | 13.6 s | 0.25 s |
| 173719 | 0 % | 96 % | never | 11.7 s | 0.30 s |

Those "after" times include about 8–11 s resting on the floor (status `ready` from
0.5 s) and about 1.5–2 s after pickup in which the lidar is below its 0.2–0.3 m
minimum and the lens is too close to track. Switched on while hand-held: 0.75 s and
0.85 s to the first valid pose. Remaining losses are the rig being put down or covered.

Consistency, not accuracy: on the 107 m walk in 171407 the old and new estimates give
path lengths 107.9 m and 106.6 m (1.2 %) and the same start-to-end distance, 36.8 m.
Gyro bias stays within about 0.002 rad/s of its rest value. Processing 17 ms median,
55 ms p99 per frame on the Pi 5.

## Limits

- Flat-floor assumption under the rig. Stairs, furniture or a slope reduce agreement;
  such frames are refused. On the stairs in 171407 tracking continued on features.
- Lidar offset/beam direction are nominal and its time offset is unmeasured.
- No live hardware run, no flight and no independent accuracy measurement with v2 yet.
- A start while walking with no rest and no gentle hold is not supported.
- Motor vibration will raise IMU noise above the rest thresholds: arm at rest before
  the motors spin.

## Reproduce

```bash
source tools/env.sh
python3 tools/prepare_hardware_replay.py data/native-live/SESSION NEW_INPUT
VIO_MAX_VISUAL_GAP_S=2 VIO_MAX_DEPTH_MOTION_S=4 build/adapter/vio_replay \
  calibration/downward-case-20261204/supervised-downward-v2/estimator_config.yaml \
  NEW_INPUT/images.csv NEW_INPUT/imu.csv NEW_OUT 0 NEW_INPUT/ranges.csv config/rangefinder-tfmini-s.yaml
python3 evidence/fast-start-20261214/timeline.py NEW_OUT
(cd build/adapter && ctest)
```
