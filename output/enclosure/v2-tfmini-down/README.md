# Grimlock VIO case v2: TFmini-S facing down

Parametric CadQuery model: `vio_case.py`. To change a number, edit the PARAMETERS block, then run `python3 vio_case.py`. That regenerates every STL and STEP file.

## Parts to print (PETG or ASA, 0.4 nozzle, 0.2 layer)
| File | Print orientation | Notes |
|---|---|---|
| `fit_test_coupon.stl` | flat | **Print this first.** It checks the lidar pocket, camera/IMU holes, Pi standoff and M3 insert hole |
| `base.stl` | upright, floor on bed | 4 lugs (lid screws on top, mounting inserts underneath) |
| `sensor_carrier.stl` | upright | One rigid piece holding camera + IMU. The platform bridges about 31 mm |
| `lid.stl` | upside down (top face on bed) | Lip only locates the lid; it touches no sensor |
| `lidar_clamp.stl` | flat | Holds the TFmini-S down onto its window ledge |

`grimlock_vio_case_assembly.step` contains every part plus reference blocks for the Pi, camera, IMU and lidar (named REF_*).

## Layout (X forward, Y left, Z up; origin = rear-right-bottom corner)
- Outer size: 146 x 68 x 40.5 mm (84 mm wide across the lugs)
- Pi 5 sits at the rear with USB/Ethernet out the back wall and USB-C/HDMI out the right side
- Camera looks +X (forward), same as before. The IMU is 25 mm behind the camera PCB, at the same height and side position
- The camera ribbon runs from the camera connector through the window in the camera plate, then under the IMU platform toward the Pi
- **TFmini-S faces down (-Z)**. It is front-left in the case, beside the carrier. Its lens face sits 1.5 mm above the case bottom on a 1.8 mm ledge, with a 39 x 12 mm window open below it

## Offsets for config
These are CAD values. Measure the real ones after assembly.
- IMU chip centre: X=112.0, Y=23.0, Z=25.4
- Camera lens axis: Y=23.0, Z=25.4
- TFmini-S centre relative to the IMU, in the body frame: **dX = +10.2, dY = +34.7, dZ = -23.9 mm**, looking down

## Hardware
- 4x M3 heat-set inserts in the base lugs (top), for the lid
- 4x M3 heat-set inserts in the lugs (underneath), as the external mount pattern: 110 x 75 mm
- 4x M3 heat-set inserts in the carrier underside + 4x M3 x 8 countersunk screws from under the base
- 2x M3 heat-set inserts for the lidar clamp + 2x M3 x 6
- 4x M2.5 x 6 for the Pi (self-tap into 2.2 mm pilots)
- 4x M2 x 6 for the camera (self-tap into 1.7 mm pilots)
- 2x M2.5 x 6 for the IMU
- Insert holes are 4.0 mm diameter x 5.5 mm deep. Check them against your inserts using the coupon

## Dimension sources
| Part | Value used | Source |
|---|---|---|
| Pi 5 board | 85 x 56; holes 58 x 49 at 3.5 mm in; dia 2.7 | Raspberry Pi 5 mechanical drawing |
| Pi 5 ports | USB-C / HDMI0 / HDMI1 centres at 11.2 / 25.8 / 39.2 mm | Raspberry Pi 5 mechanical drawing |
| Pi 5 USB stack height | 16.5 mm | Estimate, generous |
| Active Cooler | 13.7 mm high | Raspberry Pi drawing (label unverified) |
| TFmini-S | 42 x 15 x 16 mm | Benewake datasheet |
| TFmini-S lens face | 42 x 15 face pointing down | **UNVERIFIED.** The public datasheet drawing isn't machine-readable |
| LSM6DSOX #4438 | 25.4 x 17.78; 2 holes 20.32 apart; row 2.54 mm from edge | Adafruit Eagle PCB (hole row side **unverified**) |
| Camera Module 2 | 25 x 23.86; holes 21 x 12.5; lens 9.46 mm from top | Camera Module 2 drawing, from memory. **Verify your board** |
| Camera lens height | 5.5 mm above PCB | Estimate |

## Verify before the full print
1. Check that your TFmini-S fits the coupon pocket with its lens face down, and that both lenses sit inside the window.
2. Check that your IMX219 board matches the Camera Module 2 hole pattern. If it doesn't, edit the `CAM_*` parameters.
3. Check which long edge of the IMU has the holes. If it's the other edge, set `IMU_HOLES_TOWARD = +1`.

## Notes
- The TFmini-S range is 0.1-12 m. Use it for bench and low-altitude testing only. For 70-120 m you need the TF02-Pro, which needs a new pocket.
- After mounting, recalibrate the camera-IMU extrinsics with Kalibr. The old calibration does not carry over to a new case.
- Anything you mount the case on needs a hole under the lidar window.
