# Grimlock VIO case v6 (flight version)

Camera and TFmini-S both look down. **2 parts, no lid screws.** Outer size 136 x 67 x 28.1 mm (strap loops add 4 mm per side). About 57 g of plastic at 100% infill.

## Print
| File | Orientation | Note |
|---|---|---|
| `coupon_lidar_cradle.stl` | flat | **Print first.** Check that the TFmini-S drops in lens-down and that the M2 screws go into the ear posts |
| `coupon_camera_imu.stl` | flat | Camera pads, lens bore, IMU bosses |
| `coupon_snap_wall.stl` + `coupon_snap_lid.stl` | flat | Snap hook test: it should click in and release with a small screwdriver |
| `base.stl` | floor on bed | Supports only under the strap loops (or none: they bridge ~24 mm) |
| `lid.stl` | top face on bed, hooks up | No supports |

PETG, 0.2 mm layers, 4 perimeters (the walls are 1.6 mm, so they print fully solid), 15-20% infill.

## Assembly
1. **TFmini-S:** lens down into the cradle, connector facing the IMU. 2x **M2 x 16** down through the ear holes into the posts.
2. **Camera:** lens down into the bore, ribbon connector toward the Pi. 4x M2 x 6 self-tap.
3. **IMU:** 2x M2.5 x 6 self-tap.
4. **Pi 5:** flash the SD card first. 4x M2.5 x 6 self-tap.
5. **Ribbon:** feed the camera ribbon through the ribbon gate before you plug it into the Pi.
6. **Wires:** press the IMU and TFmini-S leads into the sensor clip, then into the wall clip, then onto GPIO. Bend the jumpers sideways right at the header.
7. **USB-C power:** hook the lead into the external hook behind the HDMI ports.
8. **Lid:** press down until all 5 hooks click.
9. **Mount:** 2x 20 mm straps over the drone plate, through the side loops, under the case in the grooves.

## Offsets for config (from IMU chip; X forward, Y left, Z up; CAD values, rerun Kalibr)
- Camera lens tip: dX 0.0, dY -23.2, dZ -4.0 mm. Looks -Z
- TFmini-S lens tips: dX 0.0, dY +18.9, dZ -4.0 mm. Looks -Z

## Dimension sources
- TFmini-S: Benewake PD-TFmini-S-Datasheet-A01 drawing. 42 / 33 x 15, 11 + 5 mm barrels, ears 5 mm, holes 2x 2.35 at 36 mm, barrels 9.4 / 10.4 at 10 mm.
- Camera Module 2.1: official Raspberry Pi drawing. 23.862 x 25; holes 2 / 14.5 mm from the non-connector edge, 21 mm apart; lens 9.462 mm from the connector edge.
- Pi 5: official mechanical drawing.
- **Not published / unverified:**
  - Camera lens height (recess sized for 6 mm or less).
  - IMU hole row side (`IMU_HOLES_SIDE`).
  - Pi port and jumper heights (generous estimates).

Everything is parametric in `vio_case_v6.py`.
