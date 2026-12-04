# Grimlock VIO case v4: camera + TFmini-S both looking DOWN

**2 printed parts. No clamps, no carrier, no heat-set inserts.**

| File | Print | Notes |
|---|---|---|
| `fit_coupon_seat.stl` + `fit_coupon_hook.stl` | flat | **Print first (~30 min).** Check the TFmini-S seat, its screw slots, and the snap hook |
| `base.stl` | floor on bed | Pi, camera, IMU and TFmini-S all screw into this one part |
| `lid.stl` | top face on bed, hooks up | Snaps on with 5 hooks |

Outer size: 141 x 70 x 36.5 mm (86 mm across the lugs). PETG, 0.2 mm layers, 3 walls.

## Assembly
1. **TFmini-S:** drop it lens-down into its rim. The lenses sit over the window. Drive 2 self-tapping screws **from underneath** through the slots into the two end-ear holes. The ears are 2.35 mm through-holes; Benewake recommends ST2.9 self-tappers, and an M3 self-tapper also works. The slots allow any ear spacing from 33 to 41 mm. Heads sit recessed.
2. **Camera:** lens down into the bore, image top toward the front. Ribbon connector at the rear. 4x M2 x 6 self-tap into the pads.
3. **IMU:** next to the camera, on the same thick block of floor. 2x M2.5 x 6 self-tap.
4. **Pi 5:** 4x M2.5 x 6 self-tap into the standoffs.
5. **Lid:** press down until all 5 hooks click. To open, push the barbs in through the wall windows with a small screwdriver and lift.
6. **Optional:** 4x M3 self-tap through the lid lugs if you want it fully screwed (for vibration). The same lugs take M3 from below to mount the case on a drone. Pattern: 109 x 77 mm.

## Offsets for config (body frame X forward, Y left, Z up; from IMU chip)
- Camera lens: dX 0.0, dY -22.9, dZ -7.5 mm. Optical axis -Z, image right = -Y, image down = -X
- TFmini-S: dX 0.0, dY +19.6, dZ -7.0 mm, looking -Z
- The camera and lidar sit side by side at the same X, 42.5 mm apart in Y

These are CAD values. Rerun Kalibr after assembly.

## Assumptions to check on the coupon
- The TFmini-S end-ear holes run **parallel to the lens axis**. Spacing ~37 mm, unpublished, so the slots cover 33-41 mm.
- Lens window 30 x 11.5 mm, between the ears.
- Camera = official Camera Module 2 hole pattern (21 x 12.5 mm). IMU hole row on the lidar side; if it's the other side, set `IMU_HOLES_SIDE = -1`.
- Everything is parametric in `vio_case_v4.py`. Edit a number and run it again.

## Notes
- The TFmini-S only reaches 12 m. Use the TF02-Pro for 70-120 m.
- The drone plate needs cut-outs under both windows: camera about 20 x 19 mm, lidar 30 x 12 mm. It also needs access to the 2 lidar screw slots.
