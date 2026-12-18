# Full-context prompt for the next VIO enclosure (v2)

Source: repo `/home/pluto/vio-project` (GitHub `Nikhil-Sudhan/VIO`, branch `main`), facts read from README.md, STATUS.md, calibration/new-case-20261004/*, config/camera-*.json, docs/*, and the earlier prompt `VIO_Enclosure_CAD_Prompt.md`. Each fact is tagged MEASURED (from a log or calibration file), STATED (said by the user, not verified), or UNKNOWN (must be measured or confirmed before CAD).

BEGIN PROMPT

You are helping me design a replacement 3D-printable enclosure for a handheld camera + IMU visual-inertial odometry (VIO) rig built on a Raspberry Pi 5. Please read all of the context below before proposing anything. Where I mark something UNKNOWN, ask me or leave it as a named parameter. Do not invent dimensions. Everything is in millimetres.

## 1. What the device does and why the case matters

The rig runs OpenVINS (a monocular, ROS-free build) on the Pi. It estimates its own 6-DoF pose by fusing camera images with IMU readings. The case is a measuring instrument, not just a shell.

- The VIO fits a fixed rigid transform between the camera and the IMU (camera-IMU extrinsics) and a small time offset.
- If the camera and IMU move relative to each other, even slightly, the calibration is wrong and the estimator drifts or diverges. A flexing cardboard support caused exactly this on 2026-09-29. Gyro-integrated rotation and target-derived rotation disagreed by up to 12.6 deg vs 3.4 deg. See STATUS.md.
- So the main job of the case is to keep the camera board and the IMU board locked rigidly together on one stiff carrier, including when the case is handled, when cables are touched and when the lid is removed.
- Exact CAD alignment is NOT required, because the extrinsics are fitted by calibration (Kalibr). Rigidity and repeatability are required. I must recalibrate after the new case is built and I will not claim the CAD alone fixes drift.

Current state: provisional handheld VIO works for bounded slow tests (about 120 s). It loses tracking at plain walls and is not validated for flight or room-scale accuracy. A future use may be mounting on a drone (a Pixhawk 4 is planned, wiring unverified), so keep the external mounting pattern parametric and strong. Do not add a flight controller, battery, display or extra sensors to this design.

## 2. Hardware inventory

Raspberry Pi 5 (8 GB assumed from the previous prompt, UNKNOWN):
- Debian 13, kernel 6.18 (rpi-2712), Picamera2 + libcamera.
- Runs from external USB-C power. Earlier low-voltage events (undervoltage/throttling, flags 0x50005) coincided with capture failures and reboots. A replacement supply fixed it. The case must not restrict USB-C plug access and should not make power cables easy to yank.
- It has some active cooler (the earlier prompt assumed an aluminium heatsink with a blower fan, from photos). The exact cooler model and height are UNKNOWN. Confirm whether it is the official Pi 5 Active Cooler or a third-party blower, and model its envelope, intake and exhaust as parameters.
- Pi temperature has been sampled at 45-57 C during long runs with throttled=0x0.
- Pi 5 board envelope: 85 x 56 mm. Mounting-hole pattern 58 x 49 mm (manufacturer). Use the real mechanical drawing.

Camera: Sony IMX219 on a CSI ribbon (MEASURED sensor, board UNKNOWN):
- Probably a Raspberry Pi Camera Module 2 style board (about 25 x 24 mm, four 2.2 mm holes), but I have not confirmed the board. Treat outline, holes and connector as editable parameters until I give you a photo or a caliper measurement.
- Run mode: sensor 1640 x 1232 RAW10 using the full 3280 x 2464 crop, delivered as 820 x 616 YUV luma at 20 fps.
- Exposure is fixed (8 ms or 16 ms depending on bundle), analogue gain 4, no auto-exposure.
- Calibrated pinhole + radtan intrinsics (MEASURED, 820 x 616): fx 652.88, fy 652.69, cx 402.75, cy 293.52. That gives roughly 64 deg horizontal, 50 deg vertical and 76 deg diagonal field of view, plus barrel distortion (k1 0.19, k2 -0.36). The opening must clear a cone of at least 80 deg full angle with margin. No window, no lens cover in the imaging path, no vignetting.
- Rolling shutter, about 12 ms readout. Not a case issue, but it means vibration and slow motion matter.
- Connection: a camera ribbon to the Pi's CSI port. For Pi 5 this is the 15-pin to 22-pin mini adapter cable. The exact cable and its length are UNKNOWN. On 2026-10-04 the camera was not detected at all (libcamera and rpicam both reported no cameras) until I powered off, reseated the ribbon and rebooted. So the ribbon connectors are a known weak point. Design for latch access, strain relief and no tension on the connector.

IMU: Adafruit LSM6DSOX breakout, STEMMA QT version, product 4438 (STATED/probable):
- I2C bus 1, address 0x6A (MEASURED, used by the code), read through Blinka and adafruit-circuitpython-lsm6ds.
- Wired with a four-wire harness: VIN, GND, SDA, SCL (preserve existing connections, do not infer from colors).
- Published board size is about 25.6 x 17.8 x 4.6 mm, with two 2.5 mm holes 20.32 mm apart. Verify against my actual board, header and connectors.
- Runs the hardware FIFO at about 204 Hz (MEASURED 204.06 Hz). Its readings are timestamp-matched to camera frames at the sub-millisecond level, so keep the IMU away from vibration sources.
- IMU temperature has ranged about 28-33 C in a long run, and the accelerometer Z bias is correlated with temperature at longer averaging times. So the IMU should be thermally separated from the Pi cooler exhaust. Do not put it directly under or beside the hot exhaust.

External: USB-C power, microSD, optional Ethernet/Wi-Fi/USB. Networking is used heavily (I view the live RViz page over LAN at port 8766), so Wi-Fi antenna clearance matters (no metal or dense infill over the antenna area).

## 3. Axis convention (this has changed, be careful)

Two conventions have appeared in the repo. Use the NEW one for this case, and make the choice an explicit labeled parameter.

- OLD case (2026-09-26): +X forward (out of the lens), +Y left, +Z up.
- NEW screw-fixed three-pin case (2026-10-04, calibration/new-case-20261004/mounting.json, STATED by me): viewed from behind the camera looking at the scene, IMU +X = right, +Y = forward toward the scene, +Z = up. Nominal rotation (a geometric prior, not a measurement):
  R_camera_imu = [[1,0,0],[0,0,-1],[0,1,0]], with the camera frame x right, y down, z forward.
- Engrave or mark +X, +Y, +Z arrows on the sensor carrier and an upright-image mark so the camera cannot be fitted upside down. Verify the arrows against the real IMU silkscreen, do not guess from connector direction.

Orientation of boards in the new layout: camera board vertical (about the plane perpendicular to the viewing direction), lens facing forward. IMU board horizontal with its sensing +Z up.

## 4. What the latest calibration says about the current case (MEASURED, provisional)

From calibration/new-case-20261004/supervised-natural-v4/imucam.yaml:
- IMU origin is about 32.6 mm BEHIND the camera along the optical axis (T_cam_imu z = -0.0326 m), and under 1 mm sideways and vertically (x 0.9 mm, y -0.6 mm). So the camera and IMU are nearly on one line, with the IMU about 33 mm behind the camera.
- The fitted rotation differs from the nominal 90 degree layout by about 9 degrees of pitch (R element 0.1537) and about 2.6 degrees roll. So the previous case had a real tilt between the boards. A stiff, square carrier is more important than hitting a particular angle.
- Camera-to-IMU time shift +9.7 ms. Not a mechanical parameter.
- Two independent fits agree within 0.67 deg, 8.8 mm and 0.96 ms, which is the repeatability I want to keep or improve.
- Reprojection error is about 0.32 px, gyro residual 0.0028 rad/s, accel residual 0.047 m/s2.
Use a 30-35 mm camera-to-IMU separation (parameter range 20-45 mm) and put the IMU sensing element as close as possible to the lens axis in height and sideways. Report the actual CAD values.

## 5. Lessons from the previous builds (design requirements derived from failures)

1. Flex kills calibration. The cardboard support flexed and the camera angle changed. Use one rigid carrier, thick walls, triangular gussets, screw fixation, no foam, rubber, tape, springs or flexible arms between camera and IMU.
2. The assembly has fallen once (2026-09-29). Make it survive a drop from handheld height. Add corner fillets, a stiff base and no board-only load paths.
3. The camera ribbon came loose or was unseated (2026-10-04, "no cameras available"). Add a ribbon strain relief and keep the ribbon from pulling on the connector latch. Allow the ribbon to be reseated without disassembling the sensor carrier.
4. Power problems caused reboots and corrupted recordings. Keep the USB-C connector accessible, relieve cable load into the case, and avoid long thin power traces or loose cabling.
5. Lighting and scene matter more than the case, but do not let the case block light or add reflective surfaces near the lens (no glossy flat surface directly in front).
6. The lens opening must not recess into a narrow tunnel. A chamfered, shallow rim only.
7. Heat: keep the IMU away from the Pi cooler exhaust and keep fan airflow unobstructed. Route wires around the airflow path.
8. Lid removal must not disturb the sensors. The lid only closes the case. It never sets sensor alignment and never loads the camera or IMU.

## 6. Required geometry and layout

- Front sensor compartment and rear Pi compartment, Pi horizontal behind the carrier, USB-C and other connectors reachable. Derive all port cutouts from the real Pi 5 CAD (USB-C power, two micro-HDMI, USB-A, Ethernet, microSD, power button, GPIO header access to the pins used for the IMU, CSI camera port).
- Start from an outer envelope of about 125 x 80 x 45 mm (front-to-back, width, height) and enlarge as the real cooler, connectors and cable bends require.
- Rigid sensor carrier, one piece, with a vertical camera plate and a horizontal IMU platform joined by thick triangular gussets. Camera located on its mounting holes and PCB edges, not by clamping the lens barrel. IMU located on its two holes plus an edge stop to prevent yaw.
- Previous case was "screw-fixed three-pin". I do not know exactly what that means (three mounting pins or three screw posts holding the carrier or boards). UNKNOWN: ask me, and until then design a three-point (or four-point) screwed carrier seat with hard stops so it is repeatable and keyed.
- A separate carrier part, if used, must attach to the base with a keyed seat, hard stops and at least four screws.
- Camera opening centered on the optical axis, generous, chamfered, clear of ribs, screws and cables.
- Separate channels: wide smooth ribbon route (10 mm bend radius where possible, with full ribbon width plus about 2 mm clearance each side, and a small service loop) and a different side channel for the four-wire IMU harness.
- Cooling openings above the blower intake and along the exhaust path, with a finger guard that cannot touch the fan.
- A flat bottom, a mounting pattern for external attachment (named parameter), a tripod-style 1/4-20 insert option, and reinforced points able to take loads without stressing PCB screws.
- Visible status: allow the Pi activity LED to be seen, if practical.

## 7. Printing and fasteners

- FDM, PETG or ASA, 0.4 mm nozzle, 0.2 mm layers (initial; printer model UNKNOWN, ask me).
- Walls 2.4-3 mm, base 3-4 mm, carrier and gussets about 4 mm, fillets 2-3 mm at load corners.
- Non-clamping mating clearance 0.25-0.35 mm per side, but sensor locating surfaces must stay tight so general clearance never becomes sensor play.
- M2 for the camera and IMU, M2.5 for Pi mounting, M3 with heat-set inserts for structural joints and lid. Derive screw lengths from the actual stack and size insert holes from the chosen insert's datasheet.
- Orient prints so layer lines do not run across the camera/IMU junction. Keep support away from the lens opening, latch access and precision seats.
- Make a small test coupon first to check board fit, ribbon channel and screw seats before the full print.

## 8. Deliverables

- Parametric CAD, STEP assembly, and a separate watertight STL or 3MF for each printed part.
- Dimensioned front, side, top and section views, an exploded assembly and a full fastener BOM.
- A cable-routing view with both ribbon-end orientations and bend envelopes.
- Axis arrows (+X, +Y, +Z) and an upright mark on the carrier.
- CAD datums at the IMU sensing element and the nominal camera optical reference, with their relative pose documented. Label the camera datum a mechanical reference, not a calibrated projection center.
- A table separating manufacturer dimensions, my measured dimensions, proposed dimensions and unverified dimensions.
- Interference checks (boards, solder joints, fan, cables, screw heads, plugs, latches, lid removal).

## 9. Things you must NOT do

- Do not claim the case or CAD alignment removes VIO drift. Recalibration after assembly is mandatory.
- Do not guess unknown dimensions. List them and ask.
- Do not put compliant material between the sensors and the common carrier.
- Do not load the lens barrel or press on the IMU package.
- Do not use an optical window in the imaging path.

## 10. Open questions to resolve with me before finalizing

1. Exact Pi cooler model and height.
2. Exact camera board (Module 2 vs a third-party IMX219 board) and the ribbon length and type.
3. What "three-pin screw-fixed" means in the current case, and whether I want to keep that mounting scheme.
4. Printer model, material and build volume.
5. Whether I want a tripod thread, a drone-style hole pattern, or both.
6. Whether the IMU is connected by the STEMMA QT cable or by header pins, and which Pi header pins are used.

END PROMPT
