# Pixhawk bench preparation

No firmware or TELEM2 signal wiring has been verified. No navigation message or controller parameter profile is selected yet. Physical VIO remains unvalidated. This document prepares the next stage; it is not an integration pass.

`tools/pixhawk_inspect.py` is prepared for a bounded identification/backup session after the actual connection is verified. It never sends VIO, sets parameters, changes modes, arms, or operates motors. Without flags it listens only. `--request-info` sends one standard request for AUTOPILOT_VERSION after an autopilot heartbeat; `--backup-parameters` requests the parameter list. These information requests are transmissions, not passive reads. No serial connection or information request was performed during overnight packaging.

Prefer identifying the controller over its verified USB connection before preparing the TELEM2 cable. Use separate Pi power. Opening a serial device can affect control lines; connect only the identified controller on the bench. The script rejects the current Pi 5 debug UART `ttyAMA10`. `/dev/serial0` currently points there, so it must not be assumed to be the 40-pin header UART.

After connection and device identity are verified:

```bash
cd /home/pluto/vio-project
bench-env/bin/python tools/pixhawk_inspect.py \
  --device /dev/serial/by-id/VERIFIED_CONTROLLER --baud 115200 \
  --seconds 45 --request-info --backup-parameters --output data/NEW_PIXHAWK_INSPECTION
```

The tool preserves incoming binary MAVLink messages in `received.tlog` and identity/parameter metadata in `inspection.json`. A missing firmware response or incomplete parameter list stays incomplete. An unknown autopilot or version is not replaced by a default. No automatic retry, parameter restore, or protocol fallback is implemented. Parameters retain raw float values plus MAV_PARAM_TYPE; integer encodings must be interpreted using the detected firmware's protocol, not guessed.

## Work requiring that evidence

1. Record exact firmware/version, hardware ID and USB/TELEM device identity. Select the matching version of its documentation.
2. Verify Pixhawk 4 connector orientation/pinout against manufacturer information and continuity of the actual cable. Verify Pi 5 header UART routing before configuring it. Back up relevant Pi configuration before any change; coordinate any required reboot.
3. Review the preserved complete parameter backup before changes. Select the firmware-supported external-navigation interface, rate, frames, covariance interpretation, estimator/reset/quality semantics and clock/time synchronization.
4. Measure the IMU/camera/body mounting transform and offset. Transform the **full** relevant covariance using the correct Jacobian; do not merely reorder its diagonal. OpenVINS output uses the IMU origin, local gravity frame and Hamilton xyzw IMU-to-local quaternion. It is not automatically a MAVLink body/local frame or the controller's required quaternion order.
5. Require fresh, supported, validated physical estimates before transmission. Preserve restart/reset identity, stop on stale/missing data, and verify controller receipt and estimator use through telemetry and saved logs. No arming or motors.

The actual VIO transmitter and firmware-specific parameter profile are deliberately not declared built: choosing those before identifying the installed firmware would contradict the integration sequence. The inspection dependency environment and tool are prepared; they remain untested on a controller.

## Official references

- [MAVLink AUTOPILOT_VERSION](https://mavlink.io/en/messages/common.html#AUTOPILOT_VERSION), [MAV_CMD_REQUEST_MESSAGE](https://mavlink.io/en/messages/common.html#MAV_CMD_REQUEST_MESSAGE), [parameter protocol](https://mavlink.io/en/services/parameter.html).
- [PX4 external position estimation](https://docs.px4.io/main/en/ros/external_position_estimation): select the matching installed firmware version before deriving settings.
- [ArduPilot external navigation](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html): use only if ArduPilot and its actual version are identified.
- [Raspberry Pi UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html#configuring-uarts): Pi 5 debug UART/default alias differs from older Pi assumptions.

Dependency wheel filenames, hashes and versions are recorded in `config/bench-deps.lock.json` and `config/bench-requirements.txt`. This separate environment does not replace camera-stack packages.

## Bench link established — 2026-12-08

Verified on the bench (FC disarmed, separate Pi power, only TX/RX/GND wired):

- **Firmware:** ArduPilot 4.7.2 (official), MAV_TYPE 2 (quad), sysid 1. Full parameter backup before any change: `data/pixhawk-ttyAMA2-20261208-before/`.
- **Wiring:** FC TX → Pi pin 29 (GPIO5), FC RX → Pi pin 7 (GPIO4), GND → Pi pin 14. Pi side is UART2 (`dtoverlay=uart2-pi5`, `/dev/ttyAMA2`). FC side proved to be **SERIAL2 (TELEM2)**: raising only `SERIAL2_BAUD` moved the heartbeat to the new rate.
- **Link:** 921600 baud, no flow control. 20 s at ~90 msg/s: 0 lost, 0 bad frames; commands acknowledged.
- **Rangefinder via Pi:** FC accepts `DISTANCE_SENSOR` from the Pi (synthetic 150 cm read back as 1.50 m in `RANGEFINDER`). Live TFmini-S frames were all distance 0 (sensor too close/covered on the bench); repeat `tools/fc_link_check.py` with a clear view ≥ 20 cm.

Parameter changes (audited old→new with readback in `data/pixhawk-config-20261208.json`, applied by `tools/pixhawk_configure.py`):

| Parameter | Old | New | Why |
|---|---|---|---|
| SERIAL2_BAUD | 57 | 921 | 30 Hz odometry does not fit in 57600 |
| BRD_SER2_RTSCTS | 2 | 0 | CTS/RTS not wired |
| VISO_TYPE | 0 | 1 | accept MAVLink external odometry |
| RNGFND1_TYPE | 0 | 10 | rangefinder data from Pi over MAVLink |
| RNGFND1_MIN / MAX | 0.2 / 7 | 0.2 / 8 | matched the old TFmini config. GRF-250 (2026-12-22): raised to 200 m, see below |
| RNGFND1_ORIENT | — | 25 | downward (default after enabling) |
| EK3_SRC2_POSXY / VELXY / VELZ / YAW | 0 | 6 | ExtNav as source **set 2** |
| EK3_SRC2_POSZ | 1 | 1 | baro (unchanged) |

**Deliberately unchanged:** EKF source set 1 (still GPS), arming checks, failsafes, modes. The FC behaves as before until something selects source set 2 (`MAV_CMD_SET_EKF_SOURCE_SET` or an RC switch with option 90). `VISO_POS_X/Y/Z` stay 0 until the downward rig's IMU/camera-to-FC transform is measured. No VIO is transmitted yet; items 4–5 above still apply.

Bench pre-arm messages seen (not addressed): `RC not found`, `Hardware safety switch`, `Compass 1 not healthy`.

## VIO odometry to the FC + GPS reference walk — 2026-12-15

`tools/fc_bridge.py` now sends the live estimator's health-valid poses to ArduPilot as
`ODOMETRY` (LOCAL_FRD/BODY_FRD, `reset_counter` = VIO epoch, quality 100), forwards the
lidar range as `DISTANCE_SENSOR`, and logs everything the FC sends (tlog plus a
CLOCK_BOOTTIME-stamped JSONL, TIMESYNC round trips). Nothing is sent while VIO is lost.
`tools/gps_walk.sh start|status|stop` runs recorder + bridge + LED watchdog detached.

Bench proof (replayed Dec 14 poses, FC disarmed): `PreArm: VisOdom: not healthy` and
`PreArm: Rangefinder 1: No Data` disappear while data flows and return when it stops.

| Parameter | Old | New | Why |
|---|---|---|---|
| LOG_DISARMED | 0 | 1 | FC SD log (GPS, VISO, EKF) during a hand-held, disarmed walk |
| VISO_DELAY_MS | 10 | 60 | measured camera-to-pose latency ~57 ms (Dec 14 live run) |

EKF source set 1 (GPS) remains primary; the FC checks and logs VIO but does not navigate on it.

## Flight drone (new FC) — 2026-12-18

New airframe: ArduCopter 4.7.2, fmuv3 board, QUAD/X, already tuned (MOT_THST_HOVER 0.38).
Pi on its TELEM2 (same wiring). User: the VIO module's arrow faces the same way as the FC arrow.
Full backup before changes: `data/pixhawk-newdrone-20261218-before/params.json`; after:
`data/pixhawk-newdrone-20261218-after.json`; audit: `data/pixhawk-config-newdrone-20261218.json`.

| Parameter | Old | New | Why |
|---|---|---|---|
| SERIAL2_BAUD / BRD_SER2_RTSCTS | 57 / 2 | 921 / 0 | Pi link, no flow control wired |
| VISO_TYPE / VISO_DELAY_MS | 0 / 10 | 1 / 60 | MAVLink ODOMETRY, measured latency |
| RNGFND1_TYPE / MAX | 0 / 7 | 10 / 8 | TFmini-S forwarded by the Pi |
| EK3_SRC1_POSXY/VELXY/VELZ/YAW | 3/3/3/1 | 6/6/6/6 | **VIO is the primary nav source** (POSZ stays baro) |
| EK3_SRC2_POSXY/VELXY/VELZ/YAW | 0/0/0/0 | 3/3/3/1 | GPS+compass kept as source set 2 (RC option 90 to select) |
| FS_EKF_ACTION | 1 (Land) | 2 (AltHold) | VIO loss in Loiter hands control back to the pilot |
| PILOT_SPD_UP | 2.5 | 1.0 | stay under the VIO 2.0 m/s reset (LOIT_SPEED_MS already 1.0) |

Unchanged, flagged to the user: `ARMING_SKIPCHK = -1` (all arming checks skipped), VISO_POS_X/Y/Z = 0
(lever arm not measured). `fc_bridge.py` now sends SET_GPS_GLOBAL_ORIGIN once VIO is valid if the FC has
no origin (no GPS), so Loiter can engage; `gps_walk.sh` passes `VIO_MOUNT` (default `aligned`).
`tools/mount_check.py` measures the VIO-IMU → FC rotation from gyro rates while the drone is tilted by hand.
