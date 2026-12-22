## 2026-09-30 working repeatable demo checkpoint

The user confirmed the grid-assisted camera+IMU demo works. The original physical
calibration and estimator are unchanged. Native and LAN controls use 120-second
manual takes and automatically save the actual screen. Startup failures now reach
the webpage; consecutive Start/Stop/save checks delivered 120 camera frames each
and both videos finalized with encoder exit 0. Each frame still reaches VIO; raw
camera image archival is disabled only for this experimental live demo to reduce
storage use. Full-rate acquisition remains the recorder default outside that mode.

A replacement power supply cleared undervoltage flags. The natural-feature room
trial passed a desk replay but lost tracking on a live wider turn, even with clean
power. Its approval is withdrawn. See docs/ROOM_DEVELOPMENT.md. No target-PnP pose
substitution is used. The original single-grid demo remains the live default.

Source recovery and version-control checkpoint: recovery/README.md. Raw recordings
and videos remain on the Pi by user choice; a source push is not an SD-card backup.

---

# VIO integration status

**Latest session update (2026-09-30 morning): user confirmed unchanged rigid mounting, lights on and readiness. Completed 12 offline comparisons and one fresh live movement attempt. All-axis fit improves one older motion replay but fails the older slide; fresh live run produced real poses then stopped on input backlog exceeding one second. Moving accuracy remains UNVALIDATED. Sensors are stopped; RViz shows the saved failed run. See [latest live plot](evidence/resume-20260930/live-result.png), [numerical review](evidence/resume-20260930/live-review.json), and [live repair notes](docs/LIVE_REPAIR_20260929.md). Enclosure CAD prompt: [prompt](output/enclosure/VIO_Enclosure_CAD_Prompt.md).**

Updated: 2026-09-26 23:45 IST. **Morning software package built. No new tests requested or performed. Reliable physical VIO and Pixhawk integration remain unfinished.**

## Staged plan and current gates
1. Camera baseline: fresh stock and recorder captures are clear; candidate wide geometry chosen. Original gray-image cause remains unproven.
2. Reliable acquisition: hardware FIFO and timestamped buffering implemented. 30-second checks and two ~90-second callback captures pass. Initial overflow fixed by separate raw writer; callback acquisition fixes frame loss in shorter tests. A full ten-minute callback run now passes raw capture checks; synchronization calibration is still pending.
3. OpenVINS: pinned native ROS-free build and adapter produced successful TUM VI room4 replay. Final install/replay adapter rebuilt successfully with ROS discovery disabled. Both stereo and monocular reference replays completed.
4. Calibration: target displayed on user's flat screen. Repositioned view decodes 35/36 tags. User ruler measurements agree at 133 x 133 mm across the six-tag square; measured tag width 17.733333 mm is saved with uncertainty caveats. Native Kalibr build, numerical smoke checks and actual camera-only calibration now pass. Camera-only intrinsics accepted after report review. One joint calibration candidate has converged; residual review, weight sensitivity and independent repeats are in progress, so it is not accepted for hardware VIO.
5. Hardware replay/live: physical development attempts run, but all failed usable VIO validation. No reliable physical trajectory yet.
6. Pixhawk bench: controller/firmware and wiring still unverified; no parameter changes.

## Confirmed baseline
- Debian 13.6 aarch64, kernel 6.18.39+rpt-rpi-2712; Python 3.13.5, Picamera2 0.3.37, rpicam-apps 1.13.0, libcamera 0.7.2+rpt20260817, Blinka 9.2.0, adafruit-circuitpython-lsm6ds 4.6.3.
- Original `/home/pluto/vio_test.py`, `vio_record.py`, recordings and diagnostics preserved. Script and boot-config backups in `evidence/baseline`; no boot/system-camera configuration changes made.
- Build dependencies extracted locally from authenticated Debian apt indexes; locks in `config/debian-deps.lock.json` and `kalibr-deps.lock.json`. No Ubuntu ROS packages or replacement camera stack. `sudo -n` originally required a password; no bypass attempted.
- Candidate sensor 1640x1232 RAW10, full 3280x2464 crop, 820x616 YUV luma, identity libcamera transform, 20 fps, exposure 8000 us requested / 7992 readback, gain 4, temporal denoise off. `config/camera-candidate.json`; exact geometry preserved with accepted camera-only calibration, joint calibration pending.
- Repositioned textured image: 202 FAST-20 corners across 21/25 cells. Original gray preview: zero FAST-20 corners. Invalid early probe configurations retained and labeled INVALID.

## Reference dataset result — NOT this rig
- OpenVINS commit `69488123ed9362dd44b6f28e7f4680abbff1442b`, native C++ ROS-free replay adapter in `adapter/`.
- Official TUM VI room4 512x512/16-bit archive verified against published MD5; SHA256 and provenance in `data/tumvi-room4/source.json`. Exported IMU is already calibrated, and published ground truth is in the IMU frame.
- Run `data/reference-room4-run1`: 2227 processed stereo frames, 2138 initialized states, first state 4.500 s, final 111.354 s. 2099 states matched valid ground truth intervals.
- One SE(3) alignment, metric scale fixed at 1: position RMS 0.02780 m, p95 0.05492 m; orientation RMS 0.963 degrees. This establishes a reference replay result only.
- Wall time 230.5 s; processing p95 142.0 ms while other compilation/acquisition jobs ran. Does NOT establish real-time throughput/latency.
- Pose/velocity, full 15x15 error covariance, timing, evaluation JSON, standalone HTML viewer, PNG and PDF trajectories saved in that run directory. PNG visually inspected.

- Final-install monocular reference `data/reference-room4-mono-run2`: 2138 states, 2099 ground-truth matches; position RMS 0.03529 m, p95 0.06614 m, orientation RMS 1.250 degrees. Wall 110.593 s for 111.35 s dataset duration; processing median 44.63 ms / p95 52.51 ms under concurrent load. Offline throughput is not a live latency pass. HTML/PNG/PDF and pose/covariance logs saved; trajectory inspected.

## Acquisition evidence and unresolved timing
- FIFO uses original 7-byte tags/payloads, sensor timestamps each gyro+accel slot, raw status/overflow, host receipt brackets and clock observations. SI conversion retains gravity and native XYZ.
- 10-second IMU probe: 2042 complete groups, exact 192 sensor-tick spacing, no overflow/parity error. Clock ~25.52 us/tick versus nominal 25 us.
- 30-second run `20260926_155002_wppo9qgy`: 602 frames, 6573 IMU groups, ~20.007 / 204.088 Hz, no detected loss/overflow. Updated checks include PGM header/size and clock-domain continuity. ROS bag roundtrip checks every timestamp and payload: all 602 images and 6573 IMU messages match. Exported data is calibration input, not a measured calibration.
- First 600-second attempt `20260926_155311_17b36cru` failed around 210 s: 908 ms FIFO service gap, full/overflow at 512 words, one camera gap. Raw originals and failure preserved.
- Second 600-second attempt `20260926_162024_igbwdg13`: 122895 IMU groups, no hardware slot gaps/overflow, but 11956 images and 8 request-sequence gaps. Failed complete acquisition gate. Disk image-write stall reached 1.2 s. Raw writer queue separates SD stalls from FIFO reads; status writing subsequently moved off camera capture loop too.
- Full-run global affine clock fit had ~20 ms p95 residual and even negative derived receipt latency. Its derived files are retained in `analysis-affine-v1`; it is NOT accepted as synchronized input.
- New offline mapping uses overlapping local affine fits, 1-second nominal knots and read brackets <=2 ms. Every fifth usable observation is withheld. On that 10-minute run, withheld residual p95 is 57.7 us; this is clock-map repeatability, not absolute camera/IMU synchronization. All actual hardware ticks/gaps remain explicit. 14 fault/clock-model software tests pass, including a rerun with the final read-width cutoff.
- Third attempt `20260926_163109_b1_wydcx` interrupted across an external reboot around 16:41; stale session says recording, logs contain NUL bytes, original process absent. Added `REBOOT_INTERRUPTION_AUDIT.json`; do not use for calibration or pass claims.
- Callback capture `20260926_170448_9cgf6d4f`: 1800 images / 18800 IMU groups, no faults; image writer survived 675 ms storage stall without frame loss. This session was stationary because user missed motion instructions.
- Guided moving capture `20260926_170903_uk5ads6d`: 1901 images / 19834 IMU groups, no acquisition faults; frame intervals 49.952–50.011 ms; clock held-out p95 24.68 us. Normal SIGUSR1 finish verified. Acquisition pass does not imply calibrated synchronization.
- Ten-minute callback run `20260926_171752_2_whzgna`: 12004 images / 122894 IMU groups, 20.00659 / 204.09293 Hz, no faults or missing files, FIFO maximum 48 words; camera interval 49.941–50.030 ms, clock held-out p95 34.04 us. Image writer stall 546 ms tolerated. `evidence/callback-600s-analysis.json`. Resource monitor covers only the latter part of the run, so this is not full live VIO/performance validation.
- Installed kernel changelog pins source commit `60ea684a8ace97bb0db1a16e20753bdd6ab371ff`. Matched CFE timestamps the frame-start interrupt using MONOTONIC; matched libcamera copies it unchanged. No exposure-midpoint correction assumed.
- Active V4L2 controls imply ~9.759 us/line and ~12.013 ms first-to-last row readout. OpenVINS has one timestamp per image and does not model this rolling shutter. Exposure phase, sensor/filter delays and spatial/time calibration remain unresolved. See `docs/TIMING.md`.

## Calibration and physical prerequisites
- Vector target `calibration/target/aprilgrid-a4.pdf`, nominal 20 mm tags / 6 mm gaps / 6x6 April36h11 with Kalibr two-bit border. All 36 IDs detected in digital render. NOMINAL YAML is explicitly unmeasured.
- User has no printer but has displayed target on flat screen. Repositioned capture `evidence/camera-wide-i5b74mbj/000.png` decodes 35/36 tags. Horizontal and vertical displayed extents both measured by user as 133 mm. Keep screen zoom unchanged.
- Kalibr pinned source `1f60227442d25e36365ef5f72cd80b9666d73467`; interrupted corrupt clone retained separately. Source archive SHA recorded. Native Python 3.13/Boost 1.83/NumPy 2/SuiteSparse 7 compatibility fixes are in `patches/`; Native build and binding/numerical smoke checks now pass. New SuiteSparse 7 template patch recorded. Reapplying all ten source patches to the verified pristine archive reproduces all 1629 source files exactly (`evidence/kalibr-source-reproducibility-runtime-final.json`), including the final CHOLMOD linking and Matplotlib fixes. Runtime checks pass: all calibration modules import, 20 quaternion conversion checks and 153 spline/derivative comparisons against SciPy, plus QR tolerance known-norm/large-value/invalid-layout tests. `evidence/kalibr-smoke-check3.log`. Actual camera-only Kalibr calibration completed on all 16 selected images, first in normalized units and then with measured 17.733333 mm tags. Measured report in `calibration/kalibr-camera-static16-measured/`; fx/fy 655.414/655.295 px (0.39/0.40% above accepted OpenCV), residual standard deviations 0.190/0.175 px. All 16 are fitted, so this is not a second held-out test. Residual/coverage PDF inspected: sparse extreme-corner coverage and occasional ~1.9 px errors remain. No joint extrinsics or offset produced.
- Camera-only attempt2 used 59 varied views but failed <1 px residual gates (training RMS 1.127 px). Independent motion rejection (<=2.5 px over each adjacent 100 ms interval) left only two distinct still views; that attempt is rejected as underconstrained. Third session remained largely stationary until user replied ready near its end; it serves as the ten-minute acquisition check. Session4 completed and supplied enough varied still poses for a camera-only fit.
- Detector investigation found small-tag SUBPIX refinement can produce 1.314 px static residuals; AprilTag edge fitting gave 0.510 px on the same view with the existing rejected K. Larger subpixel windows also improved it. Motion alone is not the established cause. Default candidate detector switched to AprilTag edge fitting with parameters recorded; old reports retained.
- Camera-only intrinsics accepted in `calibration/camera-820x616-v1/`: fx 652.87996, fy 652.69138, cx 402.74598, cy 293.51690; radtan [0.1900463, -0.3566297, -0.00164355, 0.00072082]. 16 independent still views, 12 fitting / 4 held-out; training RMS 0.379 px, held-out 0.200–0.591 px, coverage 24/25 cells, normal span 41.75 degrees. Residual plots reviewed and distortion radial derivative remains positive throughout image. `review.json` records accepted scope, hashes and limitations. This is scale-invariant static optical calibration only; IMU noise/extrinsics/time offset remain unaccepted.
- Guided session4 `20260926_172822_0aw0gyzi`: 6063 images / 62287 IMU groups, strict acquisition checks pass. Actual varied poses obtained after repeated explicit instructions; earlier stationary prefix retained. Saved normal guided finish.
- Preliminary 87.14-second stationary IMU Allan analysis in `calibration/noise-stationary-90s-provisional/` has no accepted random-walk values. Four of six axes show compatible short-time white-noise slope; temporal/colored variations need a longer stationary run. All 17 clock/FIFO/Allan software tests pass.
- User obtained a ruler and reported horizontal six-tag extent 13.3 cm (133 mm), giving horizontal tag size 17.7333 mm at gap/tag=0.3. Saved raw reply and derivation in `calibration/target/screen-measurement-20260926.json`. Vertical reply also 13.3 cm, consistent with square display. `target-screen-MEASURED.yaml` records tag size 0.017733333333333334 m and spacing ratio 0.3. Ruler/edge-placement uncertainty is unquantified; zoom/aspect changes invalidate target scale.

- Added buffered `--imu-only --temperature` mode for longer noise recording: no camera opened/images written, same FIFO settings, raw temperature bytes plus receipt brackets saved separately. Ten-second IMU-only, camera-plus-IMU regression, and IMU-plus-temperature runs all pass strict raw checks; 17 software tests pass. Temperature conversion follows ST/installed Adafruit driver (signed register 0x20 / 256 + 25 Celsius); temperature receipt time is not a hardware measurement timestamp.

- Buffered `record.py --imu-only --temperature` saves raw FIFO and separate 1 Hz die-temperature read brackets without camera storage. Ten-second IMU-only, camera-plus-IMU regression, and IMU/temperature captures pass raw checks; all 17 software tests pass. Evidence: `imu-only-smoke-analysis.log`, `camera-after-imu-only-change-analysis.log`, `imu-temperature-smoke-analysis.log`, `acquisition-tests-imu-only.log`. New source hashes are recorded per session.
- User confirmed the assembly is resting. The 30-minute noise run `data/noise-recordings/20260926_182118_wf02yn1t` completed normally at 18:51:18 IST. All 367344 groups pass raw continuity checks at 204.06899 Hz; FIFO max 21 words, raw queue max 2, no overflow. Clock held-out p95 20.58 us. Pi monitor covers nearly the full run, sampled 45.2–57.3 C and always throttled=0x0. However this is NOT an accepted stationary noise run: a large disturbance at ~524–530 s (about 18:30), smaller later disturbances and temperature drift are visible. Full-run Allan-derived candidates are rejected for noise use. User confirmed that the rig/table was disturbed and that both sensors stayed fixed relative to each other. This preserves the stated mounting continuity but does not make the disturbed samples stationary. Temperature conversion follows the installed Adafruit driver/ST convention (signed raw /256 +25 C); temperature receipt time is not asserted to be measurement time.
- `tools/assess_calibration_motion.py` preflights target visibility and multiaxis excitation. First run was interrupted by an external reboot; partial data and interruption marker retained. Host process check confirmed it absent. Second run completed detection but failed report serialization (NumPy integer); fixed run3 completed. In the selected 100–260 s camera interval, multiaxis gyro covariance has three positive motion components and target-pose visibility is 57–91% per 20 s window. P95 per-view reprojection RMS is 0.41–0.98 px. This is an excitation/visibility screen, not proof of joint observability. Selection and reformatted accepted intrinsics in `calibration/joint-preparation/`; noise input remains pending.

## Power, recovery, and Pixhawk
- External reboots observed around 16:08 and 16:41; none requested/executed by this project. A further external reboot occurred around 18:13. Current boot ID `44e17527-9457-46de-8c54-e35055bad738`.
- Previous boot repeatedly reported undervoltage and active throttling (`0x50005`) during work. User requested continuing software and plans supply replacement later. Current boot sampled `0x0` at 16:58; stable-power acceptance still needs a complete test.
- `/dev/serial0` originally points to Pi 5 debug UART ttyAMA10; no verified 40-pin UART/TELEM connection. No Pixhawk USB device seen in baseline. Identify firmware, verify wiring and back up parameters before bench configuration. No arming or motors authorized.

- New ROS-free `vio_stream` adapter compiled. Short official-reference transport test: 250 frames, 161 initialized states, one pending frame maximum. Full paced official room4 reference transport run completed: 2226 frames, 2137 initialized states, 2097 GT matches, position RMS 0.03596 m / p95 0.05757 m, orientation RMS 1.582 degrees; wall 111.397 s, processing p95 22.32 ms, max join queue one frame. Trajectory viewer/plots saved and visually reviewed in `data/reference-stream-room4-run1/`. These are reference data/software results, not live rig latency or accuracy. `tools/prepare_hardware_replay.py` exported two strictly checked hardware sessions without supplying guessed calibration.

- `tools/online_imu.py` causal clock and incremental FIFO decoder match all 122894 hardware groups in the ten-minute checked recording. Explicitly excludes 426 startup samples while clock warms up. Causal versus offline timestamp difference p95 23.09 us / max 81.03 us; prior-anchor prediction p95 44.10 us / max 408.45 us. This tests recorded arrival order; absolute camera/IMU synchronization is not inferred.
- Streaming fault tests reject all nine malformed/incomplete input cases. All 32 FIFO/clock/Allan/bridge/calibration-guard tests pass, including rejection of readings beyond the nominal gyro measurement range (separate from ADC clipping). `record.py --estimator-config` now connects buffered acquisition through the causal bridge and requires a hash-checked reviewed joint-calibration bundle; camera-only calibration was correctly rejected before device access. Physical live execution remains unperformed. The recorder changes passed a new 10-second physical camera/IMU regression (`data/recorder-regression/20260926_185148_jfw9bcgb`). Noise capture used the original loaded source, copied and hash-checked in its `acquisition_source/` folder.
- No Pixhawk USB serial device currently present; `/dev/serial0` remains `ttyAMA10`. No controller configuration changed.

- Noise quiet windows are analyzed separately at 60–500 s, 680–950 s and 1620–1740 s. Raw samples are unchanged and windows are not concatenated. Several white-noise slopes are compatible, but no accepted bias random-walk identification exists. Temperature, colored noise and small disturbances remain relevant. Reports in `calibration/noise-30min-*`; full disturbed-run plots reviewed and rejected for stationary identification.
- Exploratory joint attempt1 converged but aborted with exit 134 in optional covariance recovery: pinned BSplineMotionError explicitly throws for its Jacobian. No calibration was saved or accepted. Attempt2 completed successfully without that optional step; `UNCERTAINTY_LIMITATION.txt` explicitly records unavailable analytic covariance. It uses the original motion session camera interval 180–240 s (bag 182.054662994–242.054662994), 10 Hz feature extraction, original IMU timestamps and fixed accepted camera intrinsics. Selected camera positions span ~0.316/0.178/0.135 m along target-frame XYZ, with multiaxis rotations. No transform/time-offset is accepted yet.
- `calibration/noise-provisional-weights-10x/` contains explicitly experimental fitting weights derived from upper Allan envelopes of quiet windows and inflated 10x. These are empirical conservative surrogates, NOT identified white/random-walk coefficients or accepted hardware estimator noise. See its review.json and official Kalibr/OpenVINS guidance. Need residual/covariance review and 0.5x/2x sensitivity comparison, plus independent motion/restart validation; long-term noise characterization remains incomplete.

## Current joint candidate — not yet accepted
- `data/joint-calibration-attempt2` completed with the 10x exploratory weights. Mean image residual 0.247 px, gyro residual 0.00799 rad/s and acceleration residual 0.1010 m/s². Estimated camera-to-IMU timestamp shift +7.971 ms (`t_imu = t_cam + shift`); estimated camera/IMU separation 43.9 mm. These are fitted candidates, not established accuracy or a physical exposure-midpoint measurement.
- Weight-sensitivity runs completed. Across 5x/10x/20x exploratory weights: maximum pairwise rotation difference 0.145 degrees, translation difference 2.15 mm and time-offset difference 1.391 ms. Archived configurations/PDF reports and comparison: `calibration/joint-sensitivity-first-review/`. These fit the same measurements and are not independent acquisitions.
- User confirmed the disturbance and that camera/IMU mounting stayed fixed. Original raw data and separate quiet windows are preserved. Previous pre-range-review analysis hash is archived alongside the enhanced range report.

- A nonoverlapping camera interval 110–170 s also completed. Compared with 180–240 s: rotation differs 1.431 degrees, translation 3.642 mm and offset 0.486 ms. This is motion-interval repeatability, not an independent recording. `calibration/joint-independent-first-review/`. Do not accept the transform solely from convergence or these differences.
- Reviewed attempt2 report pages 4–12: predicted/measured motion broadly agrees; rapid-motion residual spikes exceed the displayed bounds, occasional reprojection errors reach several pixels, acceleration bias varies about 0.1 m/s². Gyro bias is comparatively stable. Rolling shutter and provisional noise weights remain limitations. Analytic covariance unavailable; no fabricated covariance added.

## Unattended work and resume point
- User is leaving and requested minimal testing, no repeated test loops and stopping if access is lost. Keep existing evidence; do not rerun passed suites without a concrete new failure/change.
- One end-to-end 15-second IMU job smoke check passed capture, analysis and provisional noise-report creation (`data/noise-job-smoke1/job.json`). No repeat smoke checks are planned.
- A detached, bounded **two-hour IMU-only capture** started at 19:22:39 IST, PID 10631, with automatic raw analysis and provisional noise plots afterward. Expected capture finish about 21:22:39 IST. Actual state is in `data/noise-job-unattended-20260926/job.json`; logs and temperature/resource data are beside it. It does not access the camera or Pixhawk and never auto-accepts calibration. Initial detached shell launch exited before starting; the Python session-detached launch was verified running. Raw data remains preserved if interrupted.
- One exploratory offline OpenVINS replay of the earlier moving recording finished with **1901 frames and zero initialized states (exit 1)**. It does not validate hardware VIO. It used actual fitted camera/IMU calibration and explicitly provisional empirical noise weights. Result/cause-to-investigate are saved in `data/rig-exploratory-motion1-run1/result.json`; no parameter sweep or further replay was started. Config: `calibration/rig-exploratory-offline-v1/`; output: `data/rig-exploratory-motion1-run1/`. This config stays rejected for physical live use. Initial YAML formatting failed before data processing; OpenCV-compatible formatting fixed, original files/error preserved.
- When resuming: inspect the unattended job result and stationarity/temperature plots, then diagnose the single exploratory replay initialization failure from the initializer prerequisites and recorded measurements. Do not assume a saved provisional report is accepted noise. Further hands-on movement and Pixhawk wiring/firmware checks require the user. Completed dependencies/builds do not need restarting.

The build, reference replay, static camera intrinsics and ten-minute raw acquisition continuity are established separately. Live hardware VIO, handheld validation and Pixhawk bench tests remain unperformed. Acceptance targets are defined in `docs/ACCEPTANCE.md`. Project remains incomplete.

## Pi Connect demo — 2026-09-26 22:35 IST
Launched saved reference OpenVINS trajectory in Chromium on the Pi Wayland desktop using data/presentation-demo/index.html. Viewer auto-plays actual recorded estimator positions, with a clear reference-dataset label; this is not physical-rig VIO. Initial HTTP port 8765 was already occupied (426 response); switched to a self-contained local file without modifying the existing service. Two-hour IMU job completed with capture/analysis exit codes zero; noise stationarity review remains pending.

## Actual rig replay diagnosis and current blocker
The initial adapter hid initialization diagnostics by forcing WARNING. It now honors configured verbosity. Enabled OpenVINS's supported stationary initialization via initial zero-velocity updates in a separate exploratory config; original configurations preserved. The first moving recording then passed the internal stationary initializer only near its end but never entered full visual-inertial tracking.

Selected original camera interval 100–155 s of session4, containing a stationary prefix and subsequent motion, without retiming or inventing measurements. This produced actual poses, but the first trajectory diverged by hundreds of metres. Inspected upstream ZUPT code: image disparity can OVERRIDE the IMU consistency check; prior wording claiming both were required was incorrect. A targeted correction disabled that override and removed extra 50x ZUPT covariance inflation on top of already inflated provisional sensor weights. The corrected replay produced 775 poses over 38.7 s but still diverges: XYZ spans ~38.9/42.1/17.2 m, maximum speed 5.56 m/s. This is **FAILED VIO**, not real travel and not an accepted demo. Visual updates are sparse; root cause of divergence remains unresolved. No further parameter sweep started.

Latest actual-rig diagnostic viewer: data/rig-static-start-poses4-demo2/viewer.html, conspicuously labeled FAILED. Saved complete poses, covariance, timing, plots and result.json. Reference demo remains separate. Next technical action is inspect visual-update rejection and measurement/calibration consistency; do not spend another long recording before resolving this failure. Two-hour noise capture completed raw checks with 1,469,326 groups, but five minute blocks contain gyro disturbances >0.1 rad/s and temperature changed 32.57–28.66 C. The full run is not automatically accepted as stationary noise.

## Live physical attempts — 2026-09-26 23:13 IST
Two explicit, bounded development runs used provisional calibration with a separate manual-development guard; accepted navigation calibration remains false. Saved actual camera, raw IMU, poses, covariance and latency. Neither run is a VIO pass.
- `data/live-demo/20260926_225750__hy5caq1`: gross drift, almost no accepted MSCKF features, then invalid/stale receipt timestamp error. Last camera view had 34 FAST20 corners across 9/25 cells, largely bedcover and plain cupboard.
- `data/live-demo/20260926_230715_ueia1hj6`: 2483 saved images, 2195 poses, ZERO poses with nonzero MSCKF features. Estimated travel reaches kilometres; terminal negative EKF covariance diagonal. Median processing 12.93 ms, p95 15.92 ms; sensor-to-output median 54.49 ms, p95 64.29 ms before failure. This is processing evidence, not accuracy.
- New image shows dark cupboard doors, 47 raw FAST20 corners across 12/25 cells. User asked to switch on brightest room light. Camera exposure diagnosis underway.
- The second run started during movement and accepted static initialization with ~9 px image disparity; initial estimated gyro bias differs from later resting mean by about 0.01 rad/s per axis. This is evidence of a weak stationary startup gate, not a complete explanation of earlier failures. No visual corrections were accepted in this run.
- Earlier v4 replay enabled upstream-supported online extrinsic/time refinement; it still drifted several metres on a small handheld grid motion, so is also rejected. Read-only copied-track triangulation diagnostic added; no vendor source changes.
- Browser development viewer exists in `tools/demo_viewer.py`; camera/trajectory are from the named physical session, and failures/recording end are labeled. Old viewer stopped to avoid unnecessary CPU usage.
Next: verify exposure and strengthen startup stationarity checks based on the observed false stationary initialization; test that targeted change on preserved input before another guided live motion. No Pixhawk work or accepted navigation output.

### Targeted startup/exposure check, 23:16 IST
- Auto-exposure probe `evidence/camera-wide-aqk6pxqn/`: same geometry, requested by camera ~49.96 ms / gain 4.83, versus fixed 7.992 ms / gain4 live setting. Auto probe is diagnostic only and does not replace frozen acquisition configuration. Bright image visually inspected; still largely plain cupboard.
- Raw FAST20 detections: dark image 47, histogram-equalized dark image 8515; auto-exposed image 203, equalized 637. This warns that equalization amplifies dark-image detail/noise; it does not establish repeatable tracking.
- Strict analysis of second failed live session found no raw continuity/image-file faults, but correctly retained `Session did not complete normally` and FAILED status. A clearly labeled diagnostic export was made without modifying the session or weakening the normal replay export guard.
- `rig-manual-demo-v2` changes startup disparity 15 -> 1.5 px and acceleration variation 0.45 -> 0.1 m/s2. The latter remains above the observed late-rest variation ~0.052 m/s2. These are algorithm gates, not measured new calibration. Single 800-frame (~40-second) replay of the failed capture with these gates withheld initialization entirely (image disparity still ~3 px), avoiding the known false startup. This is NOT a VIO pass. First generated diagnostic CSV had CRLF rejected by strict adapter; saved error retained and LF export used. No further sweep.
- Waiting for user's brightest-room-light action before another physical motion attempt. No acquisition running at this checkpoint.

Checkpoint: no camera/IMU/estimator processes remain running. All original captures preserved. Manual development v2 bundle hash/geometry/register review checks pass with the explicit experimental option; navigation acceptance remains false. New viewer compiled syntactically; no further hardware run performed while lighting response is pending.

## Error-reporting repair while lighting is pending
Previous goal turn made progress: preserved both failed physical runs and tested stricter startup rejection. No capture/estimator process is currently running; this is not a wait on an active recording.

The bridge now preserves the estimator exit code and a bounded final log excerpt in session errors when its input pipe closes. Previously both physical failures appeared primarily as BrokenPipeError in session.json. It also closes the dead input pipe explicitly. Three bridge tests (including a new failed-child/exit-code regression) passed. Streaming timestamp rejection now identifies input kind/sequence, measurement/receipt/current time and which condition failed. It retains rejection of future receipts and receipts older than one second; no stale-data allowance was added. Native adapter rebuilt and a single injected stale IMU record correctly reported older_than_1s=1. Evidence: `evidence/bridge-error-report-tests.log`, `evidence/stream-stale-reason-test.json`. These are software checks only.

The lighting response remains pending. No new physical data or valid trajectory was claimed; no controller connected or configured. Next physical action remains brightest room light, rig resting, then one camera check before deciding whether another guided VIO run is warranted.

## Physical prerequisite block — 2026-09-26T23:20:28.854339+05:30
The same pending physical prerequisite has persisted across three consecutive goal turns: brighter textured scene and user availability for guided motion. The preceding turn made concrete progress on error reporting; its targeted software checks passed. Current process inspection finds no recorder or estimator running; both physical live sessions are terminal FAILED, not active jobs to wait on. No new lighting confirmation or usable physical validation input has arrived. Further unattended replay/parameter sweeps would not establish the requested physical result and conflict with the request to avoid repetitive testing.

Goal is blocked, not completed. Source and evidence are committed; the full VIO and Pixhawk objective remains intact. Resume after the user confirms bright lighting with the rig resting: inspect one fresh image, then coordinate a single motion step only after genuine stationary initialization and adequate visual support. Pixhawk firmware/wiring and physical connection remain separate later prerequisites. No arming, controller parameters or operating-system changes made.

User reports room is already bright and requests actual image on Pi Connect. Fresh fixed-exposure probe saved in `evidence/camera-wide-lcsxolho/`; actual exposure 7992 us, gain4, full crop, image median43/255. Original image inspected and opened in Chromium on Wayland as a labeled saved still. Room brightness alone is not established as the fault: current manual exposure produces a dark image. No new VIO run performed.

User confirms current room lighting is the maximum available and suggests daylight tomorrow. One higher-gain probe performed: requested gain10.666666 reads back analogue10.24 (digital1.043), exposure remains7992us. Image median increases43 ->74/255; inspected image is brighter but still largely plain cupboard. Saved `evidence/camera-wide-0l03gi4b/comparison.json` and opened side-by-side comparison on Pi Connect. No tracking/VIO claim; default probe denoising differs from recorder Off. Frozen camera/calibration files unchanged. No acquisition left running. Further moving tests need adequate scene texture and user availability; daylight is a reasonable next physical condition, not a guarantee of working VIO.

## Build-only morning package (user request: everything except testing)

User authorized completing remaining software while deferring testing. Added `tools/demo_app.py`, `tools/session_view.py`, `ui/demo.html`, manual launcher/stop/install tools, and a desktop **VIO Demo** shortcut. The app is launched and idle on Pi Connect; no recorder or estimator process is running. Dynamic localhost address is in `data/demo-app.json`; reopening the shortcut reuses the app. No boot service installed.

Prepared controls: 30-second camera/IMU scene check, 180-second experimental VIO, graceful stop, bounded process duration, explicit first-motion guidance following stationary initialization, actual camera/trajectory/orientation/velocity, weak/stale/error states, saved-run browsing, CSV/report downloads. Every run gets its own directory and raw resource logs; no automatic accuracy acceptance or controller transmission. Source/configuration snapshots and estimator binary hash are now saved by the recorder. Error-related completion reasons no longer misleadingly say duration.

Built an isolated bench environment with pymavlink2.4.50, pyserial3.5, fastcrc0.5.0 and lxml6.1.3; all wheel hashes matched official PyPI metadata and installation used the recorded hashes. Camera environment unchanged. Prepared bounded firmware-identification/parameter-backup tool with optional information requests only; no serial device opened and no parameters changed. Firmware-specific VIO transmitter/parameters remain dependent on actual controller identification, as required by the original roadmap.

Compilation/syntax work only: Python byte compilation, JavaScript syntax compilation, shell syntax processing and native adapter build completed. Native build reported existing objects current. **No functional/unit suite, hardware capture, replay, or vehicle test was run for this package.** The new UI/control workflow is not thereby proven; morning operation remains the first physical exercise of it. Source/binary hashes and build scope in `config/morning-build-record.json`; [morning instructions](docs/MORNING.md), [bench preparation](docs/PIXHAWK_BENCH.md), dependency locks and setup tools are committed with the source.

Next: in daylight, open VIO Demo, inspect a fresh camera check, then start one bounded VIO run with the rig resting. Follow the console's movement instruction only after initialization and scene check; preserve any failure. Existing camera-only acceptance and earlier reference results remain historical evidence, not passes for the new physical pipeline. No promise of accurate morning output can be supported yet.

## Resumed daylight work — 2026-09-27
Pi rebooted (boot 5b7449c7-053e-4adc-a4a7-62bae841ebb4); old process IDs are invalid. Current throttling flags 0x0 and 47 GiB storage available. No previous capture was running. Restarted manual desktop app, current URL in data/demo-app.json.

Fresh fixed-geometry/exposure daylight probe: evidence/camera-wide-9bsc2umo/, 7992 us, analogue gain4, full crop, median112/255 versus previous night median43. Inspected actual image: shelf objects clearly visible, but bright window, plain surfaces and bedcover remain in view. FAST20 detects518 corners in24/25 cells; these are image observations, not tracking validation. Asked user to turn the rigid base slightly right to exclude window and frame shelves, then rest it.

Previous saved-data diagnosis now recorded: diagnostic replay data/zupt-motion-audit passed execution only, not accuracy. Target-pose comparison disproved the suspected seven-second late ZUPT release: the rig was stationary until approximately117.7 s in adapter time. No ZUPT correction applied. Gyro-only rotation disagreed with target-derived rotation by approximately3 degrees over initial motion. Diagnostic rotation/time and scalar gyro-scale fits yielded little improvement on a separate review interval (relative-rotation RMS approximately0.418 to0.414 degrees); no fitted correction was promoted to calibration. Reports: evidence/zupt-startup-pnp-comparison.json, gyro-only-pnp-integration.json, rotation-alignment-audit.json, gyro-scale-audit.json. These target poses are calibration-derived estimates, not independent ground truth.

Next: a single bounded daylight live run after scene positioning/rest; inspect actual initialization and visual updates before requesting one small translation. Physical VIO remains failed/unvalidated; no Pixhawk navigation output.

### Daylight result and mounting change
User confirmed that a camera/IMU mount shifted or may have shifted since yesterday. All joint bundle reviews carrying a mounting identity are now invalidated for physical use; original reviews backed up under config/backups/mount-change-20260927. Historical session snapshots and measured coefficients are preserved. Camera-only intrinsics are not automatically invalidated by rigid sensor remounting, but focus/lens or image-geometry changes would invalidate them and fresh target residuals must be checked. Mount shift is sufficient to require recalibration; it does not retroactively explain every earlier failure. User asked to secure both sensors in their final positions before fresh target recording.

Daylight run data/demo-sessions/20260927_101510_0394e91e/20260927_101510_ltp6x4fn completed normally:3601 images,37351 IMU samples, acquisition checks passed without listed faults.884 poses; only2 poses had any MSCKF constraints, at most2. Final estimated position(-27.14,-17.75,14.22)m for requested20cm movement: FAILED. Processing p95=13.29ms, sensor-to-output p95=61.79ms, maximum606.28ms; max pending image queue1. These are performance observations, not accurate VIO. Saved labeled trajectory and evidence/daylight-vio-result.json.

A single cropped replay reproduced no usable triangulation despite tracked image features. A targeted alternate upstream static start (without ZUPT) also failed; it remains an offline experiment and was not promoted. Image motion onset analysis records a brisk initial turn (peak angular speed~3.5rad/s); future rolling-shutter calibration/validation should use slower turns. Reports in evidence/daylight-motion-onset.csv, daylight-rotation-consistency.json. Essential-matrix rotation estimates can be degenerate and are not truth. No further live runs are appropriate with the invalidated joint calibration.

User clarification: mounts probably did not move substantially and are now fixed. This reduces certainty that mount shift caused the failure; it does not establish validity of the old joint transform. Calibration remains untrusted pending fresh joint measurement. User wants a physical demo with minimal repeated testing. Opened the actual daylight saved trajectory in Pi Connect, labeled FAILED; requested AprilGrid display for one fresh calibration capture. No further live estimation or controller work running.

Fresh target is visible at evidence/camera-wide-4653dsqq/000.png.17 decoded tags, whole board within image, same frozen geometry/7992us exposure/gain4. Existing camera intrinsics fit this one view with0.332px RMS; this is single-view consistency only. Awaiting ruler width/height for the currently displayed target; previous133mm scale is not assumed after zoom was adjusted. Recording has not yet started.

User reported current target extent12.5cm, recorded as horizontal width125mm. Vertical extent confirmation is pending; no target scale was promoted or joint fit started.

Fresh joint calibration capture started2026-09-27 10:40:21 IST: /home/pluto/vio-project/data/remount-calibration-20260927/20260927_104021_j3otjukh. User measured current six-tag extents125 x125mm; tag size125/7.5=16.6667mm, spacing ratio0.3. New measured target saved in calibration/remount-20260927/target-measured.yaml. User confirmed rigid mounting now fixed. Recorder has360s maximum and graceful SIGUSR1 finish; camera/IMU only, no estimator. Confirmed recording100frames with no session errors before requesting90seconds of smooth multiaxis motion, followed by done. Raw camera viewer opened in Pi Connect.

User has no time for further guided actions and requests an immediate demo. Fresh calibration capture already completed its360s bound:7203 frames, session errors empty; raw acquisition analysis and joint fit have NOT run for this capture. Captured motion adequacy remains unreviewed (earlier sampled intervals mostly stationary). No new calibration accepted. Preserved all data and closed only that capture's raw viewer. Opened data/presentation-demo/reference-demo-20260927.html, an autoplay of the earlier successful TUMVI OpenVINS output, clearly labeled reference playback; updated outdated physical-rig status text in this new presentation copy. Added explicitly named OpenVINS Reference Demo desktop shortcut. This does not meet the user's accurate physical VIO objective. No further capture or estimator process started.

User explicitly rejected reference playback and requests live VIO. Accurate live VIO cannot currently be delivered. New remount recording passed raw acquisition checks;20s gyro activity summaries show mostly stationary data with only brief disturbances, insufficient evidence of required sustained multiaxis excitation. No calibration fit attempted on this recording. Started bounded300s live camera/IMU acquisition at /home/pluto/vio-project/data/live-camera-20260927/20260927_105326_heqbuccy and opened its live viewer, explicitly with no estimator or position output. This is a camera feed, not fulfillment of requested live VIO.

## Continued estimator repair at user request
Added read-only rejection diagnostics to replay adapter. Rebuilt successfully after fixing const access to upstream ClonePose API. Initial build failed and an old-binary replay followed because that shell command lacked set-e; retained evidence/daylight-triangulation-reasons/ as obsolete diagnostics. Successful corrected run is data/daylight-triangulation-reasons-v2/. At initial motion t137.784s, all80 eligible copied tracks triangulated behind the camera (median depth-0.071m); at137.834s all96 were behind the camera. After motion, triangulation becomes ill-conditioned. Thresholds and upstream estimator unchanged. This identifies rejection mechanism, not its unique physical cause.

One structural startup experiment used upstream dynamic visual/inertial initialization on original poses4 data with measured resting gyro bias. Initialization converged, but the following trajectory diverged to kilometre scale. Rejected; no live configuration changed. Evidence: data/dynamic-start-poses4-review/, data/dynamic-start-diagnostic-config/.

Built tools/deskew_replay.py, an OFFLINE rotational rolling-shutter prototype. It preserves original images/timestamps, uses gyro integration and the candidate extrinsic rotation to remap rows to the calibrated effective frame time, masks invalid borders, and records explicit readout sign/phase assumptions. Translation and exposure blur remain uncorrected. Positive12.013ms readout hypothesis is based on the recorded driver line timing; scan direction and optical phase are not validated. Three analytic geometry/no-extrapolation checks passed. Processing saved original-mount poses4 sequence in data/deskew-poses4-positive/ before evaluating any trajectory. No rolling-shutter correction enabled live.

### Completed repair experiments — 2026-09-27
Deskew conversion completed all1100 frames. Prototype cost median307ms/p95 325.5ms per frame, already too slow for20Hz live use. Paired target fit median RMS0.4276 ->0.4253px and p95 0.7290 ->0.7156px (81 paired frames) is a small image-level change, not VIO validation. Corrected replay produced775 poses but drifted166m on the small original motion, worse than the already-failed uncorrected5.56m span. Rejected. Dynamic-start candidate also failed (kilometre-scale divergence). No experimental estimator settings or deskew were enabled live.

Full results and reproducible experiment descriptions in calibration/estimator-repair-20260927/report.json and docs/ESTIMATOR_REPAIR_20260927.md. The changed adapter only adds read-only rejection diagnostics. Current mounting remains untrusted; the latest six-minute calibration recording had only0.322% of bias-corrected gyro samples above0.05rad/s, mostly stationary with brief disturbances. Bias drift prevents treating long gyro-only angle integration as ground truth. Excitation review stored in calibration/remount-20260927/excitation-review.json. User declined further guided movement at this time. Further parameter sweeps or substituting playback/live camera for live VIO would not fulfill the task. Required next physical evidence remains usable multiaxis calibration motion of the now-fixed assembly. Full VIO/validation/Pixhawk objective remains incomplete.

## Blocked audit — 2026-09-27T11:35:53.740642+05:30
The same physical prerequisite recurred across the recent live-demo request, build request, and this goal continuation: the current assembly lacks trustworthy joint calibration, the fresh recording is predominantly stationary, and the user has declined further guided motion for now. The build turn and continuation made concrete progress in failure diagnosis and tested two supported hypotheses, but both failed. All involved offline jobs are terminal; both bounded physical captures report completed. No justified further software-only change is established by these results, and further speculative replay loops would conflict with the user’s request to avoid them. Marking the full goal blocked, not complete. Resume requires usable multiaxis camera/IMU recording of the fixed assembly or another concrete diagnostic input that resolves its measurement/calibration inconsistency. Pixhawk verification remains a later separate unmet prerequisite.

## Guided calibration resumed — 2026-09-27 11:40 IST
User is ready holding the fixed assembly. Started bounded600s raw camera/IMU recording data/guided-calibration-20260927/20260927_114015_36h7_85a; no estimator. Current target125x125mm and zoom must remain unchanged. Initial sandbox attempt had no I2C device and captured nothing; preserved separately. Hardware recorder launched outside sandbox with approved permission. Confirmed frames and raw FIFO records advancing. Next: guide one slow motion at a time, then assess excitation and target visibility before any joint fit. No VIO accuracy claim.

## Guided capture review after resumed access — 2026-09-27
Capture data/guided-calibration-20260927/20260927_114015_36h7_85a completed its600s duration automatically while tool approval was interrupted;12004 images,122897 IMU groups. No recorder left running for this session. Acquisition analysis FAILED with one near-full-scale accelerometer group; preserved report and original data. Peak gyro norm8.494rad/s and accel norm45.31m/s2 indicate abrupt motion; cause not established. Strict decoder rejection retained. Diagnostic motion windows and target checks saved in calibration/remount-20260927/guided-motion-check-1.json and guided-target-check-1.json. Seven of eight sampled frames decoded zero tags; one decoded two. Final image has target low/right viewed obliquely. Simple diagnostic contrast/threshold variants did not recover tags; none promoted. No joint fit or VIO run performed. Next physical action: position whole rigid base directly in front of screen at grid height, keeping screen and zoom fixed, then confirm a fresh image before another motion capture.

Fresh centred probe evidence/camera-wide-4iyha61a detected20–22 tags/frame at unchanged frozen geometry/exposure/gain. User ready; started guided retry data/guided-calibration-20260927/20260927_120357_0313wy3v,600s bounded raw capture,no estimator. Confirmed frame/raw arrival and 20 tags in a recorder image. Next: one small slow left/right tilt repeated3times, holding assembly throughout; awaiting done before the next axis. Target zoom remains user-confirmed125mm scale; no calibration acceptance yet.

Guided retry user replied done near600s duration. Capture20260927_120357_0313wy3v completed12005frames. Incremental strict decoder through582.9s found no fault; measured brief rotations around530–560s, peak1.93rad/s; most of run stationary. Sampled target detections mostly14–23tags, one4tags. Final image reveals chat window overlaid on target left side; do not assume unobstructed grid throughout motion. Diagnostic details guided-retry-check-1.json; full acquisition analysis launched. No joint calibration accepted. Next: restore AprilGrid window to foreground without zoom/size change before continuing guided capture.27GiB free; avoid unattended repeated long recordings.

Retry full acquisition analysis completed: raw_capture_checks_passed=true, faults=[], near_full_scale_groups=0. This verifies acquisition checks only, not sufficient excitation or joint calibration. No capture is running; waiting for target foreground restoration.

## Next guided axis — 2026-09-27 12:30 IST
User ready; fresh probe evidence/camera-wide-nw2wy_2y shows unobstructed full grid,29–32 decoded tags. Started bounded600s raw capture data/guided-calibration-20260927/20260927_123044_sey8fib2; confirmed saved frames, raw FIFO arrival, no reported errors and 27 tags in recorder image. Camera settings unchanged;125mm target assumption retained with unchanged zoom. Next instruction: gentle whole-base up/down nod, about10degrees,4seconds each way,3cycles, with target window foreground. Hold still afterwards and reply done. No estimator running or calibration acceptance.

## Nod instruction result — 2026-09-27
Capture20260927_123044_sey8fib2 completed600s automatically with12005frames and no recorder errors. Strict incremental FIFO decoder through602.12s reported no fault. Bias-corrected gyro exceeded0.05rad/s for only approximately0.137s total, peak0.115rad/s; data does not show requested sustained nodding. Latest nine image samples decode26–30tags; grid remains unobstructed. Saved guided-nod-check-1.json. No new capture started, no joint fit or live estimator run. Need clarify which object moved and whether movement happened during recording; do not repeat long captures without resolving this mismatch. No full acquisition-analysis pass claimed for this capture.

## Native tutorial RViz demo — 2026-09-28
User explicitly requested the physical live display in Patrick Geneva's YouTube tutorial at48:00, rejected browser/reference substitutes, and authorized Pi configuration and provisional operation without a printed AprilGrid. Retrieved and visually inspected that exact frame (`evidence/tutorial-48min/48m00.png`). It is native RViz with feature-tracked images, green trajectory and orange/red3D points. Installed local verified Debian RViz/ROS dependencies, added native controls/desktop launchers and real OpenVINS image/landmark export. One camera shown for this monocular rig. Default VIO Demo desktop entry now opens RViz controls; old browser sources remain explicit legacy options.

User confirms current rigid mounting: IMU+X camera-forward, +Z upward when image upright. New explicitly provisional bundles use R_cam_imu=[0,-1,0;0,0,-1;1,0,0], unknown translation initialized to zero, prior timing only as a guess, unchanged accepted camera intrinsics and existing provisional noise. Original invalidated bundles were preserved and no navigation-acceptance flag was enabled. User requested trying without calibration; manual-development authorization is specific to this attempt. Camera room variant uses16ms exposure and CLAHE; timing and motion blur remain unverified.

Found/fixed a real adapter startup bug: upstream initialized() stays false during successful stationary initialization/ZUPT until the first normal visual update. The adapter now distinguishes stationary_ready using initialized_time and current state timestamp, exports actual stationary poses, and tells the user when to move. Upstream estimator and gating thresholds were not changed. Native export reference check:250frames/161poses and snapshot/CSV pose agreement. Saved physical stationary regression:500frames/440poses, final position norm~1.90mm, max estimated speed0.00875m/s; only validates stationary export, not moving accuracy.

Physical moving runs remain FAILED. First native run20260928_205257_kvkxz8a7:3900frames, raw checks pass, divergent trajectory; preserved/rejected. Second run20260928_210213_bupx9z0y:1921frames, raw checks pass, only9/1881 pose frames with MSCKF updates, max estimated position norm463.7m during requested slow sideways-and-back movement. User confirmed movement done and resting. Stopped both normally, saved explicit rejection in each vio/display-review.json; no sensor or estimator process left running. Camera/gyro diagnostic had insufficient reliable essential pairs to justify a replacement transform. No parameter sweep or fabricated pointcloud. Native display is implemented, but working moving VIO is not achieved. Details:docs/NATIVE_RVIZ_20260928.md and evidence/tutorial-48min/*result.json.

Left native controller/RViz open to review the last FAILED capture, explicitly marked stopped/rejected. Controller can start a new bounded physical run only on user button press. Review warnings stay at the fixed origin even if pose diverges. ROS core useslocalhost:11319; no system boot service or autopilot connection. Remaining task is trustworthy camera/IMU calibration and successful motion validation; do not describe display implementation, zero-velocity output or reference checks as successful physical VIO.

## User hardware photos reviewed — 2026-09-28 21:2x IST
Inspected all4 references in `/home/pluto/Desktop/New/New folder`, including tutorial output and3 hardware photos. Readable Adafruit logo/LSM6DSOX label now corroborates the IMU breakout identification. User explicitly confirms +X forward,+Y left,+Z up; board arrows are consistent. Camera sits on upright cardboard flap and IMU on horizontal flap, connected by a crease. Potential relative flex is an observed mechanical concern, not proven cause of drift. Lens is behind a cardboard opening; possible clipping likewise remains unconfirmed. Need user to brace/check corner and lens, then indicate ready before a short guided camera/gyro axis-consistency capture. No capture started while requesting physical preparation. User offers to help with required actions; previous refusal of guided motion no longer applies. Exact photos/hashes and observations saved in evidence/tutorial-48min/reference-photo-review.json. Copy of existing AprilGrid PDF placed at /home/pluto/Desktop/AprilGrid-A4.pdf for later calibration; no target size assumed. Pi has rebooted (new boot ID), prior display/capture processes are no longer running.

## Remounted rig check — 2026-09-28 21:52 IST
User reports mounted. Ten-second static acquisition 20260928_214447_qns214xq passed raw checks; visible scene cabinet/bucket, lower image partly fabric. Nominal axes unchanged (+X forward,+Y left,+Z up); translation unknown. Earlier provisional bundles explicitly invalidated after remount, backed up under calibration/remount-check-20260928. No new joint calibration accepted.
First yaw capture 20260928_214556_y2w6bkad completed its90s bound with1801frames and raw checks pass. New read-only tools/check_rig_rotation.py found449pairs but only2 above1deg/s gyro motion; image yaw varied only roughly0.26degrees. Insufficient requested turn for axis validation. User confirmed two turns done around21:51, after capture ended around21:47; movement timing is unresolved. Do not interpret integral of absolute noisy gyro as actual rotation.
Fresh600s maximum RAW ONLY recording started21:51:48 to accommodate response delay; PID8304, boot ID6822b787-6b8e-4998-9624-0e3b35e7942a, logs/job in evidence/remount-check-20260928/yaw-retry-*. Stop gracefully with SIGUSR1 when user confirms completed turns. Estimator remains stopped. No drift fix or axis validation claimed.

## Captured remount turns and estimator checks — 2026-09-28 22:0x IST
User replied done while retry recorder active; normally stopped PID8304 with SIGUSR1 at21:53:38. Saved2161frames and22486IMUgroups, strict raw checks pass. Requested turns ARE present around60.6–89.0s in data/remount-yaw-retry-20260928/20260928_215148_z2zu_n68. Camera-bearing/gyro yaw rate correlation0.9955 supports nominal yaw direction, magnitude slope1.208 does NOT establish a sensor scale error (translation/rolling-shutter approximation). Visual/gyro graph and sampled images inspected. Full extrinsic calibration remains absent.
Offline nominal parameter replay failed:1169poses,65.2m maxposition norm,84poseframes with MSCKF features. It left initial ZUPT around51.6s before main movement. One evidence-based experiment enabling upstream inertial-gated ZUPT reentry (zupt_only_at_beginning:false, no changed thresholds) also failed156.4m. Both saved/rejected; no live calibration/configuration accepted. Essential rotation diagnostic on same data is poorly conditioned/ambiguous; fitted24.4degree change NOT applied. Detailed evidence in evidence/remount-check-20260928/remount-result.json and *replay-result.json.
No camera/IMU or estimator process running. Asked asynchronously whether user can use computer-screen AprilGrid or has printout. Given prior lack of printout, prepared/opened native screen target with tools/show_calibration_target.py; all36 digitally rendered IDs independently decoded. Calibration display only, not requested VIO output. Red horizontal/vertical measurement lines span the actual six-tag outer edges (75module widths; tag size is measured span /7.5). Need user measured both lengths (reject anisotropic display scale), target unobstructed in camera, and unchanged monitor zoom before new capture. No current screen target physical size assumed.

## Printed target placement check — 2026-09-29 19:19 IST
User now has printed AprilGrids around room and asks whether one on cupboard at approx120cm is suitable. Captured3seconds/60frames using existing authorized recorder prefix and unchanged room settings; normal completion, no session errors. Pi rebooted:boot55417e1e-8a40-412e-9be0-ee6b8e77ca41. New capture data/printed-target-check-20260929/20260929_191930_ulmsjxis. Inspected actual current frame: mostly close fabric with floor/bucket above; no printed grid visible. OpenCVt36h11 border1 and2 detects0tags in3sampleframes. This does NOT establish grid detectability at120cm because it is out of view. No continuous acquisition or estimator running. Advised aim whole fixed assembly at one target first, move closer rather than repaste; A4 starting distance40–60cm is provisional pending image check. Kalibr official target instructions verified: hide external AprilTags during calibration, keep board flat, measure actual printed dimensions. User printed pattern identity, actual size, visibility and subsequent movement/calibration remain outstanding. Evidence report and current-view.png under evidence/printed-target-check-20260929/. No new calibration accepted.

## Printed grid visible after repositioning — 2026-09-29 19:22 IST
User says assembly fell and asks recapture. Completed3s/60frame check20260929_192250_ej0wm23d, no recorder errors. Current image now shows TWO grid sheets on cupboard, oblique low viewpoint. Neither decodes in3sampledframes (36h11border1or2). Right-hand grid spans roughly70x75pixels, tags around8–11pixels by visual assessment, too small for reliable current detection. Advised whole rig closer to right-hand sheet (start40cm), lens near target centre height and only one grid visible/cover other sheet. No target geometry or calibration accepted. New evidence evidence/printed-target-check-20260929/repositioned-192250/. Capture stopped. Fall may have shifted relative mounting; check rigidity before later calibration, do not assume transform unchanged.

## Wall-mounted printed target check — 2026-09-29 19:25 IST
At user request recaptured3s/60frames20260929_192501_mdt69268 after aiming at different wall sheet. No recorder errors, normally stopped. Visually one grid near top-right, printed pattern roughly110x90px; no native36h11tags detected in3frames withborder1or2. Saved actualview/report under evidence/printed-target-check-20260929/wall-192501/. Also performed separately labelled3xupsampling raw/CLAHE detection diagnostic; does not add physical image resolution. Next move whole assembly roughlyhalfcurrentdistance and centre grid; no need repaste. Printed target metric dimensions and mounting rigidity after fall remain unverified. No calibration fit or continuous acquisition started.

## Printed grid readable at closer distance — 2026-09-29 19:30 IST
User ready; completed3second60framecapture20260929_193020_0jp2u04g, raw capture checks pass. Native-resolution36h11two-bit-border detection14,19,19tags in3sampledframes; typical tag edge36.5–36.8pixels. Visually confirmed supplied print (labelnominal20mm/6mm) and IDs0–23. Upper part of grid clipped at image top, lower visible grid/readability now adequate for preparation. Advised keepdistance and tilt whole assembly upward to centre entire grid. Need actual printed six-tag horizontal and vertical extents (excluding white paper and separatecornerdots) before generating measuredtargetconfig; tagSize=extent/7.5 only after confirmingequalaxes and spacing0.3. No printedscaleassumed, nojointcalibrationaccepted. Capture stopped; noestimatorrunning. Evidence evidence/printed-target-check-20260929/closer-193020/, annotated detections-border2.png. User reportfall remainsreason tocheckrigiditybeforemotion, notproofrelativeextrinsicshift.

## Printed target source identified — 2026-09-29
User states file in output/calibration is the exact image printed. That literal directory was not found in common/workspace searches; identified matching supplied file /home/pluto/vio-project/calibration/target/aprilgrid-a4.pdf and identical Desktop/AprilGrid-A4.pdf (sha25601b198c82f36ae0507ca2707eb3d7920dccff069f2dcd57372ac63169abdf800). PDF text confirms6x6t36h11two-bitborder,20mmtags,6mmgaps, nominal100mmmeasurementline, A4 Actualsize instruction. This agrees visible printed label and detectedIDs. Earlier125/133mmmeasurements belong to screen displays and cannot serve as printedscale. Simplified requestedphysicalmeasurement to just printed100mmreference line; no need resendfile or reidentifylayout. Printscaling stillunverified, nojointfitstarted. Save source-target-confirmation.json in evidence/printed-target-check-20260929/.

## Proceeding with nominal printed scale — 2026-09-29 19:40 IST
User has no ruler and simply printed suppliedPDFonA4; ruler requirement removed for preliminary work. Created calibration/printed-room-20260929/target-ASSUMED-A4.yaml:6x6,20mmtags,6mmgaps, explicit unmeasuredprintscale. preparation.json accepted_for_hardware_estimation=false. No nominalscale promoted to measuredscale. New3secondcheck20260929_193953_qonhx70s detects19tags, gridupperpartstillclipped.
Started RAW ONLY guided600smaximum recording data/printed-calibration-20260929/20260929_194041_w49d3hcz at19:40:41, PID5194, execsession76390, boot55417e1e-8a40-412e-9be0-ee6b8e77ca41, finish-on-usr1 enabled. active-capture.json savesidentity/targethash. Keeprecordinguntiluserdone thennormalSIGUSR1stop; do not leaveitwaitingafterconfirmation. Plannedinstruction: aim slightlyup tocentre wallgrid, rest5s, repeatgentle yaw/pitch/roll turns ofwholeassembly, shortside/up/down/forwardbacktranslationswhiletargetvisible, rest5s, replydone. Camera820x61620Hz16msexposure/gain4, IMUoriginalFIFO; noestimator. Mustinspecttargetvisibility/rawchecks/excitationbeforeattemptingfit. Allmetricfitresultsremainprovisionaldueunknownprintscale.

## Guided printed-target motion completed; fit in progress — 2026-09-29 19:5x IST
User completed all movements and reports hand shaking plus camera angle changing because cardboard support is inadequate. Recorded exactconcern in calibration/printed-room-20260929/mount-instability-report.json; relativeflex possible and invalidatesfixedextrinsics ifpresent. User asks actualoutputtoday and renewsallPiaccesspermissions. After interruptedstopattempt, verifiedPID5194/bootidentity and SIGUSR1stop at19:44:52. Saved4982frames; strict rawchecks pass. All3IMUaxesexcited mainly84–170s; rapidturnspeaks~80deg/s. PnPtargetvisibility reducedduringfastmotion (27–62%windows), highbefore/after; survivingfitsmedian0.3–0.4px. Geometryunchanged butexposure8->16ms: added explicitexposure-onlyexception toread-onlymotiondiagnostic aftercomparingallnonphotometricsettings; runtimecalibrationguardsremainunchanged.
Exportedandverifieddata/printed-calibration-20260929.bag (alltimestamps/payloadsmatchsource). Fullmotionpreflightfinished. Kalibrpreliminaryfit runningcalibration/printed-room-20260929/joint-fit, process5642, execsession5364, interval80–175sfrombagstart, sourcecameraonlyintrinsics, nominal20mmprintedtarget, existingprovisional10xnoiseweights. Noacceptedcalibrationyet. Diagnosticcamera/IMUrotationsuggests14.46degreechangefromnominal and1.6mstimeoffset, withheldrotationerrorp950~1.82deg; notpromoted.
Nominal-axisofflinebaseline onunchangedselectedcamera72–180s/IMU70–183s FAILED severely:3034mmaxpositionnorm,42/1927poseframesMSCKFupdates. Savednominal-replay-result.json. Candidatefitreplaystillrequired. Nativecontroller nowaccepts--calibration andpreflightsreviewbeforelaunchinghardware; help/syntaxandinvalidateddefaultrejectionchecked. Defaultoldbundle remainsinvalidated; nohardwareestimatorrunning.

## Current live trial after preliminary fit — 2026-09-29 19:58 IST
Kalibr80–175sfitcompleted. FittedRdiffers12.596degfromnominal, leverarmnorm43.995mm, dt4.109ms; reprojectionmean0.363px, gyromeanresidual0.0208rad/s, accelmeanresidual0.2407m/s2 withlargeoutliers. Residualplotsinspected; currentmountingandprintscaleunverified. Offlinecandidate replay STILL FAILED (4266mmaxposition,31/1926poseframesvisualupdates), worsethan3034mnominalbaseline. Do not claimfix oracceptedcalibration. CandidatecfgOpenCVmatrixindentationconvertedwithnumericalequalitycheck; originalfitretained.
Userexplicitlyrequestsatleastactualoutputtoday with knownpoorcardboardmount. Createdseparate manual-live-attemptbundle withmanual-development-onlyapproval,accepted_for_hardware_estimation=false, failed-replayreports/instabilityreportsincluded. StartednativecontrollerPID6187withthisexplicitconfig. REALlivecapture data/native-live/20260929_195713_4yn7523l,recorderPID6205,boot55417e1e-8a40-412e-9be0-ee6b8e77ca41,300smax,finish-on-usr1. RVizandbridgeverifiedonscreenshot native-live-desktop.png; livecamera/OpenVINStracks,stationary_readytrue,zeromovingpointcloudyet. StatusMOUNTUNVERIFIED. No reference orcamera-onlysubstitute.
Newtools/watch_short_demo.py watchesonlythisrecorderidentity andwritesrejectedreview+SIGUSR1 iftheinitializedestimateexceeds5mpositionor3m/s duringrequested~10cmdesktest. current-live-attempt.json storeswatcher/PIDs. This isnotgeneralqualityvalidation. Needusergentle10cmsideways/backmotionthenstop/check; livecaptureisACTIVEandwillendafter5minorwatchdog/userstop. No navigationorPixhawkconnection. Nativecontrollerhelp/syntaxandpreflightinvalidateddefaultrejectionpassed.
# Repair window — 2026-09-29 20:10–20:40 IST

User authorized thirty minutes autonomous Pi work, requests real moving OpenVINS/RViz only. No alternative pose source or reference playback used. Findings/report: docs/REPAIR_20260929.md; evidence calibration/repair-window-20260929/.

LSM6DSOX electrical self-test passed all six axes following ST example; exact original registers restored and checked. New five-minute IMU-only capture data/repair-static-20260929/20260929_201729_qda98zjz:61262 samples,204.139Hz,strict raw checks pass. Bias nonzero but no evidence of dead axis. Independent target-PnP vs integrated gyro on latest guided motion shows3.38deg vs12.63deg over3.55s, and2.03deg vs6.87deg over14s; gravity direction changed6.29deg. Strong evidence of inconsistent relative motion consistent with user-reported cardboard flex; not proof flex is sole cause. Fixed extrinsic rotation cannot reconcile different relative-rotation magnitudes.

Changed ONLY zupt_only_at_beginning true->false in new manual development bundle calibration/repair-window-20260929/manual-continuous. Inertial gates/noise unchanged; visual override remains0. Selected slow replay7.607m->0.0927m excursion; full old live recording0.1326m with new config. Still only5–6 visual-update frames/noSLAM; fast calibration motion still4266m. This is a partial stopping fix, NOT accurate moving VIO. Default native controller now selects this manual-only bundle; navigation acceptance remainsfalse.

Clock CausalClock now fits latest8 training anchors after original16-anchor/1.5s startup, retaining3sec observation-sufficiency window. Saved live failure showed sudden~0.5%sensor/host clock-rate change; original3secfit hit1ms held-out limit. New fit passes4saved-record arrival-order checks max0.264/0.431/0.631/0.478ms; all stale/monotonic/1ms limits unchanged. Five-minute full payload comparison passed.8clock+3transport+9guardtests pass.

Adapter snapshot now exports actual upstream zero_velocity_update, age of last MSCKF update, and raw luminance mean/std; display/controller visibly report stationary, weak tracking, dark, stale states and frame/age. Native recordings can use losslessPNG;20-image exact pixel roundtrip passed,~18ms encoding. FirstPNGtest's lazycv2import starved acquisition; moved import before hardwarethreads. Analyzer supports strictPNGdecode/geometry/type; all failed attempts retained. Fresh native test90seconds at20:34:05 (data/repair-live-20260929/20260929_203405_rnmp287n):1801frames,18561IMUsent,normaltransportend,maxclockerror0.294ms. NOinitializedstates due darkness; estimator exit1 correctly retained. Frame metadata same16msexposure/gain4 butreportedLux142.2->0.89 andmeanluma106.3->16.8. Asked user asynchronously whether roomlights switched off; noanswer yet. Do not claim fresh stationary VIO passed.

Final GUI live session will be in data/native-control/current-session.txt; runs bounded5min. Need lights on and rigid commonframe/bracket before fresh calibration/moving validation. Camera and IMU need not share same plane. Useroriginalaxis+Xforward,+Yleft,+Zup retained. Printedscale stillnominal but not immediate cause of demonstrated rotational mismatch. Allworkuncommitted; do not reset unrelated earlierchanges.

Final return GUI started20:38:01, controllerPID11106; session /home/pluto/vio-project/data/native-live/20260929_203803_y6byvq9q, recorderPID11123. Snapshotfresh~0.07s, sceneLuma16.78/std0.81, noinitialization. Five-minuteboundendsabout20:43. Noothercameraowner. Fresh90sec testtransportandPNG checkscompleted, estimator correctlyfailednoinit; reportupdated. Userstillaway/noansweronlights.

## Lights restored and rigid mounting confirmed — 2026-09-29 21:33 onwards
User confirms roommate switchedlights off, asksrecheck. Restored actualnativecapture data/native-live/20260929_213333_3in6mrhs,135lux, initialized then diverged594m duringrepeatedturns/occlusions (not stationary); normalstopandexplicitrejection. RawchecksPASS1581camera/16746IMUbagpayloadverified. User explicitly confirms BOTH SENSORS RIGID NOW; do not presume priorflex continues. Newtargetgyro diagnostic41movingpairsheldoutoldRerrorp501.82deg,p954.61deg; freeR/dtfitdoesnotresolve. Newjointfit20..70scompleted joint-fit-v2 (v1syntaxfailurepreserved), Rchanges10.48deg,dt-5.572ms,translation[-37,-47,+48]mm,reprojectionmean0.590px,gyroerror0.0249rad/s,accel0.275m/s2. Newcalibration REJECTED: samecurrentdataoffline39.97m vs21.91m baseline; disablingCLAHEworse413m. Nonepromotedlive. Detailedfiles calibration/lights-return-20260929.
User replied Resting—hands off. Started freshactualnativecontrollerPID20065 with existingmanualcontinuousconfig, sessiondata/native-live/20260929_214205_goon60aj,5minboundendsabout21:47. Stationaryupdatesactive~5mmpositionnorm, no3Dmap/visualupdatesyet. Nowasked ONEcontrolled10degleftturnover4secandreturn4sec,keepgridvisible,nofingers,restreplyDone. RecordingACTIVE, awaitinganswer; stopnormallyoncecompleteandpreservecheckeddata. Needjudgepairedrotation/returnbehavior; do notclaimwalkingVIOworks.

## Controlled slow turn, 21:42–21:47 IST
Session20260929_214205_goon60aj completed300s,rawchecksPASS6002frames61845IMU. Userreadyreceivedaftercaptureended. ActualturnatIMU204–224s;staticprefix50s~1.3mmendpointshift;livepositionnormmax0.09983m;ZEROacceptedMSCKFandSLAM. PureturnnotmovingVIOvalidation. NewindependenttargetPnP~19.46degvsbias-correctedgyro18.83deg(200–202to213–215s),muchbettercurrentrigidmountconsistency. Fullgridclippedandfabricdominatescamera. Enddirection~17degawayfromstart,notfullreturn. RestrictingZUPTtostartuponofflinecontrolledsliceWORSE26.17mvscontinuous0.0881m;neitherhasvisualupdates,notpromoted. Requestedwholeassemblyatarm-lengthwithfullgridandroomdetailvisible,restreplyReadyfortranslationtest. Nativecontrollergains--seconds15..300(default300),toenable120stestwithremaining3.3GiB;currentcontroller20065stoppedcapturebutstillopen,needsrestartwhenuserready. Detailedcalibration/lights-return-20260929/controlled/result.json.

## Repositioned motion capture and visual veto experiment, 21:55 onwards
UserReadycompletegridresting->120snativecapture20260929_215510_9a3st1lo,controller20829,recorder20838,watcher21011(default5m/3mps). Ended~78snormalSIGUSR1watcher5.38m. RawchecksPASS1563frames16573IMU,bagallpayloadverified. Initialcompletegridsmostlyvisible,actualmotiongyrospikesupto238deg/s. UserlaterASKEDwhethergridshouldstayvisible; NOTDone,soDONOTtreatcapturedmotionasprescribed20cmgroundtruth. Answeredyeskeeptargetvisiblewithoutrotatingtofollow;currentlycaptureSTOPPEDandaskedrest. OpenVINSfew6visualframesbutdiverged~5.8m. Offlinebaseline4.65m;fixedexistingcal36.02m;fixednominalRassumed50mm20.82m;allrejected. Targetgyroshortpairheldoutp501.35deg,p953.83;freeR/dtfitworsep504?notpromoted.
Testingopt-invisualstationarityveto: patches/openvins-zupt-visual-veto.patch plusvendorfourfiles. Newzupt_visual_veto_pxdefault-1preservesupstream;enabledrequires>20tracksandmeandisparitybelowthresholdANDoriginalinertialgate,disablevisualORoverrideinthismode. Offlinecandidate0.5pxonly; no liveconfigurationenabled. Buildinprogresssession93502;tools/build_openvins.shnowacceptsexactpinnedsource+exactpatchonly,appliespatchifclean. Needfinishbuild,replaydefaultbitwiseequalityandcandidateoncurrenttranslation+slowturn+oldmotion,keepdisabledifworse.

Visual-veto build COMPLETE, full all targets and install plus both adapters. Default disabled behavior byte-identical poses on controlled slice. Candidate 0.5px FAILED translation 30.94m / 4 MSCKF frames and controlled turn 259.84m / zero MSCKF, kept DISABLED all live configs. Rejected option remains explicit opt-in experimental code + exact source patch for reproduction; not drift fix. Starting new 120s proper 5–10cm side translation test at current distance; user asked if grid must stay visible, answered yes without turning to follow. Need actual completion confirmation; prior capture is not measured 20cm ground truth.

ACTIVE straight-slide session /home/pluto/vio-project/data/native-live/20260929_220949_1xjelsnb controller 22159 recorder 22168 watcher 22323. Started22:09:49,120sboundends~22:11:50. stationary_readytrue snapshot3.6s. User asked via async for5–10cm straight slide3sout3sback withoutturning,restDone. Await actual reply; afterDone normalSIGUSR1stop+checkrecording. MovingtrackingSTILLNOTvalidated.

User interrupted to request CURRENT CAMERA FOOTAGE in Pi Connect for positioning. Started full-window Qt preview tools/position_camera.py PID22827, config same820x616geometry, YUVluma, verifiedlive~18msage+grimscreenshotdata/position-preview-desktop.png. data/position-preview-job.json anddata/position-preview/status.json. This isexplicituserrequestedpositioningpreviewonly,NOTalternatepose/VIOdemo. Previewholds camera; mustclosegracefullybeforefuturephysicalrecording. Keepopenwhileuserpositions. VIOworkpreserved: currentstraight-slide rawanalysisnowpassesafterclock_mapping.pyfixfull80000tickwindowshiftatboundaries,5testsPASS;original1stendpointwindowhad4anchors,require5. Allbracket/mincount/heldoutchecksretained. Compressedbz2bagexportdata/straight-slide-20260929.bag,verificationbackgroundjob80242statusseeoutputs. NewOPTIONALAprilGridcornerfeaturefrontendadapter/aprilgrid_tracker.h and configuse_aprilgrid_features:true,actual2Dcornersonly(noPnP/map/scale), singleprintedgridassumption. Buildjob16666checkcompletion;candidatecalibration/lights-return-20260929/straight-slide/aprilgrid-candidate notyetreplayed/notliveenabled. NewjointfitNOTSTARTED. NextoncepositionedfinishverifiedbagjointfitandAprilGridfeatureofflinecheck;doNOTquietlystopliveprevieworclaimVIOworks.

Position preview VISIBLE verifiedgrimscreenshotdata/position-preview-desktop-visible.png at22:23. ClosedALLprojectstaleRVizviewers20086,20749,21513,22169;closedcontroller22159andbridge22196. OnlypositionpreviewPID22827owns camera. AprilGridadapterbuildCOMPLETE;compressedbagverifyALLpayloadsPASS1960camera/20680IMU. Startedbackgroundnice10actualOpenVINS+AprilGridcornerreplaydata/straight-slide-aprilgrid-output-20260929(logcalibration/lights-return-20260929/straight-slide/aprilgrid-replay.log);alsoKalibrfit45..99scalibration/lights-return-20260929/straight-slide/joint-fit (sourcebagstraight-slide bz2), noacceptedresultyet. Needcheckjobsandresultswhilekeepingpreviewopen.


## Deadline demo recovery — 2026-09-30 evening
User confirms unchanged camera/IMU, grid visible, lights on; explicitly chooses camera-and-IMU VIO ONLY over a target-PnP substitute. No alternative pose source permitted. Completed earlier interrupted sparse EKF optimization review: 435 poses and full covariance identical byte-for-numeric-value; moving p95 processing 79 -> 54 ms on saved input. Installed stripped optimized library; previous installed library preserved in evidence/demo-recovery-20260930. Removed only regenerable build debug symbols, reclaiming 1.24 GB; no raw captures deleted.
Fresh stationary session 20260930_190635_a1o4l9f8 completed normally. Fresh actual slide 20260930_190913_mzhvl8_2 still FAILED VIO (214 m divergence) despite raw continuity passing and live camera-to-output p95 64.7 ms/max 97.0 ms. Saved explicit failed display review. Failed screen video renamed Videos/FAILED-VIO-diagnostic-20260930.mp4.
Target/gyro diagnostic shows small actual camera movement and broadly consistent rotation; does not establish calibration acceptance. Fixed fitted extrinsic/time plus separate-tag-history visual ZUPT veto (0.5px, retaining IMU gate) bounds current replay to 0.225 m and morning heldout replay to 0.138 m. Current same-image PnP comparison retains up to 0.156 m initial transverse error, then follows later slides; not independent accuracy. Camera 10Hz decimation worsened both cases and is rejected. A tag-only MSCKF frontend trial diverged 87 m and was removed from source; final adapters rebuilt.
Candidate manual bundle: calibration/demo-recovery-20260930/manual-fixed-visual-stop, same camera geometry/exposure/20Hz, provisional navigation acceptance false. Desktop default points here; live validation pending. tools/record_desktop.py records bounded actual desktop video. User readiness for next physical check requested asynchronously; do not infer response.

Second fresh live attempt 20260930_192000__8jnre9n again failed the unchanged 1-second input freshness guard after forming 194 landmarks. Its screen video is FAILED-latency-diagnostic-20260930.mp4, not a passed demo. Added supported two-corner-per-tag selection (ordinary observations, no PnP); max_slam20 bounds persistent landmarks to92. Two saved full-rate replays finish: current max norm0.251m/p95 processing49.9ms (one397ms spike during concurrent build-cache cleanup); morning heldout0.135m/p95 33.7ms/max42.2ms. Current same-image diagnostic initial offset remains up to0.235m. Manual bundle calibration/demo-recovery-20260930/manual-bounded-landmarks selected; calibration/freshness remain unchanged. Native GUI now90sec to fit remaining storage and automatically records actual desktop to Videos/VIO-demo-TIMESTAMP.mp4. Controller idle awaiting user click Start and then movement after5sec; this avoids chat latency consuming capture. New live validation pending.

## WORKING BASIC DEMO — 2026-09-30 19:41 IST
User confirms actual application works. Pi Connect had severe display lag; direct LAN browser now shows actual RViz desktop via tools/remote_rviz.py at http://192.168.137.196:8766/ with Start/Stop and saved MP4 download. Launcher tools/start_remote_demo.sh starts idle native controller and web display; no boot service. User started latest capture via this page and moved rig. Latest session data/native-live/20260930_194025_5amh8zbn completed normally, no capture errors, estimator exit0,1201 camera frames/12544 IMU groups sent,92 maximum persistent landmarks/89 final,390 moving pose frames with MSCKF corrections. Live output p95 about90ms/max117ms; transport queue high4/max41.7ms. Native default calibration/demo-recovery-20260930/manual-quiet-veto: fixed fitted calibration, tag visual ZUPT veto1.0px, two measured corners per tag, max20 ordinary landmarks. This remains real camera+IMU OpenVINS; no PnP/reference/synthetic pose source. Veto increased from0.5 based observed stationary corner jitter and checked on two prior moving recordings. Navigation acceptance remainsfalse; basic demo success does not establish room-scale accuracy.
Actual screen recording saved /home/pluto/Videos/VIO-demo-20260930_194022.mp4 (63s,5fps,844x370,4.69MB), ffprobe passed. Browser /video downloads it. All failed trials retained/labeled. Current capture stopped after60s; preserve working setup and do not launch more tests unnecessarily. Disk space is low; recorder retains its full-run space preflight and may reject another60s run. Download saved successful video rather than discard originals. Result/evidence: evidence/demo-recovery-20260930/working-demo-result.json.


## New screw-fixed three-pin enclosure — 2026-10-04

User confirms +X right, +Y forward, +Z up when viewed from behind the camera.
Recorded as a geometric prior only; no guessed translation or time offset applied.
Old physical capture roots, calibration bags and screen videos deleted at explicit
user request: 85,383,233,536 bytes reclaimed at cleanup. Small reports preserved
with deletion manifest in evidence/new-case-20261004/. All old joint/manual reviews
invalidated in the main and room worktrees. Calibration guard suite: 9 tests pass.

Camera/IMU capture failed immediately because Picamera2 sees no camera. Independent
rpicam enumeration also says no cameras available. camera_auto_detect=1 is enabled;
no IMX219 device-tree node was found. No boot configuration changed. IMU-only 20 s
capture completed: 4,101 groups at 204.061 Hz, raw checks pass, no FIFO faults.
Current power flags 0x0. Short data is not a complete IMU noise/bias calibration.

User agrees to prepare AprilGrid. Requested power-off ribbon inspection/reseat and
restart, without moving sensor mounts. Camera recovery, measured target dimensions,
fresh calibration captures and target-free room validation remain outstanding.
The previous room trial was unreliable; no successful mapping result is claimed.
Resume details: calibration/new-case-20261004/mounting.json and
evidence/new-case-20261004/status.json. No acquisition is left running.

Camera recovered after reboot (boot 0abdf339-34f6-48c0-bbe2-4ce5cdb42ae3).
Fresh simultaneous session data/new-case-20261004/sensor-check/20261004_132106_e8b131av
completed: 400 frames at 20.006 Hz, 4,519 IMU groups at 204.060 Hz; strict raw
checks pass, no sequence gaps or FIFO faults. Power flags 0x0. Actual image
inspected upright, camera sees tabletop objects; no AprilGrid detected. Preview:
evidence/new-case-20261004/current-camera.png. This validates acquisition only;
relative camera/IMU timing, extrinsics and mapping remain uncalibrated. Awaiting
AprilGrid in view and user-measured outer tag width/height for fresh calibration.

Fresh target check: evidence/new-case-20261004/camera-wide-rgr42tik/.
Full printed six-by-six AprilGrid is visible; 12–16 tags decoded across five
frames at 820x616, 7992 us exposure, gain4. Image inspected. Target occupies
approximately 220 pixels across; closer views should improve coverage/detection.
Awaiting fresh measured outer large-tag width and height, excluding peripheral
small squares and page border. No nominal print scale promoted to measurement.

User confirms same A4 print as last time. Historical print scale was nominal
20mm tags / 6mm gaps, not measured; reuse authorized for preliminary fitting.
Copied target-ASSUMED-A4.yaml and recorded provenance in new-case-20261004.
Started fresh raw guided capture data/new-case-20261004/calibration-views/20261004_145013_ry1l759i (600s cap, SIGUSR1 finish).
Identity and finish command in calibration/new-case-20261004/active-capture.json.
On user done, finish this capture promptly, inspect acquisition, static-view
coverage and multiaxis excitation, then fit/review fresh calibration candidates.

User cannot participate in repeated guided calibration and requests autonomous
work. No more guided actions requested. The 600s capture had already completed:
12,004 frames, 122,848 IMU samples, strict acquisition passes without faults.
Gyro variation max 0.224 deg/s after median subtraction; no excitation observed.
21 sampled grid views vary only 1.96 px RMS from first. Full camera-intrinsics
preflight result: insufficient varied views, 1 distinct views.
No joint fit run on this unobservable stationary input.

Completed stationary IMU characterization over 572s (116,727 samples); reviewed
Allan and temperature plots. All six short-time white-noise slopes compatible,
but long-term random walk not identified; accelerometer Z is correlated at
longer averaging times. Bias estimates remain diagnostics, not promoted to a
validated estimator bundle. Results in calibration/new-case-20261004/
stationary-noise/ and stationary-review.json. No recorder or analysis job left
running. Calibration/mapping remain incomplete; no ongoing user question.

User is available again ("okie im in"). Started single-pass raw calibration
recording data/new-case-20261004/calibration-motion/20261004_152911_rv6mciev, 360s cap with SIGUSR1 finish.
Identity in calibration/new-case-20261004/active-capture.json. On done, finish
promptly and analyze then fit autonomously; no repeated per-step confirmations.

## New-case moving capture and provisional application update — 2026-10-04

User replied done; recorder ended normally via SIGUSR1. Motion session
`data/new-case-20261004/calibration-motion/20261004_152911_rv6mciev` has 5,743
frames and 58,999 IMU groups; strict acquisition and full bag payload verification
pass. OpenCV found only 2 still viewpoints. Native Kalibr detected small targets
much better; added opt-in native backend to existing intrinsics and visibility
tools without changing view/motion/coverage gates. Cross-detector board coordinates
agree within 0.485 px on a shared view. Native extraction yields 13 still views
covering 11/25 cells, insufficient for accepted fresh full-field intrinsics.
Existing camera-only intrinsics match geometry and yield subpixel new-view
residuals, so retained provisionally, explicitly recorded in joint-fit-plan.json.

Fresh joint fits on camera-relative 60–120s and 170–230s converged (a2/b2).
Initial a/b attempts failed only because Kalibr rejects the OpenCV YAML header;
standard YAML inputs corrected, failures retained. Repeat difference 0.6696 deg,
8.775 mm, 0.963 ms. Selected a2: effective dt +9.7057 ms, separation 32.65 mm.
Fresh stationary-noise-envelope weights tested at 0.5x and 2x: differences versus
selected fit <=0.129 deg, <=0.980 mm, <=0.069 ms. No covariance invented.

Natural-feature replay completed: 5,518 poses, 2,162 poses with MSCKF features,
peak position norm 0.742m, final norm 0.096m. Grid feature tracker and tag ZUPT
veto disabled. Physical grid was present. Target-derived comparison anchored only
on initial resting interval (no scale fit): moving RMS 0.050m, max 0.165m;
this is shared-calibration consistency, NOT independent ground truth. Added
compare_target_replay.py and verified coordinate conventions on a synthetic
known-transform trajectory. Saved figures reviewed.

Created guarded manual-natural-v1 bundle (experimental manual only, navigation
acceptance false), updated native application defaults to it and the exact 8ms
camera-candidate.json. Updated scene instructions for natural features. Offscreen
GUI/default/guard check passes; no sensors opened by that check. Original old
bundles remain invalidated. Requested one grid-covered live room test; user
readiness pending. No new sensor capture started while awaiting readiness.

User ready for grid-free room test. Actual probe camera-wide-s8u48gm_ shows
room/window/furniture, no grid. Darker than calibration scene but image detail
present; geometry/exposure kept identical. Added explicit --archive-camera
controller option; restarted idle controller with it and --start. Live session
data/native-live/20261004_180214_z0qtdjzh is recording camera+IMU+VIO with every raw PGM.
Stationary-ready true observed before requesting one slow sideways movement,
gentle room turn, return and rest. 120s bound. On done, finish promptly and
analyze; identity in calibration/new-case-20261004/active-room-test.json.

## Room-test recording failure and verified buffer fix — 2026-10-04

User replied done. The first grid-free room recording had already stopped after
942 frames (~47s): the 32-frame image queue filled during a 3.5s disk-write
stall. Saved prefix has continuous camera/IMU data but the session failed.
Estimator remained stationary-ready, initialized=false, with no MSCKF update;
stationary pose rows do not demonstrate moving tracking. Failure retained at
`data/native-live/20261004_180214_z0qtdjzh`; display review marks unusable VIO.

Increased the bounded image queue to 128 frames (6.4s at 20Hz, ~65MB).
Controlled physical test deliberately paused frame 60 writing for 3.500s.
First test attempt missed the native library environment and failed before
injection; rerun using tools/env.sh completed normally: 300/300 frames,
queue high-water 70, strict raw checks pass, no camera gaps, estimator exit 0.
Session: `data/new-case-20261004/write-stall-check/20261004_184142_wjl17os7`.
Evidence: `evidence/new-case-20261004/room-test1-review.json`.
Python compilation and git diff whitespace checks pass. Longer stalls can
still exceed this bounded queue. No capture currently running; one moving
grid-free retry remains needed. Full calibration/navigation/map acceptance
has not been granted; provisional new-case bundle remains manual-test only.

User ready; started room retry data/native-live/20261004_184508_m4n0p5ht. Recorder queue capacity 128 verified, estimator initialized seen at 7.4s. Requested one 30-second movement and done. 120-second recording cap; stop promptly on done. Active identity in calibration/new-case-20261004/active-room-test.json.

## Grid-free moving test and front-end investigation — 2026-10-04

User ready/done: saved room trial `data/native-live/20261004_184508_m4n0p5ht`
via normal finish signal. All 1782 images and 18788 IMU samples pass strict raw
checks. Recorder buffer high-water 19/128; no acquisition errors. Case movement
observed at ~20–50 camera-relative seconds. Original V1 tracking diverged to
173m norm while resting; rejected in display-review.json.

Offline original-config replay also failed (negative EKF covariance diagonal).
Contrast enhancement causes large false optical flow in dim resting images.
NONE histogram/FAST10 candidate completes the first room replay: peak 0.912m,
final norm 0.121m, resting-tail span 0.124m, final speed 0.082m/s. NONE/FAST20
ablation also completes but has fewer corrections and more final displacement.
Earlier 5743-frame motion replay completes with NONE/FAST10; shared-target
moving discrepancy 0.0578m RMS/0.1238m max, not independent ground truth.
Reference stream replay completes all 1782 room frames; processing p95 14.25ms.
V2 was provisionally installed, but then WITHDRAWN on the additional test below.

A second app capture `data/native-live/20261004_185233_60ou9gje` started during
analysis using still-loaded V1. All 2401 frames pass raw checks. Exact V2 replay
without retuning also diverges: peak 698m/final597m, only 10 output poses with
MSCKF features. Static initialization succeeds; the initial moving interval
(replay 5–13s) has zero triangulated features and 285 ill-conditioned rejections.
No SLAM landmarks established. Thus V2 is not a reliable mapping fix. Both V1
and V2 manual-demo approvals withdrawn; live start guard rejects both. Raw
sensor acquisition remains usable. App default points at retained V2 candidate,
controller reloaded idle, latest failed run marked rejected. No capture running.

Reports and plots in evidence/new-case-20261004/room-test2-review.json,
room-test2-comparison.png, room-test3-v2-review.json, room-stream-no-clahe-review.json,
no-clahe-holdout-review.json, and static-flow diagnostic. Original failures and
all inputs retained. No accepted full calibration or persistent room map. More
physical motion was not requested after these failures. Outstanding: robust
natural-feature initialization/tracking and complete calibration evidence.

Final checks: 9 calibration-guard unit tests pass; actual V1/V2 bundles both
reject experimental start with the recorded withdrawal reason. Qt widget
constructs; Python compilation and diff whitespace checks pass. Controller
reloaded idle to show the latest rejection; no active sensor capture.

User prepared shelves scene. 10s original gain4 camera/IMU check: 200 images,
2494 IMU samples, strict checks pass. Scene dim but natural ROI x<500 excludes
visible AprilGrid and gives ~104 separated FAST10 points; resting half-second
p95 apparent motion ~0.32px. Requested gain16 probe gives actual analog10.667
plus digital1.50 at same7992us; image brighter but noise motion p95~0.99px.
Gain16 not adopted. Original camera settings retained. No estimator reenabled.
Started raw sideways-only diagnostic data/new-case-20261004/room-sideways-check/20261004_190842_po_z09l7 (180s cap, SIGUSR1 finish).
Requested cover grid, 5s rest, 20–30cm slow sideways out/back without turns, rest
and done. Active identity in calibration/new-case-20261004/active-room-test.json.

## Raw recording isolation and local controls — 2026-10-04

User done: sideways capture `data/new-case-20261004/room-sideways-check/20261004_190842_po_z09l7`
had already failed after 2276 saved frames. Image queue reached128 during ~8s
write latency. Raw saved prefix has no continuity faults except failed completion,
but sampled views retain the grid and all IMU windows are resting-level. Requested
movement missed; no calibration/replay attempted on this stationary failed take.

Added opt-in raw-only `record.py --ram-recording` (<=300s, complete budget checked
against tmpfs and available memory). Source/config/raw/images/status written to
private /dev/shm directory during acquisition; no periodic SD log writes in this
mode. After all sensor/writer threads stop, archive files are copied, fsynced and
SHA-256 verified. Only successful verified staging is deleted. Failed archiving
retains complete RAM input and an error pointer. New recording_storage.py helper;
finish_capture resolves staged session; strict analysis requires saved-archive
completion evidence. Existing calibration guards remain unchanged/withdrawn.

Added desktop and LAN Record sensors action independent of VIO. User-local start,
5-second stillness countdown, camera preview, explicit Stop and save, saving
status, then Saved. No estimator or screen-video load for raw runs. Closing during
saving is deferred to preserve acquisition. Live tracking button stays disabled.

Physical 10s test: 200 images, 2484 IMU samples, all strict checks pass. Forced9s
disk-copy delay begins only after sensor shutdown; queue high-water1, 214 staged
files verify byte-for-byte, staging removed after successful archive. Real LAN
start/stop test: 180 images, guided_finish_signal, capture+save phases observed,
strict raw checks pass. No movement requested during these stationary tests.
Three storage preservation/failure/no-overwrite tests, nine calibration guard tests,
ten FIFO tests pass; Python and JS syntax checks and diff whitespace check pass.
Evidence: ram-archive-check-report.json and raw-controls-check.json. App/page
reloaded; left idle, awaiting user-controlled capture. Reliable VIO/mapping and
full calibration remain unresolved. No automatic motion take is running.

For the next user done: read data/native-control/current-session.txt and its
recording-storage.json first. Local Record sensors creates the new identity there;
calibration/new-case-20261004/active-room-test.json refers to the earlier failed
chat-started take. Never signal its old PID. If local take is still active, use
finish_capture on the current folder; otherwise analyze the saved local take.

After idle controller reload, a new local raw take started through the controls:
data/native-live/20261004_192929_fl8a4n5t. RAM capture active; no estimator. User informed
to follow movement instructions then Stop and save. Active-room-test identity
updated. On done check archive saved state and analyze; do not use older session.

## Local sideways take: complete capture and bounded natural-feature replay

The user-controlled take 20261004_192929_fl8a4n5t stopped via the page and saved
561 frames / 6157 IMU samples. RAM archive verified, strict raw checks pass.
Actual out/back movement captured. V2 offline replay completes all561 frames:
peak position norm0.222m, final0.0103m, final speed0.00183m/s, 20 SLAM landmarks.
The grid reappears at right near the end, so this alone is not grid-free evidence.

Repeated with an offline feature mask excluding every image column x>=500,
covering the target region for the whole recording. Original images/calibration
unchanged; tag tracker and tag ZUPT veto remain disabled. Natural-region replay
completes: peak0.194m, final0.00881m, final speed0.00327m/s, 20 SLAM landmarks,
86 poses with MSCKF features, final stationary update. This shows usable natural
feature triangulation on a bounded short movement; it is NOT independently
measured accuracy or persistent mapping. Prior failed room cases still unresolved.
V1/V2 live estimator approval remains withdrawn; raw Record sensors available.

Report and plots: evidence/new-case-20261004/local-sideways-review.json,
local-sideways-result.png/.pdf. User told no repeat needed. No capture or analysis
job left running; controller idle and latest local take saved. Full calibration,
robust live room tracking, and proper persistent mapping remain incomplete.

## Tracking supervision, independent reset maps, and RAM live capture — 2026-10-04

Implemented shared replay/stream health supervision. Instrumented completed
MSCKF/SLAM EKF corrections (no state arithmetic or rejection-gate changes).
Requires actual depth support before usable pose publication. Initial no-depth
motion expires after2s; established constraint freshness1s; explicit slow-handheld
speed2m/s and position-std1m envelope. Loss recreates manager with original IMU
pre-roll and a new epoch. No timestamp changes or inter-epoch registration.
OpenVINS patch audit remains exact/disjoint; VioManager.cpp's prior ZUPT wiring is
now included in openvins-visual-update-evidence.patch rather than duplicated.

Added tracking.csv, valid-poses.csv, epochs.csv, stable-ID landmarks.csv and
map-epoch-N.ply. RViz publishes health-qualified poses and accumulated real local
landmarks, clears invalid/stale/reset paths and maps; stored SLAM points no longer
imply recent corrections. Local controller reports depth initialization and loss,
including recovery after the one-frame lost event. Map scope remains sparse,
unoptimized local features; no loop closure, relocalization or dense room model.

Results in evidence/new-case-20261004/tracking-recovery/:
- Short full-image and grid-excluded replay: all561 frames, no reset; full original
  poses/covariances byte-identical. Natural-only map95 retained feature IDs,
  peak0.194m, end0.00881m, final speed0.00327m/s. Accuracy not independently known.
- Prior usable room2: all1782 frames,1265 usable poses,186 map landmarks, no reset;
  peak0.912m/end0.121m. Same estimator behavior, not tighter accuracy claims.
- Prior divergent room3: all2401 frames; initialdepth timeout7.753s, another94.276s,
  zero published usable poses/maps. Untrackable scene still lacks geometric depth;
  failure is rejected/reinitialized rather than hidden as a continuous map.
- Explicit black-image fixture11–15s: correction loss12.056s, output withheld;
  later static ready. Separate explicitly synthetic two-clip recovery fixture
  establishes a new map in epoch1. Neither fixture is physical accuracy evidence.
- Paced561-frame reference streaming + display: identical usable poses/map,
  p95total15.08ms/max22.52ms vs50ms frame period; not hardware-clock validation.
- Real15s stationary acquisition20261004_200416_6zkps202:300frames/3707IMU groups,
  strict raw pass, live transport300frames/3363mappedIMU, clockcheckmax380us,
  imagequeuehigh1, estimator exit0. No usable depth claimed:275ready frames.
  Every archived file verified. Sensor-outputp9555.63ms/max57.94ms.

Live recorder now permits full bounded RAM staging including estimator outputs;
nested ram-estimator-output rejected. Native UI always archives allcamera frames,
no desktop video encoding/SD load during capture; shutdown protects verified save.
Source snapshots include supervisor headers, binary/library/patch hashes.

V3 reviewed ONLY for bounded slow handheld manual development. V1/V2 remain
withdrawn and normal hardware acceptance remainsfalse. Default native app now
supervised-natural-v3; LANlive buttonenabled. Fresh moving live operation, broad
room mapping, full intrinsics and independently measured accuracy remain pending.
No new motion requested or started by agent; controller leftidle for local userstart.

Validation: C++healthtests; 36EKF/144feature-cleanup comparisons; 3storage/4transport/
9calibrationguard/10onlineIMU/10FIFO tests; Qtcheckshealthlabels and manual-only
review; Pythoncompile, whitespace checks. Build initialadapter template-qualification
error fixed, finaladapters andtestbuilt. Binarycompute traces unchanged on goodtakes.
Code notes docs/TRACKING_HEALTH.md; map image tracking-recovery/natural-local-map.png.

## User moving run and publication checkpoint — 2026-10-04

User reports the live test works well, then loses points at a plain wall.
Saved run data/native-live/20261004_201533_ymht70tv: all2401frames, strict raw
checks pass, verified archive saved. Epoch0:812health-qualified poses and186
retained landmarks, usable6.168–46.705s. Visual corrections expire46.755s
(1.050s age); epoch1 restarts46.805s and returns to ready without depth lock.
This is first fresh moving live evidence for V3, not independent accuracy or
uninterrupted room mapping acceptance. Prior map retained in map-epoch-0.ply.

User requested code save/push. Checkpoint new-case-local-map-2026-10-04 includes
new-case calibration results, withdrawn old approvals, code/patches/tests and
updated recovery instructions. Large raw bags and transient logs stay local.
47 Python tests, C++ health test and existing-machine restore check pass.
Drone use remains a future integration: this build has no autopilot odometry
interface, static recovery creates a new origin, and calibration/flight dynamics
are unvalidated. It estimates local pose, not georeferenced coordinates.

## Downward range finder (TFmini-S) fusion — 2026-12-04

User request: build the lidar-aided module. User stated: TFmini-S/Plus, pointing
downward; goal is lidar-aided VIO in the existing pipeline (handheld).
Found on /dev/ttyAMA0 115200 (Benewake 9-byte frames), 98.1 Hz, 0 checksum errors;
readings 2-3 cm during this session (obstructed / below minimum).
Added tools/rangefinder.py, adapter/range_update.h (plane-height state, exact
JPL Jacobians, 99% chi2 gate, surface re-initialization), PIVIO002 kind 4,
record.py --range-finder/--range-config, replay ranges.csv, native app launch.
Regression: three replays byte-identical without range. Tests: C++ range +
health; Python 57 pass. Live 12 s transport check sent 1178 range samples, but
the estimator could not initialize (9 features < 15; scene). Synthetic, circular
room2 fixture: 1247 updates, 2 expected surface changes, residual RMS = injected
2 cm; one ZUPT-threshold loss traced to horizontal divergence. NOT accuracy evidence.
Pending: measured lidar offset, physical upright take with known height change,
time offset. Details docs/RANGE_FINDER.md, evidence/rangefinder-20261204/.

## Fast start and flow/range aiding — 2026-12-14

User request: demo-ready, fastest accurate initialization, tune on existing data.
Cause of slow starts in the 2026-12-10 takes (replayed, reproduced): static init needs
image tracks, lens is blind on the floor; in the air it needed <1.5 px for 1.5 s; blind
start from the floor diverged on scale; hover was discarded by the depth timer.
Added adapter/fast_init.h (IMU rest detector), adapter/flow_init.h (gyro-carried
orientation, range-scaled image flow), start_with_state in PiVioManager, flow
displacement EKF update and logs in supervised_vio.h, config keys fast_static_init and
flow_range_update, tests/test_fast_init.cpp, --ranges in tools/stream_reference.py.
New settings folder supervised-downward-v2 (same imu/imucam as v1).
Replay results: valid poses 0/69/0 % -> 86/89/96 %; first valid pose 0.25-0.85 s after
camera+lidar see the floor; cold hand-held start 0.75-0.85 s. 107 m walk: path length
old 107.9 m vs new 106.6 m. Paced vio_stream check passes. ctest 3/3.
NOT done: live hardware run with v2, flight, independent accuracy. v2 has no
review.json yet, so the calibration guard refuses it and the native app still starts
v1; app default and status texts are unchanged. Details docs/FAST_START.md,
evidence/fast-start-20261214/summary.json. Working replays: data/fastinit-20261214/.
Nothing committed.

## TFmini-S replaced by LightWare GRF-250 (USB) — 2026-12-22

GRF-250 (hw 3, fw 1.3.1, serial GRF-00188) attached over USB:
/dev/serial/by-id/usb-LightWare_Optoelectronics_lwnx_device_64GRF-00188-if00 (ttyACM0).
User asked to remove the old lidar and use the new one: tools/rangefinder.py,
config/rangefinder-tfmini-s.yaml and tests/test_rangefinder.py removed; record.py,
native_demo.py, gps_walk.sh, fc_link_check.py now use tools/grf250.py
(--range-finder auto) and config/rangefinder-grf250.yaml; fc_bridge/fc_link_check
--max-cm default 20000 (200 m, config max_range_m 200).
Bench checks: distance scale confirmed x10 (cm message 99 = mm message 9900);
50 Hz, 0 CRC errors. Fixed two driver bugs found on the real unit: over USB no packet
was marked direct (estimator would have used none; now 151/151), and the empty
temperature field would have crashed the live stream/replay (now bit 6, ~40 degC).
tests/test_grf250.py 9 pass; Python suite has only the 2 environment errors that were
already there; C++ range test passes.
OPEN: pointed at the ceiling it reads a constant 9.90 m, strength ~70; not yet known
whether real or a no-target value. Mount offset unmeasured (0 placeholder, beam down).
Min range unconfirmed. No flight on the GRF yet.
