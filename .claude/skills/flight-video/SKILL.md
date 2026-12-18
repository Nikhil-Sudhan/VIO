---
name: flight-video
description: Make the GRIMLOCK demo video of a real drone flight recorded with tools/gps_walk.sh (3D flight path, onboard camera, flight-mode badge, height and Loiter-hold plots, dark style). Use when the user asks for a video, demo or clip of a flight / flight test, e.g. "do the video for flight 2".
---

# Flight video (GRIMLOCK style)

Renderer: `tools/demo_video_flight.py` (same look as `demo_video_3d.py` and `demo_video_gps.py`:
background #0b0f14, cyan #36c5f0 VIO/Loiter, amber #ffb000 pilot, red #ff6b6b failsafe/crash,
1920x1080 at 30 fps, rendered in parallel chunks with ffmpeg/libx264).

## Steps

1. **Find the flight.** Flights live in `data/gps-walk/<YYYYMMDD_HHMMSS>/`. List the armed spans
   from `fc/messages.jsonl` (HEARTBEAT `base_mode & 128`, `custom_mode` 0=Stabilize 2=AltHold
   5=Loiter 6=RTL 9=Land) and number the day's flights in time order. "Flight N" means the
   Nth armed span of that day. If the user's number is ambiguous, ask.
   The Pi has no RTC: times in the jsonl are Pi boot seconds (`pi_boot_ns`), and they restart after a Pi reboot.
2. **Preview one still first**, then look at it:
   ```bash
   cd ~/vio-project && source tools/env.sh
   python3 tools/demo_video_flight.py data/gps-walk/<walk> /tmp/.../still.png --still 70
   ```
   Check that the path stays inside the box, the plots aren't blank, and the camera frame isn't black.
   If a walk has more than one armed span, pass `--t0/--t1` (Pi boot seconds) for the one you want.
   The default is the first armed span ±`--pad` 4 s.
3. **Render** in the background (about 5 min on the Pi for a 2–3 min flight at `--speed 2`):
   ```bash
   python3 tools/demo_video_flight.py data/gps-walk/<walk> output/demo/grimlock-flight<N>-<walk>.mp4
   ```
4. **Spot-check the mp4.** Extract 2–3 frames with
   `ffmpeg -ss <t> -i out.mp4 -frames:v 1 x.png` and look at them.
5. **Report** the file path, the video length, and the subtitle numbers (armed time, Loiter time, hold distance, max height).

## Honesty rules (keep these in the video and the reply)
- The path and the hold distance are the **flight controller's own estimate**, and that estimate comes from VIO.
  With no GPS, there is no outside truth. Say so; the footer already does.
- Height is drawn from the lidar. Baro altitude sinks below ground near landing (ground effect), so it is
  plotted only as "EKF altitude (baro)".
- After touchdown, VIO stops (lidar < 20 cm) and the EKF slides. The renderer freezes the drawn position at touchdown.
- Show failsafes and crashes as they happened (red badge text from STATUSTEXT). Don't cut them out.

## Changing the style
Edit `tools/demo_video_flight.py`. Keep the palette and layout consistent with the other `demo_video_*.py`
renderers, so all the GRIMLOCK videos look like one series.
