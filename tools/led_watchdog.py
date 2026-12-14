#!/usr/bin/env python3
"""LED (and optional phone-push) health indicator for a live VIO run.

Read-only: it only reads the estimator's vio/display.json snapshot and never
touches the sensors, the estimator or the Pixhawk link.

LED on GPIO17 (physical pin 11), other leg to GND (pin 39):
  slow heartbeat  tracking valid (and rangefinder usable if enabled)
  fast blink      tracking lost/invalid, or rangefinder giving no usable data
  solid on        no fresh data (estimator not running / stalled / crashed)
  off             this watchdog is not running (or exited cleanly)

Optional phone alert: set NTFY_TOPIC to a long random string, subscribe to it in
the ntfy app. Messages are generic and only sent when the state changes.
"""
import argparse
import json
import os
import signal
import sys
import threading
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RANGE_BAD = {'no_samples', 'no_usable_sample'}   # 'no_config' = rangefinder not in use
PATTERNS = {'OK': (0.15, 1.85), 'WARN': (0.12, 0.12), 'DEAD': (None, None)}
MESSAGES = {'OK': 'Rig OK: tracking valid', 'WARN': 'Rig WARNING: tracking lost or range data missing',
            'DEAD': 'Rig ALERT: no data from estimator'}


SESSION = None


def newest_snapshot():
    if SESSION is not None:
        from recording_storage import capture_folder
        path = capture_folder(SESSION)/'vio/display.json'
        return path if path.exists() else None
    found = list((ROOT/'data/native-live').glob('*/vio/display.json'))
    found += Path('/dev/shm').glob('pi-vio-*/vio/display.json')
    best, best_m = None, -1
    for path in found:
        try:
            m = path.stat().st_mtime
        except OSError:
            continue
        if m > best_m:
            best, best_m = path, m
    return best


def classify(stale_s):
    path = newest_snapshot()
    if path is None:
        return 'DEAD', 'no snapshot found'
    try:
        age = time.time()-path.stat().st_mtime
        snap = json.loads(path.read_text())
    except (OSError, ValueError):
        return 'DEAD', 'snapshot unreadable'
    if age > stale_s:
        return 'DEAD', f'snapshot {age:.1f}s old'
    if not snap.get('pose_valid'):
        return 'WARN', f"tracking {snap.get('tracking_state')}: {snap.get('tracking_reason')}"
    if snap.get('range_status') in RANGE_BAD:
        return 'WARN', f"range {snap.get('range_status')}"
    return 'OK', 'tracking'


def push(topic, text):
    def send():
        try:
            req = urllib.request.Request(f'https://ntfy.sh/{topic}', data=text.encode(), method='POST')
            urllib.request.urlopen(req, timeout=5).close()
        except Exception as exc:
            print(f'(push failed: {exc})', file=sys.stderr)
    threading.Thread(target=send, daemon=True).start()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--gpio', type=int, default=17, help='BCM number (17 = physical pin 11)')
    p.add_argument('--stale', type=float, default=2.0, help='seconds without a new snapshot before DEAD')
    p.add_argument('--hold', type=float, default=1.5, help='seconds a new state must persist before switching')
    p.add_argument('--session', type=Path, help='watch this live session folder (default: newest run)')
    p.add_argument('--test', action='store_true', help='show each pattern for 5 s and exit')
    args = p.parse_args()
    global SESSION
    SESSION = args.session

    from gpiozero import LED
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    led = LED(args.gpio)
    topic = os.environ.get('NTFY_TOPIC')
    try:
        if args.test:
            for name in ('OK', 'WARN', 'DEAD'):
                print(f'{name}: {MESSAGES[name]}', flush=True)
                on, off = PATTERNS[name]
                if on is None:
                    led.on()
                else:
                    led.blink(on_time=on, off_time=off)
                time.sleep(5)
            return
        shown, candidate, since = None, None, 0.0
        while True:
            state, why = classify(args.stale)
            now = time.monotonic()
            if state != candidate:
                candidate, since = state, now
            if candidate != shown and now-since >= (0 if shown is None else args.hold):
                shown = candidate
                on, off = PATTERNS[shown]
                if on is None:
                    led.on()
                else:
                    led.blink(on_time=on, off_time=off)
                print(f'{time.strftime("%H:%M:%S")} {shown}: {why}', flush=True)
                if topic:
                    push(topic, MESSAGES[shown])
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        led.off()
        led.close()


if __name__ == '__main__':
    main()
