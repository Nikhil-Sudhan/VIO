#!/usr/bin/env python3
"""Bench round-trip check of the Pi<->FC MAVLink link (ArduPilot, TELEM2 on /dev/ttyAMA2).

Reads the GRF-250 (USB) for a bounded time, forwards plausible ranges to the FC as
DISTANCE_SENSOR (needs RNGFND1_TYPE=10, RNGFND1_ORIENT=25), sends a companion
HEARTBEAT, and reports what the FC echoes back plus link loss. Sends no VIO,
never arms, never changes modes or parameters. Refuses if the FC is armed.
"""
import argparse
import collections
import os
import sys
import threading
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

sys.path.insert(0, os.path.dirname(__file__))
from grf250 import GRFReader, classify, find_device  # noqa: E402

M = mavutil.mavlink


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fc', default='/dev/ttyAMA2')
    p.add_argument('--fc-baud', type=int, default=921600)
    p.add_argument('--range', default='auto', help='GRF device; auto = /dev/serial/by-id/usb-LightWare_*')
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--min-cm', type=int, default=20)
    p.add_argument('--max-cm', type=int, default=20000)
    a = p.parse_args()

    fc = mavutil.mavlink_connection(a.fc, baud=a.fc_baud, source_system=1,
                                    source_component=M.MAV_COMP_ID_ONBOARD_COMPUTER, autoreconnect=False)
    hb = fc.wait_heartbeat(timeout=5)
    if hb is None:
        sys.exit(f'no FC heartbeat on {a.fc} @ {a.fc_baud}')
    if hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit('FC is ARMED; refusing')
    fc.mav.command_long_send(fc.target_system, fc.target_component, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                             M.MAVLINK_MSG_ID_DISTANCE_SENSOR, 1e5, 0, 0, 0, 0, 0)
    fc.mav.command_long_send(fc.target_system, fc.target_component, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                             M.MAVLINK_MSG_ID_RANGEFINDER, 1e5, 0, 0, 0, 0, 0)

    rows, rng_stop, rng_errors = [], threading.Event(), []
    reader = GRFReader(find_device() if a.range == 'auto' else a.range, rows.append, rng_stop, rng_errors)
    reader.start()
    t0 = time.monotonic()
    next_hb = t0
    sent = rejected = 0
    reasons = collections.Counter()
    last_sent_cm = None
    echoes = []
    seq_last = None
    lost = got = 0
    while time.monotonic() - t0 < a.seconds:
        now = time.monotonic()
        if now >= next_hb:
            fc.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
            next_hb += 1.0
        if rows:
            n = len(rows)   # reader thread appends concurrently
            batch = rows[:n]
            del rows[:n]
            for f in batch:
                why = classify(f['distance_cm'], a.min_cm, a.max_cm)
                if why:
                    rejected += 1
                    reasons[why] += 1
                    continue
                fc.mav.distance_sensor_send(int((now - t0) * 1000) & 0xFFFFFFFF, a.min_cm, a.max_cm,
                                            f['distance_cm'], M.MAV_DISTANCE_SENSOR_LASER, 0,
                                            M.MAV_SENSOR_ROTATION_PITCH_270, 255)
                sent += 1
                last_sent_cm = f['distance_cm']
        while True:
            x = fc.recv_match(blocking=False)
            if x is None:
                break
            if x.get_type() == 'BAD_DATA' or x.get_srcSystem() != fc.target_system or x.get_srcComponent() != 1:
                continue
            s = x.get_seq()
            got += 1
            if seq_last is not None:
                lost += (s - seq_last - 1) % 256
            seq_last = s
            if x.get_type() == 'RANGEFINDER' and last_sent_cm is not None:
                echoes.append((x.distance * 100, last_sent_cm))
        time.sleep(0.002)
    rng_stop.set()
    report = reader.join()
    if rng_errors:
        print('\n'.join(rng_errors))
    print(f'GRF packets forwarded: {sent}  rejected: {rejected} {dict(reasons)}  '
          f'checksum failures: {report["checksum_failures"]}')
    print(f'FC->Pi packets: {got}  lost: {lost} ({100 * lost / max(1, got + lost):.2f}%)')
    if echoes:
        fc_cm, pi_cm = echoes[-1]
        print(f'FC RANGEFINDER echoes: {len(echoes)}  last FC {fc_cm:.0f} cm vs last sent {pi_cm} cm')
        print('ROUND TRIP OK')
    else:
        print('FC did not echo a RANGEFINDER message (check RNGFND1_TYPE=10 and a reboot)')
        sys.exit(1)


if __name__ == '__main__':
    main()
