#!/usr/bin/env python3
"""Bench parameter changes for the Pi<->FC link, with readback and an audit record.

Refuses to run unless the autopilot reports DISARMED. Never arms, changes modes,
or sends navigation data. Every change is recorded old -> new in a JSON file.
"""
import argparse
import json
import os
from pathlib import Path
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil


def connect(device, baud, timeout=10):
    m = mavutil.mavlink_connection(device, baud=baud, source_system=245, source_component=191,
                                   autoreconnect=False)
    hb = m.wait_heartbeat(timeout=timeout)
    if hb is None:
        raise RuntimeError(f'no heartbeat on {device} @ {baud}')
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        raise RuntimeError('autopilot is ARMED; refusing')
    return m


def get_param(m, name, tries=3):
    for _ in range(tries):
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        t = time.monotonic()
        while time.monotonic() - t < 2:
            r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
            if r and r.param_id == name:
                return r.param_value, r.param_type
    raise RuntimeError(f'parameter {name} not found / no reply')


def set_param(m, name, value):
    old, ptype = get_param(m, name)
    if abs(old - value) < 1e-6:
        return dict(name=name, old=old, new=value, changed=False)
    for _ in range(3):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(value), ptype)
        t = time.monotonic()
        while time.monotonic() - t < 2:
            r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
            if r and r.param_id == name and abs(r.param_value - value) < 1e-6:
                return dict(name=name, old=old, new=r.param_value, changed=True)
    raise RuntimeError(f'{name} readback did not confirm {value}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--device', required=True)
    p.add_argument('--baud', type=int, default=57600)
    p.add_argument('--set', action='append', default=[], metavar='NAME=VALUE')
    p.add_argument('--reboot', action='store_true', help='Reboot the autopilot after setting (disarmed only)')
    p.add_argument('--record', type=Path, required=True, help='JSON audit file to append to')
    a = p.parse_args()
    if Path(a.device).resolve().name == 'ttyAMA10':
        p.error('ttyAMA10 is the Pi 5 debug UART')
    m = connect(a.device, a.baud)
    entry = dict(time_unix_s=time.time(), device=a.device, baud=a.baud, changes=[], rebooted=False)
    for item in a.set:
        name, value = item.split('=', 1)
        c = set_param(m, name.strip(), float(value))
        print(f"{c['name']:18s} {c['old']:g} -> {c['new']:g}{'' if c['changed'] else '  (unchanged)'}")
        entry['changes'].append(c)
    if a.reboot:
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
        ack = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=3)
        entry['rebooted'] = bool(ack and ack.result == 0)
        print('reboot', 'accepted' if entry['rebooted'] else f'not confirmed ({ack})')
    log = json.loads(a.record.read_text()) if a.record.exists() else []
    log.append(entry)
    a.record.parent.mkdir(parents=True, exist_ok=True)
    a.record.write_text(json.dumps(log, indent=1) + '\n')


if __name__ == '__main__':
    main()
