#!/home/pluto/vio-env/bin/python
"""Measure the VIO IMU -> FC body rotation from gyro rates while the drone is tilted by hand.

Run with the FC DISARMED and no recorder running (needs exclusive IMU access):
    tools/mount_check.py --seconds 40
During the capture, pick the drone up and slowly tilt it: nose up/down a few times,
roll left/right a few times, then turn it left/right (yaw). Big, slow motions.

Reads the LSM6DSOX gyro (Pi I2C) and the FC's ATTITUDE body rates (FRD, TELEM2) on the
same CLOCK_BOOTTIME, finds the time lag, then fits R with w_fc = R w_imu (Kabsch).
Prints R, the nearest axis mapping, and which fc_bridge.py --mount it matches.
Never arms or changes FC parameters; asks the FC only for the ATTITUDE stream.
"""
import argparse
import json
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from imu_fifo_probe import FifoDevice  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
GYRO_SCALE = np.radians(0.0175)  # 500 dps full scale (FifoDevice.start), rad/s per LSB

MOUNTS = {  # rows: FC forward, right, down in IMU coordinates (same as fc_bridge.py)
    'imu-x-left': [[0, -1, 0], [-1, 0, 0], [0, 0, -1]],
    'aligned':    [[1, 0, 0], [0, -1, 0], [0, 0, -1]],
}

FC_READER = r'''
import os, sys, time
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil
M = mavutil.mavlink
m = mavutil.mavlink_connection(sys.argv[1], baud=int(sys.argv[2]), source_system=245, source_component=191)
hb = m.wait_heartbeat(timeout=10)
if hb is None:
    sys.exit('no FC heartbeat')
if hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
    sys.exit('FC is ARMED; refusing')
m.mav.command_long_send(m.target_system, m.target_component, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 30, 20000, 0, 0, 0, 0, 0)
end = time.monotonic() + float(sys.argv[3])
while time.monotonic() < end:
    r = m.recv_match(type='ATTITUDE', blocking=True, timeout=1)
    if r:
        print(time.clock_gettime_ns(time.CLOCK_BOOTTIME), r.rollspeed, r.pitchspeed, r.yawspeed, flush=True)
'''


def nearest_signed_permutation(r):
    out = np.zeros((3, 3))
    used = set()
    for i in np.argsort(-np.abs(r).max(axis=1)):
        j = max((j for j in range(3) if j not in used), key=lambda j: abs(r[i, j]))
        out[i, j] = np.sign(r[i, j])
        used.add(j)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seconds', type=float, default=40)
    p.add_argument('--fc', default='/dev/ttyAMA2')
    p.add_argument('--baud', type=int, default=921600)
    p.add_argument('--output', type=Path, default=None)
    a = p.parse_args()
    out = a.output or ROOT/'data'/'mount-check'/time.strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True, exist_ok=True)

    fc_rows = []
    proc = subprocess.Popen([str(ROOT/'bench-env/bin/python'), '-c', FC_READER, a.fc, str(a.baud), str(a.seconds+2)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def pump():
        for line in proc.stdout:
            fc_rows.append([float(x) for x in line.split()])
    th = threading.Thread(target=pump, daemon=True)
    th.start()

    imu_rows = []
    dev = FifoDevice(out)
    try:
        dev.start()
        dev.write(0x0a, 0)  # FIFO bypass: read the output registers directly
        time.sleep(1.0)
        print(f'CAPTURING {a.seconds:.0f} s: tilt nose up/down, roll left/right, yaw left/right (slow, large)', flush=True)
        end = time.monotonic() + a.seconds
        last = None
        while time.monotonic() < end:
            if dev.read(0x1e, 1)[0] & 2:
                raw = struct.unpack('<hhh', dev.read(0x22, 6))
                t = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
                if raw != last:
                    imu_rows.append([t, *(v*GYRO_SCALE for v in raw)])
                    last = raw
            else:
                time.sleep(0.0005)
    finally:
        dev.close()
    proc.wait(timeout=15)
    th.join(timeout=2)
    if proc.returncode not in (0, None) and not fc_rows:
        sys.exit('FC reader failed: ' + proc.stderr.read())

    imu = np.array(imu_rows)
    fc = np.array(fc_rows)
    np.savetxt(out/'imu_gyro.csv', imu, delimiter=',', header='boot_ns,gx,gy,gz', comments='')
    np.savetxt(out/'fc_rates.csv', fc, delimiter=',', header='boot_ns,roll,pitch,yaw', comments='')
    print(f'IMU samples {len(imu)} ({len(imu)/a.seconds:.0f} Hz), FC samples {len(fc)} ({len(fc)/a.seconds:.0f} Hz)')

    t0 = fc[0, 0]
    ti, tf = (imu[:, 0]-t0)*1e-9, (fc[:, 0]-t0)*1e-9
    wf = fc[:, 1:]
    mag_f = np.linalg.norm(wf, axis=1)
    best = None
    for lag in np.arange(-0.3, 0.301, 0.005):   # FC sample at tf corresponds to IMU at tf+lag
        wi = np.column_stack([np.interp(tf+lag, ti, imu[:, k]) for k in (1, 2, 3)])
        c = np.corrcoef(mag_f, np.linalg.norm(wi, axis=1))[0, 1]
        if best is None or c > best[0]:
            best = (c, lag, wi)
    c, lag, wi = best
    sel = (mag_f > 0.3) & (tf > 0.5) & (tf < tf[-1]-0.5)
    if sel.sum() < 30:
        sys.exit(f'Not enough motion ({sel.sum()} samples above 0.3 rad/s). Repeat with larger tilts.')
    h = wi[sel].T @ wf[sel]
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1, 1, d]) @ u.T       # w_fc ≈ R w_imu
    resid = wf[sel] - wi[sel] @ r.T
    rms_deg_s = np.degrees(np.sqrt((resid**2).sum(axis=1).mean()))
    perm = nearest_signed_permutation(r)
    off = np.degrees(np.arccos(np.clip((np.trace(perm.T @ r)-1)/2, -1, 1)))
    # per-axis excitation (FC frame) so a one-axis wiggle is not mistaken for a full fit
    excite = np.degrees(np.sqrt((wf[sel]**2).mean(axis=0)))
    match = [k for k, v in MOUNTS.items() if np.allclose(v, perm)]
    names = ['FC forward', 'FC right', 'FC down']
    axes = ['+X_imu', '+Y_imu', '+Z_imu']
    print(f'\nlag {lag*1000:+.0f} ms, |w| correlation {c:.3f}, samples used {sel.sum()}')
    print(f'excitation rms (deg/s) roll {excite[0]:.0f}  pitch {excite[1]:.0f}  yaw {excite[2]:.0f}')
    print('R (w_fc = R w_imu):\n' + np.array2string(r, precision=3, suppress_small=True))
    for i in range(3):
        j = int(np.argmax(np.abs(perm[i])))
        print(f'  {names[i]:10s} = {"-" if perm[i, j] < 0 else ""}{axes[j][1:]}')
    print(f'fit residual {rms_deg_s:.1f} deg/s rms; R is {off:.1f} deg from the nearest axis mapping')
    print('matches fc_bridge --mount:', match[0] if match else 'NONE (new mapping needed)')
    rep = dict(lag_s=lag, corr=c, samples=int(sel.sum()), excitation_deg_s=excite.tolist(), R=r.tolist(),
               nearest=perm.tolist(), off_nearest_deg=off, residual_deg_s=rms_deg_s,
               matches=match[0] if match else None)
    (out/'mount_check.json').write_text(json.dumps(rep, indent=1)+'\n')
    print('saved', out)


if __name__ == '__main__':
    main()
