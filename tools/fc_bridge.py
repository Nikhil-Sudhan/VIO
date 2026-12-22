#!/usr/bin/env python3
"""Live VIO -> ArduPilot bridge and FC logger for a recorded walk (TELEM2, /dev/ttyAMA2).

Tails the running estimator's outputs in the recorder session of WALK/recorder:
  vio/valid-poses.csv  -> ODOMETRY (LOCAL_FRD / BODY_FRD, reset_counter = VIO epoch)
  vio/range.csv        -> DISTANCE_SENSOR (downward)
  vio/tracking.csv     -> STATUSTEXT on tracking-state changes (shows in Mission Planner)
Only health-valid poses are sent; while VIO is lost nothing is sent, so the FC
reports VisOdom unhealthy, which is the truth.

Records everything the FC sends, for the GPS-vs-VIO drift analysis:
  WALK/fc/mavlink.tlog       standard tlog (Mission Planner / MAVExplorer)
  WALK/fc/messages.jsonl     every message with Pi CLOCK_BOOTTIME receipt (same clock as VIO origin_ns)
  WALK/fc/timesync.csv       TIMESYNC round trips: FC clock <-> Pi CLOCK_BOOTTIME
  WALK/fc/sent.csv           every ODOMETRY/DISTANCE_SENSOR sent, with the VIO time it came from
  WALK/fc/status.json        live summary (rewritten every second)

Never arms, changes modes or parameters. EKF source selection is left to the FC.
On the flight drone (2026-12-18) source set 1 = ExtNav, so the FC navigates on this VIO.
If the FC has no EKF origin (no GPS fix), --origin is sent once with SET_GPS_GLOBAL_ORIGIN
so Loiter can engage; a GPS-set origin is never overridden.

VIO frames (from adapter/stream.cpp run.txt): position = IMU origin in a gravity-aligned
local frame with z up and arbitrary yaw; quaternion = IMU-to-local, Hamilton xyzw.
Local frame: z-up -> FRD-like with L = diag(1,-1,-1) (yaw stays arbitrary).
Body frame: B maps VIO IMU axes to the FC body FRD axes (--mount). On the current rig the
VIO module's +X points to the Pixhawk's LEFT (measured 2026-12-15 from the 20261215_164139 walk,
VIO pose rates vs FC SCALED_IMU gyro, corr 0.98; confirmed by the user): FC fwd = -Y_imu,
FC right = -X_imu, FC down = -Z_imu. 'aligned' is the old assumption (IMU X = FC forward).
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

M = mavutil.mavlink
NAN = float('nan')

# FC streams requested on this link (Hz). GPS/attitude/EKF are the drift reference;
# SCALED_IMU lets the analysis align FC and Pi clocks/axes by gyro correlation.
STREAMS = {
    'GPS_RAW_INT': 10, 'GLOBAL_POSITION_INT': 10, 'ATTITUDE': 20, 'LOCAL_POSITION_NED': 10,
    'EKF_STATUS_REPORT': 2, 'SYS_STATUS': 1, 'SYSTEM_TIME': 1, 'VFR_HUD': 4, 'SCALED_IMU': 50,
    'RAW_IMU': 10, 'DISTANCE_SENSOR': 5, 'GPS_GLOBAL_ORIGIN': 0.2, 'RANGEFINDER': 5, 'GPS2_RAW': 5, 'POWER_STATUS': 1,
}


def boot_ns():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


class Tail:
    """Read complete new lines from a growing CSV; tolerates the file appearing late."""

    def __init__(self, path):
        self.path, self.f, self.rest, self.header = Path(path), None, b'', None

    def lines(self):
        if self.f is None:
            if not self.path.exists():
                return []
            self.f = self.path.open('rb')
        data = self.f.read()
        if not data:
            return []
        data = self.rest + data
        parts = data.split(b'\n')
        self.rest = parts.pop()
        rows = []
        for raw in parts:
            cols = raw.decode(errors='replace').split(',')
            if self.header is None:
                self.header = cols
                continue
            if len(cols) == len(self.header):
                rows.append(dict(zip(self.header, cols)))
        return rows


def mat_from_quat(x, y, z, w):
    return [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]


def quat_from_mat(r):
    t = r[0][0]+r[1][1]+r[2][2]
    if t > 0:
        s = math.sqrt(t+1)*2
        w, x, y, z = s/4, (r[2][1]-r[1][2])/s, (r[0][2]-r[2][0])/s, (r[1][0]-r[0][1])/s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1+r[0][0]-r[1][1]-r[2][2])*2
        w, x, y, z = (r[2][1]-r[1][2])/s, s/4, (r[0][1]+r[1][0])/s, (r[0][2]+r[2][0])/s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1+r[1][1]-r[0][0]-r[2][2])*2
        w, x, y, z = (r[0][2]-r[2][0])/s, (r[0][1]+r[1][0])/s, s/4, (r[1][2]+r[2][1])/s
    else:
        s = math.sqrt(1+r[2][2]-r[0][0]-r[1][1])*2
        w, x, y, z = (r[1][0]-r[0][1])/s, (r[0][2]+r[2][0])/s, (r[1][2]+r[2][1])/s, s/4
    n = math.sqrt(w*w+x*x+y*y+z*z)
    if w < 0:
        n = -n
    return [w/n, x/n, y/n, z/n]


# VIO IMU axes -> FC body FRD (rows: FC forward, right, down in IMU coordinates)
MOUNTS = {
    'imu-x-left': [[0, -1, 0], [-1, 0, 0], [0, 0, -1]],   # current rig (VIO +X = Pixhawk left)
    'aligned':    [[1, 0, 0], [0, -1, 0], [0, 0, -1]],    # VIO +X = Pixhawk forward
}
LOCAL = [1, -1, -1]   # z-up local -> FRD-like local


def to_frd(row, mount=MOUNTS['imu-x-left']):
    """VIO (z-up local, IMU->local quat) -> (pos FRD-like, quat wxyz body FRD->local FRD, body FRD vel)."""
    p = [float(row['px']), float(row['py']), float(row['pz'])]
    v = [float(row['vx']), float(row['vy']), float(row['vz'])]
    r = mat_from_quat(float(row['qx']), float(row['qy']), float(row['qz']), float(row['qw']))
    b = mount
    pos = [LOCAL[i]*p[i] for i in range(3)]
    # R_frd = L r B^T  (FC body -> IMU -> local -> local FRD)
    rbt = [[sum(r[i][k]*b[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    r_frd = [[LOCAL[i]*rbt[i][j] for j in range(3)] for i in range(3)]
    v_imu = [sum(r[k][i]*v[k] for k in range(3)) for i in range(3)]  # R^T v
    vel_body = [sum(b[i][k]*v_imu[k] for k in range(3)) for i in range(3)]
    return pos, quat_from_mat(r_frd), vel_body


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--walk', type=Path, required=True, help='Walk folder (recorder session is WALK/recorder/*)')
    p.add_argument('--fc', default='/dev/ttyAMA2')
    p.add_argument('--baud', type=int, default=921600)
    p.add_argument('--no-odometry', action='store_true', help='Log the FC only; send no VIO')
    p.add_argument('--no-range', action='store_true', help='Do not forward lidar range')
    p.add_argument('--mount', choices=sorted(MOUNTS), default='imu-x-left',
                   help='VIO IMU orientation relative to the FC body (default: current rig, VIO +X = Pixhawk left)')
    p.add_argument('--origin', default='12.9905455,80.2277239,14.0',
                   help='lat,lon,alt_m sent as EKF origin if the FC has none (default: Dec 17 walk GPS); "none" = never')
    p.add_argument('--min-cm', type=int, default=20)
    p.add_argument('--max-cm', type=int, default=20000)
    p.add_argument('--keepalive-after', type=float, default=0.2,
                   help='With no valid VIO pose for this long, send ODOMETRY with quality -1 (FC never fuses it, '
                        'VISO_QUAL_MIN>=0) so VisOdom stays healthy and the drone can arm on the ground; 0 = off')
    p.add_argument('--prearm-every', type=float, default=30, help='Ask the FC to run pre-arm checks every N s (its PreArm texts are logged); 0 = never')
    a = p.parse_args()

    out = a.walk/'fc'
    out.mkdir(parents=True, exist_ok=True)
    fc = mavutil.mavlink_connection(a.fc, baud=a.baud, source_system=1,
                                    source_component=M.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, autoreconnect=True)
    fc.setup_logfile(str(out/'mavlink.tlog'), mode='ab')
    # Mission Planner's heartbeat (255/190) is routed to this link too: wait for the autopilot's own.
    deadline = time.monotonic()+10
    hb = None
    while time.monotonic() < deadline:
        m = fc.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if m and m.get_srcComponent() == M.MAV_COMP_ID_AUTOPILOT1 and m.autopilot != M.MAV_AUTOPILOT_INVALID:
            hb = m
            break
    if hb is None:
        raise SystemExit(f'no autopilot heartbeat on {a.fc} @ {a.baud}')
    target = (hb.get_srcSystem(), hb.get_srcComponent())
    fc.target_system, fc.target_component = target

    stopping = [False]
    signal.signal(signal.SIGTERM, lambda *_: stopping.__setitem__(0, True))
    signal.signal(signal.SIGINT, lambda *_: stopping.__setitem__(0, True))

    jsonl = (out/'messages.jsonl').open('a', buffering=1 << 16)
    sent = (out/'sent.csv').open('a', buffering=1 << 14)
    tsync = (out/'timesync.csv').open('a', buffering=1)
    if sent.tell() == 0:
        sent.write('pi_boot_ns,kind,vio_t_rel_s,epoch,x,y,z,qw,qx,qy,qz,vx,vy,vz,range_cm\n')
    if tsync.tell() == 0:
        tsync.write('pi_sent_boot_ns,pi_recv_boot_ns,fc_tc1_ns\n')

    def request_streams():
        for name, hz in STREAMS.items():
            mid = getattr(M, f'MAVLINK_MSG_ID_{name}', None)
            if mid is not None:
                fc.mav.command_long_send(*target, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 1e6/hz, 0, 0, 0, 0, 0)

    def say(text, severity=M.MAV_SEVERITY_NOTICE):
        fc.mav.statustext_send(severity, text[:50].encode())

    st = dict(started_boot_ns=boot_ns(), mount=a.mount, fc_sysid=target[0], session=None, odometry_sent=0,
              range_sent=0, last_epoch=None, vio_state=None, vio_pose_valid=None, vio_position_std_m=None,
              gps_fix_type=None, gps_sats=None, gps_hacc_m=None, fc_armed=None, fc_messages=0,
              last_statustext=[], last_odometry_age_s=None)
    session = None
    poses = rng = trk = raw = None
    last_raw_ns = last_keep_ns = 0
    st['keepalive_sent'] = 0
    last_hb = last_req = last_status = last_ts = last_prearm = 0.0
    last_odom_ns = 0
    pending_ts = {}
    origin = None if a.origin == 'none' else [float(x) for x in a.origin.split(',')]
    st['ekf_origin'] = None
    last_origin = 0.0
    request_streams()
    say('VIO bridge: logging FC, waiting for VIO')

    while not stopping[0]:
        now = time.monotonic()
        if now-last_hb >= 1:
            fc.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
            last_hb = now
        if now-last_ts >= 1:
            ns = boot_ns()
            pending_ts[ns] = ns
            fc.mav.timesync_send(0, ns, *target) if 'target_system' in M.MAVLink_timesync_message.fieldnames \
                else fc.mav.timesync_send(0, ns)
            last_ts = now
        if now-last_req >= 10:
            request_streams()
            last_req = now
        if origin and st['ekf_origin'] is None and st['odometry_sent'] and now-last_origin >= 2:
            # FC has no origin yet: ask for it, and set ours if it still reports none.
            fc.mav.command_long_send(*target, M.MAV_CMD_REQUEST_MESSAGE, 0,
                                     M.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN, 0, 0, 0, 0, 0, 0)
            if last_origin:
                fc.mav.set_gps_global_origin_send(target[0], int(origin[0]*1e7), int(origin[1]*1e7),
                                                  int(origin[2]*1000), boot_ns()//1000)
                st['origin_sent'] = st.get('origin_sent', 0)+1
            last_origin = now
        if a.prearm_every and now-last_prearm >= a.prearm_every:
            fc.mav.command_long_send(*target, M.MAV_CMD_RUN_PREARM_CHECKS, 0, 0, 0, 0, 0, 0, 0, 0)
            last_prearm = now

        while True:
            m = fc.recv_match(blocking=False)
            if m is None:
                break
            t = m.get_type()
            if t == 'BAD_DATA':
                continue
            rx = boot_ns()
            st['fc_messages'] += 1
            d = m.to_dict()
            d.pop('mavpackettype', None)
            jsonl.write(json.dumps({'pi_boot_ns': rx, 'src': [m.get_srcSystem(), m.get_srcComponent()],
                                    'type': t, 'm': d}, default=str)+'\n')
            if m.get_srcSystem() != target[0]:
                continue
            if t == 'GPS_RAW_INT':
                st['gps_fix_type'], st['gps_sats'] = m.fix_type, m.satellites_visible
                st['gps_hacc_m'] = None if m.h_acc in (0, 0xFFFFFFFF) else m.h_acc/1000
            elif t == 'HEARTBEAT' and m.get_srcComponent() == target[1]:
                st['fc_armed'] = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == 'STATUSTEXT':
                st['last_statustext'] = (st['last_statustext']+[m.text])[-6:]
                if m.text.startswith('PreArm'):
                    st['prearm'] = st.get('prearm', {})
                    st['prearm'][m.text] = rx
            elif t == 'GPS_GLOBAL_ORIGIN':
                if st['ekf_origin'] is None:
                    say('VIO bridge: EKF origin set')
                st['ekf_origin'] = [m.latitude/1e7, m.longitude/1e7, m.altitude/1e3]
            elif t == 'TIMESYNC' and m.tc1 != 0 and m.ts1 in pending_ts:
                tsync.write(f'{pending_ts.pop(m.ts1)},{rx},{m.tc1}\n')

        if session is None:
            found = sorted((a.walk/'recorder').glob('*/session.json'))
            if found:
                session = found[-1].parent
                st['session'] = str(session)
                poses, rng, trk = (Tail(session/'vio'/n) for n in ('valid-poses.csv', 'range.csv', 'tracking.csv'))
                raw = Tail(session/'range.csv')   # raw GRF-250 samples (~50 Hz), independent of VIO
        if session is not None:
            try:
                for row in trk.lines():
                    state = row['state']
                    st['vio_pose_valid'] = row['pose_valid'] == '1'
                    st['vio_position_std_m'] = row['position_std_m']
                    if state != st['vio_state']:
                        say(f"VIO {state} e{row['reset_epoch']} {row['reason']}"[:50],
                            M.MAV_SEVERITY_WARNING if state == 'lost' else M.MAV_SEVERITY_INFO)
                        st['vio_state'] = state
                for row in poses.lines():
                    if a.no_odometry:
                        continue
                    pos, q, vb = to_frd(row, MOUNTS[a.mount])
                    if not all(map(math.isfinite, pos+q+vb)):
                        continue
                    epoch = int(row['reset_epoch'])
                    tx = boot_ns()
                    fc.mav.odometry_send(tx//1000, M.MAV_FRAME_LOCAL_FRD, M.MAV_FRAME_BODY_FRD,
                                         *pos, q, *vb, NAN, NAN, NAN,
                                         [NAN]+[0.0]*20, [NAN]+[0.0]*20,
                                         epoch & 0xFF, M.MAV_ESTIMATOR_TYPE_VIO, 100)
                    sent.write(f"{tx},odometry,{row['t_rel_s']},{epoch},{pos[0]:.4f},{pos[1]:.4f},{pos[2]:.4f},"
                               f"{q[0]:.6f},{q[1]:.6f},{q[2]:.6f},{q[3]:.6f},{vb[0]:.4f},{vb[1]:.4f},{vb[2]:.4f},\n")
                    st['odometry_sent'] += 1
                    st['last_epoch'] = epoch
                    last_odom_ns = tx
                rng.lines()   # VIO's range use is logged by the estimator; the FC gets the raw lidar below
                for row in raw.lines():
                    # Raw reading, even below min (FC: OutOfRangeLow passes prearm; no messages = 'No Data').
                    if a.no_range or row.get('valid') != 'True':
                        continue
                    tx = boot_ns()
                    if tx - last_raw_ns < 45_000_000:   # ~20 Hz is plenty for the FC
                        continue
                    try:
                        cm = int(row['distance_cm'])
                    except (KeyError, ValueError):
                        continue
                    fc.mav.distance_sensor_send((tx//1_000_000) & 0xFFFFFFFF, a.min_cm, a.max_cm, max(0, min(cm, 65535)),
                                                M.MAV_DISTANCE_SENSOR_LASER, 0, M.MAV_SENSOR_ROTATION_PITCH_270, 255)
                    sent.write(f"{tx},range,,,,,,,,,,,,,{cm}\n")
                    st['range_sent'] += 1
                    last_raw_ns = tx
            except OSError:
                pass  # vio/ symlink is swapped for the saved copy at shutdown

        # No valid VIO pose: keep VisOdom 'healthy' with explicitly invalid (quality -1) messages.
        # ArduPilot (AP_VisualOdom_MAV) never passes quality < VISO_QUAL_MIN (default 0) to the EKF.
        kn = boot_ns()
        if (not a.no_odometry and a.keepalive_after > 0 and kn - last_odom_ns > a.keepalive_after*1e9
                and kn - last_keep_ns > 50_000_000):
            fc.mav.odometry_send(kn//1000, M.MAV_FRAME_LOCAL_FRD, M.MAV_FRAME_BODY_FRD, 0.0, 0.0, 0.0,
                                 [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0, NAN, NAN, NAN,
                                 [NAN]+[0.0]*20, [NAN]+[0.0]*20,
                                 (st['last_epoch'] or 0) & 0xFF, M.MAV_ESTIMATOR_TYPE_VIO, -1)
            sent.write(f"{kn},keepalive,,,,,,,,,,,,,\n")
            st['keepalive_sent'] += 1
            last_keep_ns = kn
        if now-last_status >= 1:
            st['last_odometry_age_s'] = round((boot_ns()-last_odom_ns)/1e9, 2) if last_odom_ns else None
            st['updated_boot_ns'] = boot_ns()
            tmp = out/'status.json.tmp'
            tmp.write_text(json.dumps(st, indent=1)+'\n')
            tmp.replace(out/'status.json')
            jsonl.flush()
            sent.flush()
            last_status = now
        time.sleep(0.005)

    say('VIO bridge: stopped')
    for f in (jsonl, sent, tsync):
        f.close()
    st['stopped_boot_ns'] = boot_ns()
    (out/'status.json').write_text(json.dumps(st, indent=1)+'\n')


if __name__ == '__main__':
    main()
