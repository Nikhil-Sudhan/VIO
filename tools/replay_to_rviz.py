#!/usr/bin/python3
"""Replay a FINISHED native-live run in RViz: whole path, map, events, camera.

Read-only: it only reads files inside the session folder and publishes under
/replay/* using its own frames (replay_world, replay_imu, replay_center), so it
cannot interfere with tools/rviz_bridge.py or the live demo.

Controls while running (all optional):
  rostopic pub -1 /replay/pause std_msgs/Bool true|false
  rostopic pub -1 /replay/seek  std_msgs/Float32 120.0      # seconds into run
  rostopic pub -1 /replay/speed std_msgs/Float32 4.0
"""
import argparse
import bisect
import csv
import time
from pathlib import Path

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, ColorRGBA, Float32, Header
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

WORLD, IMU, CENTER = 'replay_world', 'replay_imu', 'replay_center'
GOOD, LOW, LIDAR = 'good', 'low_features', 'lidar_out'
COLOR = {GOOD: (0.2, 0.9, 0.3), LOW: (1.0, 0.6, 0.1), LIDAR: (1.0, 0.15, 0.15)}
LABEL = {GOOD: 'TRACKING OK', LOW: 'FEW VISUAL FEATURES (drift likely)', LIDAR: 'LIDAR DROPOUT (LED warns)'}
LOW_FEATURES = 5          # smoothed accepted features below this = weak vision
SMOOTH_ROWS = 20          # 1 s at 20 Hz
STAIR_GAP_S, STAIR_MIN = 3.0, 5


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def num(value, default=float('nan')):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def windows(t, mask, min_len, merge_gap):
    """(start, end) time spans where mask is true, merged across short gaps."""
    spans = []
    start = last = None
    for time_s, flag in zip(t, mask):
        if flag:
            if start is None:
                start = time_s
            elif time_s - last > merge_gap:
                spans.append((start, last))
                start = time_s
            last = time_s
    if start is not None:
        spans.append((start, last))
    return [(a, b) for a, b in spans if b - a >= min_len]


def rgba(c, a=1.0):
    return ColorRGBA(c[0], c[1], c[2], a)


def marker(ns, mid, kind, frame=WORLD):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def point(p):
    return Point(float(p[0]), float(p[1]), float(p[2]))


class Run:
    def __init__(self, session):
        vio = session/'vio'
        self.session = session
        tr = rows(vio/'tracking.csv')
        self.t = np.array([num(r['t_rel_s']) for r in tr])
        self.state = [r['state'] for r in tr]
        self.epoch = [int(r['reset_epoch']) for r in tr]
        self.feats = np.array([num(r['accepted_visual_features'], 0) for r in tr])
        self.std = np.array([num(r['position_std_m'], 0) for r in tr])
        self.speed = np.array([num(r['speed_m_s'], 0) for r in tr])
        rg = rows(vio/'range.csv')
        self.range_t = np.array([num(r['t_rel_s']) for r in rg])
        self.range_status = [r['status'] for r in rg]
        self.range_m = np.array([num(r['range_m']) for r in rg])
        pz = rows(vio/'valid-poses.csv')
        if not pz:
            raise SystemExit('no valid poses in this run: nothing to draw')
        self.pose_t = np.array([num(r['t_rel_s']) for r in pz])
        self.pos = np.array([[num(r['px']), num(r['py']), num(r['pz'])] for r in pz])
        self.quat = np.array([[num(r['qx']), num(r['qy']), num(r['qz']), num(r['qw'])] for r in pz])
        kernel = np.ones(SMOOTH_ROWS)/SMOOTH_ROWS
        self.feat_smooth = np.convolve(self.feats, kernel)[:len(self.feats)]
        self.range_gap = self.range_flags()
        self.level = [LIDAR if self.range_gap[i] else (LOW if self.feat_smooth[i] < LOW_FEATURES and self.t[i] >= self.pose_t[0] else GOOD)
                      for i in range(len(self.t))]
        self.epochs = rows(vio/'epochs.csv') if (vio/'epochs.csv').exists() else []

    def range_flags(self):
        bad = np.array([s == 'no_usable_sample' for s in self.range_status])
        flags = []
        for time_s in self.t:
            j = bisect.bisect_left(self.range_t, time_s)
            near = [k for k in (j-1, j) if 0 <= k < len(self.range_t) and abs(self.range_t[k]-time_s) <= 0.25]
            flags.append(bool(near) and all(bad[k] for k in near))
        return flags

    def row(self, time_s):
        return int(min(max(round((time_s-self.t[0])/(self.t[1]-self.t[0])), 0), len(self.t)-1))

    def pose_index(self, time_s):
        return int(min(max(bisect.bisect_left(self.pose_t, time_s), 0), len(self.pose_t)-1))

    def position_at(self, time_s):
        return self.pos[self.pose_index(time_s)]


def load_points(session):
    vio = session/'vio'
    map_pts = np.zeros((0, 3))
    ply = vio/'map-epoch-1.ply'
    if ply.exists():
        lines = ply.read_text().splitlines()
        start = lines.index('end_header')+1
        map_pts = np.array([[float(v) for v in ln.split()[:3]] for ln in lines[start:] if ln.strip()])
    latest = {}
    lm = vio/'landmarks.csv'
    if lm.exists():
        with open(lm) as f:
            for r in csv.DictReader(f):
                latest[(r['reset_epoch'], r['feature_id'])] = (float(r['x']), float(r['y']), float(r['z']))
    return map_pts, np.array(list(latest.values())) if latest else np.zeros((0, 3))


def build_static(run):
    """Everything that does not move: coloured path, events, stairs, labels."""
    out = []
    path = marker('path', 0, Marker.LINE_STRIP)
    path.scale.x = 0.08
    for i, time_s in enumerate(run.pose_t):
        path.points.append(point(run.pos[i]))
        path.colors.append(rgba(COLOR[run.level[run.row(time_s)]]))
    out.append(path)

    def text(ns, mid, where, msg, color, size=0.45, lift=0.8):
        m = marker(ns, mid, Marker.TEXT_VIEW_FACING)
        m.pose.position = point(np.asarray(where)+np.array([0, 0, lift]))
        m.scale.z = size
        m.color = rgba(color)
        m.text = msg
        return m

    def dot(ns, mid, where, color, size=0.5):
        m = marker(ns, mid, Marker.SPHERE)
        m.pose.position = point(where)
        m.scale.x = m.scale.y = m.scale.z = size
        m.color = rgba(color, 0.9)
        return m

    mid = 0
    first = run.pos[0]
    out.append(text('events', mid, first, f'START OF VALID POSE  t={run.pose_t[0]:.0f}s', (1, 1, 1), lift=1.0)); mid += 1
    out.append(text('events', mid, run.pos[-1], f'END  t={run.pose_t[-1]:.0f}s', (1, 1, 1), lift=1.0)); mid += 1
    for e in run.epochs:
        if e['event'] == 'lost':
            out.append(text('events', mid, first, f"TRACKING LOST t={float(e['t_rel_s']):.0f}s: {e['reason']}\n(no pose until re-init)",
                            COLOR[LIDAR], lift=2.0)); mid += 1
    for a, b in windows(run.range_t, [s == 'no_usable_sample' for s in run.range_status], 1.0, 1.0):
        out.append(dot('events', mid, run.position_at(a), COLOR[LIDAR])); mid += 1
        out.append(text('events', mid, run.position_at(a), f'LIDAR DROPOUT {a:.0f}-{b:.0f}s  (LED turns warn)',
                        COLOR[LIDAR])); mid += 1
    weak = [run.level[i] == LOW for i in range(len(run.t))]
    for a, b in windows(run.t, weak, 2.0, 1.0):
        j = run.row(b)
        out.append(dot('events', mid, run.position_at(a), COLOR[LOW])); mid += 1
        out.append(dot('events', mid, run.position_at(b), COLOR[LOW])); mid += 1
        out.append(text('events', mid, run.position_at(a),
                        f'FEW FEATURES {a:.0f}-{b:.0f}s ({b-a:.0f}s)\nposition std grows to {run.std[j]:.2f} m\n'
                        'weak vision: pose may drift without any LED warning', COLOR[LOW], lift=1.6)); mid += 1
    changes = [run.range_t[k] for k, s in enumerate(run.range_status) if s == 'surface_change']
    steps = marker('steps', 0, Marker.SPHERE_LIST)
    steps.scale.x = steps.scale.y = steps.scale.z = 0.35
    steps.color = rgba((0.2, 0.85, 1.0))
    for time_s in changes:
        steps.points.append(point(run.position_at(time_s)))
    out.append(steps)
    cluster = []
    for time_s in changes+[float('inf')]:
        if cluster and time_s-cluster[-1] > STAIR_GAP_S:
            if len(cluster) >= STAIR_MIN:
                z0, z1 = run.position_at(cluster[0])[2], run.position_at(cluster[-1])[2]
                out.append(text('events', mid, run.position_at(cluster[0]),
                                f'STAIRS? {len(cluster)} surface changes {cluster[0]:.0f}-{cluster[-1]:.0f}s\n'
                                f'height {z0:.1f} -> {z1:.1f} m', (0.2, 0.85, 1.0), lift=1.6)); mid += 1
            cluster = []
        cluster.append(time_s)
    return out


class Player:
    def __init__(self, run, args):
        self.run, self.args = run, args
        self.paused = args.paused
        self.speed = args.speed
        self.sim = args.start if args.start is not None else float(run.pose_t[0])
        self.sim = min(max(self.sim, float(run.t[0])), float(run.t[-1]))
        self.last_row = None
        self.frame = None
        self.pub_cursor = rospy.Publisher('/replay/cursor', MarkerArray, queue_size=1)
        self.pub_tf = rospy.Publisher('/tf', TFMessage, queue_size=2)
        self.pub_image = rospy.Publisher('/replay/camera', Image, queue_size=1)
        self.pub_time = rospy.Publisher('/replay/time', Float32, queue_size=1)
        rospy.Subscriber('/replay/pause', Bool, lambda m: setattr(self, 'paused', bool(m.data)))
        rospy.Subscriber('/replay/seek', Float32, self.seek)
        rospy.Subscriber('/replay/speed', Float32, lambda m: setattr(self, 'speed', float(m.data)))

    def seek(self, msg):
        self.sim = min(max(float(msg.data), float(self.run.t[0])), float(self.run.t[-1]))
        self.last_row = None

    def advance(self, dt):
        if self.paused:
            return
        self.sim += dt*self.speed
        if self.sim >= self.run.t[-1]:
            if self.args.loop:
                self.sim = float(self.run.pose_t[0])
                self.last_row = None
            else:
                self.sim, self.paused = float(self.run.t[-1]), True

    def publish(self):
        run = self.run
        i = run.row(self.sim)
        stamp = rospy.Time.now()
        pi = run.pose_index(self.sim)
        has_pose = run.t[i] >= run.pose_t[0]
        pos, quat = run.pos[pi], run.quat[pi]
        level = run.level[i]
        if has_pose:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, WORLD, IMU
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, pos)
            (tf.transform.rotation.x, tf.transform.rotation.y,
             tf.transform.rotation.z, tf.transform.rotation.w) = map(float, quat)
            self.pub_tf.publish(TFMessage([tf]))
        j = bisect.bisect_left(run.range_t, run.t[i])
        j = min(j, len(run.range_t)-1)
        rng = f'{run.range_m[j]:.2f} m' if np.isfinite(run.range_m[j]) else 'no reading'
        hud = (f'REPLAY t={run.t[i]:6.1f}s | {run.state[i]} | features {int(run.feats[i])} '
               f'| lidar {rng} ({run.range_status[j]}) | z={pos[2]:.2f} m | pos std {run.std[i]:.2f} m')
        cursor = marker('cursor', 0, Marker.ARROW)
        cursor.header.stamp = stamp
        cursor.pose.position = point(pos)
        cursor.pose.orientation.x, cursor.pose.orientation.y, cursor.pose.orientation.z, cursor.pose.orientation.w = map(float, quat)
        cursor.scale.x, cursor.scale.y, cursor.scale.z = 1.6, 0.25, 0.25
        cursor.color = rgba(COLOR[level] if has_pose else (0.6, 0.6, 0.6))
        status = marker('cursor', 1, Marker.TEXT_VIEW_FACING)
        status.header.stamp = stamp
        status.pose.position = point(pos+np.array([0, 0, 1.6]))
        status.scale.z = 0.5
        status.color = rgba(COLOR[level])
        status.text = hud + '\n' + (LABEL[level] if has_pose else 'NO POSE YET (initialising)')
        if not has_pose:
            cursor.action = Marker.DELETE
        self.pub_cursor.publish(MarkerArray([cursor, status]))
        self.pub_time.publish(Float32(float(run.t[i])))
        if not self.args.no_images and i != self.last_row:
            self.last_row = i
            self.publish_image(i, hud, level, stamp)

    def publish_image(self, i, hud, level, stamp):
        path = self.run.session/'images'/f'{i:06d}.pgm'
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            return
        px = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        bgr = tuple(int(255*c) for c in COLOR[level][::-1])
        cv2.rectangle(px, (0, px.shape[0]-64), (px.shape[1], px.shape[0]), (0, 0, 0), -1)
        cv2.putText(px, f'frame {i}  t={self.run.t[i]:.1f}s  {LABEL[level]}', (8, px.shape[0]-40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2)
        cv2.putText(px, f'features {int(self.run.feats[i])}  state {self.run.state[i]}', (8, px.shape[0]-12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2)
        self.pub_image.publish(Image(header=Header(stamp=stamp, frame_id='replay_cam'), height=px.shape[0],
                                     width=px.shape[1], encoding='bgr8', is_bigendian=0,
                                     step=px.shape[1]*3, data=px.tobytes()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session', type=Path, help='data/native-live/<run> folder')
    ap.add_argument('--speed', type=float, default=1.0, help='playback speed multiplier (default 1)')
    ap.add_argument('--start', type=float, help='start at this second of the run (default: first valid pose)')
    ap.add_argument('--loop', action='store_true', help='restart when the run ends')
    ap.add_argument('--paused', action='store_true', help='start paused (use /replay/seek and /replay/pause)')
    ap.add_argument('--no-images', action='store_true', help='skip camera frames (lighter on the Pi)')
    args = ap.parse_args()
    session = args.session.resolve()
    if not (session/'vio/tracking.csv').exists():
        raise SystemExit(f'{session}: no vio/tracking.csv - not a finished native-live run')
    run = Run(session)
    map_pts, all_pts = load_points(session)

    rospy.init_node('vio_replay_viz', disable_signals=True)
    latched = dict(queue_size=1, latch=True)
    pub_static = rospy.Publisher('/replay/static', MarkerArray, **latched)
    pub_map = rospy.Publisher('/replay/points_map', point_cloud2.PointCloud2, **latched)
    pub_all = rospy.Publisher('/replay/points_all', point_cloud2.PointCloud2, **latched)
    pub_tf_static = rospy.Publisher('/tf_static', TFMessage, **latched)

    centre = (run.pos.min(axis=0)+run.pos.max(axis=0))/2
    tf = TransformStamped()
    tf.header.stamp, tf.header.frame_id, tf.child_frame_id = rospy.Time.now(), WORLD, CENTER
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, centre)
    tf.transform.rotation.w = 1.0
    pub_tf_static.publish(TFMessage([tf]))
    header = Header(stamp=rospy.Time.now(), frame_id=WORLD)
    pub_map.publish(point_cloud2.create_cloud_xyz32(header, map_pts.tolist()))
    pub_all.publish(point_cloud2.create_cloud_xyz32(header, all_pts.tolist()))
    pub_static.publish(MarkerArray(build_static(run)))

    span = run.pos.max(axis=0)-run.pos.min(axis=0)
    rospy.loginfo('replay: %s | %d poses, %d map pts, %d landmarks | extent %.1f x %.1f x %.1f m',
                  session.name, len(run.pos), len(map_pts), len(all_pts), *span)
    player = Player(run, args)
    rate = rospy.Rate(20)
    last = time.monotonic()
    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            player.advance(now-last)
            last = now
            player.publish()
            rate.sleep()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
