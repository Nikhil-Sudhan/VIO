#!/usr/bin/env python3
"""Phone web page to start/stop a GPS-walk recording and watch live stats.

Wraps tools/gps_walk.sh (start / stop) and reads the files it already writes:
  <walk>/recorder/<session>/vio/display.json   live estimator state
  <walk>/recorder/<session>/vio/valid-poses.csv path for the top-down plot
  <walk>/fc/status.json                         FC link / GPS / ODOMETRY sent
Listens on 0.0.0.0:8080 so a phone on the same Wi-Fi (e.g. its own hotspot) can open
http://pluto.local:8080 or http://<pi-ip>:8080.

Started by the systemd user unit packaging/vio-web.service. That unit uses
KillMode=process so restarting this page never kills a running recording.
"""
import argparse
import glob
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path(__file__).resolve().parents[1]
WALK_SH = ROOT / 'tools/gps_walk.sh'
CURRENT = ROOT / 'data/gps-walk/current'
PAGE = ROOT / 'ui/control.html'
WALKS = ROOT / 'data/gps-walk'
COMPARE = ROOT / 'tools/compare_gps_walk.py'
MIN_EPOCH_PATH_M = 50.0   # shorter epochs are mostly inside compare's 30 m start-fit window
MAX_GPS_HACC_M = 3.0      # walks with worse GPS say more about GPS than about VIO


def alive(pid_file):
    try:
        pid = int(Path(pid_file).read_text().strip())
        os.kill(pid, 0)
        return True
    except (OSError, ValueError):
        return False


def read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def boot_s():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME) / 1e9


class Control:
    def __init__(self):
        self.lock = threading.Lock()
        self.busy = None          # 'starting' / 'stopping' while gps_walk.sh runs
        self.last_output = ''

    def _run(self, args, label):
        # Output goes to a file, not a pipe: gps_walk.sh leaves a background subshell
        # (LED watchdog launcher) that would hold a pipe open for up to a minute.
        try:
            with tempfile.TemporaryFile('w+') as log:
                p = subprocess.run([str(WALK_SH), *args], cwd=ROOT, stdin=subprocess.DEVNULL,
                                   stdout=log, stderr=subprocess.STDOUT, timeout=240,
                                   start_new_session=True)
                log.seek(0)
                out = log.read().strip()
            if p.returncode:
                out = f'{label} failed (exit {p.returncode}): {out}'
        except subprocess.TimeoutExpired:
            out = f'{label} timed out; check the walk logs'
        with self.lock:
            self.last_output = out[-2000:]
            self.busy = None
        if label == 'stop':
            ACCURACY.analyse(self.walk_dir())

    def start(self, indoor, seconds):
        with self.lock:
            if self.busy:
                return False, f'busy: {self.busy}'
            if self.walk_running():
                return False, 'already recording'
            self.busy = 'starting'
        args = ['start', '--seconds', str(int(seconds))] + (['--indoor'] if indoor else [])
        self._run(args, 'start')   # start returns within a second or two
        return True, self.last_output

    def stop(self):
        with self.lock:
            if self.busy:
                return False, f'busy: {self.busy}'
            if not self.walk_running():
                return False, 'nothing is recording'
            self.busy = 'stopping'
        # stop waits for the recorder to save (can take a minute): do it in the background.
        threading.Thread(target=self._run, args=(['stop'], 'stop'), daemon=True).start()
        return True, 'stopping: saving estimator output'

    @staticmethod
    def walk_dir():
        return Path(os.path.realpath(CURRENT)) if CURRENT.exists() else None

    def walk_running(self):
        w = self.walk_dir()
        return bool(w) and alive(w / 'recorder.pid')

    def status(self):
        w = self.walk_dir()
        s = {'busy': self.busy, 'last_output': self.last_output, 'time': time.strftime('%H:%M:%S')}
        s['pi'] = pi_health()
        if not w:
            s['walk'] = None
            return s
        s['walk'] = w.name
        s['recording'] = alive(w / 'recorder.pid')
        s['bridge'] = alive(w / 'bridge.pid')
        meta = read_json(w / 'walk.json') or {}
        s['indoor'] = 'indoor' in w.name
        s['seconds_limit'] = meta.get('seconds_limit')
        started = meta.get('started_boot_ns')
        sess = sorted(glob.glob(str(w / 'recorder/*/')))
        sess = Path(sess[0]) if sess else None
        sj = read_json(sess / 'session.json') if sess else None
        if sj:
            s['session_status'] = sj.get('status')
            s['frames'] = sj.get('frames_written')
        if started:
            end = None
            if not s['recording']:
                fc = read_json(w / 'fc/status.json') or {}
                end = fc.get('stopped_boot_ns')
                end = end / 1e9 if end else None
            s['elapsed_s'] = round((end or boot_s()) - started / 1e9, 1) if (s['recording'] or end) else None
        d = read_json(sess / 'vio/display.json') if sess else None
        if d:
            s['vio'] = {k: d.get(k) for k in (
                'initialized', 'tracking_state', 'pose_valid', 'reset_epoch', 'accepted_visual_features',
                'tracking_reason', 'range_status', 'range_m', 'range_height_above_surface_m',
                'zero_velocity_update', 'image_mean_luma', 'last_msckf_update_age_s', 'position', 'velocity')}
            s['vio']['t'] = d.get('t')
            s['vio']['age_s'] = round(time.time() - (sess / 'vio/display.json').stat().st_mtime, 1)
        tr = sess / 'vio/tracking.csv' if sess else None
        if tr and tr.exists():
            s['valid_pct'] = valid_percent(tr)
        fc = read_json(w / 'fc/status.json')
        if fc:
            s['fc'] = {k: fc.get(k) for k in (
                'gps_fix_type', 'gps_sats', 'gps_hacc_m', 'odometry_sent', 'range_sent',
                'last_odometry_age_s', 'fc_armed', 'fc_messages', 'last_statustext')}
            up = fc.get('updated_boot_ns')
            s['fc']['age_s'] = round(boot_s() - up / 1e9, 1) if up else None
        return s

    def path(self, max_points=600):
        w = self.walk_dir()
        sess = sorted(glob.glob(str(w / 'recorder/*/vio/valid-poses.csv'))) if w else []
        if not sess:
            return {'epochs': {}}
        epochs = {}
        try:
            with open(sess[0]) as f:
                next(f, None)
                for line in f:
                    c = line.split(',')
                    if len(c) < 5:
                        continue
                    epochs.setdefault(c[1], []).append((round(float(c[2]), 2), round(float(c[3]), 2)))
        except (OSError, ValueError):
            pass
        for k, pts in epochs.items():
            step = max(1, len(pts) // max_points)
            epochs[k] = pts[::step] + ([pts[-1]] if pts and (len(pts) - 1) % step else [])
        return {'epochs': epochs}


def valid_percent(path, tail_bytes=200_000):
    """Share of pose-valid frames over (roughly) the last part of tracking.csv."""
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - tail_bytes))
            rows = f.read().decode(errors='replace').splitlines()[1:]
        vals = [r.split(',')[3] for r in rows if r.count(',') >= 8]
        return round(100 * sum(v == '1' for v in vals) / len(vals)) if vals else None
    except OSError:
        return None


def pi_health():
    h = {}
    try:
        h['cpu_c'] = round(int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) / 1000, 1)
    except (OSError, ValueError):
        pass
    try:
        h['disk_free_gb'] = round(shutil.disk_usage(ROOT / 'data').free / 1e9, 1)
    except OSError:
        pass
    try:
        out = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=2).stdout
        h['throttled'] = out.strip().split('=')[-1]
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        h['wifi'] = subprocess.run(['iwgetid', '-r'], capture_output=True, text=True, timeout=2).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        pass
    h['host'] = socket.gethostname()
    return h


class Accuracy:
    """VIO-vs-GPS accuracy from tools/compare_gps_walk.py (<walk>/gps_compare.json).

    Accuracy rate = 100 - drift %, where drift % is the end error with the alignment held
    fixed after the first ~30 m (start fit), as a share of the GPS path length. Averages are
    weighted by path length over today's epochs of at least MIN_EPOCH_PATH_M with usable GPS.
    """
    def __init__(self):
        self.lock = threading.Lock()
        self.running = set()
        self.failed = {}

    def analyse(self, walk):
        if not walk or not (walk / 'fc/messages.jsonl').exists():
            return
        with self.lock:
            if walk.name in self.running:
                return
            self.running.add(walk.name)
        threading.Thread(target=self._run, args=(walk,), daemon=True).start()

    def _run(self, walk):
        try:
            p = subprocess.run(['bash', '-c', 'source tools/env.sh && exec python3 "$0" "$1"',
                                str(COMPARE), str(walk)], cwd=ROOT, stdin=subprocess.DEVNULL,
                               capture_output=True, text=True, timeout=600)
            err = None if p.returncode == 0 else (p.stdout + p.stderr).strip().splitlines()[-1:] or ['failed']
        except subprocess.TimeoutExpired:
            err = ['timed out']
        with self.lock:
            self.running.discard(walk.name)
            if err:
                self.failed[walk.name] = err[0][-200:]

    @staticmethod
    def summarise(j):
        path = final = rms_w = 0.0
        hacc = (j.get('gps') or {}).get('hacc_median_m')
        if hacc is None or hacc > MAX_GPS_HACC_M:
            return None
        for e in (j.get('epochs') or {}).values():
            g = e.get('gps_path_m_5s') or 0
            sf, ff = e.get('start_fit') or {}, e.get('full_fit') or {}
            if g < MIN_EPOCH_PATH_M or sf.get('final_m') is None or ff.get('rms_m') is None:
                continue
            path += g
            final += sf['final_m']
            rms_w += ff['rms_m'] * g
        if not path:
            return None
        drift = 100 * final / path
        return {'path_m': round(path), 'drift_pct': round(drift, 2),
                'accuracy_pct': round(max(0.0, 100 - drift), 1),
                'rms_m': round(rms_w / path, 2), 'gps_hacc_m': round(hacc, 2),
                '_final': final, '_rms_w': rms_w}

    def status(self, current, recording):
        walks, tot_path, tot_final, tot_rms = [], 0.0, 0.0, 0.0
        today, count = time.strftime('%Y%m%d'), 0
        cur = None
        for d in sorted(WALKS.glob('2*/')):
            if 'indoor' in d.name:
                continue
            j = read_json(d / 'gps_compare.json')
            s = self.summarise(j) if j else None
            if d.name == (current.name if current else None):
                cur = s
            if not s:
                continue
            f, r = s.pop('_final'), s.pop('_rms_w')
            if d.name.startswith(today):   # the average counts only today's walks
                tot_path += s['path_m']; tot_final += f; tot_rms += r; count += 1
            walks.append({'walk': d.name, **s})
        out = {'walks': walks[-10:], 'count': count}
        if tot_path:
            drift = 100 * tot_final / tot_path
            out['average'] = {'accuracy_pct': round(max(0.0, 100 - drift), 1), 'drift_pct': round(drift, 2),
                              'rms_m': round(tot_rms / tot_path, 2), 'path_m': round(tot_path)}
        if current:
            name = current.name
            with self.lock:
                analysing, failed = name in self.running, self.failed.get(name)
            if cur:
                cur = {k: v for k, v in cur.items() if not k.startswith('_')}
            elif recording or 'indoor' in name:
                pass
            elif analysing:
                cur = {'state': 'analysing'}
            elif failed:
                cur = {'state': 'failed', 'error': failed}
            elif (current / 'gps_compare.json').exists():
                cur = {'state': 'not enough GPS / path (needs 50 m with GPS accuracy under 3 m)'}
            else:
                self.analyse(current)
                cur = {'state': 'analysing'}
            out['current'] = {'walk': name, **(cur or {'state': 'after Stop'})}
        return out


CONTROL = Control()
ACCURACY = Accuracy()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype='application/json'):
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            return self._send(200, PAGE.read_bytes(), 'text/html; charset=utf-8')
        if self.path == '/api/status':
            return self._send(200, CONTROL.status())
        if self.path == '/api/accuracy':
            return self._send(200, ACCURACY.status(CONTROL.walk_dir(), CONTROL.walk_running()))
        if self.path == '/api/path':
            return self._send(200, CONTROL.path())
        if self.path.startswith('/api/tracks.jpg'):
            w = CONTROL.walk_dir()
            img = sorted(glob.glob(str(w / 'recorder/*/vio/tracks.jpg'))) if w else []
            if img:
                return self._send(200, Path(img[0]).read_bytes(), 'image/jpeg')
            return self._send(404, {'error': 'no image yet'})
        self._send(404, {'error': 'not found'})

    def do_POST(self):
        n = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            body = {}
        if self.path == '/api/start':
            seconds = min(max(int(body.get('seconds') or 1800), 30), 7200)
            ok, msg = CONTROL.start(bool(body.get('indoor')), seconds)
            return self._send(200 if ok else 409, {'ok': ok, 'message': msg})
        if self.path == '/api/stop':
            ok, msg = CONTROL.stop()
            return self._send(200 if ok else 409, {'ok': ok, 'message': msg})
        self._send(404, {'error': 'not found'})


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--bind', default='0.0.0.0')
    a = ap.parse_args()
    srv = ThreadingHTTPServer((a.bind, a.port), Handler)
    print(f'VIO control page on http://{socket.gethostname()}.local:{a.port}', flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
