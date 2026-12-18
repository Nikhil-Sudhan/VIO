#!/usr/bin/env python3
"""Render the Grimlock 3D demo video: animated trajectory on the left,
onboard view, height and status on the right.

usage (after `source tools/env.sh`):
  python3 tools/demo_video_3d.py OUT_DIR IMAGES_CSV OUTPUT.mp4 [--speed 2] [--fps 30]
       [--workers 4] [--epoch 1] [--title "..."]
OUT_DIR is a vio_replay output folder (run.txt, valid-poses.csv, range.csv, tracking.csv).
"""
import argparse, bisect, csv, os, subprocess, sys, tempfile
from multiprocessing import Pool
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

W, H, DPI = 1920, 1080, 100
BG, FG, ACC, DIM = "#0b0f14", "#e6edf3", "#36c5f0", "#5b6b7a"


def load(args):
    run = dict(l.strip().split("=", 1) for l in open(os.path.join(args.out, "run.txt")) if "=" in l)
    origin = int(run["origin_ns"])
    P = [r for r in csv.DictReader(open(os.path.join(args.out, "valid-poses.csv")))
         if args.epoch is None or int(r["reset_epoch"]) == args.epoch]
    t = np.array([float(r["t_rel_s"]) for r in P])
    pos = np.array([[float(r[k]) for k in ("px", "py", "pz")] for r in P])
    q = np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in P])
    vel = np.array([[float(r[k]) for k in ("vx", "vy", "vz")] for r in P])
    R = list(csv.DictReader(open(os.path.join(args.out, "range.csv"))))
    rt = np.array([float(r["sample_t_rel_s"]) for r in R])
    rr = np.array([float(r["range_m"]) for r in R])
    rh = np.array([float(r["height_above_surface_m"]) for r in R])
    T = list(csv.DictReader(open(os.path.join(args.out, "tracking.csv"))))
    tt = np.array([float(r["t_rel_s"]) for r in T])
    tstate = [(r["state"], r["accepted_visual_features"]) for r in T]
    imgs = []
    for l in open(args.images):
        if l.startswith("#") or not l.strip():
            continue
        ns, p = l.strip().split(",", 1)
        imgs.append(((int(ns) - origin) / 1e9, p))
    it = np.array([a for a, _ in imgs])
    return dict(t=t, pos=pos, q=q, vel=vel, rt=rt, rr=rr, rh=rh, tt=tt, tstate=tstate,
                it=it, ip=[b for _, b in imgs])


def rotm(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def near(arr, v):
    i = bisect.bisect_left(arr, v)
    if i <= 0:
        return 0
    if i >= len(arr):
        return len(arr) - 1
    return i if arr[i] - v < v - arr[i - 1] else i - 1


D = None
A = None


def init_worker(data, args):
    global D, A
    D, A = data, args


def render_chunk(job):
    idx, frames, path = job
    d, a = D, A
    t, pos = d["t"], d["pos"]
    lo, hi = pos.min(0), pos.max(0)
    ctr = (lo + hi) / 2
    span = max((hi - lo).max(), 2.0) * 0.6
    axlen = span * 0.08

    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor=BG)
    ax = fig.add_axes([-0.02, 0.0, 0.66, 0.95], projection="3d", facecolor=BG)
    for pane in (ax.xaxis, ax.yaxis, ax.zaxis):
        pane.set_pane_color((0.07, 0.09, 0.12, 1.0))
        pane._axinfo["grid"]["color"] = (0.25, 0.3, 0.36, 0.6)
        pane.label.set_color(DIM)
    ax.tick_params(colors=DIM, labelsize=8)
    ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("Z up (m)")
    ax.set_xlim(ctr[0] - span, ctr[0] + span)
    ax.set_ylim(ctr[1] - span, ctr[1] + span)
    z0, z1 = min(lo[2], 0) - 0.5, max(hi[2] + 1.0, lo[2] + 4.0)
    ax.set_zlim(z0, z1)
    ax.set_box_aspect((1, 1, max((z1 - z0) / (2 * span), 0.3)), zoom=1.15)
    ax.plot(pos[:, 0], pos[:, 1], np.full(len(pos), ax.get_zlim()[0]), color=DIM, lw=0.6, alpha=0.35)
    ghost, = ax.plot(pos[:, 0], pos[:, 1], pos[:, 2], color="#8aa0b4", lw=0.9, alpha=0.45)
    trail, = ax.plot([], [], [], color=ACC, lw=2.2)
    shadow, = ax.plot([], [], [], color=ACC, lw=1.0, alpha=0.3)
    drop, = ax.plot([], [], [], color="#ffb000", lw=1.0, ls="--", alpha=0.8)
    start = ax.scatter(*pos[0], color="#3fb950", s=50, depthshade=False)
    head = ax.scatter(*pos[0], color="white", s=40, depthshade=False)
    body = [ax.plot([], [], [], color=c, lw=2.5)[0] for c in ("#ff5555", "#55ff77", "#5599ff")]

    fig.text(0.015, 0.95, a.title, color=FG, fontsize=30, weight="bold")
    fig.text(0.017, 0.925, a.subtitle, color=DIM, fontsize=11)
    fig.text(0.015, 0.02, "grey: full path   |   dashed: height above ground",
             color=DIM, fontsize=10)

    cam = fig.add_axes([0.635, 0.43, 0.35, 0.53])
    cam.set_axis_off()
    im0 = np.asarray(Image.open(d["ip"][0]))
    cim = cam.imshow(im0, cmap="gray", vmin=0, vmax=255)
    cam.set_title("onboard view", color=DIM, fontsize=11, loc="left")

    alt = fig.add_axes([0.665, 0.08, 0.31, 0.2], facecolor=BG)
    for s in alt.spines.values():
        s.set_color(DIM)
    alt.tick_params(colors=DIM, labelsize=8)
    alt.set_xlabel("time (s)", color=DIM, fontsize=9)
    alt.set_ylabel("m", color=DIM, fontsize=9)
    m = (d["rt"] >= t[0]) & (d["rt"] <= t[-1])
    alt.plot(d["rt"][m] - t[0], d["rr"][m], color="#ffb000", lw=0.6, alpha=0.25)
    alt.plot(t - t[0], pos[:, 2], color=ACC, lw=0.6, alpha=0.25)
    altr, = alt.plot([], [], color="#ffb000", lw=1.2, label="Height above ground")
    altz, = alt.plot([], [], color=ACC, lw=1.2, label="Estimated height")
    altc = alt.axvline(0, color=FG, lw=0.6)
    alt.set_xlim(0, t[-1] - t[0])
    alt.legend(loc="upper left", fontsize=8, facecolor=BG, edgecolor=DIM, labelcolor=FG)
    stats = fig.text(0.665, 0.305, "", color=FG, fontsize=12, family="monospace", va="bottom")

    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba",
                           "-s", f"{W}x{H}", "-r", str(a.fps), "-i", "-", "-c:v", "libx264",
                           "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", path],
                          stdin=subprocess.PIPE)
    dist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pos, axis=0), axis=1))])
    for k in frames:
        ts = t[0] + k * a.speed / a.fps
        i = min(bisect.bisect_right(t, ts) - 1, len(t) - 1)
        i = max(i, 0)
        p = pos[i]
        trail.set_data_3d(pos[:i + 1, 0], pos[:i + 1, 1], pos[:i + 1, 2])
        shadow.set_data_3d(pos[:i + 1, 0], pos[:i + 1, 1], np.full(i + 1, ax.get_zlim()[0]))
        head._offsets3d = ([p[0]], [p[1]], [p[2]])
        Rm = rotm(d["q"][i])
        for j, ln in enumerate(body):
            e = p + Rm[:, j] * axlen
            ln.set_data_3d([p[0], e[0]], [p[1], e[1]], [p[2], e[2]])
        ri = near(d["rt"], ts)
        rng = d["rr"][ri]
        e = p - np.array([0, 0, rng])  # drawn straight down (world), length = measured range
        drop.set_data_3d([p[0], e[0]], [p[1], e[1]], [p[2], e[2]])
        ax.view_init(elev=28, azim=a.azim0 + 40 * k / max(a.nframes, 1))
        cim.set_data(np.asarray(Image.open(d["ip"][near(d["it"], ts)])))
        m2 = (d["rt"] >= t[0]) & (d["rt"] <= ts)
        altr.set_data(d["rt"][m2] - t[0], d["rr"][m2])
        altz.set_data(t[:i + 1] - t[0], pos[:i + 1, 2])
        altc.set_xdata([ts - t[0]])
        st, feats = d["tstate"][near(d["tt"], ts)]
        spd = np.linalg.norm(d["vel"][i])
        stats.set_text(
            f"t  {ts - t[0]:6.1f} s   ({a.speed:g}x speed)\n"
            f"pos  X {p[0]:7.2f}  Y {p[1]:7.2f}  Z {p[2]:6.2f} m\n"
            f"speed {spd:5.2f} m/s   path {dist[i]:6.1f} m\n"
            f"height above ground {rng:5.2f} m   status {st}")
        fig.canvas.draw()
        ff.stdin.write(fig.canvas.buffer_rgba().tobytes())
        if idx == 0 and k % 50 == 0:
            print(f"chunk0 frame {k}/{frames[-1]}", flush=True)
    ff.stdin.close(); ff.wait()
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("images"); ap.add_argument("mp4")
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--epoch", type=int, default=None)
    ap.add_argument("--azim0", type=float, default=-60)
    ap.add_argument("--limit", type=int, default=0, help="render only N frames (preview)")
    ap.add_argument("--title", default="GRIMLOCK")
    ap.add_argument("--subtitle", default="Recorded test run · 3D playback")
    a = ap.parse_args()
    d = load(a)
    dur = d["t"][-1] - d["t"][0]
    a.nframes = int(dur * a.fps / a.speed)
    n = min(a.nframes, a.limit) if a.limit else a.nframes
    print(f"{len(d['t'])} poses, {dur:.1f} s data -> {n} frames ({n / a.fps:.1f} s video)")
    tmp = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(a.mp4)))
    ks = np.array_split(np.arange(n), a.workers)
    jobs = [(j, list(c), os.path.join(tmp, f"part{j}.mp4")) for j, c in enumerate(ks) if len(c)]
    with Pool(len(jobs), initializer=init_worker, initargs=(d, a)) as pool:
        parts = pool.map(render_chunk, jobs)
    lst = os.path.join(tmp, "list.txt")
    open(lst, "w").write("".join(f"file '{p}'\n" for p in parts))
    subprocess.check_call(["ffmpeg", "-loglevel", "error", "-y", "-f", "concat", "-safe", "0",
                           "-i", lst, "-c", "copy", "-movflags", "+faststart", a.mp4])
    for p in parts + [lst]:
        os.remove(p)
    os.rmdir(tmp)
    print("wrote", a.mp4)


if __name__ == "__main__":
    main()
