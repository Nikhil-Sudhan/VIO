#!/usr/bin/env python3
"""Render a VIO-vs-GPS video of a gps_walk.sh recording, in the style of demo_video_3d.py:
animated 3D map (GPS track and VIO track) on the left, onboard camera, live error plot and
status on the right.

usage (after `source tools/env.sh`):
  python3 tools/demo_video_gps.py WALK OUTPUT.mp4 [--vio VIO_DIR] [--speed 4] [--fps 30]
       [--workers 4] [--still T_SECONDS] [--title ...]
WALK is data/gps-walk/<walk>. VIO_DIR defaults to the live run (WALK/recorder/*/vio); pass a
vio_replay output folder to show a replayed setting instead.

Alignment (stated in the video): each VIO epoch is placed on the GPS map with one rotation
and one shift fitted over that whole epoch (no scale), as in tools/compare_gps_walk.py's
"full fit". This is the best-case overlay; it shows shape and drift, not a flight start.
GPS positions are the FC's GPS_RAW_INT, stamped on the Pi clock (same clock as VIO).
--still T writes one PNG at T seconds after the first valid pose instead of a video.
"""
import argparse, bisect, csv, importlib.util, json, os, subprocess, tempfile
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

W, H, DPI = 1920, 1080, 100
BG, FG, ACC, DIM = "#0b0f14", "#e6edf3", "#36c5f0", "#5b6b7a"
GPSC, ERRC = "#ffb000", "#ff6b6b"
ROOT = Path(__file__).resolve().parent.parent
# VIO IMU axes -> FC body FRD (same as tools/fc_bridge.py MOUNTS['imu-x-left'])
MOUNT = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)

_spec = importlib.util.spec_from_file_location("cgw", ROOT / "tools/compare_gps_walk.py")
cgw = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cgw)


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


def load(a):
    walk = Path(a.walk).resolve()
    session = next(walk.glob("recorder/*/"))
    vio_dir = Path(a.vio).resolve() if a.vio else session / "vio"
    run = dict(l.split("=", 1) for l in (vio_dir / "run.txt").read_text().splitlines() if "=" in l)
    origin = int(run["origin_ns"])
    gps = cgw.load_gps(walk)
    gt = (gps["t_ns"] - origin) / 1e9
    gen = gps["en"]
    sats, hacc = gps["sats"], gps["hacc"]

    P = list(csv.DictReader(open(vio_dir / "valid-poses.csv")))
    t = np.array([float(r["t_rel_s"]) for r in P])
    ep = np.array([int(r["reset_epoch"]) for r in P])
    pos = np.array([[float(r[k]) for k in ("px", "py", "pz")] for r in P])
    q = np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in P])
    vel = np.array([[float(r[k]) for k in ("vx", "vy", "vz")] for r in P])
    inside = (t >= gt[0]) & (t <= gt[-1])
    t, ep, pos, q, vel = t[inside], ep[inside], pos[inside], q[inside], vel[inside]

    # align each epoch to GPS (yaw + shift, no scale)
    aen = np.zeros((len(t), 2))
    yaw = np.zeros(len(t))
    epochs = []
    for e in np.unique(ep):
        k = ep == e
        if k.sum() < 20:
            aen[k] = np.nan
            continue
        g = np.c_[np.interp(t[k], gt, gen[:, 0]), np.interp(t[k], gt, gen[:, 1])]
        R, tr, _ = cgw.fit_se2(pos[k, :2], g)
        aen[k] = pos[k, :2] @ R.T + tr
        yaw[k] = np.arctan2(R[1, 0], R[0, 0])
        epochs.append(int(e))
    gi = np.c_[np.interp(t, gt, gen[:, 0]), np.interp(t, gt, gen[:, 1])]
    err = np.linalg.norm(aen - gi, axis=1)
    z = pos[:, 2] - np.nanmedian(pos[:, 2])

    # lidar range (live or replay range.csv)
    rt = rr = None
    rp = vio_dir / "range.csv"
    if rp.exists():
        R_ = list(csv.DictReader(open(rp)))
        rt = np.array([float(r["sample_t_rel_s"]) for r in R_])
        rr = np.array([float(r["range_m"]) if r["range_m"] not in ("", "nan") else np.nan for r in R_])
    T = list(csv.DictReader(open(vio_dir / "tracking.csv")))
    tt = np.array([float(r["t_rel_s"]) for r in T])
    tstate = [r["state"] for r in T]

    imgs = []
    with open(session / "frames.csv") as f:
        for r in csv.DictReader(f):
            imgs.append(((int(r["sensor_timestamp_ns"]) - origin) / 1e9, str(session / r["filename"])))
    it = np.array([x for x, _ in imgs])

    gdist = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gi, axis=0), axis=1))])
    vdist = np.concatenate([[0], np.cumsum(np.where(np.diff(ep) == 0,
                            np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1), 0))])
    return dict(t=t, ep=ep, aen=aen, z=z, q=q, yaw=yaw, vel=vel, gt=gt, gen=gen, gsats=sats,
                ghacc=hacc, err=err, rt=rt, rr=rr, tt=tt, tstate=tstate, it=it,
                ip=[b for _, b in imgs], gdist=gdist, vdist=vdist, epochs=epochs,
                vio_label=("live run" if not a.vio else vio_dir.name))


D = None
A = None


def init_worker(data, args):
    global D, A
    D, A = data, args


def setup(d, a):
    t, aen = d["t"], d["aen"]
    gsel = (d["gt"] >= t[0]) & (d["gt"] <= t[-1])
    allxy = np.vstack([aen[np.isfinite(aen[:, 0])], d["gen"][gsel]])
    lo, hi = allxy.min(0), allxy.max(0)
    ctr = (lo + hi) / 2
    span = max((hi - lo).max(), 10.0) * 0.55
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor=BG)
    ax = fig.add_axes([-0.03, 0.0, 0.66, 0.93], projection="3d", facecolor=BG)
    for pane in (ax.xaxis, ax.yaxis, ax.zaxis):
        pane.set_pane_color((0.07, 0.09, 0.12, 1.0))
        pane._axinfo["grid"]["color"] = (0.25, 0.3, 0.36, 0.6)
        pane.label.set_color(DIM)
    ax.tick_params(colors=DIM, labelsize=8)
    ax.set_xlabel("East (m)"); ax.set_ylabel("North (m)"); ax.set_zlabel("Up (m)")
    ax.set_xlim(ctr[0] - span, ctr[0] + span)
    ax.set_ylim(ctr[1] - span, ctr[1] + span)
    zl = (-2.0, 4.0)
    ax.set_zlim(*zl)
    ax.set_box_aspect((1, 1, 0.22), zoom=1.32)
    g = d["gen"][gsel]
    ax.plot(g[:, 0], g[:, 1], np.full(len(g), zl[0]), color=GPSC, lw=0.8, alpha=0.25)
    ax.plot(aen[:, 0], aen[:, 1], np.full(len(aen), zl[0]), color=ACC, lw=0.8, alpha=0.25)
    art = dict(fig=fig, ax=ax, zl=zl, span=span)
    art["gtrail"], = ax.plot([], [], [], color=GPSC, lw=2.0, label="GPS (Pixhawk)")
    art["vtrail"], = ax.plot([], [], [], color=ACC, lw=2.4, label="VIO (camera + IMU + lidar)")
    art["link"], = ax.plot([], [], [], color=ERRC, lw=1.2, ls="--", alpha=0.9)
    ax.scatter(aen[0, 0], aen[0, 1], d["z"][0], color="#3fb950", s=60, depthshade=False)
    art["vhead"] = ax.scatter([aen[0, 0]], [aen[0, 1]], [d["z"][0]], color="white", s=45, depthshade=False)
    art["ghead"] = ax.scatter([g[0, 0]], [g[0, 1]], [0], color=GPSC, s=45, depthshade=False)
    art["fwd"], = ax.plot([], [], [], color="#ff5555", lw=3)
    leg = ax.legend(loc="upper left", bbox_to_anchor=(0.06, 0.93), fontsize=11, facecolor=BG,
                    edgecolor=DIM, labelcolor=FG)
    leg.get_frame().set_alpha(0.8)

    fig.text(0.015, 0.945, a.title, color=FG, fontsize=30, weight="bold")
    fig.text(0.017, 0.918, a.subtitle, color=DIM, fontsize=11)
    fig.text(0.015, 0.02, "red arrow: drone forward (Pixhawk arrow)   |   dashed red: VIO-to-GPS gap   |   "
             "VIO placed on the map by one rotation + shift for the whole run, no scaling   |   GPS itself is ±1-2 m",
             color=DIM, fontsize=9.5)

    cam = fig.add_axes([0.655, 0.47, 0.33, 0.49])
    cam.set_axis_off()
    art["cim"] = cam.imshow(np.asarray(Image.open(d["ip"][0])), cmap="gray", vmin=0, vmax=255)
    cam.set_title("onboard view (looking down)", color=DIM, fontsize=11, loc="left")

    er = fig.add_axes([0.685, 0.08, 0.29, 0.26], facecolor=BG)
    for s in er.spines.values():
        s.set_color(DIM)
    er.tick_params(colors=DIM, labelsize=8)
    er.set_xlabel("time (s)", color=DIM, fontsize=9)
    er.set_ylabel("m", color=DIM, fontsize=9)
    hk = (d["gt"] >= t[0]) & (d["gt"] <= t[-1])
    er.fill_between(d["gt"][hk] - t[0], 0, d["ghacc"][hk], color=GPSC, alpha=0.15, lw=0,
                    label="GPS accuracy (reported)")
    er.plot(t - t[0], d["err"], color=ERRC, lw=0.6, alpha=0.25)
    art["erl"], = er.plot([], [], color=ERRC, lw=1.4, label="VIO vs GPS gap")
    art["erc"] = er.axvline(0, color=FG, lw=0.6)
    er.set_xlim(0, t[-1] - t[0])
    er.set_ylim(0, max(np.nanpercentile(d["err"], 99) * 1.15, 3))
    er.legend(loc="upper left", fontsize=8, facecolor=BG, edgecolor=DIM, labelcolor=FG)
    art["stats"] = fig.text(0.685, 0.37, "", color=FG, fontsize=12, family="monospace", va="bottom")
    return art


def draw(art, d, a, k):
    t, aen, z = d["t"], d["aen"], d["z"]
    ts = t[0] + k * a.speed / a.fps
    i = max(min(bisect.bisect_right(t, ts) - 1, len(t) - 1), 0)
    p = np.array([aen[i, 0], aen[i, 1], z[i]])
    m = slice(0, i + 1)
    art["vtrail"].set_data_3d(aen[m, 0], aen[m, 1], z[m])
    gk = (d["gt"] >= t[0]) & (d["gt"] <= ts)
    g = d["gen"][gk]
    if len(g):
        art["gtrail"].set_data_3d(g[:, 0], g[:, 1], np.zeros(len(g)))
        gp = np.array([np.interp(ts, d["gt"], d["gen"][:, 0]), np.interp(ts, d["gt"], d["gen"][:, 1]), 0.0])
        art["ghead"]._offsets3d = ([gp[0]], [gp[1]], [gp[2]])
        art["link"].set_data_3d([p[0], gp[0]], [p[1], gp[1]], [p[2], gp[2]])
    art["vhead"]._offsets3d = ([p[0]], [p[1]], [p[2]])
    # drone forward axis: VIO body -> local, then the epoch's map rotation
    f_local = rotm(d["q"][i]) @ (MOUNT.T @ np.array([1.0, 0, 0]))
    c, s = np.cos(d["yaw"][i]), np.sin(d["yaw"][i])
    f = np.array([c * f_local[0] - s * f_local[1], s * f_local[0] + c * f_local[1], f_local[2]])
    f = f / max(np.linalg.norm(f), 1e-9) * art["span"] * 0.07
    art["fwd"].set_data_3d([p[0], p[0] + f[0]], [p[1], p[1] + f[1]], [p[2], p[2] + f[2]])
    art["ax"].view_init(elev=32, azim=a.azim0 + 35 * k / max(a.nframes, 1))
    art["cim"].set_data(np.asarray(Image.open(d["ip"][near(d["it"], ts)])))
    art["erl"].set_data(t[m] - t[0], d["err"][m])
    art["erc"].set_xdata([ts - t[0]])
    gi = near(d["gt"], ts)
    st = d["tstate"][near(d["tt"], ts)]
    rng = ""
    if d["rt"] is not None and len(d["rt"]):
        r = d["rr"][near(d["rt"], ts)]
        rng = f"{r:4.2f} m" if np.isfinite(r) else "  -- "
    spd = np.linalg.norm(d["vel"][i])
    art["stats"].set_text(
        f"t {ts - t[0]:6.1f} s  ({a.speed:g}x)   status {st}\n"
        f"walked  GPS {d['gdist'][i]:6.1f} m   VIO {d['vdist'][i]:6.1f} m\n"
        f"VIO-GPS gap  {d['err'][i]:5.1f} m    speed {spd:4.2f} m/s\n"
        f"GPS  {int(d['gsats'][gi]):2d} sats  ±{d['ghacc'][gi]:3.1f} m    lidar {rng}")
    art["fig"].canvas.draw()


def render_chunk(job):
    idx, frames, path = job
    art = setup(D, A)
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba",
                           "-s", f"{W}x{H}", "-r", str(A.fps), "-i", "-", "-c:v", "libx264",
                           "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", path],
                          stdin=subprocess.PIPE)
    for k in frames:
        draw(art, D, A, k)
        ff.stdin.write(art["fig"].canvas.buffer_rgba().tobytes())
        if idx == 0 and k % 50 == 0:
            print(f"chunk0 frame {k}/{frames[-1]}", flush=True)
    ff.stdin.close(); ff.wait()
    plt.close(art["fig"])
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("walk"); ap.add_argument("mp4")
    ap.add_argument("--vio", help="VIO output folder (default: live run)")
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--azim0", type=float, default=-70)
    ap.add_argument("--still", type=float, default=None, help="write one PNG at T s instead of a video")
    ap.add_argument("--title", default="GRIMLOCK  vs  GPS")
    ap.add_argument("--subtitle", default=None)
    a = ap.parse_args()
    d = load(a)
    dur = d["t"][-1] - d["t"][0]
    a.nframes = int(dur * a.fps / a.speed)
    if a.subtitle is None:
        a.subtitle = (f"Outdoor hand-held walk {Path(a.walk).name} · VIO {d['vio_label']} · "
                      f"VIO-GPS gap median {np.nanmedian(d['err']):.1f} m, RMS {np.sqrt(np.nanmean(d['err']**2)):.1f} m")
    print(f"{len(d['t'])} poses, epochs {d['epochs']}, {dur:.1f} s data -> {a.nframes} frames "
          f"({a.nframes / a.fps:.1f} s video)")
    if a.still is not None:
        init_worker(d, a)
        art = setup(d, a)
        draw(art, d, a, int(a.still * a.fps / a.speed))
        art["fig"].savefig(a.mp4, dpi=DPI, facecolor=BG)
        print("wrote", a.mp4)
        return
    tmp = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(a.mp4)))
    ks = np.array_split(np.arange(a.nframes), a.workers)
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
