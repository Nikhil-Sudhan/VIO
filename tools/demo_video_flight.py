#!/usr/bin/env python3
"""Render a flight video of a gps_walk.sh recording made on the drone, in the style of
demo_video_3d.py / demo_video_gps.py: animated 3D flight path on the left (the flight
controller's own position, which comes from VIO), onboard camera, flight-mode badge,
live height and Loiter-hold plots on the right.

usage (after `source tools/env.sh`):
  python3 tools/demo_video_flight.py WALK OUTPUT.mp4 [--t0 S --t1 S] [--speed 2] [--fps 30]
       [--workers 4] [--still T_SECONDS] [--title ...] [--subtitle ...]
WALK is data/gps-walk/<walk>. --t0/--t1 are Pi boot seconds (as in fc/messages.jsonl);
default: the first armed span, padded by --pad seconds.

What is drawn:
  path      FC LOCAL_POSITION_NED X/Y (EKF3, fed by VIO ExtNav) at lidar height; cyan in Loiter,
            amber in pilot modes (Stabilize/AltHold), red in failsafe modes
  drone     FC ATTITUDE (roll/pitch/yaw), red arm = forward
  height    TFmini lidar (DISTANCE_SENSOR) and EKF altitude (baro)
  hold      horizontal distance from where each Loiter span began (FC's own estimate:
            this shows the control loop holding, not ground-truth drift)
--still T writes one PNG at T seconds into the clip instead of a video.
"""
import argparse, bisect, csv, json, math, os, subprocess, tempfile
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

W, H, DPI = 1920, 1080, 100
BG, FG, ACC, DIM = "#0b0f14", "#e6edf3", "#36c5f0", "#5b6b7a"
PILOT, FAIL, GOOD = "#ffb000", "#ff6b6b", "#3fb950"
MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
         6: "RTL", 9: "LAND", 16: "POSHOLD", 17: "BRAKE"}
AUTO_HOLD = {"LOITER", "POSHOLD", "BRAKE", "GUIDED", "AUTO"}
FAILSAFE = {"RTL", "LAND"}


def mode_color(name):
    return ACC if name in AUTO_HOLD else FAIL if name in FAILSAFE else PILOT


def near(arr, v):
    i = bisect.bisect_left(arr, v)
    if i <= 0:
        return 0
    if i >= len(arr):
        return len(arr) - 1
    return i if arr[i] - v < v - arr[i - 1] else i - 1


def at(arr, v):
    """index of the last sample at or before v"""
    return max(min(bisect.bisect_right(arr, v) - 1, len(arr) - 1), 0)


def euler_R(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(roll), math.sin(roll), math.cos(pitch),
                                                math.sin(pitch), math.cos(yaw), math.sin(yaw)))
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])


def ned2disp(v):
    """NED -> display (X = east-ish, Y = north-ish, Up); right-handed"""
    return np.array([v[1], v[0], -v[2]])


def load(a):
    walk = Path(a.walk).resolve()
    session = next(walk.glob("recorder/*/"))
    hb, L, R, V, A, B, TX = [], [], [], [], [], [], []
    for line in open(walk / "fc/messages.jsonl"):
        r = json.loads(line)
        if r["src"] != [1, 1]:
            continue
        t, m, ty = r["pi_boot_ns"] / 1e9, r["m"], r["type"]
        if ty == "HEARTBEAT":
            hb.append((t, bool(m["base_mode"] & 128), MODES.get(m["custom_mode"], str(m["custom_mode"]))))
        elif ty == "LOCAL_POSITION_NED":
            L.append((t, m["x"], m["y"], m["z"], m["vx"], m["vy"], m["vz"]))
        elif ty == "DISTANCE_SENSOR":
            R.append((t, m["current_distance"] / 100.0))
        elif ty == "VFR_HUD":
            V.append((t, m["throttle"], m["climb"]))
        elif ty == "ATTITUDE":
            A.append((t, m["roll"], m["pitch"], m["yaw"]))
        elif ty == "SYS_STATUS":
            B.append((t, m["voltage_battery"] / 1000.0, m["current_battery"] / 100.0))
        elif ty == "STATUSTEXT" and not m["text"].startswith(("PreArm", "Arm:")):
            TX.append((t, m["text"]))
    if a.t0 is None:
        armed = [x[0] for x in hb if x[1]]
        if not armed:
            raise SystemExit("no armed span in this walk; pass --t0/--t1")
        t_arm = armed[0]
        t_dis = next((x[0] for x in hb if x[0] > t_arm and not x[1]), hb[-1][0])
        a.t0, a.t1 = t_arm - a.pad, t_dis + a.pad
    t0, t1 = a.t0, a.t1

    def arr(rows):
        return np.array([x for x in rows if t0 - 2 <= x[0] <= t1 + 2], float)
    L, R, V, A, B = arr(L), arr(R), arr(V), arr(A), arr(B)
    L = L[(L[:, 0] >= t0) & (L[:, 0] <= t1)]
    hb = [x for x in hb if x[0] <= t1]
    ht = np.array([x[0] for x in hb])
    # per-position-sample mode / armed
    pm = [hb[at(ht, t)][2] for t in L[:, 0]]
    parm = np.array([hb[at(ht, t)][1] for t in L[:, 0]])
    P = np.array([ned2disp(x[1:4]) for x in L])
    # Up = lidar height: the baro altitude sinks below ground near landing (ground effect)
    # once landed, VIO stops (lidar < 20 cm) and the EKF slides: freeze the drawn position at touchdown
    up_t = L[parm & (P[:, 2] >= 0.25), 0]
    if len(up_t):
        cut = np.searchsorted(L[:, 0], up_t[-1] + 0.5)
        if cut < len(P):
            P[cut:, :2] = P[cut - 1, :2]
    baro = P[:, 2].copy()
    P[:, 2] = np.interp(L[:, 0], R[:, 0], R[:, 1])
    # Loiter hold distance: from where each hold-mode span began
    hold = np.full(len(L), np.nan)
    start = None
    for k, md in enumerate(pm):
        if md in AUTO_HOLD and parm[k]:
            if start is None or pm[k - 1] != md:
                start = P[k, :2]
            hold[k] = np.linalg.norm(P[k, :2] - start)
        else:
            start = None
    # mode spans for plot shading (armed only)
    spans, cur = [], None
    for t, armd, md in hb:
        key = md if armd else None
        if cur is None or key != cur[2]:
            if cur is not None:
                spans.append((cur[0], t, cur[2]))
            cur = [t, None, key]
    if cur is not None:
        spans.append((cur[0], t1, cur[2]))
    spans = [(max(s, t0), min(e, t1), k) for s, e, k in spans if k and e > t0 and s < t1]

    imgs = []
    with open(session / "frames.csv") as f:
        for r in csv.DictReader(f):
            p = session / r["filename"]
            if p.exists():
                imgs.append((int(r["sensor_timestamp_ns"]) / 1e9, str(p)))
    imgs = [x for x in imgs if t0 - 1 <= x[0] <= t1 + 1]
    # flight summary for the subtitle / end card
    air = sum(e - s for s, e, k in spans)
    loit = sum(e - s for s, e, k in spans if k in AUTO_HOLD)
    st = {"air_s": air, "hold_s": loit,
          "hold_max": float(np.nanmax(hold)) if np.isfinite(hold).any() else float("nan"),
          "max_h": float(np.nanmax(R[:, 1])) if len(R) else float("nan")}
    return dict(t0=t0, t1=t1, L=L, P=P, baro=baro, pm=pm, parm=parm, hold=hold, R=R, V=V, A=A, B=B,
                hb=hb, ht=ht, TX=TX, spans=spans, it=np.array([x[0] for x in imgs]),
                ip=[x[1] for x in imgs], stats=st, walk=walk.name)


D = None
A_ = None


def init_worker(data, args):
    global D, A_
    D, A_ = data, args


def style(ax):
    ax.set_facecolor(BG)
    for s in ax.spines.values():
        s.set_color(DIM)
    ax.tick_params(colors=DIM, labelsize=8)


def setup(d, a):
    P, t0, t1 = d["P"], d["t0"], d["t1"]
    fig = plt.figure(figsize=(W / DPI, H / DPI), dpi=DPI, facecolor=BG)
    ax = fig.add_axes([-0.03, 0.07, 0.67, 0.86], projection="3d", facecolor=BG)
    for pane in (ax.xaxis, ax.yaxis, ax.zaxis):
        pane.set_pane_color((0.07, 0.09, 0.12, 1.0))
        pane._axinfo["grid"]["color"] = (0.25, 0.3, 0.36, 0.6)
        pane.label.set_color(DIM)
    ax.tick_params(colors=DIM, labelsize=8)
    ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("height (m)")
    lo, hi = P[:, :2].min(0), P[:, :2].max(0)
    ctr = (lo + hi) / 2
    span = max((hi - lo).max() * 0.6, 1.5)
    ax.set_xlim(ctr[0] - span, ctr[0] + span)
    ax.set_ylim(ctr[1] - span, ctr[1] + span)
    ground = min(0.0, float(np.nanmin(P[:, 2])))
    ztop = max(float(np.nanmax(P[:, 2])) + 0.8, 3.0)
    ax.set_zlim(ground, ztop)
    ax.set_box_aspect((1, 1, max((ztop - ground) / (2 * span), 0.45)), zoom=1.2)
    ax.plot(P[:, 0], P[:, 1], np.full(len(P), ground), color=DIM, lw=0.7, alpha=0.35)
    ax.plot(P[:, 0], P[:, 1], P[:, 2], color="#8aa0b4", lw=0.8, alpha=0.3)
    ax.scatter(P[0, 0], P[0, 1], P[0, 2], color=GOOD, s=60, depthshade=False)
    art = dict(fig=fig, ax=ax, ground=ground, span=span)
    art["trails"] = []  # filled per frame (segments by mode colour)
    art["shadow"], = ax.plot([], [], [], color=ACC, lw=1.0, alpha=0.35)
    art["drop"], = ax.plot([], [], [], color=PILOT, lw=1.0, ls="--", alpha=0.8)
    art["arms"] = [ax.plot([], [], [], color=c, lw=c2)[0]
                   for c, c2 in ((FAIL, 3.0), (FAIL, 3.0), ("#c9d1d9", 2.2), ("#c9d1d9", 2.2))]
    art["head"] = ax.scatter([P[0, 0]], [P[0, 1]], [P[0, 2]], color="white", s=30, depthshade=False)
    from matplotlib.lines import Line2D
    ax.legend(handles=[Line2D([], [], color=ACC, lw=2.4, label="LOITER: holding by VIO"),
                       Line2D([], [], color=PILOT, lw=2.4, label="pilot flying (Stabilize)"),
                       Line2D([], [], color=FAIL, lw=2.4, label="failsafe (RTL / Land)")],
              loc="upper left", bbox_to_anchor=(0.06, 0.93), fontsize=11, facecolor=BG,
              edgecolor=DIM, labelcolor=FG).get_frame().set_alpha(0.8)

    fig.text(0.015, 0.945, a.title, color=FG, fontsize=30, weight="bold")
    fig.text(0.017, 0.918, a.subtitle, color=DIM, fontsize=11)
    fig.text(0.015, 0.015, "path: flight controller's own position (EKF3 fed only by VIO, no GPS)   |   "
             "red arms: drone front   |   height: lidar   |   hold distance is the FC's own "
             "estimate, not an outside measurement", color=DIM, fontsize=9.5)

    cam = fig.add_axes([0.655, 0.50, 0.33, 0.46])
    cam.set_axis_off()
    art["cim"] = cam.imshow(np.asarray(Image.open(d["ip"][0])), cmap="gray", vmin=0, vmax=255)
    cam.set_title("onboard view (looking down)", color=DIM, fontsize=11, loc="left")

    art["badge"] = fig.text(0.655, 0.455, "", color=BG, fontsize=20, weight="bold", family="monospace",
                            bbox=dict(boxstyle="round,pad=0.35", fc=PILOT, ec="none"))
    art["msg"] = fig.text(0.86, 0.462, "", color=FAIL, fontsize=11, weight="bold", ha="left")
    art["stats"] = fig.text(0.655, 0.335, "", color=FG, fontsize=12, family="monospace", va="bottom")

    def shade(axp):
        for s, e, k in d["spans"]:
            axp.axvspan(s - t0, e - t0, color=mode_color(k), alpha=0.10, lw=0)

    hp = fig.add_axes([0.685, 0.19, 0.29, 0.12]); style(hp)
    shade(hp)
    R = d["R"]
    hp.plot(R[:, 0] - t0, R[:, 1], color=PILOT, lw=0.6, alpha=0.25)
    art["hl"], = hp.plot([], [], color=PILOT, lw=1.3, label="lidar height")
    art["hz"], = hp.plot([], [], color=ACC, lw=1.1, label="EKF altitude (baro)")
    art["hc"] = hp.axvline(0, color=FG, lw=0.6)
    hp.set_xlim(0, t1 - t0); hp.set_ylim(min(0, np.nanmin(d["baro"])), max(d["stats"]["max_h"] * 1.2, 2))
    hp.set_ylabel("m", color=DIM, fontsize=9); hp.set_xticklabels([])
    hp.legend(loc="upper left", fontsize=8, facecolor=BG, edgecolor=DIM, labelcolor=FG, ncol=2)

    dp = fig.add_axes([0.685, 0.05, 0.29, 0.12]); style(dp)
    shade(dp)
    tl = d["L"][:, 0] - t0
    dp.plot(tl, d["hold"], color=ACC, lw=0.6, alpha=0.25)
    art["dl"], = dp.plot([], [], color=ACC, lw=1.4, label="LOITER hold: distance from hold point")
    art["dc"] = dp.axvline(0, color=FG, lw=0.6)
    dp.set_xlim(0, t1 - t0)
    dp.set_ylim(0, max(np.nanmax(d["hold"]) * 1.5 if np.isfinite(d["hold"]).any() else 0, 0.5))
    dp.set_xlabel("time (s)", color=DIM, fontsize=9); dp.set_ylabel("m", color=DIM, fontsize=9)
    dp.legend(loc="upper left", fontsize=8, facecolor=BG, edgecolor=DIM, labelcolor=FG)
    return art


def draw(art, d, a, k):
    t0, L, P = d["t0"], d["L"], d["P"]
    ts = t0 + k * a.speed / a.fps
    i = at(L[:, 0], ts)
    p = P[i]
    ax = art["ax"]
    for ln in art["trails"]:
        ln.remove()
    art["trails"] = []
    j0 = int(np.searchsorted(L[:, 0], t0))
    s = j0
    while s <= i:  # one line per run of the same colour
        c = mode_color(d["pm"][s]) if d["parm"][s] else DIM
        e = s
        while e + 1 <= i and (mode_color(d["pm"][e + 1]) if d["parm"][e + 1] else DIM) == c:
            e += 1
        seg = P[max(s - 1, j0):e + 1]
        art["trails"].append(ax.plot(seg[:, 0], seg[:, 1], seg[:, 2], color=c, lw=2.4)[0])
        s = e + 1
    sh = P[j0:i + 1]
    art["shadow"].set_data_3d(sh[:, 0], sh[:, 1], np.full(len(sh), art["ground"]))
    art["head"]._offsets3d = ([p[0]], [p[1]], [p[2]])
    ai = near(d["A"][:, 0], ts)
    _, ro, pi_, ya = d["A"][ai]
    Rb = euler_R(ro, pi_, ya)
    arm = 0.28
    for n, ln in enumerate(art["arms"]):  # front-right, front-left, back-left, back-right
        ang = math.radians((45, -45, -135, 135)[n])
        v = ned2disp(Rb @ np.array([math.cos(ang), math.sin(ang), 0.0]))
        ln.set_data_3d([p[0], p[0] + v[0] * arm], [p[1], p[1] + v[1] * arm], [p[2], p[2] + v[2] * arm])
    ri = near(d["R"][:, 0], ts)
    rng = d["R"][ri, 1]
    art["drop"].set_data_3d([p[0], p[0]], [p[1], p[1]], [p[2], p[2] - rng])
    ax.view_init(elev=26, azim=a.azim0 + 40 * k / max(a.nframes, 1))
    if len(d["it"]):
        art["cim"].set_data(np.asarray(Image.open(d["ip"][near(d["it"], ts)])))
    hi = at(d["ht"], ts)
    _, armd, md = d["hb"][hi]
    art["badge"].set_text(f" {'ARMED' if armd else 'DISARMED'} · {md} ")
    art["badge"].get_bbox_patch().set_facecolor(mode_color(md) if armd else DIM)
    recent = [x for x in d["TX"] if ts - 4 <= x[0] <= ts and ("ail" in x[1] or "low" in x[1]
                                                               or "Crash" in x[1])]
    art["msg"].set_text(recent[-1][1] if recent else "")
    R = d["R"]
    m = (R[:, 0] >= t0) & (R[:, 0] <= ts)
    art["hl"].set_data(R[m, 0] - t0, R[m, 1])
    m2 = (L[:, 0] >= t0) & (L[:, 0] <= ts)
    art["hz"].set_data(L[m2, 0] - t0, d["baro"][m2])
    art["dl"].set_data(L[m2, 0] - t0, d["hold"][m2])
    art["hc"].set_xdata([ts - t0]); art["dc"].set_xdata([ts - t0])
    thr = d["V"][near(d["V"][:, 0], ts), 1] if len(d["V"]) else float("nan")
    bv, ba = d["B"][near(d["B"][:, 0], ts), 1:3] if len(d["B"]) else (float("nan"),) * 2
    hd = d["hold"][i]
    hs = f"{hd * 100:5.1f} cm" if np.isfinite(hd) else "   --   "
    spd = math.hypot(L[i, 4], L[i, 5])
    art["stats"].set_text(
        f"t {ts - t0:6.1f} s  ({a.speed:g}x)    roll {math.degrees(ro):5.1f}°  pitch {math.degrees(pi_):5.1f}°\n"
        f"lidar height {rng:5.2f} m    speed {spd:4.2f} m/s\n"
        f"hold distance {hs}   throttle {thr:3.0f} %\n"
        f"battery {bv:5.2f} V  {ba:5.1f} A")
    art["fig"].canvas.draw()


def render_chunk(job):
    idx, frames, path = job
    art = setup(D, A_)
    ff = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba",
                           "-s", f"{W}x{H}", "-r", str(A_.fps), "-i", "-", "-c:v", "libx264",
                           "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", path],
                          stdin=subprocess.PIPE)
    for k in frames:
        draw(art, D, A_, k)
        ff.stdin.write(art["fig"].canvas.buffer_rgba().tobytes())
        if idx == 0 and k % 50 == 0:
            print(f"chunk0 frame {k}/{frames[-1]}", flush=True)
    ff.stdin.close(); ff.wait()
    plt.close(art["fig"])
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("walk"); ap.add_argument("mp4")
    ap.add_argument("--t0", type=float); ap.add_argument("--t1", type=float)
    ap.add_argument("--pad", type=float, default=4.0)
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--azim0", type=float, default=-65)
    ap.add_argument("--still", type=float, default=None, help="write one PNG at T s instead of a video")
    ap.add_argument("--title", default="GRIMLOCK  ·  FLIGHT")
    ap.add_argument("--subtitle", default=None)
    a = ap.parse_args()
    d = load(a)
    dur = d["t1"] - d["t0"]
    a.nframes = int(dur * a.fps / a.speed)
    s = d["stats"]
    if a.subtitle is None:
        a.subtitle = (f"Real flight {d['walk']} · position from VIO only, no GPS · "
                      f"{s['air_s']:.0f} s armed, {s['hold_s']:.0f} s in LOITER, "
                      f"held within {s['hold_max'] * 100:.0f} cm, up to {s['max_h']:.1f} m")
    print(f"window {d['t0']:.1f}-{d['t1']:.1f} s ({dur:.1f} s), {len(d['ip'])} camera frames -> "
          f"{a.nframes} frames ({a.nframes / a.fps:.1f} s video)\n{a.subtitle}")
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
