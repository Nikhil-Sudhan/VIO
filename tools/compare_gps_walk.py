#!/usr/bin/env python3
"""Compare a gps_walk.sh recording's VIO track against the FC's GPS (horizontal only).

Time base: GPS_RAW_INT is stamped with the Pi receive time (CLOCK_BOOTTIME, fc/messages.jsonl);
VIO poses are camera-clock seconds after vio/run.txt origin_ns (same clock on the Pi 5).
GPS receive latency (~0.1-0.2 s) is ignored; at walking speed that is <0.3 m.

Each VIO reset epoch is its own local frame (gravity-aligned, arbitrary yaw), so each epoch is
aligned to GPS on its own. No scale is applied to VIO in any metric; the best-fit scale is
only reported. Two alignments:
  full fit   yaw + translation fitted on the whole epoch (absolute trajectory error, best case)
  start fit  yaw + translation fitted on the first --start-fit-m metres only, then held fixed:
             the error growth after that is the drift a flight would actually see.
GPS noise (h_acc, typically 1-2 m) is part of every number.

Usage: tools/compare_gps_walk.py data/gps-walk/<walk> [--vio REPLAY_OUT --out DIR]   (source tools/env.sh first)
Writes <walk>/gps_compare.json and <walk>/gps_compare.png.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R_EARTH = 6378137.0


def load_gps(walk):
    rows = []
    with open(walk / 'fc' / 'messages.jsonl') as f:
        for line in f:
            if '"GPS_RAW_INT"' not in line:
                continue
            d = json.loads(line)
            m = d['m']
            if m['fix_type'] >= 3:
                rows.append((d['pi_boot_ns'], m['lat'] / 1e7, m['lon'] / 1e7, m['h_acc'] / 1000.0,
                             m['satellites_visible'], m['fix_type']))
    g = np.array(rows, dtype=float)
    if len(g) < 10:
        raise SystemExit('fewer than 10 GPS fixes with fix_type >= 3')
    lat0, lon0 = g[0, 1], g[0, 2]
    east = np.radians(g[:, 2] - lon0) * R_EARTH * math.cos(math.radians(lat0))
    north = np.radians(g[:, 1] - lat0) * R_EARTH
    return {'t_ns': g[:, 0], 'en': np.c_[east, north], 'hacc': g[:, 3], 'sats': g[:, 4], 'fix': g[:, 5],
            'origin_latlon': (lat0, lon0)}


def load_vio(vio_dir):
    vio_dir = Path(vio_dir)
    run = dict(l.split('=', 1) for l in (vio_dir / 'run.txt').read_text().splitlines() if '=' in l)
    origin = int(run['origin_ns'])
    with open(vio_dir / 'valid-poses.csv') as f:
        rows = list(csv.DictReader(f))
    epochs = {}
    for r in rows:
        epochs.setdefault(int(r['reset_epoch']), []).append(
            (origin + float(r['t_rel_s']) * 1e9, float(r['px']), float(r['py']), float(r['pz'])))
    with open(vio_dir / 'tracking.csv') as f:
        trk = list(csv.DictReader(f))
    return origin, {k: np.array(v) for k, v in sorted(epochs.items())}, trk


def path_len(xy, t_ns, step_s=5.0):
    """Path length sampled every step_s seconds (suppresses GPS jitter; same sampling for VIO)."""
    keep, last = [0], t_ns[0]
    for i in range(1, len(t_ns)):
        if t_ns[i] - last >= step_s * 1e9:
            keep.append(i)
            last = t_ns[i]
    if keep[-1] != len(t_ns) - 1:
        keep.append(len(t_ns) - 1)
    p = xy[keep]
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


def fit_se2(src, dst, with_scale=False):
    a, b = src.mean(0), dst.mean(0)
    A, B = src - a, dst - b
    u, s, vt = np.linalg.svd(A.T @ B)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    D = np.diag([1.0, d])
    R = vt.T @ D @ u.T
    c = float((s * np.diag(D)).sum() / (A ** 2).sum()) if with_scale else 1.0
    return R, b - c * R @ a, c


def stats(e):
    return {'rms_m': float(np.sqrt(np.mean(e ** 2))), 'median_m': float(np.median(e)),
            'p95_m': float(np.percentile(e, 95)), 'max_m': float(e.max()), 'final_m': float(e[-1])}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('walk', type=Path)
    p.add_argument('--rate', type=float, default=2.0, help='VIO samples per second used (default 2)')
    p.add_argument('--start-fit-m', type=float, default=30.0, help='GPS path length used by the start fit')
    p.add_argument('--vio', type=Path, help='VIO output folder to score (default: the live run, WALK/recorder/*/vio), e.g. a vio_replay output')
    p.add_argument('--out', type=Path, help='Write gps_compare.json/png here instead of WALK')
    p.add_argument('--heading-window-m', type=float, default=40.0, help='GPS path per heading-offset window')
    a = p.parse_args()
    walk = a.walk.resolve()
    vio_dir = a.vio.resolve() if a.vio else next(walk.glob('recorder/*/')) / 'vio'
    out_dir = a.out.resolve() if a.out else walk
    out_dir.mkdir(parents=True, exist_ok=True)
    gps = load_gps(walk)
    origin, epochs, trk = load_vio(vio_dir)
    gt = gps['t_ns']

    out = {'walk': str(walk), 'vio': str(vio_dir), 'gps': {
        'fixes': int(len(gt)), 'duration_s': float((gt[-1] - gt[0]) / 1e9),
        'sats_min': int(gps['sats'].min()), 'sats_max': int(gps['sats'].max()),
        'hacc_median_m': float(np.median(gps['hacc'])), 'hacc_p95_m': float(np.percentile(gps['hacc'], 95)),
        'path_m_5s': path_len(gps['en'], gt), 'origin_latlon_hidden_in_png': True},
        'vio_first_valid_s_after_origin': None, 'epochs': {}}

    # reasons VIO was not valid (tracking.csv state changes)
    changes, prev = [], None
    for r in trk:
        key = (r['state'], r['pose_valid'], r['reason'])
        if key != prev:
            changes.append({'t_rel_s': round(float(r['t_rel_s']), 2), 'epoch': int(r['reset_epoch']),
                            'state': r['state'], 'pose_valid': r['pose_valid'] == '1', 'reason': r['reason']})
            prev = key
    out['tracking_changes'] = changes[:60]

    curves = {}
    for ep, v in epochs.items():
        # subsample VIO to --rate, keep only times inside the GPS span
        t = v[:, 0]
        sel, last = [], -1e30
        for i in range(len(t)):
            if t[i] - last >= 1e9 / a.rate:
                sel.append(i)
                last = t[i]
        v = v[sel]
        v = v[(v[:, 0] >= gt[0]) & (v[:, 0] <= gt[-1])]
        if len(v) < 20:
            out['epochs'][ep] = {'skipped': 'fewer than 20 samples inside the GPS span'}
            continue
        t = v[:, 0]
        g_en = np.c_[np.interp(t, gt, gps['en'][:, 0]), np.interp(t, gt, gps['en'][:, 1])]
        g_hacc = np.interp(t, gt, gps['hacc'])
        vio = v[:, 1:3]

        R, tr, _ = fit_se2(vio, g_en)
        full = vio @ R.T + tr
        e_full = np.linalg.norm(full - g_en, axis=1)
        _, _, scale = fit_se2(vio, g_en, with_scale=True)

        gcum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(g_en, axis=0), axis=1))]
        n0 = max(int(np.searchsorted(gcum, a.start_fit_m)), 10)
        Rs, ts, _ = fit_se2(vio[:n0], g_en[:n0])
        start = vio @ Rs.T + ts
        e_start = np.linalg.norm(start - g_en, axis=1)

        # heading offset VIO->GPS in sliding windows of ~win_m GPS path (only windows spanning >= 15 m)
        yaw_full = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        head_t, head_d = [], []
        for i in range(0, len(t), max(1, int(a.rate * 5))):
            j = int(np.searchsorted(gcum, gcum[i] + a.heading_window_m))
            if j >= len(t):
                break
            if np.ptp(g_en[i:j + 1], axis=0).max() < 15:
                continue
            Rw, _, _ = fit_se2(vio[i:j + 1], g_en[i:j + 1])
            d = (math.degrees(math.atan2(Rw[1, 0], Rw[0, 0])) - yaw_full + 180) % 360 - 180
            head_t.append(float((t[(i + j) // 2] - origin) / 1e9))
            head_d.append(d)
        hs = [(x, y) for x, y in zip(head_t, head_d) if x >= head_t[0] + 60] if head_t else []
        head_slope = float(np.polyfit([x for x, _ in hs], np.unwrap(np.radians([y for _, y in hs])), 1)[0]) if len(hs) >= 5 else None
        g_len, v_len = path_len(g_en, t), path_len(vio, t)
        out['epochs'][ep] = {
            't_from_s': float((t[0] - origin) / 1e9), 't_to_s': float((t[-1] - origin) / 1e9),
            'samples': int(len(t)), 'gps_path_m_5s': g_len, 'vio_path_m_5s': v_len,
            'path_ratio_vio_over_gps': v_len / g_len if g_len > 0 else None,
            'best_fit_scale_not_applied': scale,
            'gps_hacc_median_m': float(np.median(g_hacc)),
            'full_fit': {**stats(e_full), 'yaw_deg': float(math.degrees(math.atan2(R[1, 0], R[0, 0])))},
            'start_fit': {**stats(e_start), 'fit_on_first_m': float(gcum[n0 - 1]),
                          'final_error_pct_of_gps_path': 100 * float(e_start[-1]) / g_len if g_len > 0 else None},
            'heading_drift_deg_per_min_vs_gps': math.degrees(head_slope) * 60 if head_slope is not None else None,
            'heading_offset_deg_vs_full_fit': {'window_m': a.heading_window_m,
                'min': min(head_d) if head_d else None, 'max': max(head_d) if head_d else None,
                'spread': (max(head_d) - min(head_d)) if head_d else None,
                'series': [[round(x, 1), round(y, 1)] for x, y in zip(head_t, head_d)]},
            'vio_z_range_m': [float(v[:, 3].min()), float(v[:, 3].max())]}
        out['epochs'][ep]['start_fit']['error_at_m'] = {str(D): float(e_start[np.searchsorted(gcum, D)]) for D in (25, 50, 100, 200, 300) if D < gcum[-1]}
        curves[ep] = dict(t=(t - origin) / 1e9, g=g_en, full=full, start=start, e_full=e_full,
                          e_start=e_start, hacc=g_hacc, n0=n0, head_t=head_t, head_d=head_d)

    (out_dir / 'gps_compare.json').write_text(json.dumps(out, indent=1))

    # ---- plot ----
    fig = plt.figure(figsize=(16, 13))
    gs = fig.add_gridspec(3, 2, height_ratios=[2.2, 1.2, 0.9])
    ax = fig.add_subplot(gs[0, :])
    ax.plot(gps['en'][:, 0], gps['en'][:, 1], color='0.75', lw=1, label='GPS (whole walk)')
    colors = {0: ('#1f5fbf', '#7fa6e0'), 1: ('#c2410c', '#f0a070'), 2: ('#15803d', '#86c99a')}
    for ep, c in curves.items():
        col = colors.get(ep, ('k', '0.5'))
        ax.plot(c['g'][:, 0], c['g'][:, 1], color='0.35', lw=1.3, label=f'GPS during VIO epoch {ep}' if ep == min(curves) else None)
        ax.plot(c['full'][:, 0], c['full'][:, 1], color=col[0], lw=1.6, label=f'VIO epoch {ep} (full fit)')
        ax.plot(c['start'][:, 0], c['start'][:, 1], color=col[1], lw=1.2, ls='--',
                label=f'VIO epoch {ep} (start fit, first {out["epochs"][ep]["start_fit"]["fit_on_first_m"]:.0f} m)')
        ax.plot(*c['g'][0], 'o', color=col[0], ms=7)
        ax.plot(*c['g'][-1], 's', color=col[0], ms=7)
    ax.plot(*gps['en'][0], 'k^', ms=8, label='walk start')
    ax.set_aspect('equal')
    ax.set_xlabel('east [m]')
    ax.set_ylabel('north [m]')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc='best')
    ax.set_title('Top view: VIO aligned to GPS (o = epoch start, ■ = end)')

    ax2 = fig.add_subplot(gs[1, 0])
    for ep, c in curves.items():
        col = colors.get(ep, ('k', '0.5'))
        ax2.plot(c['t'], c['e_full'], color=col[0], lw=1.3, label=f'epoch {ep} full fit')
        ax2.plot(c['t'], c['e_start'], color=col[1], lw=1.2, ls='--', label=f'epoch {ep} start fit')
        ax2.fill_between(c['t'], 0, c['hacc'], color='0.85', lw=0, label='GPS h_acc' if ep == min(curves) else None)
    ax2.set_ylabel('horizontal error vs GPS [m]')
    ax2.set_xlabel('time since VIO origin [s]')
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=8)
    ax2.set_title('Horizontal error over time (grey = GPS reported accuracy)')

    ax4 = fig.add_subplot(gs[1, 1])
    for ep, c in curves.items():
        ax4.plot(c['head_t'], c['head_d'], 'o-', ms=3, color=colors.get(ep, ('k',))[0], label=f'epoch {ep}')
    ax4.axhline(0, color='0.5', lw=0.8)
    ax4.set_xlabel('time since VIO origin [s]')
    ax4.set_ylabel('VIO heading offset vs GPS [deg]')
    ax4.set_title(f'Heading drift ({a.heading_window_m:.0f} m windows, relative to full fit)')
    ax4.grid(alpha=0.3)
    ax4.legend(fontsize=8)

    ax3 = fig.add_subplot(gs[2, :])
    ax3.axis('off')
    lines = [f"GPS: {out['gps']['fixes']} fixes, {out['gps']['sats_min']}-{out['gps']['sats_max']} sats, "
             f"h_acc median {out['gps']['hacc_median_m']:.1f} m (p95 {out['gps']['hacc_p95_m']:.1f} m)", '']
    for ep, e in out['epochs'].items():
        if 'skipped' in e:
            lines.append(f'Epoch {ep}: skipped ({e["skipped"]})')
            continue
        lines += [f"Epoch {ep}: {e['t_from_s']:.0f}-{e['t_to_s']:.0f} s, GPS path {e['gps_path_m_5s']:.0f} m, "
                  f"VIO path {e['vio_path_m_5s']:.0f} m (ratio {e['path_ratio_vio_over_gps']:.2f}, best-fit scale {e['best_fit_scale_not_applied']:.2f})",
                  f"   full fit:  RMS {e['full_fit']['rms_m']:.1f} m, median {e['full_fit']['median_m']:.1f}, max {e['full_fit']['max_m']:.1f}, end {e['full_fit']['final_m']:.1f} m",
                  f"   start fit: RMS {e['start_fit']['rms_m']:.1f} m, max {e['start_fit']['max_m']:.1f}, end {e['start_fit']['final_m']:.1f} m "
                  f"= {e['start_fit']['final_error_pct_of_gps_path']:.1f}% of path",
                  (f"   heading offset across {e['heading_offset_deg_vs_full_fit']['window_m']:.0f} m windows: "
                   f"{e['heading_offset_deg_vs_full_fit']['min']:+.0f} .. {e['heading_offset_deg_vs_full_fit']['max']:+.0f} deg"
                   if e['heading_offset_deg_vs_full_fit']['min'] is not None else '   heading offset: too little straight path'), '']
    lines.append('No scale applied to VIO. GPS noise is included in every error.')
    ax3.text(0.01, 1, '\n'.join(lines), va='top', family='monospace', fontsize=8.5)
    fig.suptitle(f'VIO vs GPS - {walk.name}' + (f'  [{vio_dir.parent.name}/{vio_dir.name}]' if a.vio else ''), fontsize=13)
    fig.tight_layout()
    fig.savefig(out_dir / 'gps_compare.png', dpi=110)
    print(json.dumps({k: v for k, v in out.items() if k != 'tracking_changes'}, indent=1))


if __name__ == '__main__':
    main()
