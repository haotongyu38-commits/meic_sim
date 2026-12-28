#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""meic_livo 2.5D/3D planned route.path vs MuJoCo actual trajectory (RViz-style plot).
Run with system python (matplotlib available): MPLCONFIGDIR=/tmp/mplconfig python3 ..."""
import json, sys
from pathlib import Path
import numpy as np

def main():
    import argparse, matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True); ap.add_argument('--out', required=True)
    ap.add_argument('--title', default='route'); ap.add_argument('--outdir', required=True)
    a = ap.parse_args()
    d = np.load(a.data, allow_pickle=True)
    planned = d['planned']; actual = d['actual']; surf_x = d['surf_x']; surf_y = d['surf_y']; surf_z = d['surf_z']
    ps = d['path_s']; pz = d['path_z']; act_s = d['act_s']; act_z = d['act_z']; act_lat = d['act_lat']
    phases = d['phases']; note = str(d['note'])
    fig = plt.figure(figsize=(16, 11))
    ax = fig.add_subplot(2, 2, 1, projection='3d')
    X, Y, Z = surf_x, surf_y, surf_z
    ax.plot_surface(X, Y, Z, cmap='terrain', alpha=.55, linewidth=0, antialiased=False)
    ax.plot(planned[:, 0], planned[:, 1], planned[:, 2], color='#fbbf24', lw=3.5, label='planned: meic_livo route.path()')
    ax.plot(actual[:, 0], actual[:, 1], actual[:, 2], color='#2563eb', lw=2.2, label='actual: MuJoCo base (x,y,z)')
    ax.scatter(actual[0, 0], actual[0, 1], actual[0, 2], color='#22c55e', s=40); ax.scatter(actual[-1,0], actual[-1,1], actual[-1,2], color='#ef4444', s=50)
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)'); ax.set_zlabel('Z (m)'); ax.legend(fontsize=8)
    ax.set_title(f'{a.title}: 3D planned vs actual (RViz-style)'); ax.view_init(elev=28, azim=-62)
    ax.set_box_aspect((np.ptp(surf_x) + 1e-6, np.ptp(surf_y) + 1e-6, 1.2))
    # top view, color height
    a2 = fig.add_subplot(2, 2, 2)
    sc = a2.scatter(X.ravel(), Y.ravel(), c=Z.ravel(), cmap='terrain', s=2, alpha=.35)
    plt.colorbar(sc, ax=a2, label='terrain z (m)')
    a2.plot(planned[:,0], planned[:,1], color='#fbbf24', lw=3, label='planned')
    a2.plot(actual[:,0], actual[:,1], color='#2563eb', lw=2, label='actual')
    a2.set_aspect('equal'); a2.set_xlabel('X'); a2.set_ylabel('Y'); a2.legend(fontsize=8); a2.set_title('Top view (x-y)')
    # profile
    a3 = fig.add_subplot(2, 2, 3)
    a3.plot(ps, pz, color='#fbbf24', lw=3, label='planned terrain/profile')
    a3.plot(act_s, act_z, color='#2563eb', lw=2.2, label='actual base z - 0.121 (MuJoCo)')
    a3.fill_between(ps, 0, pz, color='#94a3b8', alpha=.25, label='terrain profile')
    a3.set_xlabel('route s (m)'); a3.set_ylabel('z (m)'); a3.legend(fontsize=8); a3.grid(alpha=.3); a3.set_title('Side profile: along-route height')
    # error
    a4 = fig.add_subplot(2, 2, 4)
    a4.plot(act_s, act_z - np.interp(act_s, ps, pz), color='#ef4444', lw=2, label='z - planned terrain')
    a4.plot(act_s, act_lat, color='#8b5cf6', lw=2, label='lateral y (m)')
    a4.axhline(0, color='k', lw=.5); a4.set_xlabel('route s (m)'); a4.set_ylabel('m'); a4.legend(fontsize=8); a4.grid(alpha=.3); a4.set_title('Tracking errors / jitter')
    fig.suptitle(f'{a.title} · meic_livo 2.5D route.path() vs MuJoCo actual trajectory · {note}', fontsize=12)
    fig.tight_layout(rect=(0,0,1,.96))
    out = Path(a.outdir)/a.out; out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=140); plt.close(fig)
    # stats json
    stats = {'title': a.title, 'note': note, 'n_actual': int(len(actual)), 'phases': sorted(set(str(x) for x in phases)),
             'final_xyz': actual[-1].tolist(), 'max_abs_lateral_m': float(np.max(np.abs(act_lat))),
             'max_abs_z_error_m': float(np.max(np.abs(act_z - np.interp(act_s, ps, pz)))),
             'rms_z_error_m': float(np.sqrt(np.mean((act_z - np.interp(act_s, ps, pz)) ** 2)))}
    Path(a.outdir, Path(a.out).stem + '_stats.json').write_text(json.dumps(stats, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(stats, ensure_ascii=False))

if __name__ == '__main__':
    main()
