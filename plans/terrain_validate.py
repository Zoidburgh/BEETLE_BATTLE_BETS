"""Offline check for TERRAIN arenas (plans/terrain_arenas_plan.md).

    python plans/terrain_validate.py [arena ...]     (default: every terrain arena)

Builds each arena exactly like the game (shape builder + terrain voxels + the
smooth floor mesh) and prints one line per arena:
  slope   steepest rise between neighboring floor cells (rule: <= 2.5)
  height  min / max ground
  spawns  ground height + steepness under every spawn / respawn point
  quads   floor quads -> draw tier (SMALL 1700 / MED 4800 / BIG 8000)
  drawn   drawn surface vs physics ground (interior, 99th pct / max)
"""
import importlib.util
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
os.chdir(ROOT)
sys.path.insert(0, ROOT)
_want = sys.argv[1:]
sys.argv = ['x', '32']
spec = importlib.util.spec_from_file_location('am', os.path.join(HERE, 'arena_measure.py'))
am = importlib.util.module_from_spec(spec)
spec.loader.exec_module(am)
sim = am.simulation
import renderer as R  # noqa: E402

MAX_SLOPE = 2.5


ext_g = None   # unmasked ground of the arena being checked


def tsamp(tg, x, z):
    """physics ground (beetle_physics.terrain_sample rule) at world (x, z)"""
    fx, fz = x + 63.5, z + 63.5
    i0 = max(0, min(126, int(math.floor(fx))))
    k0 = max(0, min(126, int(math.floor(fz))))
    tx, tz = max(0.0, min(1.0, fx - i0)), max(0.0, min(1.0, fz - k0))
    h = [tg[i0, k0], tg[i0 + 1, k0], tg[i0, k0 + 1], tg[i0 + 1, k0 + 1]]
    w = [(1 - tx) * (1 - tz), tx * (1 - tz), (1 - tx) * tz, tx * tz]
    ok = [v > -500 for v in h]
    if not any(ok):
        return None
    # missing cells: the ground continued past the edge (same rule as the game)
    hx = [ext_g[i0, k0], ext_g[i0 + 1, k0], ext_g[i0, k0 + 1], ext_g[i0 + 1, k0 + 1]]
    h = [a if o else e for a, o, e in zip(h, ok, hx)]
    return sum(a * b for a, b in zip(h, w))


def check(name):
    global ext_g
    sim.init_shape_arena(name)
    tg = sim.terrain_height_grid(name)
    ext_g = sim.terrain_height_grid(name, extended=True)
    on = tg > -500
    # steepest rise between floor neighbors (straight + diagonal per unit length)
    worst = 0.0
    for di, dk, L in ((1, 0, 1.0), (0, 1, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2))):
        a = tg[2:126, 2:126]
        b = tg[2 + di:126 + di, 2 + dk:126 + dk]
        m = (a > -500) & (b > -500)
        if m.any():
            worst = max(worst, float(np.abs(a - b)[m].max() / L))
    hmin, hmax = float(tg[on].min()), float(tg[on].max())
    # spawns
    a = sim.ARENAS[name]
    sp = []
    for lab in ('spawn', 'respawn'):
        for (x, z) in a.get(lab, ()):
            g = tsamp(tg, x, z)
            gr = max(abs(tsamp(tg, x + 1.5, z) - tsamp(tg, x - 1.5, z)) / 3.0,
                     abs(tsamp(tg, x, z + 1.5) - tsamp(tg, x, z - 1.5)) / 3.0)
            i, k = int(round(x + 63.5)), int(round(z + 63.5))
            solid = bool(on[i - 2:i + 3, k - 2:k + 3].all())
            sp.append(f"{lab[0]}({x:+.0f},{z:+.0f}) h{g:+.1f} s{gr:.2f}{'' if solid else ' NO-FLOOR'}")
    # mesh
    R.load_sdf_params(); R.set_arena_snap(14); R.set_terrain_mode(True); R.set_terrain_smooth(True)
    R.terrain_col_top.from_numpy(np.where(on, 33 + np.rint(tg), -1).astype(np.int32))
    R.terrain_h.from_numpy(np.where(on, tg, -1000.0).astype(np.float32))
    R.terrain_h_ext.from_numpy(ext_g)

    def build():
        R.num_floor_quads[None] = 0
        R.extract_voxels(sim.voxel_type, 128, 1, 0)
        R.merge_terrain_smooth(sim.voxel_type, 128)
        R.merge_terrain_rects(sim.voxel_type, 128)
        R.emit_terrain_rim(sim.voxel_type, 128)
        n_surface = R.num_floor_quads[None]          # the floor itself (accuracy is measured on these)
        R.emit_terrain_underlay(sim.voxel_type, 128)  # + backing layer (deliberately below the ground)
        return R.num_floor_quads[None], n_surface
    build()
    t0 = time.perf_counter()
    n, n_surf = build()
    dt = (time.perf_counter() - t0) * 1000.0
    # drawn vs physics on interior cells (sample cell centers + quarter points)
    V = R.floor_vertices.to_numpy()[:min(n_surf, R.MAX_FLOOR_QUADS) * 4].reshape(-1, 4, 3)
    errs = []
    for q in range(len(V)):
        p = V[q]
        if np.allclose(p[0, [0, 2]], p[3, [0, 2]], atol=1e-4):
            continue        # skirt
        for P in (p[0], (p[0] + p[2]) * 0.5):
            x, z = float(P[0]), float(P[2])
            i, k = int(round(x + 64)), int(round(z + 64))
            if 1 <= i < 127 and 1 <= k < 127 and on[i - 1:i + 2, k - 1:k + 2].all():
                g = tsamp(tg, x + 0.5, z + 0.5)
                if g is not None:
                    errs.append(abs(float(P[1]) - 33.0 - R.VOXEL_RADIUS - g))
    errs = np.array(errs) if errs else np.zeros(1)
    flag = [] if worst <= MAX_SLOPE + 1e-3 else ['SLOPE>2.5']
    if n > R.MAX_FLOOR_QUADS:
        flag.append('QUAD OVERFLOW')
    print(f"{name:11s} r{a.get('r', 0):4.0f} | slope max {worst:4.2f} | height {hmin:+5.1f}..{hmax:+5.1f} | "
          f"quads {n:5d} (+{n - n_surf} backing) -> {R.pick_floor_tier(n):5s} ({dt:.1f}ms) | drawn p99 {np.percentile(errs, 99):.3f} "
          f"max {errs.max():.3f} | {'OK' if not flag else ' '.join(flag)}")
    print(f"{'':11s} spawns: " + '  '.join(sp))


names = _want or [n for n in sim.SHAPE_ARENAS if 'terrain' in sim.ARENAS[n]]
for nm in names:
    check(nm)
