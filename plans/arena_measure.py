"""Arena hole measurer (plans/arena_rework_plan.md phase 0, "no tiny holes").

Builds every arena with the GAME'S OWN builder kernels (simulation.py),
reads the floor layer back and reports, per arena:
  - reach of the floor along X/Z from center (grid is 128: ~52 is the safe max)
  - every enclosed hole: area, widest inscribed circle (diameter), and how
    much of it is NARROWER than MIN_HOLE (parts a disc of MIN_HOLE can't
    reach = tips / slivers / thin gaps)
  - PASS / FAIL against THE RULE

Run from the repo root:  python plans/arena_measure.py [MIN_HOLE]
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MIN_HOLE = float(sys.argv[1]) if len(sys.argv) > 1 else 32.0

import simulation  # noqa: E402  (ti.init + fields; builds nothing until called)

FLOOR_Y = 33
ARENAS = [('circle', simulation.init_beetle_arena), ('donut', simulation.init_donut_arena),
          ('x_stage', simulation.init_x_stage_arena), ('barbell', simulation.init_barbell_arena),
          ('figure8', simulation.init_figure8_arena), ('yinyang', simulation.init_yinyang_arena),
          ('hourglass', simulation.init_hourglass_arena), ('square', simulation.init_square_arena),
          ('star', simulation.init_star_arena), ('tripad', simulation.init_tripad_arena),
          ('square_bridge', simulation.init_square_bridge_arena),
          ('cut_square', simulation.init_cut_square_arena), ('squiggle', simulation.init_squiggle_arena)]


def floor_mask():
    vt = simulation.voxel_type.to_numpy()[:, FLOOR_Y, :]
    return vt == simulation.CONCRETE


def label(mask):
    """4-connected components of mask -> (labels, count)."""
    lab = np.zeros(mask.shape, np.int32)
    n = 0
    H, W = mask.shape
    for si in range(H):
        for sk in range(W):
            if mask[si, sk] and not lab[si, sk]:
                n += 1
                stack = [(si, sk)]
                lab[si, sk] = n
                while stack:
                    i, k = stack.pop()
                    for di, dk in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        a, c = i + di, k + dk
                        if 0 <= a < H and 0 <= c < W and mask[a, c] and not lab[a, c]:
                            lab[a, c] = n
                            stack.append((a, c))
    return lab, n


def measure(name, init):
    init()
    fl = floor_mask()
    ii, kk = np.nonzero(fl)
    if not len(ii):
        return f"{name:14s} NO FLOOR"
    reach = max(np.abs(ii - 64).max(), np.abs(kk - 64).max())
    empty = ~fl
    lab, n = label(empty)
    border = set(np.unique(np.concatenate([lab[0, :], lab[-1, :], lab[:, 0], lab[:, -1]])))
    fpts = np.stack([ii, kk], 1).astype(np.float32)
    lines = []
    ok = reach <= 52
    R = MIN_HOLE / 2.0
    for h in range(1, n + 1):
        if h in border:
            continue                       # the outside, not a hole
        hi, hk = np.nonzero(lab == h)
        hp = np.stack([hi, hk], 1).astype(np.float32)
        # distance from each hole cell to the nearest floor cell
        dt = np.empty(len(hp), np.float32)
        for s in range(0, len(hp), 512):
            d2 = ((hp[s:s + 512, None, :] - fpts[None, :, :]) ** 2).sum(-1)
            dt[s:s + 512] = np.sqrt(d2.min(1))
        inscribed = 2.0 * dt.max()
        # parts a MIN_HOLE disc can't reach (opening): narrow tips / slivers
        centers = hp[dt >= R - 0.5]
        if len(centers):
            covered = np.zeros(len(hp), bool)
            for s in range(0, len(hp), 512):
                d2 = ((hp[s:s + 512, None, :] - centers[None, :, :]) ** 2).sum(-1)
                covered[s:s + 512] = d2.min(1) <= (R + 0.5) ** 2
            narrow = int((~covered).sum())
        else:
            narrow = len(hp)
        frac = narrow / len(hp)
        bad = frac > 0.05
        ok = ok and not bad
        lines.append(f"      hole {len(hp):5d} cells | widest {inscribed:5.1f} across | "
                     f"narrower than {MIN_HOLE:.0f}: {narrow:4d} cells ({frac * 100:4.1f}%) {'<-- FAIL' if bad else ''}")
    head = f"{name:14s} reach {reach:3d} {'(grid OK)' if reach <= 52 else '(TOO BIG for grid)'} | holes {len(lines)} | {'PASS' if ok else 'FAIL'}"
    return "\n".join([head] + lines)


if __name__ == "__main__":
    print(f"THE RULE: holes >= {MIN_HOLE:.0f} across (or none); floor reach <= 52\n")
    for nm, fn in ARENAS:
        print(measure(nm, fn))
