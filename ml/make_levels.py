"""Puts chosen training stages into brains/ as the levels of LEARNED FIGHTER in the game. From the repo: python -m ml.make_levels
LEVELS: (run, stage, minutes practised in all, won as rhino, won as stag). Won = % of 56 fights against today's bot as a rhino, the winner still on the board 1.5 s
later (2026-12-31, all levels in the same exam). The runs lie outside the repo (../ml_runs)."""
import glob, os
import numpy as np
LEVELS = [('m2_rhino', 0, 0, 9, 2), ('m2_rhino', 1, 1, 27, 23), ('m3_rhino', 0, 3, 46, 54), ('m3_rhino', 4, 8, 52, 48),
          ('m4_both', 1, 72, 84, 82), ('m4_both', 3, 87, 93, 82), ('m4_both', 8, 124, 91, 86)]
new = []
for run, stage, minutes, rhino, stag in LEVELS:
    path = sorted(glob.glob(f'../ml_runs/{run}/brains/*.npz'))[stage]
    text = ('knows nothing yet' if minutes == 0 else f'practised {minutes} min') + f', beats our bot: rhino {rhino}%, stag {stag}%'
    more = dict(after=1) if run == 'm4_both' else {}         # (learned to stay on the board after a win)
    with np.load(path) as q:
        new.append((dict(see=q['see'], says=text, kinds=['rhino', 'stag'], **more, **{f'p{i}': q[f'p{i}'] for i in range(6)}), os.path.basename(path)))
for q in glob.glob('brains/level_*.npz'):
    os.remove(q)
for n, (d, name) in enumerate(new, 1):
    np.savez(f'brains/level_{n:02d}.npz', **d)
    print(n, name, d['says'])
