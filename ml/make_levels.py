"""Puts chosen training stages into brains/ as the levels of LEARNED FIGHTER in the game. From the repo: python -m ml.make_levels
LEVELS: (run, stage, minutes practised in earlier runs). The text says how it did in its exam (progress.csv, 200 fights against today's bot)."""
import csv, glob, os
import numpy as np
LEVELS = [('m2_rhino', 0, 0), ('m2_rhino', 1, 0), ('m3_rhino', 0, 3), ('m3_rhino', 4, 3), ('m3_rhino', 5, 3), ('m3_rhino', 7, 3), ('m3_rhino', 8, 3), ('m3_rhino', -1, 3)]
for q in glob.glob('brains/level_*.npz'):
    os.remove(q)
n, done = 0, set()
for run, stage, before in LEVELS:
    path = sorted(glob.glob(f'../ml_runs/{run}/brains/*.npz'))[stage]
    if path in done:
        continue
    done.add(path)
    name = os.path.basename(path)
    minutes = float(name[4:].split('min')[0])
    exam = [r for r in csv.DictReader(open(f'../ml_runs/{run}/progress.csv')) if r['exam_won']]
    k = int(name[:3])                            # (a stage's exam stands in the row after it was taken)
    won = float(exam[k]['exam_won']) if k < len(exam) else None
    text = 'knows nothing yet' if minutes + before == 0 else 'practised %.0f min' % max(1, minutes + before)
    if won is not None and run != 'm2_rhino':
        text += ', beats our bot %.0f%%' % (100 * won)
    elif run == 'm2_rhino' and minutes:
        text += ', only on one standing still'
    n += 1
    with np.load(path) as q:
        np.savez(f'brains/level_{n:02d}.npz', see=q['see'], says=text, **{f'p{i}': q[f'p{i}'] for i in range(6)})
    print(n, name, text)
