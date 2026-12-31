"""ALL BRAINS IN ONE PLACE. From the repo: python -m ml.library            lists every run in ../ml_runs, newest brain first
                                         python -m ml.library --save     also copies the last brain of each run, its exams and its about.json into brains/library/RUN/ (the backup, in git)
Every brain file carries a passport (ml.brain.passport), written by ml/train.py. Runs from before 2027-01-01 got theirs here, from their logs."""
import csv, glob, json, os, shutil, sys
import numpy as np
from ml.brain import passport

RUNS = os.path.join('..', 'ml_runs')
EARLY = {'m2_rhino': ('rhino-rhino:1', 'still:1', 'still'), 'm3_rhino': ('rhino-rhino:1', 'self:0.45,old:0.2,bot:0.3,still:0.05', 'bot'),
         'm4_both': ('stag-stag:0.3,stag-rhino:0.3,rhino-stag:0.2,rhino-rhino:0.2', 'self:0.5,old:0.2,bot:0.3', 'bot')}


def add_passports(run):
    """For the three runs that were trained before brain files had one."""
    kinds, mix, foe = EARLY[run]
    here = os.path.join(RUNS, run)
    paths = sorted(glob.glob(os.path.join(here, 'brains', '*.npz')))
    if all(passport(p) for p in paths):
        return
    with open(os.path.join(here, 'about.json')) as f:
        about = json.load(f)
    with open(os.path.join(here, 'progress.csv')) as f:
        rows = [(float(r['minutes']), int(r['decisions'])) for r in csv.DictReader(f)]
    with open(here + '.log', errors='replace') as f:
        exams = [q for q in f if q.startswith('EXAM after')]
    parent = about['start_from'] and '/'.join(about['start_from'].split('/')[-3:])
    earlier = passport(os.path.join(RUNS, *parent.split('/')))['decisions_in_all'] if parent else 0
    for i, p in enumerate(paths):
        minutes = float(os.path.basename(p)[4:].split('min')[0])
        seen = max([n for m, n in rows if m <= minutes + 0.06], default=0)
        won, lost = (float(exams[i].split(k)[1].split(',')[0]) for k in ('won ', 'lost '))
        info = dict(run=run, stage=i, date=about['started'], physics=about['version'], parent=parent, minutes=minutes, decisions=seen, decisions_in_all=seen + earlier, kinds=kinds, mix=mix,
                    win_rule='still on the board 1.5 s later' if run == 'm4_both' else 'the other one fell first', exam=dict(against=foe, fights=240 if run == 'm4_both' else 200, won=won, lost=lost))
        with np.load(p) as q:
            d = {k: q[k] for k in q.files}
        d['info'] = json.dumps(info)
        if run == 'm4_both':
            d.update(after=1, kinds=['rhino', 'stag'])
        np.savez(p + '.new.npz', **d)
        os.replace(p + '.new.npz', p)


def last(run):
    q = sorted(glob.glob(os.path.join(RUNS, run, 'brains', '*.npz')))
    return q[-1] if q else None


if __name__ == '__main__':
    for run in EARLY:                            # (in family order: a child needs its parent's)
        if os.path.isdir(os.path.join(RUNS, run)):
            add_passports(run)
    runs = [q for q in sorted(os.listdir(RUNS)) if last(q)]
    for run in runs:
        i = passport(last(run))
        e = i['exam']
        print(f"{run:14} {i['minutes']:5.0f} min {i['decisions'] / 1e6:5.2f} M decisions ({i['decisions_in_all'] / 1e6:.2f} M in all)  from {i['parent'] or 'nothing'}  physics {i['physics']}\n"
              f"{'':14} practised {i['kinds']}\n{'':14} exam against {e['against']}: won {e['won']:.0%} lost {e['lost']:.0%} (won = {i['win_rule']})")
        if '--save' in sys.argv:
            to = os.path.join('brains', 'library', run)
            os.makedirs(to, exist_ok=True)
            for q in glob.glob(os.path.join(to, '*.npz')):
                os.remove(q)
            for q in (last(run), os.path.join(RUNS, run, 'progress.csv'), os.path.join(RUNS, run, 'about.json')):
                shutil.copy(q, to)
