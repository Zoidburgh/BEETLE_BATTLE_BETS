"""TRAINING. From the repo: ../ml_env/Scripts/python.exe -m ml.train NAME [--from other/brain.npz] [--hours 1] [--workers 7] [--mix self:0.45,old:0.2,bot:0.3,still:0.05] [--exam bot]
    [--kinds stag-rhino:0.5,rhino-rhino:0.5] (who fights whom, the learner first) [--every 5] (minutes between exams)
    [--decisions 3200000] (stops there instead of after --hours) [--warmup 120000] (decisions against a standing one first, from scratch) [--exam-kinds stag-stag,stag-rhino]
    [--mix bot:0.25,level_03:0.75] (level_0N = the game's levels as opponents) [--kinds stag-rhino+heavy:1] (+heavy, +light: ml.fight.SETUPS) [--stages 40000,80000] (a brain file at these decisions,
    instead of by time) [--exam-fights 240] [--luck 1] (another number = other dice)
Every brain file carries a passport (ml.brain.passport): run, parent, practice, physics version, exam. `python -m ml.library` lists them all and backs up the best.
First start copies the game's physics into ../ml_runs/NAME/game and trains on THAT copy (tuning goes on undisturbed); a second start goes on where it stopped. Stops: file ../ml_runs/NAME/STOP.
Waits while the game is open. Writes: progress.csv, brains/ (one per stage), fights/ (the same few fights of each stage as poses, for videos), last.pt."""
import argparse, csv, json, math, multiprocessing as mp, os, shutil, subprocess, sys, threading, time, traceback

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GAMMA, LAM, CLIP, LR, EPOCHS, BATCH, ENTROPY = 0.995, 0.95, 0.2, 3e-4, 4, 1024, 0.01
HELP_UNTIL = 1_000_000      # decisions after which the small help is gone: then only winning counts
DRAW = -0.2


def worker(pipe, number):
    import numpy as np
    from ml.fight import Fight, Brain, HEADS
    from ml.brain import load
    try:
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.c_void_p(-1), 0x4000)     # below normal
    except Exception:
        pass
    f, nothing = Fight(), np.zeros(HEADS, int)
    rng, going, foe, old, kinds = None, False, 'still', {}, None

    def other(foe, brain, r):
        """What slot 1 does this decision."""
        if foe == 'still':
            return nothing
        if foe == 'bot':
            return 'bot'
        if isinstance(foe, str) and foe.startswith('level_'):
            if foe not in old:
                old[foe] = Brain(load(os.path.join(HERE, 'brains', foe + '.npz')))
            foe = old[foe]
        return (brain if foe == 'self' else foe).act(f.see(1), r)[0]
    while True:
        job = pipe.recv()
        if job is None:
            return
        brain = Brain(job['brain'])
        if job['what'] == 'exam':                # fixed seeds, always the same fights
            res = []
            for seed in job['seeds']:
                r = np.random.default_rng(seed)
                kinds = job['kinds'][seed % len(job['kinds'])]
                f.start(r, kinds)
                if job.get('record'):
                    f.poses = [[f._pose(b) for b in f.b]]
                end = None
                while end is None:
                    end = f.play((brain.act(f.see(0), r)[0], nothing if f.fell == 1 else other(job['foe'], brain, r)))
                    if f.fell == 0 and end is None:
                        end = 1
                res.append((seed, end, f.n, kinds, None if f.poses is None else np.array(f.poses, np.float32)))
            going = False
            pipe.send(res)
            continue
        rng = rng or np.random.default_rng(job['seed'] * 1000 + number)
        rows, ends, broken = ([], []), [], []    # rows: what slot 0 lived through, and slot 1 when that is the learner too
        while len(rows[0]) + len(rows[1]) < job['n']:
            try:
                if not going:
                    kinds = list(job['kinds'])[rng.choice(len(job['kinds']), p=list(job['kinds'].values()))]
                    f.start(rng, kinds)
                    going, name = True, rng.choice(list(job['mix']), p=list(job['mix'].values()))
                    foe = str(name)
                    if foe == 'old':             # one of its own earlier stages
                        path = job['old'][rng.integers(len(job['old']))]
                        if path not in old:
                            old[path] = Brain(load(path))
                        foe = old[path]
                me = [i for i in ((0, 1) if foe == 'self' else (0,)) if i != f.fell]
                x, before = {i: f.see(i) for i in me}, {i: f.help(i) for i in me}
                did = {i: brain.act(x[i], rng) for i in me}
                end = f.play([did[i][0] if i in did else nothing if i == f.fell else other(foe, brain, rng) for i in (0, 1)])
                if end is None and foe != 'self' and f.fell == 0:
                    end = 1                      # (it lost: whether the other one stays on is nobody's lesson)
            except Exception:                    # a hole in the physics: write it down, next fight
                broken.append(traceback.format_exc())
                going = False
                for q in rows:
                    if q:
                        q[-1][4] = 1.0
                continue
            for i in me:
                done = end is not None or i == f.fell
                r = job['help'] * ((GAMMA * f.help(i) if not done else 0.0) - before[i])
                if done:                         # (won, but over the edge behind the other one: worth no more than a draw)
                    r += -1.0 if i == f.fell else 1.0 if end == i else DRAW
                rows[i].append([x[i], did[i][0], did[i][1], r, float(done)])
            if end is not None:
                ends.append((str(name), end, f.n))
                going = False
        lived = []
        for i, q in enumerate(rows):
            if q:
                lived.append((*[np.array([k[c] for k in q], np.int64 if c == 1 else np.float32) for c in range(5)], q[-1][0] if q[-1][4] else f.see(i)))
        pipe.send((lived, ends, broken))


def game_is_open(state):
    while True:
        try:
            out = subprocess.run(['powershell', '-NoProfile', '-Command',
                                  "(Get-CimInstance Win32_Process -Filter \"name like 'python%' or name like '%beetle%'\") | % { $_.Name + ' ' + $_.CommandLine }"],
                                 capture_output=True, text=True, creationflags=0x08000000).stdout.lower()
            state['open'] = any('beetle_physics.py' in q or q.startswith('beetle') for q in out.splitlines())
        except Exception:
            pass
        time.sleep(15)


def go(a):
    import numpy as np
    import torch
    from torch import nn
    from ml import fight
    from ml.brain import SEES, load, passport
    run = os.path.dirname(HERE)
    for d in ('brains', 'fights'):
        os.makedirs(os.path.join(run, d), exist_ok=True)
    torch.set_num_threads(6)
    torch.manual_seed(a.luck)
    try:
        import ctypes
        ctypes.windll.kernel32.SetThreadExecutionState(0x80000001)      # the laptop does not fall asleep while this runs
    except Exception:
        pass
    probe = fight.Fight()
    probe.start(np.random.default_rng(0))
    size = len(probe.see(0))

    def net(out):
        return nn.Sequential(nn.Linear(size, 128), nn.Tanh(), nn.Linear(128, 128), nn.Tanh(), nn.Linear(128, out))
    pol, val = net(12), net(1)
    with torch.no_grad():
        pol[-1].weight *= 0.01                   # starts out pressing keys at random
        pol[-1].bias *= 0.0
    opt = torch.optim.Adam([*pol.parameters(), *val.parameters()], LR)
    mix = {k: float(v) for k, v in (q.split(':') for q in a.mix.split(','))}
    kinds = {tuple(k.split('-')): float(v) for k, v in (q.split(':') for q in a.kinds.split(','))}
    pairs = [tuple(k.split('-')) for k in a.exam_kinds.split(',')] if a.exam_kinds else list(kinds)
    assert size == SEES[fight.SEE_VERSION]
    with open(os.path.join(run, 'about.json')) as f:
        about = json.load(f)
    before = passport(a.start_from) if a.start_from else {}
    s = dict(update=0, seen=0, seconds=0.0, next=0.0, stage=0)
    last = os.path.join(run, 'last.pt')
    if os.path.exists(last):
        q = torch.load(last, weights_only=False)
        pol.load_state_dict(q['pol']); val.load_state_dict(q['val']); opt.load_state_dict(q['opt']); s.update(q['s'])
    elif a.start_from:
        with torch.no_grad():
            for m, k in ((pol, 'p'), (val, 'v')):
                q = load(a.start_from, k)
                for i, l in enumerate((0, 2, 4)):
                    m[l].weight.copy_(torch.tensor(q[2 * i].T)); m[l].bias.copy_(torch.tensor(q[2 * i + 1]))

    def weights(m):
        return [q for l in (0, 2, 4) for q in (m[l].weight.detach().numpy().T.copy(), m[l].bias.detach().numpy().copy())]
    pipes, procs = [], []
    for i in range(a.workers):
        p, q = mp.Pipe()
        procs.append(mp.Process(target=worker, args=(q, i), daemon=True)); procs[-1].start(); pipes.append(p)
    state = dict(open=False)
    threading.Thread(target=game_is_open, args=(state,), daemon=True).start()

    def everybody(jobs):
        for p, j in zip(pipes, jobs):
            p.send(j)
        return [p.recv() for p in pipes[:len(jobs)]]

    def exam():
        w = weights(pol)
        res = [q for r in everybody([dict(what='exam', foe=a.exam, brain=w, kinds=pairs, seeds=range(900_000 + i, 900_000 + a.exam_fights, a.workers)) for i in range(min(a.workers, a.exam_fights))]) for q in r]
        film = [q for r in everybody([dict(what='exam', foe=a.exam, brain=w, kinds=pairs, seeds=range(800_000 + i, 800_006, a.workers), record=True) for i in range(min(6, a.workers))]) for q in r]
        name = '%03d_%05.1fmin' % (s['stage'], s['seconds'] / 60)
        win, lose, both = (sum(q[1] == k for q in res) / len(res) for k in (0, 1, -2))
        info = dict(run=os.path.basename(run), stage=s['stage'], date=time.strftime('%Y-%m-%d %H:%M'), physics=about['version'], parent=a.start_from and '/'.join(a.start_from.replace(os.sep, '/').split('/')[-3:]),
                    minutes=round(s['seconds'] / 60, 1), decisions=s['seen'], decisions_in_all=s['seen'] + before.get('decisions_in_all', 0), kinds=a.kinds, mix=a.mix,
                    win_rule='still on the board 1.5 s later', exam=dict(against=a.exam, fights=len(res), won=round(win, 3), lost=round(lose, 3), both=round(both, 3),
                                                                         by_kind={'-'.join(k): [sum(q[1] == e for q in res if q[3] == k) for e in (0, 1, -2, -1)] for k in pairs}))
        np.savez(os.path.join(run, 'brains', name + '.npz'), see=fight.SEE_VERSION, after=1, kinds=sorted({q for k in kinds for q in (k if mix.get('self') else k[:1])}), info=json.dumps(info), **{f'p{i}': q for i, q in enumerate(w)}, **{f'v{i}': q for i, q in enumerate(weights(val))})
        np.savez_compressed(os.path.join(run, 'fights', name + '.npz'), arena='circle', kinds=[q[3] for q in film], what='x y z rotation pitch roll horn_pitch horn_yaw vx vy vz, 60 a second',
                            seconds=s['seconds'], ends=[q[1] for q in film], **{f'fight{q[0] - 800_000}': q[4] for q in film})
        s['stage'] += 1
        by = '  '.join('%s: won %.0f%% lost %.0f%% both %.0f%% draw %.0f%%' % ('-'.join(k), *(100 * sum(q[1] == e for q in res if q[3] == k) / max(1, sum(q[3] == k for q in res)) for e in (0, 1, -2, -1))) for k in pairs)
        print(by, flush=True)
        return win, lose, sum(q[2] for q in res if q[1] == 0) / max(1, sum(q[1] == 0 for q in res)) / 10, by

    def save():
        torch.save(dict(pol=pol.state_dict(), val=val.state_dict(), opt=opt.state_dict(), s=s), last + '.new')
        os.replace(last + '.new', last)
    table = os.path.join(run, 'progress.csv')
    if not os.path.exists(table):
        with open(table, 'w', newline='') as f:
            csv.writer(f).writerow('minutes decisions fights won lost seconds_per_fight exam_won exam_lost exam_seconds_to_win exam_by_kind'.split())
    stages = [int(q) for q in a.stages.split(',')] if a.stages else []
    end_at, saved = s['seconds'] + a.hours * 3600, time.time()
    while True:
        while state['open'] and not os.path.exists(os.path.join(run, 'STOP')):
            time.sleep(3)
        t = time.time()
        test = ['', '', '', '']
        over = (s['seen'] >= a.decisions if a.decisions else s['seconds'] >= end_at) or os.path.exists(os.path.join(run, 'STOP'))
        due = s['stage'] < len(stages) and s['seen'] >= stages[s['stage']] if stages else s['seconds'] >= s['next']
        if due or over:
            *test, by = exam()
            test = ['%.3f' % q for q in test] + [by]
            s['next'] = s['seconds'] + a.every * 60 if a.every else max(60.0, s['seconds'] * 1.6) if s['seconds'] < 1800 else s['seconds'] + 1200     # stages: close together at first
            print('EXAM after %.1f min: won %s, lost %s, %s s to win' % (s['seconds'] / 60, *test[:3]), flush=True)
            save()
        if over:
            break
        t = time.time()                          # (the exam is not training time)
        help_ = 0.0 if a.start_from else max(0.0, 1.0 - max(0, s['seen'] - a.warmup) / HELP_UNTIL)      # (a brain that can fight needs none)
        older = sorted(os.path.join(run, 'brains', q) for q in os.listdir(os.path.join(run, 'brains')))
        got = everybody([dict(what='play', brain=weights(pol), n=a.each, help=help_, seed=s['update'] + 1 + 100_000 * a.luck, mix=mix if s['seen'] >= a.warmup else dict(still=1.0), kinds=kinds, old=older)] * a.workers)
        X, A, L, R, D, V, ADV = [], [], [], [], [], [], []
        for x, act, logp, r, d, x_end in (q for g in got for q in g[0]):
            with torch.no_grad():
                v = val(torch.tensor(np.vstack([x, x_end[None]])))[:, 0].numpy()
            adv, g = np.zeros(len(r), np.float32), 0.0
            for i in range(len(r) - 1, -1, -1):
                g = r[i] + GAMMA * v[i + 1] * (1 - d[i]) - v[i] + GAMMA * LAM * (1 - d[i]) * g
                adv[i] = g
            for q, k in zip((X, A, L, V, ADV), (x, act, logp, adv + v[:-1], adv)):
                q.append(torch.tensor(k))
        X, A, L, V, ADV = (torch.cat(q) for q in (X, A, L, V, ADV))
        ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-6)
        for _ in range(EPOCHS):
            for i in torch.randperm(len(X)).split(BATCH):
                dist = torch.distributions.Categorical(logits=pol(X[i]).view(-1, 4, 3))
                logp = dist.log_prob(A[i]).sum(1)
                ratio = (logp - L[i]).exp()
                loss = -torch.min(ratio * ADV[i], ratio.clamp(1 - CLIP, 1 + CLIP) * ADV[i]).mean() \
                    + 0.5 * ((val(X[i])[:, 0] - V[i]) ** 2).mean() - ENTROPY * dist.entropy().sum(1).mean()
                opt.zero_grad(); loss.backward()
                nn.utils.clip_grad_norm_([*pol.parameters(), *val.parameters()], 0.5)
                opt.step()
        ends = [q for g in got for q in g[1]]
        for g in got:
            for b in g[2]:
                with open(os.path.join(run, 'errors.txt'), 'a') as f:
                    f.write(b + '\n')
        s['update'] += 1; s['seen'] += len(X); s['seconds'] += time.time() - t
        real = [q for q in ends if q[0] != 'self']   # (against itself it always wins as much as it loses)
        n = max(1, len(real))
        row = ['%.2f' % (s['seconds'] / 60), s['seen'], len(ends), '%.3f' % (sum(e == 0 for _, e, _ in real) / n), '%.3f' % (sum(e == 1 for _, e, _ in real) / n), '%.1f' % (sum(q for _, _, q in ends) / max(1, len(ends)) / 10)]
        with open(table, 'a', newline='') as f:
            csv.writer(f).writerow(row + test)
        print('%s min  %s decisions  %s fights  won %s lost %s  %s s each' % tuple(row), flush=True)
        if time.time() - saved > 600:
            save(); saved = time.time()
    for p in pipes:
        p.send(None)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('name'); p.add_argument('--from', dest='start_from'); p.add_argument('--hours', type=float, default=1.0)
    p.add_argument('--workers', type=int, default=7); p.add_argument('--each', type=int, default=1024); p.add_argument('--mix', default='self:0.45,old:0.2,bot:0.3,still:0.05'); p.add_argument('--exam', default='bot')
    p.add_argument('--kinds', default='rhino-rhino:1'); p.add_argument('--every', type=float, default=0.0)
    p.add_argument('--decisions', type=int, default=0); p.add_argument('--warmup', type=int, default=0); p.add_argument('--exam-kinds', default='')
    p.add_argument('--stages', default=''); p.add_argument('--exam-fights', type=int, default=240); p.add_argument('--luck', type=int, default=0)
    p.add_argument('--go', action='store_true')
    a = p.parse_args()
    if a.go:
        go(a)
    else:
        run = os.path.abspath(os.path.join(HERE, '..', 'ml_runs', a.name))
        game = os.path.join(run, 'game')
        if not os.path.exists(game):
            os.makedirs(os.path.join(game, 'ml'))
            for f in ('beetle_physics.py', 'simulation.py', 'beetle_tuning.json', 'ml/__init__.py', 'ml/world.py', 'ml/brain.py', 'ml/fight.py', 'ml/train.py'):
                shutil.copy(os.path.join(HERE, f), os.path.join(game, f))
            os.makedirs(os.path.join(game, 'brains'))
            for f in os.listdir(os.path.join(HERE, 'brains')):
                if f.startswith('level_'):
                    shutil.copy(os.path.join(HERE, 'brains', f), os.path.join(game, 'brains', f))
            if os.path.exists(os.path.join(HERE, 'game_tuning.json')):      # (the knobs, once saved)
                shutil.copy(os.path.join(HERE, 'game_tuning.json'), os.path.join(game, 'game_tuning.json'))
            with open(os.path.join(run, 'about.json'), 'w') as f:
                json.dump(dict(started=time.strftime('%Y-%m-%d %H:%M'), version=subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=HERE, capture_output=True, text=True).stdout.strip(),
                               start_from=a.start_from), f)
        if os.path.exists(os.path.join(run, 'STOP')):
            os.remove(os.path.join(run, 'STOP'))
        env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
        more = ['--from', os.path.abspath(a.start_from)] if a.start_from else []
        sys.exit(subprocess.run([sys.executable, '-m', 'ml.train', a.name, '--go', '--hours', str(a.hours), '--workers', str(a.workers), '--each', str(a.each), '--mix', a.mix, '--exam', a.exam, '--kinds', a.kinds, '--every', str(a.every), '--decisions', str(a.decisions), '--warmup', str(a.warmup), '--exam-kinds', a.exam_kinds, '--stages', a.stages, '--exam-fights', str(a.exam_fights), '--luck', str(a.luck), *more], cwd=game, env=env).returncode)
