"""IS THE TRAINING WORLD THE GAME? The same fixed keys in both, side by side (plans/ml_fighter_plan.md, M1).
1) python beetle_physics.py --parity     real game, hands off, about 80 s, closes by itself, writes ../ml_runs/parity_game.json
2) python -m ml.parity                   the same in ml/world.py, prints both next to each other
SLOPES (the game only, the training world has none): python beetle_physics.py --parity slopes    writes ../ml_runs/parity_slopes.json. For changes that
must not change a thing: run it before and after, both files have to be the same."""
import json, math, os, random
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'ml_runs', 'parity_game.json')
F, B, L, R, UP, DN, HL, HR = 1, 2, 4, 8, 16, 32, 64, 128
PI = math.pi


def _random(seed):
    r, keys = random.Random(seed), []
    while len(keys) < 300:
        k = [r.choice((F, F, F, B, 0)) | r.choice((0, 0, L, R)) | r.choice((0, UP, DN)) | r.choice((0, HL, HR)) for _ in (0, 1)]
        keys += [k] * r.randint(10, 45)
    return lambda s: keys[min(s, 299)]


# name, start of both (x, z, rotation), keys at step s, steps
CASES = [
    ('walk and stop', ((-28, 18, 0.0), (28, -18, PI)), lambda s: (F if s < 100 else 0, B if s < 60 else 0), 150),
    ('turn, turn walking', ((-10, 18, 0.0), (10, -18, PI)), lambda s: (R, F | L), 90),
    ('horn up down sides', ((-15, 18, 0.0), (15, -18, PI)), lambda s: ((UP, DN, HL, HR)[s // 30 % 4],) * 2, 120),
    ('off the edge', ((10, 18, 0.0), (-24, -10, 0.0)), lambda s: (F, B), 150),
    ('charge a standing one, front', ((-20, 0, 0.0), (18, 0, PI)), lambda s: (F, 0), 170),
    ('charge a standing one, side', ((-24, 0, 0.0), (10, 0, PI / 2)), lambda s: (F, 0), 170),
    ('charge a standing one, back', ((-24, 0, 0.0), (10, 0, 0.0)), lambda s: (F, 0), 170),
    ('both charge', ((-24, 2, 0.0), (24, -2, PI)), lambda s: (F, F), 200),
    ('drive in and lift', ((-20, 0, 0.0), (12, 0, PI / 2)), lambda s: (F | (UP if s > 60 else DN), 0), 200),
    ('turn the horn into it', ((-6, 0, 0.0), (6, 16, PI)), lambda s: (R, 0), 150),
    ('sweep the horn into it', ((-6, 0, -0.3), (12, 10, PI)), lambda s: (HL if s < 40 else HR, 0), 150),
] + [(f'random keys {n}', ((-20, 0, 0.0), (20, 0, PI)), _random(n), 300) for n in range(8)]

# arena, both types, seed of the keys. All types, all sloped boards; they start facing each other, keys that fire a weapon are left out (sprays are made of chance)
SLOPES = [('funnel', 'scorpion', 'spider', 1), ('funnel', 'rhino', 'stag', 2), ('dunes', 'stag', 'scorpion', 3), ('dunes', 'giraffe', 'hercules', 4),
          ('koth', 'spider', 'stag', 5), ('koth', 'atlas', 'rhino', 6), ('crater', 'rhino', 'giraffe', 7), ('slope_test', 'bombardier', 'giraffe', 8),
          ('ridge', 'hercules', 'atlas', 9), ('tilt', 'scorpion', 'bombardier', 10), ('saddle', 'atlas', 'spider', 11), ('halfpipe', 'stag', 'rhino', 12),
          ('lip_circle', 'rhino', 'scorpion', 13), ('lip_yinyang', 'giraffe', 'stag', 14)]
NO_FIRE = {'scorpion': ~HR, 'bombardier': F | B | L | R, 'spider': F | B | L | R}


def _slope_case(arena, one, two, seed):
    keys = _random(seed)
    at = ((-23, 0, 0.0), (23, 0, PI)) if arena != 'funnel' else ((-20, -14, PI / 2), (-20, 14, -PI / 2))      # (funnel: along the ring, not into its hole)
    return (f'{arena} {one} {two}', at,
            lambda s: tuple((F if s < 70 else k) & NO_FIRE.get(t, 255) for k, t in zip(keys(s), (one, two))), 260, arena, (one, two))


class Player:
    """step(g): called before each step with the game's (or the world's) names; writes down where both are, gives the keys. None = all played."""
    def __init__(self, slopes=False):
        self.cases = [_slope_case(*c) for c in SLOPES] if slopes else CASES
        self.out = OUT.replace('parity_game', 'parity_slopes') if slopes else OUT
        self.case, self.s, self.rows, self.done = 0, -1, [[] for _ in self.cases], False
        self.placed, self.wait = 0, None

    def _board(self, g):
        """Slopes: this case's board and types first, then a moment until all of it is there. True = ready."""
        arena, kinds = self.cases[self.case][4:]
        if self.wait is None:
            g['queue_arena_switch'](arena)
            self.wait = 0
        if g['simulation'].CURRENT_ARENA != arena:
            return False
        self.wait += 1
        if self.wait == 60:
            g['blue_horn_type'], g['red_horn_type'] = kinds
            for i in (0, 1):
                g['apply_horn_defaults'](g['beetles'][i], kinds[i])
                g['rebuild_beetle'](i, 12, 5, horn_type=kinds[i])
        return self.wait > 90

    def step(self, g):
        if self.done or any(g['hovering'][:2]) or g['physics_frame'] < 60:
            return (0, 0)
        if len(self.cases[self.case]) > 4 and not self._board(g):
            return (0, 0)
        name, at, keys, steps = self.cases[self.case][:4]
        if self.s >= 0 and not self.placed:
            self.rows[self.case].append([[round(float(v), 4) for v in (b.x, b.y, b.z, b.rotation, b.pitch, b.roll, b.vx, b.vz, b.forward_bonus, b.horn_pitch, b.horn_yaw)]
                                         + [int(b.is_falling)] for b in g['beetles'][:2]])
        self.s = 0 if self.placed else self.s + 1
        if self.s >= steps or (self.s and any(b.is_falling for b in g['beetles'][:2])):   # a fall ends it, as in training (else the game's respawn gets into the next one)
            self.case, self.s, self.wait = self.case + 1, 0, None
            if self.case == len(self.cases):
                self.done = True
                return (0, 0)
            if len(self.cases[self.case]) > 4:
                self.s = -1
                return (0, 0)
            name, at, keys, steps = self.cases[self.case][:4]
        if self.s == 0:
            for i, b in enumerate(g['beetles'][:2]):
                new = g['Beetle'](*at[i], 5 + i)
                new.horn_type, new.horn_type_id, new.color = b.horn_type, b.horn_type_id, b.color
                b.__dict__.update(new.__dict__)
                for k in [k for k in b.__dict__ if k not in new.__dict__]:
                    del b.__dict__[k]
                if len(self.cases[self.case]) > 4:
                    b.y = max(0.0, float(g['probe_floor_height'](b.x, b.z))) + 1.0
                b.save_previous_state()
                for k in ('spawn_immunity', 'geyser_save_t'):
                    g[k][i] = 0.0
            self.placed = (self.placed + 1) % 3
            if self.placed:                      # two pictures of the new places first: touches are measured on the last DRAWN picture, that was still the case before
                return (0, 0)
        return keys(self.s)

    def save(self):
        with open(self.out, 'w') as f:
            json.dump(self.rows, f)


def main():
    from ml.world import World
    game = json.load(open(OUT))
    w, p = World(), Player()
    w.start([w.beetle(0, 'rhino', -20, 0, 0.0), w.beetle(1, 'rhino', 20, 0, PI)])
    while not p.done:
        w.step(p.step(w.g))
    other = OUT.replace('.json', '_a.json')      # (an earlier run of the game, if kept: the game does not repeat itself exactly either, touches are measured on the last DRAWN picture)
    runs = [('game', game)] + ([('game again', json.load(open(other)))] if os.path.exists(other) else []) + [('world', p.rows)]

    def say(rows, i, at):
        fall = next((s for s, q in enumerate(rows) if q[i][11]), None)
        return 'way %3.0f speed %4.1f tilt %3.0f %-10s' % (math.dist(rows[-1][i][0:3:2], at[i][:2]), max(math.hypot(q[i][6], q[i][7]) for q in rows),
                                                           max(math.degrees(math.hypot(q[i][4], q[i][5])) for q in rows), '' if fall is None else 'FELL %.1f s' % (fall / 60))

    def apart(a, b):                             # biggest distance between the two runs, over all steps both have
        return max(math.dist(q[i][:3], r[i][:3]) for q, r in zip(a, b) for i in (0, 1))
    print('%-30s' % '' + ''.join('%-42s' % n for n, _ in runs))
    for c, (name, at, _, _) in enumerate(CASES):
        for i in (0, 1):
            print('%-30s' % (name if i == 0 else '') + ''.join('%-42s' % say(r[c], i, at) for _, r in runs)
                  + (' farthest from the game: ' + ', '.join('%s %.1f' % (n, apart(game[c], r[c])) for n, r in runs[1:]) if i == 0 else ''))

if __name__ == '__main__':
    main()
