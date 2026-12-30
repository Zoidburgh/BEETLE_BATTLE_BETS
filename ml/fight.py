"""One fight for training: what a fighter sees, its keys, what counts. Plain numpy (plans/ml_fighter_plan.md)."""
import math, random
import numpy as np
from ml.brain import *
from ml.brain import look, see
from ml.world import World

VARY_STATS = ('weight', 'accel', 'fwd', 'charge', 'turn')
VARY_RULES = ('NEW_HIT_STRENGTH', 'HIT_SLIDE', 'NEW_THROW_HEIGHT', 'NEW_LIFT_TIP')


class Fight:
    def __init__(self, root='.', vary=0.15):
        self.w, self.vary = World(root), vary
        self.rules, self.stats = dict(self.w.P), [dict(s) for s in self.w.stats]
        self.edge = self.w.sim.ARENAS['circle']['r']

    def start(self, rng, kinds=('rhino', 'rhino')):
        """Both somewhere on the board, looking anywhere. A few strengths differ from fight to fight, so no exact number can be learned by heart."""
        w, v = self.w, self.vary
        w.P.update(self.rules)
        for now, was in zip(w.stats, self.stats):
            now.update(was)
        for k in VARY_RULES:
            w.P[k] = self.rules[k] * rng.uniform(1 - v, 1 + v)
        for kind in set(kinds):
            i = w.names.index(kind)
            for k in VARY_STATS:
                w.stats[i][k] = self.stats[i][k] * rng.uniform(1 - v, 1 + v)
        while True:
            at = [(r * math.cos(a), r * math.sin(a)) for r, a in ((rng.uniform(0, self.edge * 0.7), rng.uniform(-math.pi, math.pi)) for _ in (0, 1))]
            if math.dist(*at) > 22.0:
                break
        w.start([w.beetle(i, kinds[i], *at[i], rng.uniform(-math.pi, math.pi)) for i in (0, 1)])
        self.n, self.last = 0, [np.zeros(HEADS, int), np.zeros(HEADS, int)]
        self.past = [[look(b)] * (LATE + 1) for b in self.b]
        self.poses = None
        w.g['_bot_ai_state'].clear()
        random.seed(int(rng.integers(1 << 30)))      # (today's bot rolls its dice there)

    @property
    def b(self):
        return self.w.g['beetles']

    def see(self, me):
        b, o = self.b[me], self.b[1 - me]
        return see(b, self.past[1 - me][0], [self.w.stats[q.horn_type_id] for q in (b, o)], self.w.g['floor_height_np'], self.last[me], self.n)

    def help(self, me):
        """Small help at the start of the training: near the other one, and the other one near the edge."""
        b, o = self.b[me], self.b[1 - me]
        return 0.3 * math.hypot(o.x, o.z) / self.edge + 0.2 * (1.0 - math.dist((b.x, b.z), (o.x, o.z)) / 60.0)

    def play(self, acts):
        """One decision of both ('bot' = today's bot decides, every step, like in the game). Returns None (goes on), 0 / 1 (who won) or -1 (draw)."""
        keys = [None if isinstance(a, str) else int(KEYS[np.arange(HEADS), a].sum()) for a in acts]
        for _ in range(STEPS):
            self.w.step([self.w.g['get_bot_inputs'](i) if k is None else k for i, k in enumerate(keys)])
            if self.poses is not None:
                self.poses.append([self._pose(b) for b in self.b])
            down = [b.is_falling for b in self.b]
            if any(down):
                return -1 if all(down) else down.index(False)
        self.last = [np.zeros(HEADS, int) if isinstance(a, str) else np.asarray(a) for a in acts]
        for past, b in zip(self.past, self.b):
            past.pop(0)
            past.append(look(b))
        self.n += 1
        if not all(math.isfinite(b.x + b.y + b.z + b.vx) for b in self.b):
            raise FloatingPointError('a beetle is nowhere')
        return -1 if self.n >= LONGEST else None

    def _pose(self, b):
        return (b.x, b.y, b.z, b.rotation, b.pitch, b.roll, b.horn_pitch, b.horn_yaw, b.vx, b.vy, b.vz)
