"""One fight for training: what a fighter sees, its keys, what counts. Plain numpy (plans/ml_fighter_plan.md)."""
import math, random
import numpy as np
from ml.brain import *
from ml.brain import look, see
from ml.world import World

VARY_STATS = ('weight', 'accel', 'fwd', 'charge', 'turn')
VARY_RULES = ('NEW_HIT_STRENGTH', 'HIT_SLIDE', 'NEW_THROW_HEIGHT', 'NEW_LIFT_TIP')

# Practice partners with other stats: 'rhino+heavy' as a kind. Times the saved tuning, only in the memory of the training. (Stats belong to the type: not in a fight against its own type.)
# Measured on the rhino (2027-01-01), normal / heavy / light: speed after 1.8 s 28 / 24 / 33, turn in 1 s 199 / 166 / 241 deg, speed when the stag hits it 22.4 / 20.0 / 24.2, speed its charge gives the stag
# 16.2 / 16.7 / 15.1. Weight alone made the heavy one weak (slow, 14.3): it needs the legs to carry it.
SETUPS = {'heavy': dict(weight=1.5, accel=1.5, fwd=0.85, turn=0.85), 'light': dict(weight=0.7, accel=0.8, fwd=1.2, turn=1.2)}


class Fight:
    def __init__(self, root='.', vary=0.15):
        self.w, self.vary = World(root), vary
        self.rules, self.stats = dict(self.w.P), [dict(s) for s in self.w.stats]
        self.edge = self.w.sim.ARENAS['circle']['r']

    def start(self, rng, kinds=('rhino', 'rhino')):
        """Both somewhere on the board, looking anywhere. A few strengths differ from fight to fight, so no exact number can be learned by heart."""
        w, v = self.w, self.vary
        kinds, setups = zip(*[k.partition('+')[::2] for k in kinds])
        assert not any(setups) or kinds[0] != kinds[1], 'a setup needs two different types'
        w.P.update(self.rules)
        for now, was in zip(w.stats, self.stats):
            now.update(was)
        for k in VARY_RULES:
            w.P[k] = self.rules[k] * rng.uniform(1 - v, 1 + v)
        for kind, setup in dict.fromkeys(zip(kinds, setups)):        # (not a set: its order differs from process to process)
            i = w.names.index(kind)
            for k in VARY_STATS:
                w.stats[i][k] = self.stats[i][k] * SETUPS.get(setup, {}).get(k, 1.0) * rng.uniform(1 - v, 1 + v)
        while True:
            at = [(r * math.cos(a), r * math.sin(a)) for r, a in ((rng.uniform(0, self.edge * 0.7), rng.uniform(-math.pi, math.pi)) for _ in (0, 1))]
            if math.dist(*at) > 22.0:
                break
        w.start([w.beetle(i, kinds[i], *at[i], rng.uniform(-math.pi, math.pi)) for i in (0, 1)])
        self.fell = self.until = None            # who fell first; the other one goes on until then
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
        return 0.3 * min(1.2, math.hypot(o.x, o.z) / self.edge) + 0.2 * (1.0 - min(1.0, math.dist((b.x, b.z), (o.x, o.z)) / 60.0))

    def play(self, acts):
        """One decision of both ('bot' = today's bot decides, every step, like in the game). 
        Returns None (goes on), 0 / 1 (who won: it stayed on the board for AFTER decisions more), -1 (nobody fell in time) or -2 (both fell)."""
        keys = [None if isinstance(a, str) else int(KEYS[np.arange(HEADS), a].sum()) for a in acts]
        for _ in range(STEPS):
            self.w.step([0 if i == self.fell else self.w.g['get_bot_inputs'](i) if k is None else k for i, k in enumerate(keys)])
            if self.poses is not None:
                self.poses.append([self._pose(b) for b in self.b])
            down = [b.is_falling for b in self.b]
            if all(down):
                return -2
            if any(down) and self.fell is None:
                self.fell, self.until = down.index(True), self.n + 1 + AFTER
        self.last = [np.zeros(HEADS, int) if isinstance(a, str) else np.asarray(a) for a in acts]
        for past, b in zip(self.past, self.b):
            past.pop(0)
            past.append(look(b))
        self.n += 1
        if not all(math.isfinite(b.x + b.y + b.z + b.vx) for b in self.b):
            raise FloatingPointError('a beetle is nowhere')
        if self.fell is not None:
            return 1 - self.fell if self.n >= self.until else None
        return -1 if self.n >= LONGEST else None

    def _pose(self, b):
        return (b.x, b.y, b.z, b.rotation, b.pitch, b.roll, b.horn_pitch, b.horn_yaw, b.vx, b.vy, b.vz)
