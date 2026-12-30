"""One fight for training: what a fighter sees, its keys, what counts. Plain numpy (plans/ml_fighter_plan.md)."""
import math, random
import numpy as np
from ml.world import World

SEE_VERSION = 1        # the list in Fight.see(): it only grows at the END, then this goes up
STEPS = 6              # physics steps per decision: 10 decisions a second
LATE = 2               # decisions the OTHER one is seen late (0.2 s, like a person)
LONGEST = 200          # decisions per fight (20 s), then it is a draw
HEADS = 4              # drive, turn, horn up / down, horn left / right: each 0 nothing, 1, 2
KEYS = np.array([[0, 1, 2], [0, 4, 8], [0, 16, 32], [0, 64, 128]])
RAY = np.arange(1.0, 49.0, 1.5)
STATS = (('weight', 1.0), ('accel', 1.0), ('fwd', 1.0), ('charge', 1.0), ('turn', 1.0), ('tilt', 1.0), ('yaw', 1.0), ('pitch_up', 50.0), ('yaw_max', 50.0))
VARY_STATS = ('weight', 'accel', 'fwd', 'charge', 'turn')
VARY_RULES = ('NEW_HIT_STRENGTH', 'HIT_SLIDE', 'NEW_THROW_HEIGHT', 'NEW_LIFT_TIP')


class Brain:
    """tanh layers in numpy. weights: [W, b, W, b, ...], last layer = 3 numbers per head."""
    def __init__(self, weights):
        self.w = [np.asarray(q, np.float32) for q in weights]

    def out(self, x):
        for i in range(0, len(self.w) - 2, 2):
            x = np.tanh(x @ self.w[i] + self.w[i + 1])
        return x @ self.w[-2] + self.w[-1]

    def act(self, x, rng):
        z = self.out(x).reshape(HEADS, 3)
        z = z - z.max(1, keepdims=True)
        p = np.exp(z)
        p /= p.sum(1, keepdims=True)
        a = (p.cumsum(1) < rng.random((HEADS, 1))).sum(1).clip(0, 2)
        return a, float(np.log(p[np.arange(HEADS), a] + 1e-9).sum())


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
        self.past = [[self._look(b)] * (LATE + 1) for b in self.b]
        self.poses = None
        w.g['_bot_ai_state'].clear()
        random.seed(int(rng.integers(1 << 30)))      # (today's bot rolls its dice there)

    @property
    def b(self):
        return self.w.g['beetles']

    def _look(self, b):                          # what the other one can see of b
        return (b.x, b.y, b.z, b.rotation, b.vx, b.vy, b.vz, b.pitch, b.roll, b.horn_pitch, b.horn_yaw)

    def _floor(self, x, z, ways):
        """How far the board goes from (x, z), each way."""
        i = np.clip((x + 64.0 + np.outer(np.cos(ways), RAY)).astype(int), 0, 127)
        k = np.clip((z + 64.0 + np.outer(np.sin(ways), RAY)).astype(int), 0, 127)
        gone = self.w.g['floor_height_np'][i, k] < -500.0
        return np.where(gone.any(1), RAY[gone.argmax(1)], RAY[-1])

    def see(self, me):
        b = self.b[me]
        x, y, z, rot, vx, vy, vz, pit, rol, hp, hy = self.past[1 - me][0]
        c, s = math.cos(b.rotation), math.sin(b.rotation)

        def mine(px, pz):                        # world -> as seen from me: ahead, to the right
            return px * c + pz * s, -px * s + pz * c
        fw, sd = mine(b.vx, b.vz)
        nose, side = mine(b.pitch, -b.roll)      # (tilts are along the world's axes)
        ax, az = mine(x - b.x, z - b.z)
        far = math.hypot(ax, az)
        ovx, ovz = mine(vx, vz)
        onose, oside = mine(pit, -rol)
        way = math.atan2(z - b.z, x - b.x)
        st = [self.w.stats[q.horn_type_id] for q in (b, self.b[1 - me])]
        v = [fw / 20, sd / 20, b.vy / 20, (b.angular_velocity + getattr(b, 'turn_input_rate', 0.0)) / 5, nose, side, (b.y - 1) / 5, float(b.on_ground), b.forward_bonus, b.backward_bonus, b.horn_pitch, b.horn_yaw,
             ax / 30, az / 30, far / 30, ax / (far + 1e-6), az / (far + 1e-6), math.cos(rot - b.rotation), math.sin(rot - b.rotation), ovx / 20, ovz / 20, vy / 20, (y - 1) / 5, onose, oside, hp, hy,
             self._floor(x, z, np.array([way]))[0] / 30, self.n / LONGEST]
        for q in st:
            v += [q[k] / d for k, d in STATS]
        one = np.zeros((HEADS, 3))
        one[np.arange(HEADS), self.last[me]] = 1.0
        return np.concatenate([v, self._floor(b.x, b.z, b.rotation + np.arange(16) * math.pi / 8) / 30, one[:, 1:].ravel()]).astype(np.float32)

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
            past.append(self._look(b))
        self.n += 1
        if not all(math.isfinite(b.x + b.y + b.z + b.vx) for b in self.b):
            raise FloatingPointError('a beetle is nowhere')
        return -1 if self.n >= LONGEST else None

    def _pose(self, b):
        return (b.x, b.y, b.z, b.rotation, b.pitch, b.roll, b.horn_pitch, b.horn_yaw, b.vx, b.vy, b.vz)
