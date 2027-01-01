"""A learned fighter's head: what it sees, its keys, its brain. Plain numpy, used by the training (ml/fight.py) AND the game (Player), so both see exactly the same."""
import glob, json, math, os
import numpy as np
from grid import GRID_LAST, MID

SEE_VERSION = 1        # the list in Fight.see(): it only grows at the END, then this goes up
SEES = {1: 71}         # how many inputs each version has
STEPS = 6              # physics steps per decision: 10 decisions a second
LATE = 2               # decisions the OTHER one is seen late (0.2 s, like a person)
LONGEST = 200          # decisions per fight (20 s), then it is a draw
AFTER = 15             # decisions a winner goes on after the other one fell: it has to stay on the board itself
HEADS = 4              # drive, turn, horn up / down, horn left / right: each 0 nothing, 1, 2
KEYS = np.array([[0, 1, 2], [0, 4, 8], [0, 16, 32], [0, 64, 128]])
RAY = np.arange(1.0, 49.0, 1.5)
STATS = (('weight', 1.0), ('accel', 1.0), ('fwd', 1.0), ('charge', 1.0), ('turn', 1.0), ('tilt', 1.0), ('yaw', 1.0), ('pitch_up', 50.0), ('yaw_max', 50.0))


def load(path, part='p'):
    """The weights in a brain file. One that learned with fewer inputs gets the new ones with no effect: it plays as before and can learn to use them."""
    with np.load(path) as q:
        assert int(q['see']) <= SEE_VERSION, 'this brain sees more than the game knows: ' + path
        w = [q[f'{part}{i}'] for i in range(6)]
    more = SEES[SEE_VERSION] - len(w[0])
    if more:
        w[0] = np.vstack([w[0], np.zeros((more, w[0].shape[1]), w[0].dtype)])
    return w


def passport(path):
    """What a brain file says about where it comes from (written by ml/train.py): {} for one without."""
    with np.load(path) as q:
        return json.loads(str(q['info'])) if 'info' in q else {}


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


def look(b):
    """What the other one can see of b."""
    return (b.x, b.y, b.z, b.rotation, b.vx, b.vy, b.vz, b.pitch, b.roll, b.horn_pitch, b.horn_yaw)


def floor_ways(floor, x, z, ways):
    """How far the board goes from (x, z), each way."""
    i = np.clip((x + MID + np.outer(np.cos(ways), RAY)).astype(int), 0, GRID_LAST)
    k = np.clip((z + MID + np.outer(np.sin(ways), RAY)).astype(int), 0, GRID_LAST)
    gone = floor[i, k] < -500.0
    return np.where(gone.any(1), RAY[gone.argmax(1)], RAY[-1])


def see(b, late, stats, floor, last, n):
    """Everything b knows. late: look() of the other one LATE decisions ago, stats: BEETLE_TYPE_STATS rows (own, other), floor: height map, last: its last keys, n: decisions so far."""
    x, y, z, rot, vx, vy, vz, pit, rol, hp, hy = late
    y, vy = max(-14.0, min(16.0, y)), max(-60.0, min(60.0, vy))      # (falling to its death: no endless numbers)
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
    v = [fw / 20, sd / 20, b.vy / 20, (b.angular_velocity + getattr(b, 'turn_input_rate', 0.0)) / 5, nose, side, (b.y - 1) / 5, float(b.on_ground), b.forward_bonus, b.backward_bonus, b.horn_pitch, b.horn_yaw,
         ax / 30, az / 30, far / 30, ax / (far + 1e-6), az / (far + 1e-6), math.cos(rot - b.rotation), math.sin(rot - b.rotation), ovx / 20, ovz / 20, vy / 20, (y - 1) / 5, onose, oside, hp, hy,
         floor_ways(floor, x, z, np.array([way]))[0] / 30, n / LONGEST]
    for q in stats:
        v += [q[k] / d for k, d in STATS]
    one = np.zeros((HEADS, 3))
    one[np.arange(HEADS), last] = 1.0
    return np.concatenate([v, floor_ways(floor, b.x, b.z, b.rotation + np.arange(16) * math.pi / 8) / 30, one[:, 1:].ravel()]).astype(np.float32)


def levels(folder):
    """The learned brains to choose from, weakest first: [(path, what it says about itself, the beetles it can play)]."""
    out = []
    for path in sorted(glob.glob(os.path.join(folder, 'level_*.npz'))):
        with np.load(path) as q:
            if int(q['see']) <= SEE_VERSION:
                out.append((path, str(q['says']), tuple(str(k) for k in q['kinds']) if 'kinds' in q else ('rhino',)))
    return out


class Player:
    """A brain playing in the real game. keys(...) once per physics step."""
    def __init__(self, path):
        self.brain = Brain(load(path))
        with np.load(path) as q:
            self.after = 'after' in q                # learned to stay on the board after the other one fell
        self.foe, self.gone = None, 0
        self.rng = np.random.default_rng()
        self.rest()

    def rest(self):                              # nobody to fight: starts fresh afterwards
        self.step, self.past, self.last, self.now = 0, [], np.zeros(HEADS, int), 0

    def keys(self, b, o, stats, floor):
        if self.step % STEPS == 0:
            self.past = (self.past or [look(o)] * LATE)[-LATE:] + [look(o)]
            x = see(b, self.past[0], stats, floor, self.last, min(self.step // STEPS, LONGEST // 2))   # (no 20 s limit here: it never thinks time is running out)
            self.last = self.brain.act(x, self.rng)[0]
            self.now = int(KEYS[np.arange(HEADS), self.last].sum())
        self.step += 1
        return self.now
