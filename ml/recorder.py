"""Writes down how a PERSON plays, for their ghost (ml/ghost.py). Plain numpy, used by the game (window LEARNED FIGHTER, "Record how I play"). Changes nothing in the fight.
One file per fight, from the moment both stand there until one falls. Every physics step (60 a second): see = what a brain in that place would have seen, keys = what was pressed,
poses = where both were (to play the fight back). A shorter fight than a second is thrown away."""
import glob, json, os, threading, time
import numpy as np
from ml.brain import HEADS, LATE, LONGEST, SEE_VERSION, STEPS, look, see
from ml.ghost import pressed


class Recorder:
    def __init__(self, folder):
        self.folder = folder
        os.makedirs(folder, exist_ok=True)
        self.fights, self.seconds = 0, 0.0
        for p in glob.glob(os.path.join(folder, '*.npz')):       # goes on counting after a restart
            try:
                with np.load(p) as q:
                    self.fights, self.seconds = self.fights + 1, self.seconds + len(q['keys']) / 60
            except Exception:
                pass
        self.drop()

    def drop(self):
        self.X, self.K, self.P, self.past = [], [], [], []

    def step(self, b, o, keys, stats, floor, ready, **about):
        """Once per physics step, before it: b = the person's beetle, o = the other one. ready: both are in the fight (not hovering)."""
        if not (ready and b.active and o.active):
            self.drop()
            return
        if b.is_falling or o.is_falling:
            if len(self.K) >= 60:
                self._save(1 if b.is_falling and not o.is_falling else 0 if not b.is_falling else -2, about)
            self.drop()
            return
        n = len(self.K)
        self.past = (self.past or [look(o)] * (LATE * STEPS))[-LATE * STEPS:] + [look(o)]
        last = pressed(self.K[-STEPS:]) if n >= STEPS else np.zeros(HEADS, int)
        self.X.append(see(b, self.past[0], stats, floor, last, min(n // STEPS, LONGEST // 2)))
        self.K.append(keys)
        self.P.append([(q.x, q.y, q.z, q.rotation, q.pitch, q.roll, q.horn_pitch, q.horn_yaw, q.vx, q.vy, q.vz) for q in (b, o)])

    def _save(self, end, about):
        """end: 0 the person won, 1 lost, -2 both fell at once."""
        d = dict(see=np.array(self.X, np.float32), keys=np.array(self.K, np.int16), poses=np.array(self.P, np.float32), end=end, see_version=SEE_VERSION, about=json.dumps(about))
        path = os.path.join(self.folder, time.strftime('%Y%m%d_%H%M%S') + f'_{self.fights:04}.npz')
        self.fights += 1
        self.seconds += len(self.K) / 60
        threading.Thread(target=np.savez, args=(path,), kwargs=d).start()       # (not on the game's time)


def read(folder):
    """All recorded fights -> [(see, keys, end, about)], oldest first."""
    out = []
    for p in sorted(glob.glob(os.path.join(folder, '*.npz'))):
        with np.load(p) as q:
            out.append((q['see'], q['keys'], int(q['end']), json.loads(str(q['about']))))
    return out
