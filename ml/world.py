"""THE FIGHT WORLD for training (plans/ml_fighter_plan.md): the game's OWN physics without window and graphics card.
Not a copy: every step is the game's own fight_step() (beetle_physics.py), made of the same parts the game's loop calls. Starting beetle_physics.py would start the game, so its plain
functions and numbers are read out of the file instead. Only what the graphics card measures is done here again: the lowest point of a beetle (_lowest), and 'do they touch'
(always answered no: then the game itself compares the drawn shapes, _drawn_touch).
World(root) = root holds beetle_physics.py, simulation.py, beetle_tuning.json (the repo or a frozen copy)."""
import ast, collections, copy, json, math, os, random, struct, sys, time
import numpy as np
from grid import *

DT = 1.0 / 60.0
SAFE = {'float', 'int', 'max', 'min', 'dict', 'set', 'list', 'range', 'deque', 'frozenset', 'abs', 'tuple', 'sorted', 'len', 'round', 'sum', 'bool', 'zip', 'enumerate'}


class _Nothing:                                  # stands for everything that draws, counts time or makes sound
    def __getattr__(s, k): return _Nothing()
    def __call__(s, *a, **k): return _Nothing()
    def __getitem__(s, k): return 0.0
    def __setitem__(s, k, v): pass


class _Ti:
    round = staticmethod(lambda x: float(math.floor(abs(x) + 0.5) * (1 if x >= 0 else -1)))
    cos, sin, sqrt, floor, f32, i32 = math.cos, math.sin, math.sqrt, math.floor, 'f32', 'i32'


def _safe(n):
    for c in ast.walk(n):
        if isinstance(c, ast.Call):
            f = c.func
            if isinstance(f, ast.Name) and f.id in SAFE:
                continue
            if isinstance(f, ast.Attribute) and (f.attr in ('ravel', 'reshape', 'astype', 'copy') or isinstance(f.value, ast.Name) and f.value.id in ('math', 'np')):
                continue
            return False
    return True


class World:
    def __init__(self, root='.', args=()):
        path = os.path.join(root, 'beetle_physics.py')
        tree = ast.parse(open(path, encoding='utf-8').read())
        g = self.g = dict(math=math, time=time, random=random, _random=random, deque=collections.deque, collections=collections, sys=type('S', (), {'argv': ['x', *args]}),
                          os=os, json=json, np=np, copy=copy, struct=struct, __file__=path, ti=_Ti, print=lambda *a, **k: None, renderer=_Nothing())
        self.skipped = []
        for n in tree.body:
            ok = (isinstance(n, ast.FunctionDef) and not n.decorator_list) or (isinstance(n, ast.ClassDef) and n.name == 'Beetle') \
                or (isinstance(n, ast.Assign) and _safe(n)) or (isinstance(n, ast.ImportFrom) and n.module == 'grid')
            if ok:
                try:
                    exec(compile(ast.Module([n], []), path, 'exec'), g)
                except Exception as e:
                    self.skipped.append((n.lineno, type(e).__name__, str(e)[:80]))
        self._simulation(root)
        window = type('W', (), {})
        for c in ('blue', 'red'):
            for k, v in dict(horn_shaft=12, horn_prong=5, back_body_height=6, body_length=12, body_width=7, leg_length=8).items():
                setattr(window, f'{c}_{k}_value', v)
        g.update(window=window, network_manager=None, _COLOR_TO_SLOT={5: 0, 6: 1, 7: 2, 8: 3}, TERRAIN_ON=False, beetle_ball=type('B', (), {'active': False})(),
                 balls=[], bomb_ball=type('B', (), {'active': False})(), _beetle_bounds_cache=None, sync_shot_holes=lambda: None,
                 beetle_pairs_touch=lambda n: [0] * 6, lowest_point_batch=self._lowest, lowest_point_kernels=[lambda *a, s=s: self._low(s, *a) for s in range(4)], _gather_cross_voxels=self._near, _pair_window_beetles=lambda *a: (0, 0, 0, 0), BOT_AI_MODE='seek')
        for k in ('floor_height_np', 'floor_height_ext_np'):
            g[k] = np.zeros((GRID_W, GRID_W), np.float32)
        for k in ('shrink_mask_np', 'bb_mask_np'):
            g[k] = np.zeros((GRID_W, GRID_W), np.uint8)
        g['_physics_timing'] = collections.defaultdict(float)
        _v, px, py = g['generate_giraffe_weevil_neck'](12, 5)      # (the joint of its neck, from the shape itself: a made-up one bent it in the wrong place)
        g.setdefault('beetle_geo', [dict(giraffe_pivot_x={None: float(px)}, giraffe_pivot_y={None: float(py)})] * 4)
        g['BEETLE_TUNING_FILE'] = os.path.join(root, 'beetle_tuning.json')
        if not g['load_beetle_tuning']():        # the user's saved weights and speeds, like the game at boot (the loader itself keeps quiet about errors)
            raise RuntimeError('beetle_tuning.json could not be loaded: ' + g['BEETLE_TUNING_FILE'])
        g['GAME_TUNING_FILE'] = os.path.join(root, 'game_tuning.json')      # (the knobs; older frozen copies have none)
        if 'load_game_tuning' in g and not g['load_game_tuning']():
            raise RuntimeError('game_tuning.json could not be loaded: ' + g['GAME_TUNING_FILE'])
        g['rebuild_horn_limit_tables']()
        self.P, self.stats, self.names = g['physics_params'], g['BEETLE_TYPE_STATS'], [s['name'] for s in g['BEETLE_TYPE_STATS']]
        assert 'fight_step' in g, 'no fight_step() in ' + path + ' (an older version: load it with its own ml/world.py)'
        self._cells = {}
        g['physics_frame'] = 1000
        self.arena('circle')

    def _simulation(self, root):
        s = dict(math=math, np=np, sys=sys, os=os)
        for n in ast.parse(open(os.path.join(root, 'simulation.py'), encoding='utf-8').read()).body:
            if (isinstance(n, ast.FunctionDef) and not n.decorator_list) or (isinstance(n, ast.Assign) and _safe(n)) or (isinstance(n, ast.ImportFrom) and n.module == 'grid'):
                try:
                    exec(compile(ast.Module([n], []), 'simulation.py', 'exec'), s)
                except Exception:
                    pass
        self.sim = type('Simulation', (), {})
        for k in ('ARENAS', 'PLAYER_VOXEL_IDS', 'terrain_height_grid', 'arena_hazard_scale', 'BEETLE_BLUE', 'BEETLE_RED', 'BEETLE_P3', 'BEETLE_P4', 'n_grid'):
            if k in s:
                setattr(self.sim, k, staticmethod(s[k]) if callable(s[k]) else s[k])
        self.sim.CURRENT_ARENA = 'circle'
        self.g['simulation'] = self.sim

    def arena(self, name):
        """circle, donut: flat round boards. Others only once their floor is checked against the game."""
        a = self.sim.ARENAS[name]
        assert name in ('circle', 'donut'), name
        i, k = np.meshgrid(np.arange(GRID_W), np.arange(GRID_W), indexing='ij')
        d = np.hypot(i - GRID_MID, k - GRID_MID)
        self.g['floor_height_np'] = np.where((d <= a['r']) & (d >= a.get('inner', -1)), 0.0, -1000.0).astype(np.float32)
        self.g['floor_height_ext_np'] = np.zeros((GRID_W, GRID_W), np.float32)
        self.sim.CURRENT_ARENA = name

    def _voxels(self, b):
        k = self.g['_drawn_shape_key'](b)
        v = self._cells.get(k)
        if v is None:
            q = self.g['generate_beetle_geometry'](k[1], k[2], 4, k[3], k[4], k[5], k[6], k[0])
            cells = []

            def collect(n):                      # body, legs, leg tips: lists in lists, down to (x, y, z, ...)
                if len(n) and not isinstance(n[0], (list, tuple, set)):
                    if len(n) >= 3:
                        cells.append(n[:3])
                else:
                    for m in n:
                        collect(m)
            for part in q[:3]:
                collect(part)
            v = self._cells[k] = np.unique(np.array(cells, float), axis=0).T
        return v

    def _lowest(self, mask, pose, xz, types, terrain, air, immune=0):
        """lowest_point_batch for flat boards: the lowest drawn row, from int(y) like the game (its voxels are not turned by the horn there either)."""
        assert not terrain, 'sloped boards: not built yet'
        out = [[9999.0, 9999.0, -1.0, 9999.0, 0.0, 0.0] for _ in range(4)]
        for s in range(4):
            if mask >> s & 1:
                out[s][0] = self._low(s, *pose[s * 4:s * 4 + 4])
        return out

    def _low(self, slot, y, rot, pit, rol, *rest):
        lx, ly, lz = self._voxels(self.g['beetles'][slot])
        c, z = math.cos(rot), math.sin(rot)
        tx, tz = lx * c - lz * z, lx * z + lz * c
        return float(np.float32(int(y) + ((tx * math.sin(pit) + ly * math.cos(pit)) * math.cos(rol) - tz * math.sin(rol)).min()))

    def _near(self, s1, s2, c, rad):
        """_gather_cross_voxels: the drawn voxels of both within rad of c, and how close middles are when they touch (2 x VOXEL_RADIUS x scale)."""
        v = [self.g['_placed_voxels'](self.g['beetles'][s]) for s in (s1, s2)]
        return (*[q[((q - np.asarray(c, float)) ** 2).sum(1) <= rad * rad] for q in v], 2.0 * 0.407 * 1.1)

    def beetle(self, slot, kind, x, z, rotation, y=None):
        b = self.g['Beetle'](x, z, rotation, 5 + slot)
        b.horn_type, b.horn_type_id = kind, self.names.index(kind)
        if y is not None:
            b.y = y
        b.save_previous_state()
        return b

    def start(self, beetles):
        g = self.g
        g['beetles'], g['active_player_count'] = beetles, len(beetles)
        for k, v in dict(hovering=False, spawn_immunity=0.0, cog_floor_y=None, edge_scramble_mult=1.0, geyser_save_t=0.0, drop_anchor=None, spray_aim=0.0, spider_aim=0.0,
                         silk_speed_net=1.0).items():
            g[k] = [v] * 4
        g['floor_cache'] = [(None, None, -1000.0)] * 4
        g['pair_collision_last'] = {}
        g['frame_inputs'] = [0] * 4
        g['silk_might_exist'] = g['spray_might_exist'] = False
        for k in ('horn_cross_sign_prev', 'horn_cross_prev_segs', '_pair_tip_blend', 'horn_cross_fire_frame'):
            if hasattr(g.get(k), 'clear'):
                g[k].clear()

    def step(self, keys):
        self.g['frame_inputs'] = list(keys) + [0] * (4 - len(keys))
        self.g['fight_step']()
