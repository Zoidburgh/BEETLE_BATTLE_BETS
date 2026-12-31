"""THE FIGHT WORLD for training (plans/ml_fighter_plan.md): the game's OWN physics without window and graphics card.
Not a copy of the main loop: the blocks that make a fight are cut out of the game's `while accumulator >= PHYSICS_TIMESTEP` loop and run as they are, so a change in
the game is a change here. If a block cannot be found any more, loading stops with an error: then look at BLOCKS. Only what the graphics card measures is done here again
(Kernels below): the lowest point of a beetle, and 'do they touch' (always answered no: then the game itself compares the drawn shapes, _drawn_touch).
World(root) = root holds beetle_physics.py, simulation.py, beetle_tuning.json (the repo or a frozen copy)."""
import ast, collections, copy, json, math, os, random, struct, sys, time
import numpy as np

DT = 1.0 / 60.0
# (how the statement starts, a text only that block has), in the order the loop runs them
BLOCKS = [
    ('for _slot in range(active_player_count):', 'save_previous_state()'), ('for _ais in range(4):', 'spray_aim'),
    ('_damp_cap =', ''), ('apply_weight_to_beetles()', ''), ('for _ob in beetles', '_own_v0'),
    ('for slot in range(active_player_count):', 'beetle._walks = None'), ('on_ice =', ''), ('balls_on_ice =', ''),
    ('for _slot in range(active_player_count):', '_spin_about_weight('), ('POINT_OF_NO_RETURN =', ''), ('if EDGE_FALL_SLIDE:', ''),
    ('for slot in range(active_player_count):', 'geyser_save_t[slot] <= 0.0'), ('floor_y_by_slot =', ''), ('_lp_slots =', ''),
    ('for slot in range(active_player_count):', 'terrain_support('), ('_lp_vals =', ''), ('_lp_clear =', ''), ('if len(_lp_slots) >= 2', 'lowest_point_batch('),
    ('for slot in range(active_player_count):', 'MAX_FLOOR_CORRECTION'), ('_tip_scanned =', ''), ('for _slot in range(active_player_count):', 'spawn_immunity[_slot] -='),
    ('for slot in range(active_player_count):', 'b.no_floor_below = floor_y_by_slot'), ('if _new_edges():', '_edge_floor('), ('_glide_before =', ''), ('for _hb in beetles', 'in_horn_collision'),
    ('if physics_frame > 30:', 'beetle_pairs_touch('), ('for _gs in range(active_player_count):', '_hit_glide_step('), ('physics_frame +=', '')]
# ALARM: everything else in the loop, looked through by hand (2027-01-01): none of it moves a beetle in a fight without hazards, ball and weapons. A piece that is in neither list stops the
# loading: decide whether it matters for a fight, then put it into BLOCKS (the training runs it) or in here (it does not).
LEFT_OUT = [
    # clock, counters, online
    ('_t_', ''), ('_hz_now =', ''), ('_physics_timing[', ''), ('_bp0_s', ''), ('accumulator -=', ''), ('physics_iterations_this_frame +=', ''), ('input_buffer.advance_frame()', ''),
    ('if physics_iterations_this_frame >=', ''), ('if game_state == GAME_STATE_ONLINE_PLAY', ''), ('is_host_or_local =', ''), ('if is_host_or_local:', ''), ('g = globals()', ''),
    # ball and bomb
    ('for _mb_ball in balls', ''), ('for _pb in balls', ''), ('for _rb in balls', ''), ('_bb_list =', ''), ('if len(_bb_list)', ''), ('_ball_close =', ''), ('if beetle_ball.active:', ''),
    ('if ball_dust_cooldown', ''), ('if any(_b.active and not _b.has_exploded', ''), ("if g['goal_scored_by']", ''), ('if BALL_TRACE', ''), ('if bomb_mode:', ''), ('tick_blast_waves(', ''),
    # hazards and arenas
    ('if ice_mode:', ''), ('if hole_mode:', ''), ('if tornado_mode:', ''), ('if sandstorm_mode:', ''), ('if ufo_mode', ''), ('if comet_mode:', ''), ('if comet_shove_effects:', ''),
    ('if mine_mode', ''), ('if (geyser_mode', ''), ('if board_break_mode', ''), ('if (shrink_mode', ''), ('if arena_transition_active:', ''), ('update_pending_arena_switch(', ''),
    # weapons
    ('for _ws in range(active_player_count):', 'spray_cooldown[_ws]'), ('if spray_might_exist:', ''), ('if silk_might_exist:', ''),
    # death, coming back, crumbs (a training fight ends at the fall)
    ('if simulation.num_debris', ''), ('FALL_DEATH_Y =', ''), ('EXPLOSION_', ''), ('TOTAL_PARTICLES =', ''), ('PARTICLES_PER_FRAME =', ''),
    ('for slot in range(active_player_count):', 'b.explosion_delay = EXPLOSION_DELAY'), ('for slot in range(active_player_count):', 'hover_spin_dir ='), ('def _downwash_push_others(', ''),
    ('for slot in range(active_player_count):', '_anc = drop_anchor[slot]'), ('for slot in range(active_player_count):', '_spawn_air_step(')]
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
        self.source = open(path, encoding='utf-8').read()
        tree = ast.parse(self.source)
        g = self.g = dict(math=math, time=time, random=random, _random=random, deque=collections.deque, collections=collections, sys=type('S', (), {'argv': ['x', *args]}),
                          os=os, json=json, np=np, copy=copy, struct=struct, __file__=path, ti=_Ti, print=lambda *a, **k: None, renderer=_Nothing())
        self.skipped = []
        for n in tree.body:
            ok = (isinstance(n, ast.FunctionDef) and not n.decorator_list) or (isinstance(n, ast.ClassDef) and n.name == 'Beetle') \
                or (isinstance(n, ast.Assign) and _safe(n))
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
                 balls=[], bomb_ball=type('B', (), {'active': False})(), _beetle_bounds_cache=None, _sync_exact_contact=lambda: None, sync_shot_holes=lambda: None,
                 beetle_pairs_touch=lambda n: [0] * 6, lowest_point_batch=self._lowest, lowest_point_kernels=[lambda *a, s=s: self._low(s, *a) for s in range(4)], _gather_cross_voxels=self._near, _pair_window_beetles=lambda *a: (0, 0, 0, 0), BOT_AI_MODE='seek')
        for k in ('floor_height_np', 'floor_height_ext_np'):
            g[k] = np.zeros((128, 128), np.float32)
        for k in ('shrink_mask_np', 'bb_mask_np'):
            g[k] = np.zeros((128, 128), np.uint8)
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
        self._loop(tree, path)
        self._cells = {}
        g['physics_frame'] = 1000
        self.arena('circle')

    def _loop(self, tree, path):
        lines = self.source.splitlines()
        loops = [n for n in ast.walk(tree) if isinstance(n, ast.While) and 'accumulator >= PHYSICS_TIMESTEP' in ast.unparse(n.test)]
        assert len(loops) == 1, 'the game loop was not found'
        body, at, take = loops[0].body, 0, []
        for start, has in BLOCKS:
            hit = [i for i in range(at, len(body)) if lines[body[i].lineno - 1].strip().startswith(start)
                   and has in '\n'.join(lines[body[i].lineno - 1:body[i].end_lineno])]
            assert hit, f'the game loop changed: no block "{start} ... {has}" any more, look at BLOCKS in ml/world.py'
            at = hit[0] + 1
            take.append(body[hit[0]])
        new = []
        for n in body:
            text = '\n'.join(lines[n.lineno - 1:n.end_lineno])
            if not any(n is t for t in take) and not any(text.strip().startswith(start) and has in text for start, has in LEFT_OUT):
                new.append(f'  line {n.lineno}: {lines[n.lineno - 1].strip()[:110]}')
        if new:
            raise RuntimeError('ALARM: the game step has pieces the training does not know. Does it matter for a fight? Yes: into BLOCKS, no: into LEFT_OUT (ml/world.py)\n' + '\n'.join(new))
        self.step_code = compile(ast.Module(take, []), path, 'exec')

    def _simulation(self, root):
        s = dict(math=math, np=np, sys=sys, os=os)
        for n in ast.parse(open(os.path.join(root, 'simulation.py'), encoding='utf-8').read()).body:
            if (isinstance(n, ast.FunctionDef) and not n.decorator_list) or (isinstance(n, ast.Assign) and _safe(n)):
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
        i, k = np.meshgrid(np.arange(128), np.arange(128), indexing='ij')
        d = np.hypot(i - 64, k - 64)
        self.g['floor_height_np'] = np.where((d <= a['r']) & (d >= a.get('inner', -1)), 0.0, -1000.0).astype(np.float32)
        self.g['floor_height_ext_np'] = np.zeros((128, 128), np.float32)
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
        for k, v in dict(hovering=False, spawn_immunity=0.0, cog_floor_y=None, edge_scramble_mult=1.0, edge_lip_time=0.0, geyser_save_t=0.0, drop_anchor=None, spray_aim=0.0, spider_aim=0.0,
                         edge_noenter_total=0.0, edge_hardfloor_total=0.0, edge_hardfloor_prev=False, silk_speed_net=1.0).items():
            g[k] = [v] * 4
        g['edge_tip_cog_py'] = [(0.0, 0.0, 0.0)] * 4
        g['floor_cache'] = [(None, None, -1000.0)] * 4
        g['pair_collision_last'] = {}
        g['frame_inputs'] = [0] * 4
        g['silk_might_exist'] = g['spray_might_exist'] = False
        for k in ('horn_cross_sign_prev', 'horn_cross_prev_segs', '_pair_tip_blend', 'horn_cross_fire_frame'):
            if hasattr(g.get(k), 'clear'):
                g[k].clear()

    def step(self, keys):
        self.g['frame_inputs'] = list(keys) + [0] * (4 - len(keys))
        exec(self.step_code, self.g)
