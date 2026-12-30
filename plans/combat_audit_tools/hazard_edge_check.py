"""DO MOVING HOLE, BOARD BREAK AND SHRINKING BOARD USE THE SAME EDGES AS THE BOARD'S OWN? (1) the same edge once as board shape, once cut by the hazard: does a
beetle go over it the same way? (2) the floor changes under one that stands still: sudden jumps / turns, does it fall when nothing is under it, does the floor
coming back throw it? Real edge functions (edge_fall_check.py), the hazards' own floor test (_floor_there). Run from repo root."""
import sys, ast; sys.argv = ['x', 'none']
exec(open('plans/combat_audit_tools/edge_fall_check.py', encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
P = N['physics_params']; P['CLAW_GRIP'] = 1.32
src = open(os.environ.get('BP_SRC', 'beetle_physics.py'), encoding='utf-8').read()
real = [n for n in ast.parse(src).body if (isinstance(n, ast.FunctionDef) and n.name in ('_floor_there', '_edge_near', '_floor_gone', '_bb_step', '_bb_compute_layers', 'rebuild_time'))
        or (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ('_BB_CROSS', 'HOLE_RADIUS', 'REBUILD_LAYERS_PER_SEC', 'REBUILD_MAX_TIME', 'HOLE_WANDER_RANGE', 'HOLE_SPEED', 'EDGE_NEAR_WINDOW', 'BOARD_BREAK_GAP_DURATION') for t in n.targets))]
exec(compile(ast.Module(real, []), 'real', 'exec'), N)
N['beetle_ball'] = type('B', (), {'active': False})(); N.setdefault('spawn_immunity', [0.]*4)
def ON(v): return N['_floor_there'](v[:, 0], v[:, 2])
R0 = np.hypot(np.arange(128)[:, None]-64., np.arange(128)[None]-64.); CX = np.arange(128)[:, None]-63.5+0.*R0; CZ = CX.T; FULL = R0 <= 32.
def state(floor=FULL, hole=None, bb=None, shrink=None):
    N['floor_height_np'] = np.where(floor, 0., -1000.).astype(np.float32); N.get('edge_reset', lambda: None)()
    N['hole_mode'] = hole is not None; N['hole_x'], N['hole_z'] = hole or (0., 0.)
    N['board_break_active'] = bb is not None; N['bb_mask_np'] = (np.zeros((128, 128)) if bb is None else bb).astype(np.uint8)
    N['shrink_radius'] = shrink; N['shrink_mask_np'] = ((R0 > (shrink or 999.)) & floor).astype(np.uint8)
NOW, EVENT = [{}], [None]; _drive = DRIVE
def board(kind): state(**NOW[0])
def DRIVE(b, walk):
    if EVENT[0]: EVENT[0](N['physics_frame']-START[0])
    _drive(b, walk)
START = [0]
def trip(t, x, yaw, walk=0., secs=4., ev=None, **st):
    NOW[0], EVENT[0], START[0] = st, ev, N['physics_frame']+1
    if ev and not walk: walk = 1e-9                                  # (so that DRIVE is called)
    return run(t, 'edge', LIP-x, yaw, walk, secs=secs)
def worst(R):
    """most it goes up in one step, in 0.1 s, biggest real turn in one step (deg)"""
    M = [N['_turns'](('z', p), ('x', r)) for p, r in R[:, 3:5]]; y = R[:, 1]
    turn = [math.degrees(math.acos(max(-1., min(1., (np.trace(a.T @ b)-1.)/2.)))) for a, b in zip(M, M[1:])]
    return max(0., np.diff(y).max()), max(0., (y[6:]-y[:-6]).max()) if len(y) > 7 else 0., max(turn)
H = PI/2; strip = np.abs(CX) < 9.
if __name__ == '__main__':
    print('(1) SAME EDGE, board shape against hazard: biggest difference on the way over (place in voxels, tilt in degrees)')
    for nm, a, b, x, turn in (('shrunk to 24 / board of 24', dict(floor=R0 <= 24.), dict(shrink=24.), 12., 0.), ('broken strip / same gap in the board', dict(floor=FULL & ~strip), dict(bb=FULL & strip), -22., 0.),
                              ('moving hole (still) / round pit', dict(floor=FULL & (np.hypot(CX, CZ) >= 16.)), dict(hole=(0., 0.)), -28., 0.)):
        for t in ('rhino', 'scorpion', 'giraffe', 'spider'):
            o = []
            for yaw, w in ((0., 1.), (PI, -1.), (.6, 1.)):
                A, B = trip(t, x, yaw, w, **a)[0], trip(t, x, yaw, w, **b)[0]; n = min(len(A), len(B)); o.append('%.2f / %.0f, %s' % (np.abs(A[:n, :3]-B[:n, :3]).max(), np.degrees(np.abs(A[:n, 3:5]-B[:n, 3:5]).max()), 'both fall' if A[-1, 1] < -4 and B[-1, 1] < -4 else 'both stay' if A[-1, 1] > -1 and B[-1, 1] > -1 else 'both hang' if max(A[-1, 1], B[-1, 1]) < -.9 else 'DIFFERENT END'))
            print('  %-38s %-9s forward %s | backward %s | slanted %s' % (nm, t, *o))
    print('(2) FLOOR CHANGES UNDER A BEETLE THAT STANDS STILL: how many fall, most it goes UP in one step, biggest turn in one step')
    def many(nm, make, secs):
        for t in ('rhino', 'hercules', 'scorpion', 'giraffe'):
            W, fell, n = [], 0, 0
            for x in (0., 6., 12., 18., 22.):
                for yaw in (0., 1., H, 2.5, PI):
                    st, ev = make(); R, _p = trip(t, x, yaw, secs=secs, ev=ev, **st); W.append(worst(R[8:])); n += 1; fell += R[-1, 1] < -4
            W = np.array(W); print('  %-28s %-9s fell %2d of %d | up in one step %.2f, in 0.1 s %.1f (over 2.5: %d) | turn in one step %4.1f' % (nm, t, fell, n, W[:, 0].max(), W[:, 1].max(), (W[:, 1] > 2.5).sum(), W[:, 2].max()))
    def shrinks():
        def ev(k):
            if k > 0 and k % 30 == 0: state(shrink=max(10., 32.-k//30))
        return dict(), ev
    many('board shrinks 1 per 0.5 s', shrinks, 12.)
    def hole():
        def ev(k): T = k/60*N['HOLE_SPEED']*2+4.; N['hole_x'], N['hole_z'] = 18.*math.sin(T), 18.*math.cos(T*.73)
        return dict(hole=(18.*math.sin(4.), 18.*math.cos(2.92))), ev
    many('hole wanders by (2 x speed)', hole, 8.)
    def breaks():
        m = FULL & strip; state(); lay, most = N['_bb_compute_layers'](m); gap = int(N['BOARD_BREAK_GAP_DURATION']*60)
        def ev(k):
            if k == 30: state(bb=m)
            q = (k-30-gap)//2
            if k > 30+gap and q <= most: state(bb=m & (lay > q)) if q < most else state()
        return dict(), ev
    many('board breaks, comes back', breaks, 6.)
