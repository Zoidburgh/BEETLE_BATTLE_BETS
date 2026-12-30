"""HOW HUMAN DO THE BOTS PRESS KEYS, and do they walk off? The real bot code in a simple mock fight (walking as measured, bodies = discs) on a round board, a ring and
bridges. Key changes per second, keys held under 0.1 s, falls, time touching. BP_SRC=<source> for before / after. Run from repo root."""
import ast, math, os, random, sys, time, types, numpy as np
src = open(os.environ.get('BP_SRC', 'beetle_physics.py'), encoding='utf-8').read(); STAT = None
n = dict(math=math, random=random, time=time, np=np, BOT_AI_MODE='seek', shrink_radius=None, board_break_active=False, hole_mode=False, hovering=[False]*4, pair_collision_last={}, physics_frame=0,
         active_player_count=2, spray_charges=[1]*4, spray_cooldown=[0]*4, venom_charges=[1]*4, venom_cooldown=[0]*4, spray_aim=[0.]*4, ROTATION_SPEED=2.5, PHYSICS_TIMESTEP=1/60)
for q in ast.parse(src).body:
    names = [q.name] if isinstance(q, ast.FunctionDef) else [t.id for t in q.targets if isinstance(t, ast.Name)] if isinstance(q, ast.Assign) else []
    if any(k.startswith(('_bot_', '_get_bot', 'get_bot', '_BOT_', 'BOT_SPRAY', 'BOT_VENOM', 'BOT_FIRE', 'BOT_KEY', 'BOT_SWING', 'INPUT_')) or k in ('_wrap_pi', 'BEETLE_TYPE_STATS') for k in names) and names != ['_bot_type_choices']:
        exec(compile(ast.Module([q], []), 'bot', 'exec'), n)
n['_bot_horn_keys'] = lambda *a: 0      # (no beetle shapes here: the horn is checked by bot_duel_check.py)
X, Z = np.meshgrid(np.arange(128)-63.5, np.arange(128)-63.5, indexing='ij'); RR = np.hypot(X, Z)
BOARDS = {'round': RR <= 32, 'ring 14 wide': (RR <= 32) & (RR >= 18), 'bridge 16 wide': (np.abs(Z) < 8) & (np.abs(X) < 45), 'two pads + bridge 12': (np.hypot(np.abs(X)-32, Z) < 18) | ((np.abs(Z) < 6) & (np.abs(X) < 32)), 'cross 14': ((np.abs(Z) < 7) | (np.abs(X) < 7)) & (RR < 45)}
def fight(ok, ty, secs, seed):
    random.seed(seed); n['_bot_ai_state'].clear(); n['floor_height_np'] = np.where(ok, 0., -1000.); st = n['BEETLE_TYPE_STATS'][ty]; r = 25.
    def new(i): return types.SimpleNamespace(x=(-r, r)[i], z=0., y=1., vx=0., vz=0., rotation=(0., math.pi)[i], active=True, is_falling=False, horn_type_id=ty, air_no_traction=False, pitch=0., roll=0., hold=0., no_floor_below=False, _turn_rate=2.5)
    B = [new(0), new(1)]; n['beetles'] = B; K = [[], []]; falls = touch = 0
    for s in range(secs*60):
        n['physics_frame'] = s; d = math.hypot(B[0].x-B[1].x, B[0].z-B[1].z); n['pair_collision_last'][(0, 1)] = int(d < 19); touch += d < 19; I = [n['get_bot_inputs'](i) for i in (0, 1)]
        for i, b in enumerate(B):
            q = I[i]
            for t_, keys, ch in ((5, 48, n['spray_charges']), (3, 128, n['venom_charges'])):      # a shot uses the charge up, 3 s to the next
                if ty == t_: b.load = 180 if ch[i] and q & keys else max(0, getattr(b, 'load', 0)-1); ch[i] = int(b.load == 0)
            K[i].append(q); f = (q & 1)-(q >> 1 & 1); t = (q >> 3 & 1)-(q >> 2 & 1); b._turn_rate = 2.5*st['turn']*(1. if f else 1.3); b.rotation += t*b._turn_rate/60
            b.hold = b.hold+1/60 if f > 0 else 0.; top = 12.5*st['fwd']*(1+min(st['charge'], b.hold/2/st['ramp_time']*st['charge'])) if f > 0 else 7*st['back']
            b.vx = .88*b.vx+.12*f*top*math.cos(b.rotation); b.vz = .88*b.vz+.12*f*top*math.sin(b.rotation); b.x += b.vx/60; b.z += b.vz/60
        if d < 18:
            ux, uz = (B[0].x-B[1].x)/max(d, .1), (B[0].z-B[1].z)/max(d, .1); p = (18-d)/2; B[0].x += ux*p; B[0].z += uz*p; B[1].x -= ux*p; B[1].z -= uz*p
        for i, b in enumerate(B):
            if not ok[min(127, max(0, int(b.x+64))), min(127, max(0, int(b.z+64)))]: falls += 1; B[i] = new(i); n['_bot_ai_state'].pop(i, None)
    return K, falls, touch/secs/60
if __name__ == '__main__':
    for nm, ok in BOARDS.items():
        for ty, tn in ((0, 'rhino'), (5, 'bombardier'), (3, 'scorpion')):
            o, F, C, T = {}, 0, 0, 0
            for seed in range(4):
                Ks, f, c = fight(ok, ty, 40, seed); F += f; C += c/4
                for k in Ks:
                    k = np.array(k)
                    for g, m in (('drive', 3), ('turn', 12), ('horn', 240)):
                        ch = np.nonzero(np.diff(k & m))[0]; runs = np.diff(np.r_[-1, ch, len(k)-1]); o.setdefault(g, []).append((len(ch)*60/len(k), np.histogram(ch, bins=np.arange(0, len(k)+1, 60))[0].max(), 100*(runs < 4).mean()))
            print('%-21s %-10s' % (nm, tn), ' | '.join('%s %4.1f/s, worst second %2d, held < 4 steps %2.0f%%' % (g, np.mean([q[0] for q in v]), max(q[1] for q in v), np.mean([q[2] for q in v])) for g, v in o.items()), '| fell %d in %d s | touching %2.0f%%' % (F, 4*40, 100*C))
