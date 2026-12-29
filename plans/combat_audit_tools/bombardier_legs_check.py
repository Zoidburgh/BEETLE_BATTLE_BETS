"""Bombardier's legs while it aims, drawn like the kernel does it: gaps inside a leg, hip to body, does the foot stay, biggest move per step."""
import sys; sys.argv = ['x', 'none', 'rhino']
exec(open('plans/combat_audit_tools/eight_types_check.py', encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
b = mk('bombardier', 0., 0., 0., 5); b.is_falling = False; k = ns['_drawn_shape_key'](b); bl = k[4]
g = ns['generate_beetle_geometry'](k[1], k[2], 4, k[3], k[4], k[5], k[6], k[0]); B = np.array([q[:3] for q in g[0]], float)
cells, which = ns['_leg_cells'](b); feet = ns['_leg_joints'](b)[0]; MAX = ns['SPRAY_AIM_MAX']; slot = ns['_slot_of'](b); out = np.minimum(15, np.abs(cells[:, 2]).astype(int))
for n in (0, 2, 4): c = cells[which == n]; print('leg', n, {int(s): sorted(set(c[np.abs(c[:, 2]) == s, 1].astype(int).tolist())) for s in sorted(set(np.abs(c[:, 2])))}, 'foot', feet[n])
def turn(v, a, keep):
    x, y = v[:, 0] + bl, v[:, 1]
    return np.c_[-bl + x*math.cos(a) - y*math.sin(a), np.rint(y*math.cos(a) if keep else x*math.sin(a) + y*math.cos(a)), v[:, 2]]
def pieces(v):                               # how many lumps (corner to corner counts as joined)
    left = set(map(tuple, np.rint(v).astype(int).tolist())); n = 0
    while left:
        n += 1; go = [left.pop()]
        while go:
            p = go.pop(); near = [q for q in left if max(abs(q[i]-p[i]) for i in range(3)) <= 1]
            left -= set(near); go += near
    return n
for old in (1, 0):
    worst = [0, 0., 0., 0.]; last = None
    for a in np.linspace(-1., 1., 90):
        aim = a*MAX; ns['spray_aim'][slot] = a; T = None if old else ns['_leg_table'](b, aim); V = turn(cells, aim, True)
        W = V.copy(); E = V.copy()
        if T is not None: W[:, 1] -= T[which, out]
        if not old and a != 0.: E[:, 1] = cells[:, 1]*math.cos(aim) - ns['_leg_down'](b, aim)[0][which, out]
        D_ = turn(B, aim, False)
        for n in range(6):
            w = W[which == n]; c = cells[which == n]; hip = out[which == n] == out[which == n].min()
            worst[0] = max(worst[0], pieces(w) - pieces(c)); worst[1] = max(worst[1], np.abs(w[hip][:, None] - D_[None]).max(2).min())
            real = (c[hip][:, 0]+bl)*math.sin(aim) + c[hip][:, 1]*math.cos(aim); worst[2] = max(worst[2], np.abs(E[which == n][hip][:, 1] - real).max())
            f = np.abs(c[:, 2]) >= abs(feet[n][2]); worst[3] = max(worst[3], np.abs(w[f][:, 1] - c[f][:, 1]).max())
        if last is not None and not old: step = np.abs(E - last)[:, 1].max(); worst.append(step)
        last = E
    print('BEFORE' if old else 'NOW   ', 'extra pieces in a leg %d | hip to nearest body voxel %.1f | hip off its place on the body %.2f | foot moved %.1f' % tuple(worst[:4]), '' if old else '| most a piece moves per 1/45 of the aim %.3f' % max(worst[4:]))
for a in (-1., 1.):
    ns['spray_aim'][slot] = a; T = ns['_leg_table'](b, a*MAX); V = turn(cells, a*MAX, True); V[:, 1] -= T[which, out]; P_ = ns['_bent'](b, cells, which)
    print('aim', a, 'hit rule vs drawn: most apart %.2f' % np.abs(P_ - V).max(), '| leg 0 down by', T[0][:9])
print('BENT DOWN A SLOPE AND AIMING:')
_f, most, share, gives = ns['_leg_joints'](b); print('can give', gives[:6].round(1), 'slopes use up to', np.round(most[:6], 1)); ns['TERRAIN_ON'] = True; b._leg_way = 1
for a in (-1., 0., .5, 1.):
    o = []
    for s in (.25, .5, .75, 1.):
        b._leg_deep = share*np.array(most)[:, None]*s; b._leg_whole = np.rint(b._leg_deep); ns['spray_aim'][slot] = a; v = ns['_bent'](b, cells, which); v = np.c_[v[:, 0], np.rint(v[:, 1]), v[:, 2]]
        o.append([pieces(v[which == n]) - pieces(cells[which == n]) for n in range(6)])
    print('aim %4.1f, extra pieces per leg at 1/4 .. full bend' % a, o)
