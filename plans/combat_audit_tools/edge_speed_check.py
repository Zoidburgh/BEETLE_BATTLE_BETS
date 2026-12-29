# WHAT IS LEFT OF ITS SPEED AND SPIN over the edge: walks / is shoved off (lip circle and the same board flat), drive and speed limit cut by the feet that hold, as in the
# game. Keys let go or held once it tips. BP_SRC=<source> for before / after. Run from repo root.
import sys; sys.argv=['x']
exec(open('plans/combat_audit_tools/lip_save_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
def go2(t,face,flat,held,spin=6.):
    a=_S.ARENAS['lip_circle']; keep=dict(a)
    if flat: a.update(r=31.9,lip_slope=0.)
    sn['_EDGE_DIST'].clear(); load('lip_circle'); a.clear(); a.update(keep)
    b=mk(t,20.,0.,(0.,math.pi)[face]); b.index=0; ns['beetles']=[b]; [step(b,t,0,0) for _ in range(8)]; COG(b); d=(1.,-1.)[face]; o=[]; k=None
    for s in range(260):
        fell=b.no_floor_below; h=ns['edge_scramble_mult'][0] if fell else 1.
        b.silk_speed_mult=h; ok=step(b,t,(d*h if held or k is None else 0.),0)
        if ok and not b.no_floor_below: COG(b)
        if b.no_floor_below and k is None: k=s; v0=max(.1,math.hypot(b.vx,b.vz)); b.angular_velocity=spin
        if k is not None: o.append((math.hypot(b.vx,b.vz),b.angular_velocity))
        if not ok: break
    if k is None: return '-'
    at=lambda q:o[min(q,len(o)-1)]; return 'speed %4.1f -> %4.1f after .1 s, %4.1f after .25 s, %4.1f at the end | spin %.0f -> %.1f after .1 s (%.2f s)'%(v0,at(6)[0],at(15)[0],o[-1][0],spin,at(6)[1],len(o)/60)
_ef=ns['_edge_fall']; ns.setdefault('edge_scramble_mult',[1.]*4)
def _ef2(b,dt): r=_ef(b,dt); ns['edge_scramble_mult'][0]=r; return r
ns['_edge_fall']=_ef2
for flat in(1,0):
    for t in('rhino','hercules','scorpion'):
        for face in(0,1):
            for held in(1,0): print('%-4s %-9s %-8s %-8s'%('flat' if flat else 'lip',t,'forward' if not face else 'backward','held' if held else 'let go'),go2(t,face,flat,held))
