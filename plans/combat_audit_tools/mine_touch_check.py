# Landmine trigger: real voxels (_touches_mine) against the old rule (body strip 3.5 wide / center within 8), every spot around each beetle. Run from repo root.
import time
exec(open('plans/combat_audit_tools/bomb_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
import numpy as np
T=N['_touches_mine']; cells=np.array([c[:3] for c in G('MINE_SHAPE')],float); OY=int(G('RENDER_Y_OFFSET')); N['_mine_cells']=cells
if __name__=='__main__':
    for t in ('rhino','hercules','stag','scorpion','atlas','spider','bombardier'):
        for lab,h,pitch in (('stands',0.,0.),('nose down',0.,-.35)):
            b=beetle(t,0.,0.,0.); b.pitch=pitch; b.y+=h
            v=N['_placed_voxels'](b,True)
            if pitch: b.y+=1.-v[:,1].min(); v=N['_placed_voxels'](b,True)
            g=np.rint(v); n=dict(both=0,missed=0,early=0); wrong=0; far=0.
            for gx in range(-26,27):
                for gz in range(-26,27):
                    m=dict(gx=gx+64,gy=OY+1,gz=gz+64,x=gx+.5,z=gz+.5)
                    drawn=bool((np.abs(g[:,None]-(cells+(gx,1.,gz))[None])<.5).all(2).any())     # share a cell = clip
                    new=T(b,m); d2=m['x']**2+m['z']**2
                    old=max(abs(m['x'])-5.5,0)**2+m['z']**2<12.25
                    wrong+=drawn and not new
                    if new and not old: n['missed']+=1; far=max(far,d2**.5)
                    if old and not new: n['early']+=1
                    if old and new: n['both']+=1
            t0=time.perf_counter()
            for i in range(200): b._posed=None; T(b,m2:=dict(gx=70,gy=OY+1,gz=66))
            print('%-10s %-9s both %3d | only new (old strip missed) %3d up to %4.1f from the middle | only old (no touch) %3d | overlaps drawn but no boom %d | %.2f ms'%(t,lab,n['both'],n['missed'],far,n['early'],wrong,(time.perf_counter()-t0)*5))
    for r in (5.,):
        b=ball_(0.,0.); print('ball radius %.1f y %.1f goes off with its middle this far away:'%(b.radius,b.y),max(x for x in range(0,12) if T(b,dict(gx=x+64,gy=OY+1,gz=64))))
    print('driving straight over it: how far off the middle line it still goes off | spots farther than 8 from the middle where only the new one can see it')
    for t in ('rhino','hercules','stag','scorpion','atlas','spider','bombardier'):
        b=beetle(t,0.,0.,0.); hit={gz:[gx for gx in range(-28,29) if T(b,dict(gx=gx+64,gy=OY+1,gz=gz+64))] for gz in range(-20,21)}
        ok=[z for z in hit if hit[z]]; print('  %-10s %d..%d, gaps in between: %s | %d'%(t,min(ok),max(ok),[z for z in range(min(ok),max(ok)) if z not in ok],
            sum((gx+.5)**2+(gz+.5)**2>64 and max(abs(gx+.5)-5.5,0)**2+(gz+.5)**2>=12.25 for gz in hit for gx in hit[gz])))
