"""Same random fights with REAL_SHAPES 0 / 1 / 2: how far and high victims go, how deep the drawn beetles overlap, jerks."""
import sys,collections; T='plans/combat_audit_tools'; sys.argv=['x',T]
exec(open(T+'/sim.py').read().replace("TID={'rhino':0,'stag':1,'hercules':2}","TID={'rhino':0,'stag':1,'hercules':2,'atlas':4}").replace("open(sys.argv[1]+'/h.py')","open('plans/combat_audit_tools/h.py')"))
_v0=vox
def vox(b):    # atlas: only the middle horn turns
    if b.horn_type!='atlas': return _v0(b)
    B0,L=GEO['atlas']; h=(B0[:,0]>=3)&(abs(B0[:,2])<=1.5); X=B0.copy(); c,s=math.cos(b.horn_pitch),math.sin(b.horn_pitch); rx,ry=X[h,0]-3,X[h,1]-2; X[h,0]=rx*c-ry*s+3; X[h,1]=rnd(rx*s+ry*c+2)
    GEO['atlas']=(X,L); hp=b.horn_pitch; b.horn_pitch=0.
    try: return _v0(b)
    finally: GEO['atlas']=(B0,L); b.horn_pitch=hp
ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4
for grp,ok in(('no atlas',lambda a,v:'atlas' not in(a,v)),('with atlas',lambda a,v:'atlas' in(a,v))):
    for rs in(0.,1.,2.):
        P['REAL_SHAPES']=rs; rng=np.random.default_rng(11); far=[];up=[];hits=0;n=0;err=0;ov=[];pop=[];spin=[]
        for mode in('ram','lift','both'):
            for ta in TID:
                for tv in TID:
                    if not ok(ta,tv): continue
                    for k in range(8):
                        seed=int(rng.integers(1<<30))
                        try: rows,a,v=fight(np.random.default_rng(seed),ta,tv,mode,65)
                        except Exception as e: err+=1; last=repr(e); continue
                        n+=1; c=[r['c'] for r in rows]; hits+=any(c)
                        if not any(c): continue
                        q=np.array([r['v'] for r in rows]); far.append(np.hypot(*(q[-1]-q[0])[[0,2]])); up.append(q[:,1].max()-q[0,1]); d=np.hypot(*np.diff(q[:,[0,2]],axis=0).T); pop.append(np.abs(np.diff(d)).max()); spin.append(max(abs(np.diff([r['rot'] for r in rows])))*57.3)
                        ov.append(np.mean([len({tuple(p) for p in r['ovl']}) if 'ovl' in r else (r['pack'][3] if r['pack'] else 0) for r in rows]))
        print(f"{grp:10s} shapes {rs:.0f}: fights {n} hit {hits} errors {err} | victim moved {np.mean(far):.1f} (p90 {np.percentile(far,90):.1f}) up {np.mean(up):.1f} (p90 {np.percentile(up,90):.1f}) | contact size {np.mean(ov):.1f} | worst speed jump p50/p90 {np.percentile(pop,50):.2f}/{np.percentile(pop,90):.2f} | fastest spin/step p50/p90 {np.percentile(spin,50):.1f}/{np.percentile(spin,90):.1f}"+(' '+last if err else ''),flush=True)
