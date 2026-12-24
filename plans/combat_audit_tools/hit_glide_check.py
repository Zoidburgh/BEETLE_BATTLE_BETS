# args: tools-dir seed. Real glide code on sim fights: drawn vs real jumps, lag, physics untouched, cost.
import sys,warnings,time as TT; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
hd=open(sys.argv[1]+'/hit_power_fights.py').read(); a0=hd.index('def contact('); a1=hd.index('for k in(KK,)')
cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[a0:a1]); sbc=bc
snap,step=ns['_hit_glide_snapshot'],ns['_hit_glide_step']; G,GP=ns['hit_glide'],ns['hit_glide_prev']; cost=[]; REC=[]
def bc(a,b,p,**k):
    TB.on=False; s=[snap(a),snap(b)]; TB.on=True
    sbc(a,b,p,**k); TB.on=False; t0=TT.perf_counter()
    for i,q in enumerate((a,b)): step(q,i,s[i])
    cost.append((TT.perf_counter()-t0)*1e3)
    REC.append([[(q.x,q.y,q.z),(q.prev_x,q.prev_y,q.prev_z),tuple(G[i]),tuple(GP[i])] for i,q in enumerate((a,b))])
    TB.on=True
def run(keep):
    P['HIT_GLIDE']=keep; rng=np.random.default_rng(int(sys.argv[2])); out=[]
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    ns['physics_frame']=0
    for m in('ram','lift','both'):
        for ta in TID:
            for i in range(3):
                ns['physics_frame']+=100; REC.clear()
                for g in G+GP: g[:]=[0.,0.,0.]
                fight(rng,ta,'rhino',m,55); out.append(np.array(REC))
    return out
R={k:run(k) for k in(0.,.6,.8)}
for k,F in R.items():
    same=all(np.array_equal(x[:,:,0],y[:,:,0]) for x,y in zip(F,R[0.]))
    d=np.concatenate([np.linalg.norm(np.diff(f[:,:,0]+f[:,:,2],axis=0),axis=2).ravel() for f in F])
    ac=np.concatenate([np.linalg.norm(np.diff(f[:,:,0]+f[:,:,2],n=2,axis=0),axis=2).ravel() for f in F])
    seam=max(np.abs((f[1:,:,1]+f[1:,:,3])-(f[:-1,:,0]+f[:-1,:,2]))[:,:,[0,2]].max() for f in F)
    lag=np.concatenate([np.linalg.norm(f[:,:,2],axis=2).ravel() for f in F])
    print('glide',k,'| physics same as off:',same,'| drawn steps >0.5:',(d>.5).sum(),'>0.8:',(d>.8).sum(),'max',d.max().round(2),'| sudden change p99/max',np.percentile(ac,99).round(2),ac.max().round(2),'| lag >0.1 on',round(100*(lag>.1).mean(),1),'% of steps, max',lag.max().round(2),'| seam x/z',round(float(seam),4))
print('cost of 2 glide steps ms: mean',round(float(np.mean(cost)),4),'p99',round(float(np.percentile(cost,99)),4))
