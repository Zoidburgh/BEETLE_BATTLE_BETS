import sys,collections; sys.argv=[sys.argv[0],sys.argv[1]]
exec(open(sys.argv[1]+'/sim.py').read())
import time as T
rng=np.random.default_rng(3); cs=ns['collision_stats']; t0=T.time()
KEY=('x','y','z','rotation','pitch','roll','horn_pitch')
def snap(b): return {k:getattr(b,k) for k in KEY}
def hv(b):  # horn voxels, exact (unsnapped cells + frac = drawn)
    A=vox(b)+frac(b); th=b.rotation; f=(A[:,0]-b.x)*math.cos(th)+(A[:,2]-b.z)*math.sin(th); return A[f>4]
def mind(a,b):
    A,B=hv(a),hv(b)
    return 9 if len(A)==0 or len(B)==0 else math.sqrt(((A[:,None]-B[None])**2).sum(2).min())
fires=0; real=0; dists=[]; steps=0; disp=[]; tips=[]
types=list(TID)
while T.time()-t0<95:
    ta,tb=rng.choice(types,2); d=rng.uniform(20,34)
    a=mk(ta,0,0,rng.uniform(-.9,.9),5); b=mk(tb,d,0,PI+rng.uniform(-.9,.9),6)
    for k in('horn_cross_sign_prev','horn_cross_fire_frame'): ns[k].clear()
    wa,wb=rng.uniform(-4.2,4.2,2); ha,hb=rng.choice([-2,0,2],2); va,vb=rng.uniform(-4,14,2)
    for s in range(26):
        ns['physics_frame']+=1; steps+=1; pa,pb=snap(a),snap(b)
        for q,w,h,vv in((a,wa,ha,va),(b,wb,hb,vb)):
            q.save_previous_state(); q.rotation+=w*DT; q.horn_pitch=max(-.08,min(.8,q.horn_pitch+h*DT)); q.x+=vv*DT*math.cos(q.rotation); q.z+=vv*DT*math.sin(q.rotation)
        na,nb=snap(a),snap(b)
        if math.hypot(a.x-b.x,a.z-b.z)<14: break
        pack,_,_,_=contact(a,b)
        f0=cs.get('horn_crossing_fires',0)
        if pack is None:
            bc(a,b,P,precomputed_collision=0)
        else: break_=1
        if cs.get('horn_crossing_fires',0)>f0:
            fires+=1; disp.append(math.hypot((a.x-na['x'])-(b.x-nb['x']),(a.z-na['z'])-(b.z-nb['z'])))
            m=9
            for u in np.linspace(0,1,9):
                for q,p,n in((a,pa,na),(b,pb,nb)):
                    for k in KEY: setattr(q,k,p[k]+(n[k]-p[k])*u)
                m=min(m,mind(a,b))
            dists.append(m); real+=m<=.85; break
        if pack is not None and s>20: break
print('steps',steps,'fires',fires,'horns really touched during that step:',real,'closest gap (voxel centres) pcts',[round(float(np.percentile(dists,q)),2) for q in(10,25,50,75,90)] if dists else '')
print('relative shove voxels',np.round(np.percentile(disp,[10,50,90]),2) if disp else '')
