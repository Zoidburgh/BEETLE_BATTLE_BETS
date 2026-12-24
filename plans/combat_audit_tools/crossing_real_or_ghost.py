import sys,warnings; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
import time as TT
cs=ns['collision_stats']; KEY=('x','y','z','rotation','pitch','roll','horn_pitch'); cp2=ns['closest_points_between_segments']; seg=ns['_pair_horn_segments']
rng=np.random.default_rng(8); t0=TT.time(); E=[]; steps=0
def hv(b):
    A=vox(b)+frac(b); return A
def setp(q,p,n,u):
    for k in KEY: setattr(q,k,p[k]+(n[k]-p[k])*u)
snap=lambda b:{k:getattr(b,k) for k in KEY}
while TT.time()-t0<105:
    ta,tb=rng.choice(list(TID),2); a=mk(ta,0,0,rng.uniform(-1.2,1.2),5); b=mk(tb,rng.uniform(16,36),0,PI+rng.uniform(-1.2,1.2),6)
    for q in(a,b):
        if rng.random()<.5: q.pitch,q.roll=rng.uniform(-.7,.7,2); q.y=rng.uniform(3,10)
    for k in('horn_cross_sign_prev','horn_cross_fire_frame'): ns[k].clear()
    W=rng.uniform(-8,8,2); H=rng.choice([-2,0,2],2); VV=rng.uniform(-6,20,2)
    for s in range(24):
        ns['physics_frame']+=1; steps+=1; pa,pb=snap(a),snap(b)
        for q,w,h,vv in((a,W[0],H[0],VV[0]),(b,W[1],H[1],VV[1])):
            q.rotation+=w*DT; q.horn_pitch=max(-.08,min(.8,q.horn_pitch+h*DT)); q.x+=vv*DT*math.cos(q.rotation); q.z+=vv*DT*math.sin(q.rotation)
        na,nb=snap(a),snap(b)
        if math.hypot(a.x-b.x,a.z-b.z)<13: break
        f0=cs.get('horn_crossing_fires',0); X=(a.x,a.z,b.x,b.z)
        bc(a,b,P,precomputed_collision=0)
        fired=cs.get('horn_crossing_fires',0)>f0
        setp(a,pa,na,1); setp(b,pb,nb,1)
        if fired:
            if contact(a,b)[0] is not None: break    # live: contact owns this frame
            m=9
            for u in np.linspace(0,1,13):
                setp(a,pa,na,u); setp(b,pb,nb,u); A,B=hv(a),hv(b)
                m=min(m,math.sqrt(((A[:,None]-B[None])**2).sum(2).min()))
            E.append(m); break
E=np.array(E); print('steps',steps,'crossing fires with no contact',len(E),'drawn beetles really touched mid-step:',int((E<=.82).sum()),'within 0.5 voxel daylight',int((E<=1.32).sum()),'daylight p10/50/90',np.round(np.percentile(E-.82,[10,50,90]),2))
