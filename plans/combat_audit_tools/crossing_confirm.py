import sys,warnings; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
# REAL detector + confirm: do kept shoves match beetles that really touched mid-step?
import time as TT, copy; ns['copy']=copy
cs=ns['collision_stats']; KEY=('x','y','z','rotation','pitch','roll','horn_pitch'); fn=ns['_crossing_is_real']; VERD=[]; ms=[]
ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4
def wrap(*a):
    t=TT.perf_counter(); r=fn(*a); ms.append((TT.perf_counter()-t)*1e3); VERD.append(r); return True   # always let it fire, record verdict
ns['_crossing_is_real']=wrap; P['CROSSING_CONFIRM']=1.
def gather(s1,s2,c,rad):
    o=[]
    for W in CL: o.append(W[((W-np.array(c))**2).sum(1)<=rad*rad])
    return o[0],o[1],.814
ns['_gather_cross_voxels']=gather
snap=lambda b:{k:getattr(b,k) for k in KEY}
def setp(q,p,n,u):
    for k in KEY: setattr(q,k,p[k]+(n[k]-p[k])*u)
rng=np.random.default_rng(int(sys.argv[2])); t0=TT.time(); R=[]
while TT.time()-t0<100:
    ta,tb=rng.choice(list(TID),2); a=mk(ta,0,0,rng.uniform(-1.2,1.2),5); b=mk(tb,rng.uniform(16,36),0,PI+rng.uniform(-1.2,1.2),6)
    for q in(a,b):
        if rng.random()<.5: q.pitch,q.roll=rng.uniform(-.7,.7,2); q.y=rng.uniform(3,10)
    for k in('horn_cross_sign_prev','horn_cross_fire_frame','horn_cross_prev_segs'): ns[k].clear()
    W=rng.uniform(-8,8,2); H=rng.choice([-2,0,2],2); VV=rng.uniform(-6,20,2); pp=None; al=rng.uniform(0,1)
    for s in range(24):
        ns['physics_frame']+=1; pa,pb=snap(a),snap(b)
        for q,w,h,vv in((a,W[0],H[0],VV[0]),(b,W[1],H[1],VV[1])):
            q.rotation+=w*DT; q.horn_pitch=max(-.08,min(.8,q.horn_pitch+h*DT)); q.x+=vv*DT*math.cos(q.rotation); q.z+=vv*DT*math.sin(q.rotation)
        na,nb=snap(a),snap(b)
        if math.hypot(a.x-b.x,a.z-b.z)<13: break
        if pp:
            CL=[]   # drawn between the two previous steps
            for i,(q,p0,p1,n) in enumerate(((a,pp[0],pa,na),(b,pp[1],pb,nb))):
                setp(q,p0,p1,al); CL.append(vox(q)+frac(q)); ns['stamp_pose'][i]=(q.x,q.y,q.z,q.rotation,q.pitch,q.roll,q.horn_pitch,q.horn_yaw,q.tail_rotation_angle,0.,0.); setp(q,p1,n,1)
        pp=(pa,pb); VERD.clear(); f0=cs.get('horn_crossing_fires',0)
        bc(a,b,P,precomputed_collision=0); setp(a,pa,na,1); setp(b,pb,nb,1)
        if cs.get('horn_crossing_fires',0)>f0:
            if not VERD or contact(a,b)[0] is not None: break
            m=9
            for u in np.linspace(0,1,17):
                setp(a,pa,na,u); setp(b,pb,nb,u); X,Y=vox(a)+frac(a),vox(b)+frac(b); m=min(m,math.sqrt(((X[:,None]-Y[None])**2).sum(2).min()))
            R.append((m,VERD[0])); break
M=np.array(R); real=M[:,0]<=.82; k=M[:,1]>0
print(f'fires {len(M)} | real {real.sum()}: kept {(k&real).sum()} | ghosts {(~real).sum()}: still shoved {(k&~real).sum()}, worst daylight {(M[k][:,0].max()-.82):.2f} | cost ms p50/max {np.percentile(ms,50):.1f}/{max(ms):.1f}')
