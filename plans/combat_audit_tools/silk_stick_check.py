# SILK STUCK TO A BEETLE: does it sit just outside the body as DRAWN and stay there while the beetle moves? The game's own kernels, checked against the game's drawing rule
# (whole voxels at 3 degree steps, the rest turned smoothly) worked out separately here. BP_SRC=<source> for before. Run from repo root.
# ("most" up to 2 on horned beetles is this check: _posed_voxels skips the extra height rounding a turned horn gets when drawn. By hand it is exact.)
import sys,os; sys.argv=['x']; exec(open('plans/combat_audit_tools/hit_clip_where.py').read().split("LOG=[]; bh=ns")[0])
import taichi as ti, types, ast; ti.init(arch=ti.cpu,log_level=ti.ERROR,offline_cache=False)
SRC=open(os.environ.get('BP_SRC','beetle_physics.py'),encoding='utf-8').read(); N=600; V3=lambda:ti.Vector.field(3,ti.f32,N); I1=lambda:ti.field(ti.i32,N)
sim=types.SimpleNamespace(MAX_SILK=N,num_silk=ti.field(ti.i32,()),silk_active=I1(),silk_stuck=I1(),silk_owner=I1(),silk_stuck_beetle=I1(),silk_stuck_voxel_idx=I1(),silk_lifetime=ti.field(ti.f32,N),silk_pos=V3(),silk_vel=V3(),silk_stuck_offset=V3(),silk_on=ti.field(ti.i32,4))
f=lambda t,n=():ti.field(t,n); geo=[dict(body_cache_size=f(ti.i32),body_cache_x=f(ti.i32,1500),body_cache_y=f(ti.i32,1500),body_cache_z=f(ti.i32,1500),giraffe_pivot_x=f(ti.f32),giraffe_pivot_y=f(ti.f32))]
want={'_transform_trig','make_transform_func','_spin2','make_outward_func','make_silk_collision_kernel','make_stuck_silk_update_kernel'}; body=['import taichi as ti','RENDER_Y_OFFSET=33.','SILK_LIFETIME_STUCK=12.','SILK_HIT_RADIUS=40.','@ti.func\ndef _strand_near_beetle(p,s): return 1']
L=SRC.split('\n')
for q in ast.parse(SRC).body:
    if isinstance(q,ast.FunctionDef) and q.name in want:
        body.append('\n'.join(L[min([q.lineno]+[d.lineno for d in q.decorator_list])-1:q.end_lineno]))
        if q.name=='make_transform_func': body.append('transform_funcs=[make_transform_func(0)]')
        if q.name=='make_outward_func': body.append('outward_funcs=[make_outward_func(0)]\nSILK_OUT=.65')
open('_silk_tmp.py','w',encoding='utf-8').write('\n\n'.join(body))
import importlib.util; sp=importlib.util.spec_from_file_location('st','_silk_tmp.py'); M=importlib.util.module_from_spec(sp); M.simulation=sim; M.beetle_geo=geo; sp.loader.exec_module(M); import atexit; atexit.register(os.remove,os.path.abspath('_silk_tmp.py'))
hit,upd=M.make_silk_collision_kernel(0),M.make_stuck_silk_update_kernel(0); NEW='make_outward_func' in SRC; rng=np.random.default_rng(3); DP=[10,18,15,20,-33,0,0,0]
def turn(a,b,q): return a*np.cos(q)-b*np.sin(q),a*np.sin(q)+b*np.cos(q)
def body_turn(v,y,p,r): x,h,z=v.T.copy(); x,z=turn(x,z,y); x,h=turn(x,h,p); h,z=turn(h,z,r); return np.c_[x,h,z]
def drawn(b,at,tail):      # the shell as the renderer shows it: posed at the 3 degree steps on whole voxels, then the rest of the turn about the middle
    c=copy.copy(b); c._posed=None; qs=[round(q/.05)*.05 for q in at[3:6]]; c.rotation,c.pitch,c.roll=qs; c.x=c.y=c.z=0.; v=ns['_posed_voxels'](c)[1]
    return body_turn(v,*[a-q for a,q in zip(at[3:6],qs)])+np.array(at[:3])+(0,33.,0),qs
bad=0
for t in NAMES:
    k=TID[t]; b=mk(t,0.,0.,0.,5); g=ns['generate_beetle_geometry'](horn_type=t); parts=ns['_drawn_parts'](b); allv=np.unique(np.rint(np.vstack([v for n,v in parts])).astype(int),axis=0); body_=np.array([q[:3] for q in g[0]]).astype(int); n=len(body_)
    geo[0]['body_cache_size'][None]=n
    for a,c in zip('xyz',(0,1,2)): w=np.zeros(1500,np.int32); w[:n]=body_[:,c]; geo[0]['body_cache_'+a].from_numpy(w)
    if t=='giraffe': geo[0]['giraffe_pivot_x'][None],geo[0]['giraffe_pivot_y'][None]=_pv[0],_pv[1]
    st=ST[k]; pose=lambda:(math.radians(rng.uniform(st['pitch_dn'],st['pitch_up'])),math.radians(rng.uniform(st['yaw_min'],st['yaw_max'])))
    hp,hy=pose(); tail=0.; at0=[0.,1.,0.,.3,0.,0.]; a=[*at0,hp,hy,math.radians(15.),k,12,6,0.,0.,math.radians(DP[k])]
    b.horn_pitch,b.horn_yaw,b.tail_rotation_angle=hp,hy,0.; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4
    D,_=drawn(b,at0,0.); far=D[rng.integers(0,len(D),400)]; mid=np.array([0.,37.,0.]); w=far-mid; w/=np.maximum(1e-6,np.linalg.norm(w,axis=1))[:,None]
    p=np.zeros((N,3),np.float32); p[:400]=far+w*.9; m=np.zeros(N,np.int32); m[:400]=1; sim.num_silk[None]=400; sim.silk_active.from_numpy(m); sim.silk_stuck.from_numpy(m*0); sim.silk_owner.from_numpy(m*0+3); sim.silk_stuck_beetle.from_numpy(m*0-1); sim.silk_lifetime.from_numpy((m*3).astype(np.float32)); sim.silk_pos.from_numpy(p); hit(*a)
    on=sim.silk_stuck.to_numpy()==2; dep=[]; jump=[]; last=None; x=np.array([0.,1.,0.,.3,.0,.0]); vel=np.array([.12,.02,.09,.021,.006,-.005])
    for s in range(60):
        x=x+vel; hp=min(math.radians(st['pitch_up']),hp+.006); at=x.tolist(); b.horn_pitch=hp; D,qs=drawn(b,at,0.); rest=[u-q for u,q in zip(at[3:6],qs)]
        upd(*(at[:3]+qs if NEW else at[:3]+at[3:6]),hp,hy,math.radians(15.),k,12,6,0.,0.,math.radians(DP[k]),*(rest if NEW else ())) if NEW else upd(at[0],at[1],at[2],*at[3:6],hp,hy,math.radians(15.),k,12,6,0.,0.,math.radians(DP[k]))
        P_=sim.silk_pos.to_numpy()[on]; d=np.sqrt(((P_[:,None]-D[None])**2).sum(2)).min(1); dep.append(d); 
    dep=np.array(dep); seen=dep>.45; print('%-10s %3d strands | middle to nearest body voxel: usual %.2f, 5%% %.2f, most %.2f | hidden in the body %4.1f%% of the time | in and out %4.1f times a second per strand'%(t,on.sum(),np.median(dep),np.percentile(dep,5),dep.max(),100*(~seen).mean(),60*(np.diff(seen.astype(int),axis=0)!=0).mean()),flush=True)
# AIMING: bombardier tips up / down, spider raises its abdomen; the drawing's own steps by hand for every body voxel, against where the strand on that voxel is put
if NEW:
    for t,aim in (('bombardier',.175),('bombardier',-.175),('spider',.52),('spider',-.52),('spider',.2)):
        k=TID[t]; g=ns['generate_beetle_geometry'](horn_type=t); v=np.array([q[:3] for q in g[0]]).astype(int)[:N]; n=len(v); geo[0]['body_cache_size'][None]=n
        for a,c in zip('xyz',(0,1,2)): w=np.zeros(1500,np.int32); w[:n]=v[:,c]; geo[0]['body_cache_'+a].from_numpy(w)
        x,y,z=v.T.astype(float); R=np.round
        if t=='bombardier':
            hx=x>=3; h0=x.copy(); x2,y2=turn(x+12,y,aim); lx=x2-12; ly=R(y2); tip=h0<-9; ly=np.where(tip,ly-R(aim*np.minimum((-9-h0)/3,1)*25),ly)
        else: ab=x<3; x2,y2=turn(x-3,y,aim); lx=np.where(ab,x2+3,x); ly=np.where(ab,R(y2),y)
        D=R(body_turn(np.c_[lx,ly,z],.3,.05,0.))+(0,34,0)
        m=np.zeros(N,np.int32); m[:n]=1; sim.num_silk[None]=n; sim.silk_active.from_numpy(m); sim.silk_stuck.from_numpy(m*2); sim.silk_stuck_beetle.from_numpy(m*0); sim.silk_stuck_voxel_idx.from_numpy(np.arange(N).astype(np.int32)); o=np.zeros((N,3),np.float32); o[:,1]=1; sim.silk_stuck_offset.from_numpy(o)
        upd(0.,1.,0.,.3,.05,0.,0.,0.,0.,k,12,6,aim if k==5 else 0.,aim if k==6 else 0.,0.,0.,0.,0.); d=np.linalg.norm(sim.silk_pos.to_numpy()[:n]-D,axis=1); print('aim %-10s %+.2f: strand to the middle of its own drawn voxel %.2f to %.2f (want 0.65)'%(t,aim,d.min(),d.max()))
