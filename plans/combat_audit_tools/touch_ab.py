"""Which beetle pairs touch: results + time, 4 beetles in real shapes.
python touch_ab.py <source.py> <out.npy>, then compare two outputs."""
import sys,os,ast,time; sys.path.insert(0,os.getcwd()); SRC_,OUT=sys.argv[1:3]; T='plans/combat_audit_tools'; sys.argv=['x',T]
exec(open(T+'/sim.py').read()); SRC=SRC_; import taichi as ti, simulation, renderer, builtins
t=ast.parse(open(SRC,encoding='utf-8').read()); G=dict(ti=ti,np=np,simulation=simulation,renderer=renderer,math=math,sys=sys,os=os,time=time); D={}
for n in t.body:
    if isinstance(n,(ast.FunctionDef,ast.ClassDef)): D.setdefault(n.name,[]).append(n)
    elif isinstance(n,ast.Assign):
        for g in n.targets:
            for q in ast.walk(g):
                if isinstance(q,ast.Name) and isinstance(q.ctx,ast.Store): D.setdefault(q.id,[]).append(n)
done=set()
def need(nm):
    """define a top-level name and everything it uses, from the real source"""
    if nm in done or nm in G or hasattr(builtins,nm) or nm not in D: return
    done.add(nm)
    for n in D[nm][:1]:
        for q in ast.walk(n):
            if isinstance(q,ast.Name) and isinstance(q.ctx,ast.Load): need(q.id)
        exec(compile(ast.Module([n],[]),SRC,'exec'),G)
for nm in ('check_collision_pairs_kernel','beetle_pairs_touch','pair_check_data','pair_check_colors','pair_check_result','_pair_np_data','_pair_np_colors','exact_contact_on','read_small'): need(nm)
rd=G['read_small']; G['exact_contact_on'][None]=1; renderer.beetle_voxel_scale[None]=renderer.BEETLE_VOXEL_SCALE_DEFAULT
rng=np.random.default_rng(8); col=[int(simulation.PLAYER_VOXEL_IDS[o][0]) for o in range(4)]; dt_=simulation.voxel_type.to_numpy().dtype; R=[]; tm=[]
D_,C_=G['_pair_np_data'],G['_pair_np_colors']; pairs=[(i,j) for i in range(4) for j in range(i+1,4)]
def run(n):
    if 'beetle_pairs_touch' in G: return G['beetle_pairs_touch'](n)
    G['pair_check_data'].from_numpy(D_); G['pair_check_colors'].from_numpy(C_); G['check_collision_pairs_kernel'](n); return rd(G['pair_check_result'])
for trial in range(150):
    sp=(8,14,20)[trial%3]; g=np.zeros((128,)*3,dt_); B=[]; bb=[]
    for o in range(4):
        b=mk(('rhino','stag','hercules')[int(rng.integers(3))],rng.uniform(-sp,sp),rng.uniform(-sp,sp),rng.uniform(-PI,PI),5); b.y=1+rng.uniform(0,3); b.pitch,b.roll=rng.uniform(-.4,.4,2); B.append(b)
        A=vox(b).astype(int)+np.array([64,33,64]); A=A[((A>=0)&(A<128)).all(1)]; g[A[:,0],A[:,1],A[:,2]]=col[o]; bb.append((A.min(0),A.max(0)))
    simulation.voxel_type.from_numpy(g); f=lambda F,a,b: F.from_numpy(rng.uniform(a,b,F.to_numpy().shape).astype(np.float32)); f(renderer.owner_frac_offset,0,1); f(renderer.owner_rot_residual,-.05,.05)
    for p,(i,j) in enumerate(pairs):
        a,c=bb[i],bb[j]; x0=max(a[0][0],c[0][0])-2; z0=max(a[0][2],c[0][2])-2; D_[p]=[B[i].x,B[i].z,B[i].y,B[j].x,B[j].z,B[j].y,x0,max(x0,min(a[1][0],c[1][0])+3),z0,max(z0,min(a[1][2],c[1][2])+3)]; C_[p]=[col[i],col[j]]
    q=[]
    for _ in range(7): t0=time.perf_counter(); r=run(6); q.append(time.perf_counter()-t0)
    tm.append(np.median(q[2:])*1000); R.append(np.array(r)[:6])
R=np.array(R); np.save(OUT,R); print('150 x 6 pairs, touching',R.sum(),'| ms per step p50 %.2f p90 %.2f max %.2f'%tuple(np.percentile(tm,[50,90,100])))
