"""Ball: touching check + stamp, old vs new source. python ball_ab.py <old.py> <new.py>
(old = the version with check_collision_pairs_kernel_ball)"""
import sys,os,ast,time,builtins,math,types; sys.path.insert(0,os.getcwd()); OLD,NEW=sys.argv[1:3]; sys.argv=['x']
import taichi as ti,numpy as np,simulation as D,renderer
def load(SRC,names):
    t=ast.parse(open(SRC,encoding='utf-8').read()); G=dict(ti=ti,np=np,simulation=D,renderer=renderer,math=math,sys=sys,os=os,time=time); DD={}; done=set()
    for n in t.body:
        if isinstance(n,(ast.FunctionDef,ast.ClassDef)): DD.setdefault(n.name,n)
        elif isinstance(n,ast.Assign):
            for g in n.targets:
                for q in ast.walk(g):
                    if isinstance(q,ast.Name) and isinstance(q.ctx,ast.Store): DD.setdefault(q.id,n)
    def need(nm):
        if nm in done or nm in G or hasattr(builtins,nm) or nm not in DD: return
        done.add(nm); n=DD[nm]
        for q in ast.walk(n):
            if isinstance(q,ast.Name) and isinstance(q.ctx,ast.Load): need(q.id)
        exec(compile(ast.Module([n],[]),SRC,'exec'),G)
    for nm in names: need(nm)
    return G
S=('clear_and_render_ball_fast','_pair_np_data','_pair_np_colors','exact_contact_on','read_small','ball_last_rendered')
A=load(OLD,S+('check_collision_pairs_kernel_ball','pair_check_data','pair_check_colors','pair_check_result')); B=load(NEW,S+('beetle_pairs_touch',))
def ta(n): A['pair_check_data'].from_numpy(A['_pair_np_data']); A['pair_check_colors'].from_numpy(A['_pair_np_colors']); A['check_collision_pairs_kernel_ball'](n); return np.array(A['read_small'](A['pair_check_result']))[:n]
def tb(n): return B['beetle_pairs_touch'](n)[:n]
R=np.random.default_rng(3); renderer.beetle_voxel_scale[None]=renderer.BEETLE_VOXEL_SCALE_DEFAULT; T={k:[] for k in('stamp old','stamp new','touch old','touch new')}; bad=pos=tot=touch=tbad=0; cols=[int(D.PLAYER_VOXEL_IDS[o][0]) for o in range(4)]
def tm(k,f): t0=time.perf_counter(); r=f(); T[k].append((time.perf_counter()-t0)*1000); return r
dt_=D.voxel_type.to_numpy().dtype
for trial in range(60):
    rad=(4,5.5,8)[trial%3]; v=[(x,y,z) for x in range(-9,10) for y in range(-9,10) for z in range(-9,10) if x*x+y*y+z*z<=rad*rad]
    for G in (A,B):
        G['exact_contact_on'][None]=trial%2; G['ball_cache_size'][None]=len(v); G['ball_last_rendered'].fill(0)
        for c,n in enumerate(('ball_cache_x','ball_cache_y','ball_cache_z')):
            q=np.zeros(G[n].shape[0],np.int32); q[:len(v)]=[w[c] for w in v]; G[n].from_numpy(q)
    base=np.zeros((128,)*3,dt_); B4=[]
    for o in range(4):
        p=R.uniform([-22,2,-22],[22,8,22]); B4.append(p); c=(p+[64,33,64]).astype(int); m=R.random((22,8,16))<.55; s=base[c[0]-11:c[0]+11,c[1]-4:c[1]+4,c[2]-8:c[2]+8]; s[m]=cols[o]
    f=lambda F,a,b: F.from_numpy(R.uniform(a,b,F.to_numpy().shape).astype(np.float32)); f(renderer.owner_frac_offset,0,1); f(renderer.owner_rot_residual,-.05,.05)
    balls=[types.SimpleNamespace(index=i,owner_slot=(4,6,7)[i],color=int(D.BALL)+2*i if i else int(D.BALL)) for i in range(3)]; P=[R.uniform([-25,2,-25],[25,12,25]) for _ in range(3)]; E=R.uniform(-3,3,(3,3)); ga,gb=base.copy(),base.copy()
    for step in range(5):
        for i in range(3): P[i]=P[i]+R.uniform(-1.5,1.5,3); E[i]+=R.uniform(-.2,.2,3)
        out=[]
        for G,g,k in ((A,ga,'stamp old'),(B,gb,'stamp new')):
            D.voxel_type.from_numpy(g); renderer.owner_frac_np[:]=0
            for i in range(3): tm(k,lambda:G['clear_and_render_ball_fast'](balls[i],*[float(q) for q in P[i]],*[float(q) for q in E[i]]))
            out.append((D.voxel_type.to_numpy(),renderer.owner_frac_np.copy(),[G[n].to_numpy() for n in('ball_last_grid_x','ball_last_grid_y','ball_last_grid_z','ball_last_rendered')]))
        ga,gb=out[0][0],out[1][0]; tot+=int((ga!=base).sum()); bad+=int((ga!=gb).sum()); pos+=int((out[0][1]!=out[1][1]).sum())+sum(int((x[:3]!=y[:3]).sum()) for x,y in zip(out[0][2],out[1][2]))
        for r in range(12):
            i,o=r%3,r//3; bx,bz=int(P[i][0]+64),int(P[i][2]+64); w=[bx-12,bx+13,bz-12,bz+13]
            if r%2: w=[max(w[0],B4[o][0]+51),min(w[1],B4[o][0]+77),max(w[2],B4[o][2]+54),min(w[3],B4[o][2]+74)]; w[1]=max(w[:2]); w[3]=max(w[2:])
            for G in (A,B): G['_pair_np_data'][r]=[B4[o][0],B4[o][2],B4[o][1],P[i][0],P[i][2],P[i][1],*w]; G['_pair_np_colors'][r]=[cols[o],balls[i].color]
        x,y=tm('touch old',lambda:ta(12)),tm('touch new',lambda:tb(12)); touch+=int(x.sum()); tbad+=int((x!=y).sum())
print('stamp: ball blocks',tot,'different',bad,'| positions different',pos); print('touching: 3600 checks,',touch,'touch, different',tbad)
print(' | '.join('%s %.3f'%(k,np.median(v[20:])) for k,v in T.items()),'ms')
