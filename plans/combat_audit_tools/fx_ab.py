"""Venom / spray hit check + tracked-voxel cleanup, old vs new source. python fx_ab.py <old.py> <new.py>
(old = the version with the spray_pack field and reset_dirty_voxels)"""
import sys,os,ast,time,builtins,math; sys.path.insert(0,os.getcwd()); OLD,NEW=sys.argv[1:3]; sys.argv=['x']
import taichi as ti,numpy as np,simulation as D,renderer as r
def load(SRC,names):
    t=ast.parse(open(SRC,encoding='utf-8').read()); G=dict(ti=ti,np=np,simulation=D,renderer=r,math=math,sys=sys,os=os,time=time); DD={}; done=set()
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
C=('check_spray_hits_all','clear_dirty_voxels','dirty_voxel_count','dirty_voxel_x','dirty_voxel_y','dirty_voxel_z','spray_landed')
A,B=load(OLD,C+('spray_pack','reset_dirty_voxels')),load(NEW,C+('_spray_pack_np',)); R=np.random.default_rng(6); T={k:[] for k in('hits old','hits new','clean old','clean new','shadow+squash new')}
def tm(k,f):
    q=[]
    for _ in range(5): t0=time.perf_counter(); o=f(); q.append(time.perf_counter()-t0)
    T[k].append(np.median(q)*1000); return o
def oh(m,n,c): A['check_spray_hits_all'](m,n); return A['spray_pack'].to_numpy()[:c].copy()
def nh(m,n,c): B['check_spray_hits_all'](m,n,B['_spray_pack_np']); return B['_spray_pack_np'][:c].copy()
ty=list(range(0,int(D.MAX_VOXEL_TYPE)+1)); bad=hits=cb=cl=0; dt_=D.voxel_type.to_numpy().dtype; M=D.MAX_SPRAY
for t in range(80):
    g=np.zeros((128,)*3,dt_); g[40:88,30:50,40:88]=np.where(R.random((48,20,48))<.12,R.choice(ty,(48,20,48)),0)
    for o in range(4): x,y,z=R.integers([42,31,42],[70,40,70]); g[x:x+14,y:y+7,z:z+7]=int(D.PLAYER_VOXEL_IDS[o][int(R.integers(5))])
    D.voxel_type.from_numpy(g); c=int(R.integers(1,M+1)); D.num_spray[None]=c; L=R.integers(0,2,M).astype(np.int32)
    for F,v in((D.spray_pos,R.uniform([-26,28,-26],[26,52,26],(M,3))),(D.spray_vel,R.normal(size=(M,3))*30),(D.spray_color,R.random((M,3))),(D.spray_lifetime,R.uniform(0,2,M)),(D.spray_active,(R.random(M)<.8)),(D.spray_owner,R.integers(-1,4,M))): F.from_numpy(v.astype(np.int32 if F.dtype==ti.i32 else np.float32))
    for G in(A,B): G['spray_landed'].from_numpy(L.astype(np.int32 if G['spray_landed'].dtype==ti.i32 else np.float32))
    m=int(R.integers(16)); n=int(R.integers(2,5)); a,b=tm('hits old',lambda:oh(m,n,c)),tm('hits new',lambda:nh(m,n,c)); bad+=int((a!=b).sum()); hits+=int(((a[:,0].astype(int)&255)>0).sum())
    k=int(R.integers(0,2500)); P=R.integers([40,30,40],[88,50,88],(k,3)); out=[]
    for G,nm in((A,'clean old'),(B,'clean new')):
        N=G['dirty_voxel_x'].shape[0]; D.voxel_type.from_numpy(g)
        for i,f in enumerate('xyz'): q=np.zeros(N,np.int32); q[:k]=P[:,i]; G['dirty_voxel_'+f].from_numpy(q)
        G['dirty_voxel_count'][None]=k; t0=time.perf_counter(); G['clear_dirty_voxels']()
        if G is A: G['reset_dirty_voxels']()
        T[nm].append((time.perf_counter()-t0)*1000); out.append((D.voxel_type.to_numpy(),G['dirty_voxel_count'][None]))
    cb+=int((out[0][0]!=out[1][0]).sum())+int(out[0][1]!=out[1][1]); cl+=int((out[0][0]!=g).sum())
print('venom: hits',hits,'| values different',bad); print('cleanup: blocks removed',cl,'different',cb)
sb=0
for t in range(40):
    n=int(R.integers(0,9)); V=R.uniform(-40,40,(n,3)).astype(np.float32); t0=time.perf_counter()
    for i in range(n): r.set_shadow_params(i,*[float(q) for q in V[i]])
    r.set_num_shadows(n)
    for s in(4,6,7): r.set_owner_squash(s,1.,1.,1.,0.)
    T['shadow+squash new'].append((time.perf_counter()-t0)*1000); sb+=int((r.shadow_disc_params.to_numpy()[:n]!=V).sum())+int(r.num_shadow_discs[None]!=n)
r.set_owner_squash(6,1.2,.8,1.2,.5,7.); q=r.owner_squash.to_numpy()[6].tolist()+[r.owner_squash_yaw[6],r.owner_squash_pivot_y[6]]; r.set_owner_squash(6,1.,1.,1.,0.); print('shadows wrong',sb,'| squash written',np.round(q,3).tolist(),'back to',r.owner_squash.to_numpy()[6].tolist())
print(' | '.join('%s %.3f'%(k,np.median(v[10:])) for k,v in T.items()),'ms')
