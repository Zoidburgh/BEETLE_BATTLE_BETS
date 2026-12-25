"""Edge tipping kernels: results + time on real shapes at the rim of several arena kinds.
python tip_ab.py <source.py> <out.npz>, then compare two outputs."""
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
for nm in ('calculate_edge_tipping_kernel','beetle_cog_kernel','beetle_weights_kernel','lip_grid_scan','lip_grid','lip_out','lip_point_kernels','edge_tip_cog','edge_tip_pack','edge_tipping_vy','edge_tipping_pitch_vel','edge_tipping_roll_vel','beetle_stamp_bounds','floor_height_cache','bb_tip_immune','edge_tip_strength','edge_tip_axis_fix','hole_hazard_active','donut_mode_active','star_mode_active','star_params','square_mode_active','hourglass_mode_active','figure8_mode_active','yinyang_mode_active','hole_center_x','hole_center_z'): need(nm)
need('read_small'); rd=G.get('read_small') or (lambda f:f.to_numpy())
print('loaded',len(done),'names'); g_=G.get; NEW='beetle_weights_kernel' in G
G['edge_tip_strength'][None]=.51; G['edge_tip_axis_fix'][None]=1; rng=np.random.default_rng(6); col=[int(simulation.PLAYER_VOXEL_IDS[o][0]) for o in(0,1)]

V=vox(mk('rhino',0,0,0,5)); V=(V-[0,V[:,1].min(),0]).round().astype(int); geo=G['beetle_geo'][0]
def fill(pre,vv):
    for ax,k in zip('xyz',range(3)):
        f=geo[pre+'_cache_'+ax]; q=f.to_numpy(); q[:len(vv)]=vv[:,k]; f.from_numpy(q)
low=V[V[:,1]<3][:240]; hi=V[V[:,1]>=3]; fill('body',hi); geo['body_cache_size'][None]=len(hi); fill('leg',low)
for l_ in range(8): geo['leg_start_idx'][l_]=l_*len(low)//8; geo['leg_end_idx'][l_]=(l_+1)*len(low)//8
X,Z=np.meshgrid(np.arange(128)-64.,np.arange(128)-64.,indexing='ij'); dt_=simulation.voxel_type.to_numpy().dtype; R=[]; C=[]; tm={}
def clock(k,f):
    q=[]
    for _ in range(9): t0=time.perf_counter(); r=f(); q.append(time.perf_counter()-t0)
    tm.setdefault(k,[]).append(np.median(q[2:])*1000); return r
modes=('circle','donut','square','hourglass','figure8','yinyang','shape','hole','broken')
for trial in range(54):
    mode=modes[trial%len(modes)]
    for m in ('donut','star','square','hourglass','figure8','yinyang'): G[m+'_mode_active'][None]=int(m==mode or (m=='star' and mode=='shape'))
    G['hole_hazard_active'][None]=int(mode=='hole'); G['hole_center_x'][None]=20.; G['hole_center_z'][None]=3.
    renderer.board_break_mask_active[None]=int(mode=='broken'); renderer.board_break_mask.from_numpy(((X>18)*(1+(Z>0))).astype(renderer.board_break_mask.to_numpy().dtype)); G['bb_tip_immune'][None]=trial//9%2
    fl=np.where(np.hypot(X,Z)<=32,0.,-1000.); G['floor_height_cache'].from_numpy(fl.astype(np.float32)); G['star_params'][6]=1.
    ty=('rhino','stag','hercules')[trial%3]; h=rng.uniform(-PI,PI); d=rng.uniform(18,36); fa=rng.uniform(-PI,PI)
    a=mk(ty,d*math.cos(h),d*math.sin(h),fa,5); a.y=1-rng.uniform(0,3); a.pitch,a.roll=rng.uniform(-.6,.6,2)
    A=vox(a).astype(int)+np.array([64,33,64]); A=A[((A>=0)&(A<128)).all(1)]; g=np.zeros((128,)*3,dt_); g[A[:,0],A[:,1],A[:,2]]=col[0]; simulation.voxel_type.from_numpy(g)
    b=G['beetle_stamp_bounds'].to_numpy(); b[0,:6]=[*A.min(0),*A.max(0)]; G['beetle_stamp_bounds'].from_numpy(b)
    def tip():
        if NEW: o=np.empty(6,np.float32); G['calculate_edge_tipping_kernel'](a.x,a.z,col[0],1/60,3.,2.5,o); return o
        G['calculate_edge_tipping_kernel'](a.x,a.z,col[0],1/60,3.,2.5)
        if 'edge_tip_pack' in G: return rd(G['edge_tip_pack'])
        c=G['edge_tip_cog'][None]; return np.array([G['edge_tipping_vy'][None],G['edge_tipping_pitch_vel'][None],G['edge_tipping_roll_vel'][None],c[0],c[1],c[2]],np.float32)
    def cog():
        if NEW: w=np.zeros((4,7),np.float32); w[0,:4]=1,a.x,a.z,col[0]; G['beetle_weights_kernel'](w); return w[0,4:]
        if 'beetle_cog_kernel' in G: G['beetle_cog_kernel'](a.x,a.z,col[0]); return rd(G['edge_tip_pack'])[3:]
        G['calculate_edge_tipping_kernel'](a.x,a.z,col[0],1/60,3.,2.5); c=G['edge_tip_cog'][None]; return np.array([c[0],c[1],c[2]],np.float32)
    def grid():
        if NEW: o=np.empty(5,np.int32); G['lip_grid_scan'](a.x,a.z,col[0],o); return o
        G['lip_grid_scan'](a.x,a.z,col[0]); return rd(G['lip_grid'])
    def lip():
        if NEW: o=np.empty(30,np.float32); G['lip_point_kernels'][0](a.x,a.y,a.z,a.rotation,a.pitch,a.roll,.3,.2,o); return o
        G['lip_point_kernels'][0](a.x,a.y,a.z,a.rotation,a.pitch,a.roll,.3,.2); return rd(G['lip_out'])
    r=clock('tip scan',tip); c=clock('weight only',cog); l=clock('grid scan',grid); o=clock('leg scan',lip); R.append(np.r_[r,c,l,o]); C.append(r[0]!=0)
np.savez(OUT,np.array(R)); print('cases',len(R),'really over the edge',sum(C)); [print('%-12s ms p50 %.2f  max %.2f'%(k,np.median(v),max(v))) for k,v in tm.items()]
print('body voxels in leg scan',G['beetle_geo'][0]['body_cache_size'][None])
