"""Contact measuring of touching beetles (cluster + surface kernels): result + time on real shapes.
python clash_ab.py <source.py> <out.npy>, then compare two outputs."""
import sys,os,ast,time; sys.path.insert(0,os.getcwd()); SRC_,OUT=sys.argv[1:3]; T='plans/combat_audit_tools'; sys.argv=['x',T]
exec(open(T+'/sim.py').read()); SRC=SRC_; import taichi as ti, simulation, renderer
s_=open(SRC,encoding='utf-8').read(); t=ast.parse(s_); G=dict(ti=ti,np=np,simulation=simulation,renderer=renderer,math=math,sys=sys)
want={'_cluster_pair','_contact_surface','contact_pairs_kernel','CONTACT_IN','CONTACT_COLS','CONTACT_SURFACE_COL','_drawn_beetle_voxel','_drawn_pose','_drawn_voxel_at','contact_surface_kernel_row','cluster_pair_kernel_row','_occupied_scan','_collision_point_scan','_collision_reset','_collision_pack_out','_collision_column','cluster_batch_pack','collision_pack','CONTACT_SURFACE_RADIUS','RENDER_Y_OFFSET','MAX_COLLISION_PAIRS','MAX_OCCUPIED_VOXELS','scan_extra_rows','collision_spatial_hash'}
for n in t.body:
    nm=getattr(n,'name',None) or (getattr(n.targets[0],'id',None) if isinstance(n,ast.Assign) else None)
    if nm in want or (isinstance(n,ast.Assign) and nm and (nm.startswith(('beetle1_occ','beetle2_occ','collision_')) and 'ti.' in ast.unparse(n.value))): exec(compile(ast.Module([n],[]),SRC,'exec'),G)
renderer.beetle_voxel_scale[None]=renderer.BEETLE_VOXEL_SCALE_DEFAULT; rng=np.random.default_rng(4); col=[int(simulation.PLAYER_VOXEL_IDS[o][0]) for o in(0,1)]; res=[]; tc=[]; ts=[]; ct=[]
dt=simulation.voxel_type.to_numpy().dtype
for trial in range(24):
    names=[('rhino','stag','hercules')[k] for k in rng.integers(0,3,2)]; a=mk(names[0],0,0,rng.uniform(-3,3),5); d=rng.uniform(8,24); h=rng.uniform(-3,3); v=mk(names[1],d*math.cos(h),d*math.sin(h),h+PI,6); a.rotation=h
    for b in(a,v): b.y=1.+rng.uniform(0,2); b.pitch=rng.uniform(-.3,.3); b.roll=rng.uniform(-.3,.3)
    g=np.zeros((128,128,128),dt)+int(simulation.EMPTY); bx=[]
    for b,c in((a,col[0]),(v,col[1])):
        A=vox(b).astype(int)+np.array([64,33,64]); A=A[(A[:,1]>0)&(A[:,1]<127)]; g[A[:,0],A[:,1],A[:,2]]=c; bx.append((A.min(0),A.max(0)))
    simulation.voxel_type.from_numpy(g); renderer.owner_frac_offset.from_numpy(rng.uniform(0,1,(10,3)).astype(np.float32)); renderer.owner_rot_residual.from_numpy(rng.uniform(-.05,.05,renderer.owner_rot_residual.to_numpy().shape).astype(np.float32)); renderer.owner_rot_pivot.from_numpy(np.tile(np.float32([0,34,0]),(renderer.owner_rot_pivot.shape[0],1)))
    lo=np.maximum(bx[0][0],bx[1][0])-2; hi=np.minimum(bx[0][1],bx[1][1])+3
    if (hi<=lo).any(): continue
    if 'contact_pairs_kernel' in G:   # one launch for both: its time is split evenly over the two columns
        q=[]
        for r in range(9):
            A_=np.zeros((3,G['CONTACT_COLS']),np.float32); A_[2,17:]=a.x,a.z,col[0],v.x,v.z,col[1],0,1,lo[0],hi[0],lo[1],hi[1],lo[2],hi[2]; t0=time.perf_counter(); G['contact_pairs_kernel'](3,1,A_); q.append(((time.perf_counter()-t0)/2,)*2)
        r=A_[2,:17].copy(); q=np.median(np.array(q)[2:],0)*1000; res.append(r)
        if r[12]>0: tc.append(q[0]); ts.append(q[1]); ct.append(r[12])
        continue
    pc_=G['cluster_batch_pack']; q=[]
    for r in range(9):
        ti.sync(); t0=time.perf_counter(); G['cluster_pair_kernel_row'](a.x,a.z,col[0],v.x,v.z,col[1],2); ti.sync(); t1=time.perf_counter()
        G['contact_surface_kernel_row'](0,1,int(lo[0]),int(hi[0]),int(lo[1]),int(hi[1]),int(lo[2]),int(hi[2]),4.0,2); ti.sync(); q.append((t1-t0,time.perf_counter()-t1))
    r=pc_.to_numpy()[2]; q=np.median(np.array(q)[2:],0)*1000; res.append(r)
    if r[12]>0: tc.append(q[0]); ts.append(q[1]); ct.append(r[12])
np.save(OUT,np.array(res)); o=np.argsort(ct)
print('touching cases',len(ct),'| cluster ms p50 %.2f max %.2f | surface ms p50 %.2f max %.2f'%(np.median(tc),max(tc),np.median(ts),max(ts)))
print('surface ms by touching block pairs:',[(int(ct[i]),round(ts[i],2)) for i in o[::3]])
