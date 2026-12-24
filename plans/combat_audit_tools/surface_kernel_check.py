import sys,os,ast,time; sys.path.insert(0,os.getcwd())
import taichi as ti, numpy as np, simulation, renderer
src=open('beetle_physics.py',encoding='utf-8').read(); t=ast.parse(src)
want={'_drawn_beetle_voxel','contact_surface_kernel_row','contact_surface_pack','CONTACT_SURFACE_RADIUS','RENDER_Y_OFFSET','MAX_COLLISION_PAIRS'}
for n in t.body:
    nm=getattr(n,'name',None) or (getattr(n.targets[0],'id',None) if isinstance(n,ast.Assign) else None)
    if nm in want: exec(compile(ast.Module([n],[]),'beetle_physics.py','exec'),globals())
rng=np.random.default_rng(1); E=int(simulation.EMPTY); ids=[int(simulation.PLAYER_VOXEL_IDS[o][0]) for o in(0,3)]; worst=0; ts=[]
renderer.beetle_voxel_scale[None]=renderer.BEETLE_VOXEL_SCALE_DEFAULT; tc=2*renderer.VOXEL_RADIUS*renderer.beetle_voxel_scale[None]
for trial in range(16):
    g=np.zeros((128,128,128),np.int32)+E; X,Y,Z=np.meshgrid(*[np.arange(128)]*3,indexing='ij'); c=rng.integers(50,75,3); c[1]=rng.integers(38,60)
    q=rng.normal(size=3); q/=np.linalg.norm(q); dd=rng.uniform(8.5,11)
    for idv,cc,rr in((ids[0],c,5.5),(ids[1],c+q*dd,5.5)): g[((X-cc[0])**2+(Y-cc[1])**2+(Z-cc[2])**2)<rr*rr]=idv
    simulation.voxel_type.from_numpy(g.astype(simulation.voxel_type.to_numpy().dtype)); fr=rng.uniform(0,1,(10,3)).astype(np.float32); renderer.owner_frac_offset.from_numpy(fr)
    P=[np.argwhere(g==idv)-np.array([64,33,64])+fr[o] for idv,o in zip(ids,(0,3))]; box=[int(min((np.argwhere(g==i)).min(0)[k] for i in ids))-1 for k in range(3)]
    t0=time.perf_counter(); contact_surface_kernel_row(0,3,box[0],box[0]+26,box[1],box[1]+26,box[2],box[2]+26,4.0,2); r=contact_surface_pack.to_numpy()[2]; ts.append((time.perf_counter()-t0)*1e3)
    d2=((P[0][:,None]-P[1][None])**2).sum(2); i,j=np.where(d2<=1.44)
    if len(i)==0: assert r[3]==0; continue
    cp=((P[0][i]+P[1][j])/2).mean(0); m=[p[((p-cp)**2).sum(1)<16].mean(0) for p in P]; ex=np.r_[cp,len(i),m[0]-m[1]]; worst=max(worst,np.abs(ex-r[:7]).max()); nn=ex[4:]; h=np.hypot(nn[0],nn[2]); R=P[0][i]-P[1][j]; q2=(R**2).sum(1); al=(R[:,0]*nn[0]+R[:,2]*nn[2])/h; ok=q2<tc*tc; dep=float((np.sqrt(tc*tc-q2[ok]+al[ok]**2)-al[ok]).max()) if ok.any() else 0.; worst=max(worst,abs(dep-r[7])); print('overlap kernel',round(float(r[7]),3),'numpy',round(dep,3),end=' '); u=r[4:7]/np.linalg.norm(r[4:7]); print('pairs',len(i),'dir vs true sphere axis deg',round(float(np.degrees(np.arccos(np.clip(u@-q,-1,1)))),1))
print('worst difference from numpy',worst,'| first call ms',round(ts[0]),'| later p50 ms',round(float(np.median(ts[1:])),2))
