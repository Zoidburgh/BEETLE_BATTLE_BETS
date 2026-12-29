# SHADOWS OVER FOLDS (cliff edges), real kernels on the CPU: how much of a shadow is under the ground = torn, how far it floats, and is it darker than the
# ground it lies on. Run from repo root: ... shadow_fold_check.py [arena ...]   REN_DIR=<folder with an older renderer.py> for before / after
import sys, os, time, numpy as np
W=sys.argv[1:] or ['slope_test','koth','dunes','ridge','halfpipe']; sys.argv=['x','--backend','cpu']; sys.path.insert(0,os.getcwd())
import simulation as sim
if os.environ.get('REN_DIR'): sys.path.insert(0,os.environ['REN_DIR'])
import renderer as R
tri=np.array(R._shadow_indices_np).reshape(-1,3)-R.SHADOW_VERT_BASE; tri=tri[(tri>=0).all(1)&(tri<R.SHADOW_VERTS_PER_DISC).all(1)]
B=np.array([(a,b,1-a-b) for a in np.linspace(.05,.9,6) for b in np.linspace(.05,.9,6) if a+b<.97])
for name in W:
    F=sim.terrain_height_grid(name); H=np.asarray(sim.terrain_height_grid(name,extended=True),float); R.hole_params[None]=[0,0,0]; R.board_break_mask_active[None]=0
    sim.init_shape_arena(name); R.set_arena_snap(14); on=F>-500; R.terrain_floor_mode[None]=1; R.terrain_h.from_numpy(np.where(on,F,-1000.).astype(np.float32)); R.terrain_h_ext.from_numpy(H.astype(np.float32))
    R.fill_terrain_corners(sim.voxel_type,128); sh=R._corner_at.to_numpy()[...,1]; bc=np.array(sim.board_color[None])
    gx,gz=np.gradient(H); bend=np.hypot(*[np.abs(np.gradient(q)[d]) for d,q in((0,gx),(1,gz))]); spots=np.argwhere(on&(bend>.6)) if (on&(bend>.6)).sum()>50 else np.argwhere(on)
    rng=np.random.default_rng(1); torn=[];fl=[];li=[];tm=[]
    for _ in range(80):
        i,k=spots[rng.integers(len(spots))]; r=rng.uniform(3,10); R.num_shadow_discs[None]=1; R.shadow_disc_params[0]=[i-64+rng.random(),k-64+rng.random(),r]
        t=time.perf_counter(); R.build_shadow_discs(33.,sim.voxel_type,128,1,R.floor_vertices,R.floor_normals,R.floor_colors,R.SHADOW_VERT_BASE); tm.append(time.perf_counter()-t)
        P=R.floor_vertices.to_numpy()[R.SHADOW_VERT_BASE:][tri]; C=R.floor_colors.to_numpy()[R.SHADOW_VERT_BASE:][tri]; N=R.floor_normals.to_numpy()[R.SHADOW_VERT_BASE:][:R.SHADOW_VERTS_PER_DISC]; assert np.allclose(N,[0,1,0])
        ar=np.abs((P[:,1,0]-P[:,0,0])*(P[:,2,2]-P[:,0,2])-(P[:,2,0]-P[:,0,0])*(P[:,1,2]-P[:,0,2])); w=np.repeat(ar,len(B)); p=np.einsum('bj,tjc->tbc',B,P).reshape(-1,3); c=np.einsum('bj,tjc->tbc',B,C).reshape(-1,3)
        fx=np.clip(p[:,0]+64,0,126.99); fz=np.clip(p[:,2]+64,0,126.99); a,b=fx.astype(int),fz.astype(int); fx-=a; fz-=b; y=(H[a,b]*(1-fx)+H[a+1,b]*fx)*(1-fz)+(H[a,b+1]*(1-fx)+H[a+1,b+1]*fx)*fz+33+R.VOXEL_RADIUS
        d=p[:,1]-y; g=w>1e-6
        if not g.any(): continue
        u=np.clip((p[:,0]+64.5).astype(int),0,127); v=np.clip((p[:,2]+64.5).astype(int),0,127); ground=sh[u,v].mean(1)*bc.sum()
        torn.append((w*(d<0)).sum()/w.sum()*100); fl.append(np.percentile(d[g],99)); li.append((w*(c.sum(1)>ground+.01)).sum()/w.sum()*100)
    print('%-11s torn: average %5.2f%%, worst %5.1f%% | floats up to %.2f (99%%) | lighter than its ground: %5.1f%% of it | %.2f ms'%(name,np.mean(torn),max(torn),max(fl),np.mean(li),np.median(tm)*1000),flush=True)
