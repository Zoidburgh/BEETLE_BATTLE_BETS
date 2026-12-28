# SHADOWS AT THE BOARD'S EDGE (real kernels, on the CPU): how much of a shadow is drawn past the board's outline (what its edge is
# drawn along), and how much is missing on it. Also: where the voxel cells and the outline disagree by more than the edge band.
# Run from repo root: ... shadow_edge_check.py [arena ...]   REN_DIR=<folder with an older renderer.py> for before / after
import sys, os, time, numpy as np
W=sys.argv[1:]; sys.argv=['x','--backend','cpu','--fresh']; sys.path.insert(0,os.getcwd())
import simulation as sim
if os.environ.get('REN_DIR'): sys.path.insert(0,os.environ['REN_DIR'])
import renderer as R
S=10; g=(np.arange(128*S)+.5)/S-64.5; X,Z=np.meshgrid(g,g,indexing='ij')
def raster(T3):
    hit=np.zeros(X.shape,bool)
    for T in T3:
        x,z=T[:,0],T[:,2]; d=(z[1]-z[2])*(x[0]-x[2])+(x[2]-x[1])*(z[0]-z[2])
        if abs(d)<1e-6 or T[:,1].max()<0: continue
        i0,i1=[int(np.clip((v+64.5)*S,0,128*S-1)) for v in (x.min(),x.max())]; k0,k1=[int(np.clip((v+64.5)*S,0,128*S-1)) for v in (z.min(),z.max())]
        px,pz=X[i0:i1+1,k0:k1+1],Z[i0:i1+1,k0:k1+1]; a=((z[1]-z[2])*(px-x[2])+(x[2]-x[1])*(pz-z[2]))/d; b=((z[2]-z[0])*(px-x[2])+(x[0]-x[2])*(pz-z[2]))/d
        hit[i0:i1+1,k0:k1+1]|=(a>=-1e-4)&(b>=-1e-4)&(a+b<=1.0001)
    return hit
def wide(b):
    c=0
    while b.any() and c<60: b=b&np.roll(b,1,0)&np.roll(b,-1,0)&np.roll(b,1,1)&np.roll(b,-1,1); c+=1
    return 2*c/S
tri=np.array(R._shadow_indices_np).reshape(-1,3)-R.SHADOW_VERT_BASE; tri=tri[(tri>=0).all(1)&(tri<R.SHADOW_VERTS_PER_DISC).all(1)]
MODES=dict(beetle=1,donut=2,x_stage=3,barbell=4,figure8=9,yinyang=5,hourglass=6,square_bridge=7,square=11,cut_square=11,squiggle=10,star=12,tristar=12,tripad=13)
for name in W or list(MODES)+list(sim.SHAPE_ARENAS):
    F=None; R.hole_params[None]=[0,0,0]; R.board_break_mask_active[None]=0
    try:
        if hasattr(sim,'clear_terrain_high_rows'): sim.clear_terrain_high_rows()
        if name in ('star','tristar'): sim.init_star_arena(name)
        elif name in MODES: getattr(sim,'init_%s_arena'%name)()
        else: sim.init_shape_arena(name); F=sim.terrain_height_grid(name) if 'terrain' in sim.ARENAS[name] else None
        for at in ('current_star','star_name','active_star','STAR_NAME'):
            if hasattr(sim,at): setattr(sim,at,name)
        R.set_arena_snap(MODES.get(name,14))
    except Exception as e: print(name,'skipped:',type(e).__name__,e); continue
    if F is not None:
        F=F.astype(np.float32); on=F>-500; R.terrain_floor_mode[None]=1; R.terrain_h.from_numpy(np.where(on,F,-1000.).astype(np.float32)); R.terrain_h_ext.from_numpy(sim.terrain_height_grid(name,extended=True).astype(np.float32))
    else: R.terrain_floor_mode[None]=0; v=sim.voxel_type.to_numpy()[:,33:36]; on=((v==2)|(v==21)).any(1)
    C=R.sdf_cache.to_numpy(); c=C[0:256:2,0:256:2]; odd=((c>.75)&on)|((c<-.75)&~on)     # (cell centers)
    fx=(X+64.5); i=np.clip(fx.astype(int),1,126); fz=(Z+64.5); k=np.clip(fz.astype(int),1,126); fx=fx-i; fz=fz-k; a,b=2*i-1,2*k-1
    board=((C[a,b]*(1-fx)+C[a+2,b]*fx)*(1-fz)+(C[a,b+2]*(1-fx)+C[a+2,b+2]*fx)*fz)<0
    rim=board&~(np.roll(board,1,0)&np.roll(board,-1,0)&np.roll(board,1,1)&np.roll(board,-1,1)); I,Kk=np.nonzero(rim); rng=np.random.default_rng(1); over=[];miss=[];wo=[];wm=[]
    for _ in range(30):
        q=rng.integers(len(I)); r=rng.uniform(3,10); cx,cz=g[I[q]]+rng.uniform(-.7,.7)*r,g[Kk[q]]+rng.uniform(-.7,.7)*r
        R.num_shadow_discs[None]=1; R.shadow_disc_params[0]=[cx,cz,r]; R.build_shadow_discs(33.,sim.voxel_type,128,1,R.floor_vertices,R.floor_normals,R.floor_colors,R.SHADOW_VERT_BASE)
        P=R.floor_vertices.to_numpy()[R.SHADOW_VERT_BASE:]; sh=raster(P[tri]); full=np.hypot(X-cx,Z-cz)<r*.99
        o=sh&~board; m=full&board&~sh; over.append(o.sum()/S/S); miss.append(m.sum()/S/S); wo.append(wide(o)); wm.append(wide(m))
    print('%-13s cells unlike outline %3d | past the edge %5.2f voxels2 on average, widest %.1f | missing on the board %5.2f, widest %.1f'%(name,odd.sum(),np.mean(over),max(wo),np.mean(miss),max(wm)),flush=True)
