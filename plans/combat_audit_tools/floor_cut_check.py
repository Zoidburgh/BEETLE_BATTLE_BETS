# HOLE / BROKEN BOARD / SHRUNK EDGE in the drawn floor of the sloped arenas (real drawing kernels, on the CPU). Where there is board the floor must be drawn, where it is
# missing nothing may be, and the heights must be the ground's. Run from repo root: ... floor_cut_check.py [arena ...]
import sys, os, time, numpy as np
W=sys.argv[1:] or ['koth','dunes','halfpipe','funnel']; sys.argv=['x','--backend','cpu','--fresh']; sys.path.insert(0,os.getcwd())
import simulation as sim, renderer as R
def surf(H,x,z):
    fx=np.clip(x+64,0,126.999); fz=np.clip(z+64,0,126.999); i=fx.astype(int); k=fz.astype(int); tx=fx-i; tz=fz-k
    return (H[i,k]*(1-tx)+H[i+1,k]*tx)*(1-tz)+(H[i,k+1]*(1-tx)+H[i+1,k+1]*tx)*tz
def build():
    R.num_floor_quads[None]=0; vt=sim.voxel_type
    R.extract_voxels(vt,128,1,0); a=R.num_floor_quads[None]; R.mark_open_columns(); R.merge_terrain_smooth(vt,128); R.merge_terrain_rects(vt,128); R.emit_terrain_rim(vt,128); n=R.num_floor_quads[None]; R.emit_terrain_underlay(vt,128)
    m=R.num_floor_quads[None]; V=R.floor_vertices.to_numpy()[:m*4].reshape(-1,4,3); return a,n,m,V
S=8; g=(np.arange(128*S)+.5)/S-64.5; X,Z=np.meshgrid(g,g,indexing='ij')      # sample points, drawn coordinates
def raster(V):
    top=np.full(X.shape,-999.)
    for q in V:
        for T in (q[[0,1,2]],q[[0,2,3]]):
            x,y,z=T[:,0],T[:,1],T[:,2]; d=(z[1]-z[2])*(x[0]-x[2])+(x[2]-x[1])*(z[0]-z[2])
            if abs(d)<1e-6: continue
            i0,i1=[int(np.clip((v+64.5)*S,0,128*S-1)) for v in (x.min(),x.max())]; k0,k1=[int(np.clip((v+64.5)*S,0,128*S-1)) for v in (z.min(),z.max())]
            px,pz=X[i0:i1+1,k0:k1+1],Z[i0:i1+1,k0:k1+1]; a=((z[1]-z[2])*(px-x[2])+(x[2]-x[1])*(pz-z[2]))/d; b=((z[2]-z[0])*(px-x[2])+(x[0]-x[2])*(pz-z[2]))/d
            m=(a>=-1e-4)&(b>=-1e-4)&(a+b<=1.0001); t=top[i0:i1+1,k0:k1+1]; t[m]=np.maximum(t[m],(a*y[0]+b*y[1]+(1-a-b)*y[2])[m])
    return top
D=np.hypot(*np.meshgrid(np.arange(128)-64,np.arange(128)-64,indexing='ij')); cell=lambda M: np.repeat(np.repeat(M,S,0),S,1)
for name in W:
    sim.init_shape_arena(name); F=sim.terrain_height_grid(name).astype(np.float32); H=sim.terrain_height_grid(name,extended=True).astype(np.float32); on=F>-500
    R.load_sdf_params(); R.set_arena_snap(14); R.set_terrain_mode(True); R.set_terrain_smooth(True); old=np.where(on,33+np.rint(F),-1).astype(np.int32); R.terrain_col_top.from_numpy(old); R.terrain_h.from_numpy(np.where(on,F,-1000.).astype(np.float32)); R.terrain_h_ext.from_numpy(H)
    R.hole_params[None]=[0,0,0]; R.board_break_mask_active[None]=0; R.mark_open_columns(); print(name,'columns as before:',bool((R.terrain_col_top.to_numpy()==old).all()))
    _,_,_,V=build(); full=raster(V)>0; brk=np.zeros((128,128),np.int32); brk[60:67,20:110]=1; brk[70:100,64:80]=1; brk&=on; shr=((D>30)&on).astype(np.int32)
    for lab,hp,mask in (('nothing',[0,0,0],None),('hole',[11.3,-9.6,16.],None),('break',[0,0,0],brk),('shrink',[0,0,0],shr),('hole + break',[11.3,-9.6,16.],brk)):
        R.hole_params[None]=hp; R.board_break_mask_active[None]=0 if mask is None else 1
        if mask is not None: R.board_break_mask.from_numpy(mask)
        a,n,m,V=build(); t0=time.perf_counter(); build(); ms=(time.perf_counter()-t0)*1e3; top=raster(V); got=top>0; gone=np.zeros(X.shape,bool)
        if hp[2]: gone|=np.hypot(X-hp[0],Z-hp[1])<hp[2]
        if mask is not None: gone|=cell(mask)>0
        want=full&~gone; hid=want&~got; ghost=got&gone&full; e=(top-33.-R.VOXEL_RADIUS-surf(H,X,Z))[got&want]
        # how far from the cut the wrong spots are: only a thin line along it is fine
        def far(b):
            q=b.copy(); c=0
            while q.any() and c<60: q=q&np.roll(q,1,0)&np.roll(q,-1,0)&np.roll(q,1,1)&np.roll(q,-1,1); c+=1
            return c/S
        print('  %-13s quads %4d (flat leftovers %d) %.1f ms | board not drawn %5.1f voxels2, widest %.2f | drawn where missing %5.1f, widest %.2f | height off p99 %.2f max %.2f'%(lab,m,a,ms,hid.sum()/S/S,2*far(hid),ghost.sum()/S/S,2*far(ghost),np.percentile(abs(e),99),abs(e).max()))
