# SLOPED GROUND DRAWING: how long does each of its kernels take to compile from nothing, and does it draw the same tiles as before?
# Run from repo root: ... terrain_draw_same.py save|same <file.npz>     (REN_DIR=<folder with an older renderer.py>)   No cache is used or written.
# FLAT=1: the flat arenas instead (extract_voxels + merge_interior_floor), with their voxels.
import sys, os, time, numpy as np
MODE,FILE=sys.argv[1:3]; sys.argv=['x','--backend','cpu','--fresh']; sys.path.insert(0,os.getcwd())
import simulation as sim
if os.environ.get('REN_DIR'): sys.path.insert(0,os.environ['REN_DIR'])
import renderer as R
vt=sim.voxel_type
STEPS=[('extract_voxels',lambda:R.extract_voxels(vt,128,1,0)),('mark_open_columns',lambda:R.mark_open_columns())]
if hasattr(R,'fill_terrain_corners'): STEPS.append(('fill_terrain_corners',lambda:R.fill_terrain_corners(vt,128)))
STEPS+=[(n,(lambda n:lambda:getattr(R,n)(vt,128))(n)) for n in ('merge_terrain_smooth','merge_terrain_rects','emit_terrain_rim','emit_terrain_underlay')]
first={}; ms={}
def build():
    R.num_floor_quads[None]=0; R.num_voxels[None]=0
    for n,f in STEPS:
        if n in SKIP: continue
        t=time.perf_counter(); f(); R.num_floor_quads[None]; t=time.perf_counter()-t
        if n not in first: first[n]=t; print('  compile %-22s %6.1f s'%(n,t),flush=True)
        else: ms.setdefault(n,[]).append(t*1e3)
    m=R.num_floor_quads[None]
    q=np.concatenate([F.to_numpy()[:m*4].reshape(m,-1) for F in (R.floor_vertices,R.floor_normals,R.floor_colors)],1)
    if FLAT:
        n=R.num_voxels[None]; v=np.concatenate([R.voxel_positions.to_numpy()[:n],R.voxel_colors.to_numpy()[:n],R.voxel_radii.to_numpy()[:n,None]],1); q=np.concatenate([q,np.pad(v,((0,0),(0,q.shape[1]-7)))])
    return q[np.lexsort(np.round(q,3).T[::-1])]
FLAT=bool(os.environ.get('FLAT'))
if FLAT: STEPS=[STEPS[0],('merge_interior_floor',lambda:R.merge_interior_floor(vt,128,33))]
SKIP=set(os.environ.get('SKIP','').split(','))
D=np.hypot(*np.meshgrid(np.arange(128)-64,np.arange(128)-64,indexing='ij')); out={}
MODES=dict(beetle=1,donut=2,x_stage=3,barbell=4,figure8=9,yinyang=5,hourglass=6,square_bridge=7,square=11,cut_square=11,squiggle=10,star=12,tristar=12,tripad=13)
for name in [n for n in (list(MODES) if FLAT else [])+list(sim.SHAPE_ARENAS) if FLAT != ('terrain' in sim.ARENAS.get(n,{}))]:
    if name in ('star','tristar'): sim.init_star_arena(name)
    elif name in MODES: getattr(sim,'init_%s_arena'%name)()
    else: sim.init_shape_arena(name)
    R.set_arena_snap(MODES.get(name,14)); on=np.ones((128,128),bool)
    if FLAT: R.set_terrain_mode(False)
    else: F=sim.terrain_height_grid(name).astype(np.float32); on=F>-500; R.set_terrain_mode(True); R.set_terrain_smooth(True); R.terrain_h.from_numpy(np.where(on,F,-1000.).astype(np.float32)); R.terrain_h_ext.from_numpy(sim.terrain_height_grid(name,extended=True).astype(np.float32)); R.goal_tint_on[None]=int(name=='ballbowl')
    brk=np.zeros((128,128),np.int32); brk[60:67,20:110]=1; brk[70:100,64:80]=1; brk&=on; shr=((D>30)&on).astype(np.int32)
    for lab,hp,mask in (('whole',[0,0,0],None),('hole',[11.3,-9.6,16.],None),('break',[0,0,0],brk),('shrink',[0,0,0],shr)):
        R.hole_params[None]=hp; R.board_break_mask_active[None]=0 if mask is None else 1
        if mask is not None: R.board_break_mask.from_numpy(mask)
        out[name+' '+lab]=build()
print('per rebuild, ms: '+', '.join('%s %.1f'%(n,np.median(v)) for n,v in ms.items())); print('compile in all %.0f s'%sum(first.values()))
if MODE=='save': np.savez_compressed(FILE,**out); print('saved',len(out),'pictures')
else:
    old=np.load(FILE); bad=0
    for n,q in out.items():
        o=old[n]; o=o[np.lexsort(np.round(o,3).T[::-1])]; same=o.shape==q.shape and abs(o-q).max()<2e-5
        if not same: bad+=1; print('  DIFFERENT %-18s tiles %d -> %d, biggest difference %s'%(n,len(o),len(q),'%.7f'%abs(o-q).max() if o.shape==q.shape else '-'))
    print('the same (to 0.00002): %d of %d'%(len(out)-bad,len(out)))
