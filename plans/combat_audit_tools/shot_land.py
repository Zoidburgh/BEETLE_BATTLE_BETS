"""Do venom / spray shots and webs land on the real ground? python shot_land.py [source.py]
Fires both over every arena type, measures the height error where they come to rest."""
import sys,ast,math,re,time; import numpy as np; sys.path.insert(0,'.'); P=(sys.argv+['beetle_physics.py'])[1]; sys.argv=['x']
import taichi as ti, simulation
src=open(P,encoding='utf-8').read(); T=ast.parse(src)
ns=dict(ti=ti,simulation=simulation,math=math,np=np,RENDER_Y_OFFSET=33.0,board_break_active=False,shrink_radius=None)
want={'floor_height_cache','floor_height_ext','floor_height_ext_np','floor_height_np','hole_hazard_active','hole_center_x','hole_center_z','HOLE_RADIUS','ARENA_RADIUS','SILK_HIT_RADIUS','shot_open','spray_landed','_shot_open_key','bb_mask_np','shrink_mask_np',
 '_ground_bilinear','terrain_sample','sync_shot_holes','_shot_ground','_shot_land','update_spray_particles','silk_pos_to_grid','check_silk_nearby_grid','update_silk_particles'}
for n in T.body:
    nm=n.name if isinstance(n,ast.FunctionDef) else n.targets[0].id if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) else ''
    if nm in want or re.match(r'SILK_[A-Z_]+$',nm):
        try: exec(compile(ast.Module([n],[]),P,'exec'),ns)
        except NameError as e: print('skip',nm,e)
rng=np.random.default_rng(3); N=480; dt=1/60
def run(name,kind,setup=None):
    g=simulation.terrain_height_grid(name) if name else None; ter=g is not None
    if not ter:
        c=np.arange(128)-64.; X,Z=np.meshgrid(c,c,indexing='ij'); r=np.hypot(X,Z); g=np.where((r<40)&(r>12),0.,-1000.).astype(np.float32)   # flat ring with a hole
        e=np.zeros((128,128),np.float32)
    else: e=simulation.terrain_height_grid(name,extended=True)
    ns['floor_height_np']=g; ns['floor_height_ext_np']=e; ns['floor_height_cache'].from_numpy(g); ns['floor_height_ext'].from_numpy(e)
    ns['board_break_active']=False
    if setup: setup()
    ns['sync_shot_holes']()
    F=simulation; pre='spray' if kind=='spray' else 'silk'; f=lambda q:getattr(F,pre+'_'+q)
    M=f('pos').shape[0]; pos=np.zeros((M,3),np.float32); vel=pos.copy(); k=0
    while k<N:
        x,z=rng.uniform(-45,45,2); i,j=int(x+64),int(z+64)
        if g[i,j]<-500: continue
        an=rng.uniform(0,2*math.pi); sp=rng.uniform(17,80); pos[k]=(x,33+g[i,j]+6,z); vel[k]=(sp*math.cos(an),rng.uniform(-28,8),sp*math.sin(an)); k+=1
    f('pos').from_numpy(pos); f('vel').from_numpy(vel); f('lifetime').fill(5.); f('active').fill(0); f('owner').fill(0)
    a=np.zeros(M,np.int32); a[:N]=1; f('active').from_numpy(a); getattr(F,'num_'+pre)[None]=N
    if pre=='silk': F.silk_stuck.fill(0)
    for _ in range(130):
        if pre=='spray': ns['update_spray_particles'](dt,int(ter))
        else: ns['update_silk_particles'](dt,int(ter),*[0.]*16)
    p=f('pos').to_numpy()[:N]; al=f('active').to_numpy()[:N]==1; v=f('vel').to_numpy()[:N]
    st=al&((F.silk_stuck.to_numpy()[:N]==1) if pre=='silk' else (np.abs(v[:,1])<.6)&(np.hypot(v[:,0],v[:,2])<.5))
    h=np.array([ns['_np_ground'](q[0],q[2],ter) for q in p[st]]); er=p[st,1]-33-h
    on=np.array([g[min(127,max(0,int(math.floor(q[0]+64)))),min(127,max(0,int(math.floor(q[2]+64))))]>-500 for q in p[st]])
    fall=al&~st; fy=p[fall,1]-33
    ug=0
    print('%-12s %-5s landed %3d (on real floor %3d) height above ground min %.2f median %.2f max %.2f | fell off %3d, spaced out %d'%(name or 'flat ring',kind,st.sum(),on.sum(),er.min(),np.median(er),er.max(),fall.sum(),N-al.sum()))
    return p,st
def _np_ground(x,z,ter):
    return ns['terrain_sample'](x,z) if ter else 0.
ns['_np_ground']=_np_ground
for nm in [None]+[k for k,a in simulation.ARENAS.items() if 'terrain' in a]:
    for kind in ('spray','silk'): run(nm,kind)
def br():
    m=np.zeros((128,128),np.uint8); m[64:,:]=1; ns['bb_mask_np']=m; ns['board_break_active']=True
p,st=run(None,'spray',br); print('half the board gone: landed on the missing half:',(p[st,0]>0.01).sum())
ns['board_break_active']=False; ns['sync_shot_holes'](); ns['hole_hazard_active'][None]=1; ns['hole_center_x'][None]=26.; ns['hole_center_z'][None]=0.
p,st=run(None,'spray'); print('moving hole: landed inside it:',(np.hypot(p[st,0]-26,p[st,2])<15.9).sum())
