"""Run one version of the web code on a fixed scene, save the result + time. python silk_ab.py <source.py> <out.npy>"""
import sys,ast,math,re,time; import numpy as np; sys.path.insert(0,'.'); P,O=sys.argv[1:3]; sys.argv=['x']
import taichi as ti, simulation
src=open(P,encoding='utf-8').read(); T=ast.parse(src); ns=dict(ti=ti,simulation=simulation,math=math,np=np,sys=sys,time=time,RENDER_Y_OFFSET=33.0)
a=src.index('# ============== SPIDER SILK PARTICLE'); la=src[:a].count('\n')+1; lb=max(n.end_lineno for n in T.body if getattr(n,'name','')=='check_silk_ball_collision')
def put(n): exec(compile(ast.Module([n],[]),P,'exec'),ns)
for n in T.body:
    if isinstance(n,ast.Assign) and n.lineno<la and isinstance(n.targets[0],ast.Name) and re.match(r'(SILK_|HORN_|BODY_|ARENA_RADIUS|floor_height_cache|SPIDER|SPRAY_AIM|TAIL|BALL_|MAX_)',n.targets[0].id):
        try: put(n)
        except Exception: pass
    if isinstance(n,ast.FunctionDef) and n.name=='_make_beetle_geo_fields': put(n); ns['beetle_geo']=[ns['_make_beetle_geo_fields']() for _ in range(4)]
rng=np.random.default_rng(1); vox=[(x,y,z) for x in range(-8,9) for y in range(0,6) for z in range(-4,5)]
for g in ns['beetle_geo']:
    for k in range(3):
        f=g['body_cache_'+'xyz'[k]]; arr=f.to_numpy(); arr[:len(vox)]=[v[k] for v in vox]; f.from_numpy(arr)
    g['body_cache_size'][None]=len(vox)
ns['floor_height_cache'].fill(0.)
W={'floor_height_ext','hole_hazard_active','hole_center_x','hole_center_z','HOLE_RADIUS','shot_open','_ground_bilinear','_shot_ground','_shot_land'}
for n in T.body:
    if getattr(n,'name',None) in W or (isinstance(n,ast.Assign) and getattr(n.targets[0],'id',None) in W): put(n)
for n in T.body:
    if la<=n.lineno<=lb:
        if isinstance(n,ast.Expr) and not (isinstance(n.value,ast.Constant)): continue
        put(n)
class B: pass
bs=[]
for i in range(4): b=B(); b.x,b.z=[(-14,0),(14,0),(0,16),(0,-18)][i]; b.y=1.; b.active=True; bs.append(b)
ball=B(); ball.active=False; ball.x=ball.y=ball.z=0.; ball.radius=4.; ns.update(beetles=bs,beetle_ball=ball,active_player_count=4)
st=lambda b:(b.x,b.y,b.z,.3,0.,0.,0.,0.,0.,0,8,4,0.,0.,0.,1)
# draw the beetles into the voxel grid one step late, like the game does
TR=(lambda: (ns['_transform_trig'](.3,0.,0.,0.,0.,0.,0.,0.,0.),)) if '_transform_trig' in ns else (lambda: ())
def _mk(s):
    tf=ns['transform_funcs'][s]; n=ns['beetle_geo'][s]['body_cache_size']; vid=simulation.PLAYER_VOXEL_IDS[s][0]
    @ti.kernel
    def stamp(x:ti.f32,y:ti.f32,z:ti.f32,v:ti.i32):
        for i in range(n[None]):
            w=tf(i,x,y,z,.3,0.,0.,0.,0.,0.,0,8,4,0.,0.,0.,*TR()); simulation.voxel_type[ti.cast(ti.round(w.x),ti.i32)+64,ti.cast(ti.round(w.y),ti.i32),ti.cast(ti.round(w.z),ti.i32)+64]=v
    return lambda q,on: stamp(*q,vid if on else 0)
ST=[_mk(s) for s in range(4)]; old=[None]*4
new='build_silk_spatial_grid' not in ns; out=[]; tt=dict(flying=[],still=[])
for step in range(420):
    if step<200:
        for k in range(2):
            i=simulation.num_silk[None]
            if i<600: 
                an=rng.uniform(0,2*np.pi); sp=rng.uniform(15,60); simulation.num_silk[None]=i+1; simulation.silk_active[i]=1; simulation.silk_stuck[i]=0; simulation.silk_owner[i]=k; simulation.silk_lifetime[i]=3.; simulation.silk_pos[i]=[bs[k].x+4*np.cos(an),39.,bs[k].z+4*np.sin(an)]; simulation.silk_vel[i]=[sp*np.cos(an),rng.uniform(-5,8),sp*np.sin(an)]
    for s in range(4):
        if old[s]: ST[s](old[s],0)
    for s in range(4): old[s]=(bs[s].x,bs[s].y,bs[s].z); ST[s](old[s],1)
    for i,b in enumerate(bs): b.x+=.05*math.sin(step*.05+i)
    t0=time.perf_counter()
    if new:
        nr=ns['update_silk_particles'](1/60,*([0] if '_shot_land' in ns else []),*[q for b in bs for q in (b.x,b.y,b.z,1.)]); ns['check_silk_beetle_collisions']([st(b) if nr>>i&1 else None for i,b in enumerate(bs)])
        if step%2: ns['count_floor_silk_under_all']()      # once per frame at 2 steps per frame
    else:
        ns['build_silk_spatial_grid'](); ns['update_silk_particles'](1/60); ns['check_silk_beetle_collisions']([st(b) for b in bs]); ns['count_floor_silk_under_all']()
    d=(time.perf_counter()-t0)*1000
    if step>20: tt['still' if step>390 else 'flying'].append(d)
    if step%2: out.append(np.concatenate([simulation.silk_on.to_numpy(),simulation.silk_under.to_numpy(),simulation.silk_stuck.to_numpy(),simulation.silk_stuck_voxel_idx.to_numpy(),np.round(simulation.silk_pos.to_numpy().ravel(),3),np.round(simulation.silk_lifetime.to_numpy(),3)]))
np.save(O,np.array(out)); print('NEW' if new else 'OLD','ms per step: webs flying %.3f, all lying still %.3f'%(np.median(tt['flying']),np.median(tt['still'])),'| stuck floor/beetle',(simulation.silk_stuck.to_numpy()==1).sum(),(simulation.silk_stuck.to_numpy()==2).sum(),'under',simulation.silk_under.to_numpy())
