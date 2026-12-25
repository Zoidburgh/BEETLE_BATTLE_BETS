# S1 CHECK: _surface_speed (hit_rule.py) against how far the drawn voxels really move in one step, all 8 types.
# The reference is not a copy: it is place_animated_beetle's own source, cut out of beetle_physics.py and run without
# its rounding to whole voxels. Run from repo root: python plans/combat_audit_tools/hit_surface_speed.py
import os,sys,copy,warnings; warnings.filterwarnings('ignore')
exec(open('plans/combat_audit_tools/shape_audit.py').read().split("if __name__")[0].replace("os.path.abspath(__file__)","'plans/combat_audit_tools/x'"))
exec(compile(open('plans/combat_audit_tools/hit_rule.py').read(),'hit_rule.py','exec'),ns)
P=ns['physics_params']; ST=ns['BEETLE_TYPE_STATS']; DT=1/60; TID={n:i for i,n in enumerate(NAMES)}
SA,SP=ns['SPRAY_AIM_MAX'],ns['SPIDER_AIM_MAX']; YO=ns.get('RENDER_Y_OFFSET',0.)
# ---- the drawing itself
fn=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='place_animated_beetle')
fn=copy.deepcopy(fn); fn.decorator_list=[]; fn.args.args[0].annotation=None
def names(n): return {t.id for t in ast.walk(n) if isinstance(t,ast.Name) and isinstance(t.ctx,ast.Store)}
first,second=[n for n in fn.body if isinstance(n,ast.For)][:2]
def cut(loop):          # keep a voxel loop up to grid_z = ..., then note the position
    i=max(k for k,s in enumerate(loop.body) if isinstance(s,ast.Assign) and 'grid_z' in names(s)); loop.body=loop.body[:i+1]+ast.parse('OUT.append((grid_x,grid_y,grid_z))').body
cut(first)
for l in [n for n in second.body if isinstance(n,ast.For)]: cut(l)
fn.body=[s for s in fn.body[:fn.body.index(first)] if 'beetle_stamp_bounds' not in ast.unparse(s)]+[first,second]
class Fld(list): __getitem__=lambda s,i:list.__getitem__(s,0 if i is None else i)
class SmoothTI: round=staticmethod(lambda v:v); cos=math.cos; sin=math.sin; min=staticmethod(min); max=staticmethod(max); sqrt=math.sqrt; f32=float; i32=int; cast=staticmethod(lambda v,t:v)
def drawer(t,g):
    env=dict(ti=SmoothTI,int=lambda v:v,float=float,abs=abs,range=range,slot=0,RENDER_Y_OFFSET=YO,OUT=[]); S=type('S',(),{})(); S.n_grid=128; env['simulation']=S
    B=g[0]; env['body_cache_size']=Fld([len(B)])
    for a,c in enumerate('xyz'): env['body_cache_'+c]=[int(q[a]) for q in B]
    for nm,part in (('leg',g[1]),('leg_tip',g[2])):
        st,en,al=[],[],[]
        for i in range(8): st.append(len(al)); al+=[q[:3] for q in part[i]] if i<len(part) else []; en.append(len(al))
        env[nm+'_start_idx'],env[nm+'_end_idx']=st,en
        for a,c in enumerate('xyz'): env[f'{nm}_cache_{c}']=[int(q[a]) for q in al]
    env['giraffe_pivot_x'],env['giraffe_pivot_y']=Fld([float(PIV[0])]),Fld([int(PIV[1])])
    exec(compile(ast.fix_missing_locations(ast.Module([fn],[])),'drawing','exec'),env)
    def draw(b,lift=False):   # walk phase pi: every leg on the ground or at the turning point; same phase before / after
        env['OUT'].clear(); s=ns['_slot_of'](b); bl,bb=ns['_slot_body_dims'](s)
        env['place_animated_beetle']([b.x,b.y,b.z,b.rotation,b.pitch,b.roll,b.horn_pitch,b.horn_yaw,math.radians(15.+b.tail_rotation_angle),b.horn_type_id,0.,1,2,3,0.,0,DEFP.get(b.horn_type,0.),bl,bb,0,0,0.,0.,0.,ns['spray_aim'][s]*SA,ns['spider_aim'][s]*SP])
        return np.array(env['OUT'])-(64.,YO,64.)
    return draw
def setsize(slot,sh,pr,bl,bb,bw,ll):
    c='blue' if slot==0 else 'red'
    for k,v in dict(horn_shaft=sh,horn_prong=pr,body_length=bl,back_body_height=bb,body_width=bw,leg_length=ll).items(): setattr(_W,f'{c}_{k}_value',v)
def make(t,slot,size):
    sh,pr,bl,bb,bw,ll=size; setsize(slot,*size); g=ns['generate_beetle_geometry'](sh,pr,4,bb,bl,bw,ll,t)
    if t=='giraffe': PIV[:]=ns['generate_beetle_geometry']._giraffe_pivot
    b=ns['Beetle'](0.,0.,0.,5+slot); b.horn_type=t; b.horn_type_id=TID[t]; b.horn_shaft_len=sh; b.horn_prong_len=pr
    lab=np.array([0]*len(g[0])+[1]*sum(len(l) for q in(g[1],g[2]) for l in q)); return b,drawer(t,g),lab
def pose(b,rng,tilt=.6):
    st=ST[b.horn_type_id]; s=ns['_slot_of'](b); b.x,b.y,b.z=rng.uniform(-9,9),rng.uniform(0,5),rng.uniform(-9,9); b.rotation=rng.uniform(-3.1,3.1); b.pitch,b.roll=rng.uniform(-tilt,tilt),rng.uniform(-tilt,tilt)
    b.horn_pitch=math.radians(rng.uniform(st['pitch_dn'],st['pitch_up'])); b.horn_yaw=math.radians(rng.uniform(st['yaw_min'],st['yaw_max'])) if b.horn_type!='scorpion' else 0.; b.tail_rotation_angle=rng.uniform(-24,19)
    ns['spray_aim'][s]=rng.uniform(-.95,.95); ns['spider_aim'][s]=rng.uniform(-.95,-.05); return still(b)
def still(b):
    for k in('vx','vy','vz','angular_velocity','turn_input_rate','pitch_velocity','roll_velocity','horn_pitch_velocity','horn_yaw_velocity','tail_vel','spray_aim_vel','spider_aim_vel'): setattr(b,k,0.)
    return b
def rates(b,what,rng):          # the fastest each thing gets in play
    st=ST[b.horn_type_id]; g=lambda:rng.choice((-1,1)); t=b.horn_type
    if what in('walk','all'): b.vx,b.vz,b.vy=rng.uniform(-15,15),rng.uniform(-15,15),rng.uniform(-6,12)
    if what in('turn','all'): b.turn_input_rate=g()*ns['ROTATION_SPEED']*st['turn']*1.3*1.3
    if what in('spin','all'): b.angular_velocity=g()*4.
    if what in('horn pitch / claws','all') and t not in('bombardier','spider'): b.horn_pitch_velocity=g()*ns['HORN_TILT_SPEED']*st['tilt']
    if what in('horn sweep / twist','all') and t not in('bombardier','spider','scorpion'): b.horn_yaw_velocity=g()*ns['HORN_YAW_SPEED']*st['yaw']
    if what in('tail / aim','all'):
        if t=='scorpion': b.tail_vel=-math.radians(50)
        if t=='bombardier': b.spray_aim_vel=g()*2.7*SA
        if t=='spider': b.spider_aim_vel=g()*ns['SPIDER_AIM_SPEED']*SP
    if what in('tilt','all'): b.pitch_velocity,b.roll_velocity=g()*6.,g()*6.
def moved(b,h):                 # the step the game makes with these rates
    c=copy.copy(b); s=ns['_slot_of'](b); keep=ns['spray_aim'][s],ns['spider_aim'][s]
    c.x+=b.vx*h; c.y+=b.vy*h; c.z+=b.vz*h; c.rotation+=(b.turn_input_rate+b.angular_velocity)*h; c.pitch+=b.pitch_velocity*h; c.roll+=b.roll_velocity*h
    c.horn_pitch+=b.horn_pitch_velocity*h; c.horn_yaw+=b.horn_yaw_velocity*h; c.tail_rotation_angle+=math.degrees(b.tail_vel)*h
    return c,(keep[0]+b.spray_aim_vel/SA*h,keep[1]+b.spider_aim_vel/SP*h),keep,s
def real(b,draw):               # voxel speeds over one step, centered on now
    q=[]
    for h in(-DT/2,DT/2):
        c,aim,keep,s=moved(b,h); ns['spray_aim'][s],ns['spider_aim'][s]=aim; q.append(draw(c)); ns['spray_aim'][s],ns['spider_aim'][s]=keep
    return (q[1]-q[0])/DT
SIZES=[(12,5,12,6,7,8),(8,3,9,4,5,6),(15,6,14,8,9,10)]
WHAT=['walk','turn','spin','tilt','horn pitch / claws','horn sweep / twist','tail / aim','all']
if __name__=='__main__':
    print('ONE STEP, every drawn voxel. error = |formula - drawn| in voxels per second. leg = legs only'); bad=0
    for t in NAMES:
        for w in WHAT:
            rng=random.Random(7); E=[];V=[];L=[]; far=[]
            for sz in SIZES:
                b,draw,lab=make(t,0,sz)
                for _ in range(3):
                    pose(b,rng); rates(b,w,rng); X=draw(b); R=real(b,draw); 
                    if np.abs(R).max()<1e-6: continue
                    pick=rng.sample(range(len(X)),min(150,len(X))); U=[ns['_surface_speed'](b,*X[i]) for i in pick]; e=np.linalg.norm(np.array([q[:3] for q in U])-R[pick],axis=1)
                    E+=list(e[lab[pick]==0]); L+=list(e[lab[pick]==1]); V+=list(np.linalg.norm(R[pick],axis=1)); far+=[(round(float(x),1),U[k][3],np.round(X[pick[k]],1)) for k,x in enumerate(e) if x>1. and lab[pick[k]]==0]
            if not V: continue
            bad+=len(far); print(f"{t:10} {w:20} speed avg {np.mean(V):5.1f} max {max(V):5.1f} | error avg {np.mean(E):.3f} worst {max(E):.2f} | leg worst {max(L or [0]):.2f} | off by > 1: {len(far)}/{len(E)} {far[:2] if far else ''}",flush=True)
    print('body / horn voxels off by more than 1:',bad)
    # ---- at real touches: the touch point is the middle of all touching voxel pairs
    print('AT TOUCHES: formula at the touch point against the average of the voxels that touch (all types against all types, everything moving)')
    rng=random.Random(3); al=[]; res=collections.defaultdict(list)
    for ta in NAMES:
        for tv in NAMES:
            for _ in range(6):
                A,da,_l=make(ta,0,SIZES[0]); pa=list(PIV); V,dv,_l=make(tv,1,SIZES[0]); pv=list(PIV)
                pose(A,rng,.25); pose(V,rng,.25); th=rng.uniform(-3.1,3.1); V.x,V.z,V.y=A.x+45*math.cos(th),A.z+45*math.sin(th),A.y; PIV[:]=pa; XA=da(A); PIV[:]=pv; XV=dv(V); s=0.
                while s<45:         # slide in until they touch
                    D=np.sqrt(((XA[:,None]-(XV-(s*math.cos(th),0,s*math.sin(th)))[None])**2).sum(2)); m=D.min()
                    if m<.8: break
                    s+=max(.1,(m-.75)*.9)
                else: continue
                V.x-=s*math.cos(th); V.z-=s*math.sin(th); XV=XV-(s*math.cos(th),0,s*math.sin(th)); i,j=np.where(D<=1.2)
                cp=((XA[i]+XV[j])/2).mean(0); wide=np.linalg.norm((XA[i]+XV[j])/2-cp,axis=1).max()
                for b,dr,k,X,pp in((A,da,i,XA,pa),(V,dv,j,XV,pv)):
                    PIV[:]=pp; rates(b,'all',rng); tr=real(b,dr)[k].mean(0); u=np.array(ns['_surface_speed'](b,*cp)[:3]); al.append((np.linalg.norm(u-tr),np.linalg.norm(tr),wide,b.horn_type))
    for lo,hi,nm in((0,3,'one spot (within 3 voxels)'),(3,99,'spread out / several spots')):
        q=np.array([(e,v) for e,v,w,_ in al if lo<=w<hi])
        if len(q): print(f"{nm:28} {len(q)} sides | speed avg {q[:,1].mean():5.1f} | error avg {q[:,0].mean():.2f} 95% {np.percentile(q[:,0],95):.2f} worst {q[:,0].max():.2f}")
    b,draw,_l=make('hercules',0,SIZES[0]); pose(b,rng); rates(b,'all',rng); X=draw(b); ns['_surface_speed'](b,*X[0]); t0=time.perf_counter()
    for i in range(300): ns['_surface_speed'](b,*X[i%len(X)])
    print(f"cost {(time.perf_counter()-t0)/300*1e6:.0f} us per point")
