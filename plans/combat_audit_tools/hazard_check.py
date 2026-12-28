# HAZARDS on standing beetles, ball and bomb: runs the hazard blocks of the real main loop. BP_SRC=<source> to compare old / new. Run from repo root:
#   python plans/combat_audit_tools/hazard_check.py sandstorm|tornado|laser|beam|comet|geyser [types]
import sys,os,re,textwrap,time as T0; ARGS=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/head_snap.py').read().split("def nose(")[0])
class Off: active=False
S=open(os.environ.get('BP_SRC','beetle_physics.py'),encoding='utf-8').read(); N=ns; TYPES=[t['name'] for t in ST]; TID.update({t:i for i,t in enumerate(TYPES)})
for t in re.findall(r"^(?:TORNADO|SANDSTORM|UFO|COMET|GEYSER|MINE|BOMB|SPAWN_WIND)_\w+ = .+",S,re.M):
    try: exec(t.split('  #')[0],N)
    except Exception: pass
N.setdefault('network_manager',None); P['HIT_SYSTEM']=P['BALL_SYSTEM']=1; P.setdefault('BALL_WEIGHT',.3); N['physics_params']=P; N['TERRAIN_ON']=False; N['note_touch']=lambda *a:None
class Sim(N['simulation']):
    num_debris={None:0}; ufo_dome_flash={}; HAZARD_REACH_LIVE=0.
    arena_hazard_scale=staticmethod(lambda:1.)
class _F(float):
    def __getitem__(s,k): return float(s)
N['generate_beetle_geometry'](horn_type='giraffe'); _pv=N['generate_beetle_geometry']._giraffe_pivot; N['beetle_geo']=[dict(giraffe_pivot_x=_F(_pv[0]),giraffe_pivot_y=_F(_pv[1]))]*4
N['_floor_there']=lambda x,z,immune=False: np.ones(len(np.atleast_1d(x)),bool); N['simulation']=Sim; N['PHYSICS_TIMESTEP']=DT; N['physics_iterations_this_frame']=0
for f in set(re.findall(r"\b(spawn_\w+|expire_buoyant_debris|_comet_diag_event|clear_mine_voxel)\(",S)):
    if f not in N or f in('spawn_mine',): N[f]=lambda *a,**k:None
for g in('tornado','sandstorm','ufo','comet','ice','hole','bomb','mine','chain_mine','board_break','geyser'): N[g+'_mode']=False
N.update(hazard_seed=42,_physics_timing=collections.defaultdict(float),_t_hz_mark=0.,_hz_now=0.,hovering=[False]*4,assembling=[False]*4,blast_waves=[],comet_shove_effects=[],_is_net_guest=lambda:False,_is_net_host=lambda:False,floor_height_np=np.zeros((128,128),np.float32))
def block(a,b): i=S.index(a); i=S.rindex('\n',0,i)+1; return compile(textwrap.dedent(S[i:S.rindex('\n',0,S.index(b,i))+1]),a,'exec')
B={'tornado':block('# === ARENA TORNADO HAZARD','_hz_now = time.perf_counter(); _physics_timing[\'hz_tornado\']'),'sandstorm':block('# === ARENA SANDSTORM HAZARD','# === UFO ABDUCTION'),
   'ufo':block('# === UFO ABDUCTION','# === ARENA ICE'),'comet':block('# === COMET RAIN HAZARD','# === SUSTAINED SHOVE EFFECTS'),'shove':block('# === SUSTAINED SHOVE EFFECTS',"_hz_now = time.perf_counter(); _physics_timing['hz_comet']")}
def floorstep(b):   # flat floor, lowest DRAWN voxel (every type)
    low=math.floor(b.y)+N['_posed_voxels'](b)[1][:,1].min(); r=math.floor(b.y)-low; t=max(0.,r-getattr(b,'_fr',r)); b._fr=r; b.air_gap=max(0.,low-.5)
    if low<.5: b.y+=min(.5-low,1.2+t); fell=-b.vy; b.vy=max(b.vy,0.); b.on_ground=True; fell>0. and getattr(b,'slammed',None) and N['_slam_bounce'](b,fell,P)
    if b.airborne_h: b.airborne_h=b.air_gap>.8
    elif b.air_gap>1.2: b.airborne_h=True
def beetle(t,x,z,r):
    b=N['Beetle'](x,z,r,6); b.horn_type=t; b.horn_type_id=TID[t]; b.y=1.; b.on_ground=True; b.active=True; b.is_falling=False; b.airborne_h=False; b.air_gap=0.; b.save_previous_state()
    b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; return b
def ball_(x,z,bomb=False):
    b=N['Beetle'](x,z,0.,9); b.horn_type='ball'; b.radius=5.; b.index=0; b.y=5.; b.vx=b.vy=b.vz=0.; b.on_ground=True; b.active=True; b.is_falling=False; b.is_bomb=bomb; b.squash_amount=b.squash_timer=b.squash_yaw=0.; b.squash_horiz=False; b.air_gap=0.; return b
def run(kind,secs,mk_,step,each=None,walk=None):
    """step(k): sets the clocks; returns the blocks to run. -> path numbers"""
    b=mk_(); bl=b.horn_type=='ball'; N['beetles']=[beetle('rhino',500.,500.,0.)] if bl else [b]; N['active_player_count']=1; N['balls']=[b] if bl and not b.is_bomb else []; N['bomb_ball']=b if bl and b.is_bomb else Off(); N['comet_shove_effects']=[]; N['blast_waves']=[]
    x0,z0,r0=b.x,b.z,b.rotation; o=dict(top=0.,high=0.,tilt=0.,jump=0.,air=0.,near=1e9); ms=0.; last=(0.,0.,0.)
    for k in range(int(secs/DT)):
        N['physics_frame']+=1; b.save_previous_state(); b.turn_input_rate=0.
        if bl: N['_ball_fly'](b,DT,P)
        else:
            if walk is not None and not b.airborne_h: w=120*ST[b.horn_type_id]['accel']/ST[b.horn_type_id]['weight']; b.apply_force(w*math.cos(walk),w*math.sin(walk),DT)
            b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
        if bl:
            b.on_ground=b.y<=5.01; b.air_gap=max(0.,b.y-5.)
            if b.y<=5.: b.y=5.; N['_ball_on_ground'](b,0.,1.,0.,P)
        else: floorstep(b)
        c=T0.perf_counter()
        for q in step(k,b): exec(B[q],N)
        N['tick_blast_waves'](DT); exec(B['shove'],N); ms=max(ms,(T0.perf_counter()-c)*1e3)
        a=0. if bl else math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))); sp=math.hypot(b.vx,b.vz); j=math.dist((b.vx,b.vy,b.vz),last); last=(b.vx,b.vy,b.vz)
        assert all(math.isfinite(q) for q in (b.x,b.y,b.z,b.vx,b.vy,b.vz,b.pitch,b.roll,b.rotation)),'NaN'
        o['top']=max(o['top'],sp); o['high']=max(o['high'],b.air_gap if WHAT!='geyser' else 0.); o['tilt']=max(o['tilt'],a); o['jump']=max(o['jump'],j); o['air']+=DT*(b.air_gap>1.2)
        if each: each(k,b,o)
    o.update(moved=math.hypot(b.x-x0,b.z-z0),turn=math.degrees(b.rotation-r0),ms=ms); return o
def show(lab,rs):
    g=lambda k:[r[k] for r in rs]; f=lambda k:'%5.1f-%5.1f'%(min(g(k)),max(g(k)))
    ex=''.join(' | %s %s'%(k,' '.join('%.1f'%q if isinstance(q,float) else str(q) for q in g(k))) for k in rs[0] if k not in('top','high','tilt','jump','air','near','moved','turn','ms'))
    print('%-24s moved %s | speed %s | high %s | tilt %s | turned %s | in air %s s | biggest step %s%s'%(lab,f('moved'),f('top'),f('high'),f('tilt'),f('turn'),f('air'),f('jump'),ex),flush=True)
WHAT=ARGS[0] if ARGS else 'sandstorm'; WHO=ARGS[1:] or TYPES
THINGS=[(t,lambda r,x=0.,z=0.,t=t:beetle(t,x,z,r)) for t in WHO]+([('ball',lambda r,x=0.,z=0.:ball_(x,z)),('bomb',lambda r,x=0.,z=0.:ball_(x,z,True))] if len(ARGS)<2 else [])
if WHAT=='sandstorm':
    def step(k,b):
        if k==0: N.update(sandstorm_mode=True,sandstorm_time=1.2,sandstorm_force_intensity=0.,sandstorm_dust_timer=0.,sandstorm_intensity=0.)
        return ['sandstorm']
    print('one whole storm (8 s), standing, 4 facings'); [show(n,[run(WHAT,8.,lambda r=r:m(r),step) for r in (0.,1.6,3.1,4.7)]) for n,m in THINGS]
    def step2(k,b):
        r=step(k,b); return r
    print('walking with / against the wind (its direction at the start)')
    for t in WHO[:3]:
        a=0.15*3+math.sin(3*.37)*.5; show(t+' with, against',[run(WHAT,6.,lambda w=w:beetle(t,0.,0.,w),step,walk=w) for w in (a,a+math.pi)])
if WHAT=='tornado':
    def mkstep(off,still):
        def step(k,b):
            if k==0: N.update(tornado_mode=True,tornado_time=3.,tornado_phase=0.,tornado_dust_timer=0.,TORNADO_MOVE_SPEED=0. if still else .18); step.x0=None
            # hold it still: the block computes a place from the phase; move the target instead
            return ['tornado']
        return step
    N.setdefault('tornado_x',0.); N.update(tornado_mode=True,tornado_time=3.,tornado_phase=0.,tornado_dust_timer=0.,hazard_targets=N['hazard_targets'])
    N['beetles']=[beetle('rhino',500.,500.,0.)]; N['active_player_count']=1; N['balls']=[]; N['bomb_ball']=Off(); exec(B['tornado'],N); TX,TZ=N['tornado_x'],N['tornado_z']
    for lab,still in(("standing still tornado",True),('it passes over (moves as in the game)',False)):
        print(lab)
        for n,m in THINGS:
            for d in((3.,10.,15.,20.) if still else (8.,)):
                def each(k,b,o):
                    q=math.hypot(b.x-N['tornado_x'],b.z-N['tornado_z']); o['near']=min(o['near'],q); o['out']=q
                show('%s at %.0f'%(n,d),[run(WHAT,5.,lambda r=r,i=i:m(r,TX-d*math.cos(i*1.6),TZ-d*math.sin(i*1.6)),mkstep(d,still),each) for i,r in enumerate((0.,1.6,3.1,4.7))])

if WHAT=='comet':
    N.update(MAX_COMET_CHECKS=16,_comet_batch_np=np.zeros((16,8),np.float32),comet_batch_data=Any(),check_comet_collision_batch=lambda n:None,comet_batch_hit=None,comet_rng=random.Random(1),comet_cycle_count=1,comet_landing_spots=[],comet_spawned_indices=[],comet_spawn_times=[],comet_spawn_order=[],comet_horiz_vels=[],comet_strip_angle=0.,comet_strip_cx=0.,comet_strip_cz=0.,shrink_radius=None,board_break_active=False)
    def seen(_f):
        h=np.zeros((16,4,4)); o=N['_comet_batch_np']
        for r in range(16):
            if o[r,1]<=0.: continue
            for s_ in range(N['active_player_count']):
                v=N['_placed_voxels'](N['beetles'][s_])+(0,33.,0); near=np.abs(v-o[r,:3]).max(1)<=3.5
                if near.any(): q=v[near][0]; h[r,s_]=(1.,*q)
        return h
    N['read_small']=seen
    def mkstep(dx,dz,fly):
        def step(k,b):
            if k==0: N.update(comet_mode=True,comet_time=4.,comet_current_cycle_len=9.,comet_dust_timer=0.,comet_impacts=[[b.x+dx-fly[0]*.6,b.z+dz-fly[1]*.6,.6,False,*fly]]); N['_comet_batch_np'][:]=0.
            return ['comet']
        return step
    for lab,dx,dz in(('on its back',0.,0.),('on its front',12.,0.),('on its rear',-8.,0.),('its left side',0.,6.),('on the floor, 10 behind',-14.,0.),('on the floor, 10 beside',0.,14.)):
        print(lab)
        for n,m in THINGS: show(n,[run(WHAT,2.5,lambda:m(0.),mkstep(dx,dz,f)) for f in((9.,0.),(-9.,0.),(0.,9.))])

def ufo_on(state,x,z,t):
    N.update(ufo_mode=True,ufo_time=t,ufo_x=x,ufo_z=z,ufo_prev_x=x,ufo_prev_z=z,ufo_phase=0.,ufo_dust_timer=0.,ufo_abduct_state=state,ufo_abduct_timer=0.,ufo_abduct_victim=None,ufo_abduct_dir=(1.,0.),ufo_ring_phase=0.,ufo_ring_prefilled=True,ufo_beam_hit=[0]*4)
def beam_scan(x,z,head):
    for s_ in range(N['active_player_count']):
        v=N['_placed_voxels'](N['beetles'][s_]); N['ufo_beam_hit'][s_]=int(((np.abs(v[:,0]-x)<=3.5)&(np.abs(v[:,2]-z)<=3.5)&(v[:,1]>=int(head)-1)).any())
N['check_ufo_beam_collision']=beam_scan
if WHAT=='laser':
    CYC=next(c for c in range(1,50) if not N['_ufo_beams'](c)); g=1.6180339887; MT=N['_match_turn'](); R=N['UFO_ORBIT_BOUNDS']*.6*(.5+.5*math.sin(CYC*g*2.3+MT*6.2832)); UX,UZ=math.cos((CYC*g+MT)*6.2832)*R,math.sin((CYC*g+MT)*6.2832)*R
    def mkstep(dx,dz):
        def step(k,b):
            if k==0: ufo_on(0,UX,UZ,CYC*4.+2.4)
            return ['ufo']
        return step
    for lab,d in(('right under it',0.),('4 off its middle',4.),('8 off its middle',8.)):
        print(lab)
        for n,m in THINGS: show(n,[run(WHAT,2.4,lambda r=r,a=a:m(r,UX+d*math.cos(a),UZ+d*math.sin(a)),mkstep(0,0)) for r,a in((0.,0.),(0.,1.6),(0.,3.1),(2.,4.7))])
if WHAT=='beam':
    def step(k,b):
        if k==0: ufo_on(1,0.,0.,2.6); random.seed(3)
        return ['ufo']
    def each(k,b,o):
        o['near']=min(o['near'],math.hypot(b.x-N['ufo_x'],b.z-N['ufo_z'])); o['held']=o.get('held',0.)+DT*(N['ufo_abduct_state']==2 and b.y>8.)
    for d in(0.,5.,9.,12.,15.):
        print('%.0f from the beam'%d)
        for n,m in THINGS: show(n,[run(WHAT,4.4,lambda r=r,a=a:m(r,d*math.cos(a),d*math.sin(a)),step,each) for r,a in((0.,0.),(1.6,0.),(3.1,0.))])
    print('standing in its way while it flies on (starts 16 away, moves toward it; off its line by 0, 4, 8)')
    def step(k,b):
        if k==0: ufo_on(2,-16.,0.,2.6); N['ufo_abduct_dir']=(1.,0.)
        return ['ufo']
    for n,m in THINGS: show(n,[run(WHAT,3.6,lambda z=z:m(1.,0.,z),step,each) for z in(0.,4.,8.)])

if WHAT=='geyser':   # board = x < 20, geyser 6 off its edge at x 26. Falling / tipping over the lip itself is only roughly simulated here
    LIP=20.; F=np.zeros((128,128),np.float32); F[int(LIP+64):]=-1000.; SO=np.array([(i-63.5,k-63.5) for i in range(int(LIP)+60) for k in range(4,124)],np.float32)
    def solid(v): return v[:,0]<LIP
    def floorstep(b):
        v=N['_posed_voxels'](b)[1]+(b.x,math.floor(b.y),b.z); on=(v[:,0]<LIP)&(v[:,1]>-5.); low=v[on,1].min() if on.any() else 99.; b.no_floor_below=b.x>LIP
        r=math.floor(b.y)-low; t=max(0.,r-getattr(b,'_fr',r)) if on.any() else 0.; b._fr=r; b.air_gap=max(0.,low-.5)
        if low<.5 and b.x<=LIP+1: b.y+=min(.5-low,1.2+t); b.vy=max(b.vy,0.); b.on_ground=True
        if b.airborne_h: b.airborne_h=b.air_gap>.8
        elif b.air_gap>1.2: b.airborne_h=True
        if b.y<-5. and not b.is_falling and N['geyser_save_t'][0]<=0.: b.is_falling=True
        N['geyser_save_t'][0]-=DT
    class Out:
        def to_numpy(s): return Out.a
    def scan(gx,gz,r,lo,hi):
        Out.a=np.zeros((4,4))
        for s_ in range(N['active_player_count']):
            v=np.floor(N['_placed_voxels'](N['beetles'][s_])); w=(np.hypot(v[:,0]+.5-gx,v[:,2]+.5-gz)<=r)&(v[:,1]>=lo-33)&(v[:,1]<hi-33)
            if w.any(): q=np.unique(v[w][:,[0,2]],axis=0)+.5; Out.a[s_]=(len(q),q[:,0].sum(),0,q[:,1].sum())
    N.update(geyser_column_scan=scan,geyser_scan_out=Out(),floor_height_np=F,_geyser_floor_ref=F,_geyser_solid_pts=SO,geyser_spots=[(26.,0.,-1.,0.,False,None,0.)],geyser_mode=True,_geyser_ring_t=0.,_geyser_cycle_seen={},_geyser_fade_seen={},_geyser_hit={},geyser_diag=collections.defaultdict(int),geyser_save_t=[0.]*4,edge_lip_time=[0.]*4,physics_params=P)
    B['geyser']=compile('geyser_step(False)','g','exec'); T0_=N['GEYSER_DORMANT']+N['GEYSER_BUILD']
    def mkstep(w):
        def step(k,b):
            if k==0: N.update(geyser_time=T0_-w*DT,_geyser_hit={},_geyser_cycle_seen={}); N['geyser_save_t'][0]=0.; b.land=None
            N['geyser_time']+=DT; return ['geyser']
        return step
    def each(k,b,o):
        o['high']=max(o['high'],b.y-(5. if b.horn_type=='ball' else 1.)); o['x']=b.x; o['y']=b.y
        if b.x<LIP and b.air_gap<1. and k>40: o['ok']=o.get('ok',0)or 1
        o.setdefault('ok',0)
    def at(m,r,x,y,z=0.,vy=0.,vx=0.,pit=0.):
        def f():
            b=m(r,x,z); b.y=y if b.horn_type!='ball' else y+4.; b.vy=vy; b.vx=vx; b.pitch=pit; b.on_ground=y>=1. and x<LIP; b.airborne_h=not b.on_ground; b.air_gap=0. if b.on_ground else 99.; b.no_floor_below=x>LIP; return b
        return f
    CASES=[('standing, horn over the water',lambda m:[at(m,0.,x,1.) for x in(8.,12.,16.)],6),('standing, rear over the water',lambda m:[at(m,3.14,x,1.) for x in(10.,13.,16.)],6),('tipping over the lip',lambda m:[at(m,0.,22.,0.,pit=-.6,vx=4.),at(m,3.14,22.,0.,pit=.6,vx=4.),at(m,1.57,22.,0.,vx=4.)],6),('falling in the water',lambda m:[at(m,r,x,-2.,z,-12.,2.,pit=.7) for r,x,z in((0.,25.,0.),(1.6,27.,3.),(3.1,24.,-3.),(4.7,30.,0.))],6)]
    for lab,mk_,w in CASES:
        print(lab)
        for n,m in THINGS: show(n,[run(WHAT,2.2,f,mkstep(w),each) for f in mk_(m)])
