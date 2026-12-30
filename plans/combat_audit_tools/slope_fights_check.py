# MOVING FIGHTS on the 8 real sloped arenas against the same fights on a flat round board: 2 bots, all types mixed. Crazy throws, bodies inside each other or in the ground,
# jitter, who falls off. Run from repo root: ... slope_fights_check.py [fights per arena] [seconds] [arena ...]
import sys,collections as C; A_=sys.argv[1:]; NF=int(A_[0]) if A_ else 4; SECS=float(A_[1]) if len(A_)>1 else 5.; WHICH=A_[2:]
src=open('plans/combat_audit_tools/hit_clip_where.py').read().split("LOG=[]; bh=ns")[0]; sys.argv=['x','1','1']; exec(src)
P['HIT_SYSTEM']=1; ns.setdefault('drop_anchor',[None]*4); ns.setdefault('network_manager',None); ns['beetle_ball']=type('B_',(),{'active':False})(); ns['cog_floor_y']=[None]*4; ns.setdefault('edge_tip_cog_py',[(0.,0.,0.)]*4)
sm=open('simulation.py',encoding='utf-8').read(); sn={'math':math,'np':np,'sys':sys,'os':__import__('os')}
for n in ast.parse(sm).body:
    if isinstance(n,(ast.FunctionDef,ast.Assign)) and not getattr(n,'decorator_list',None):
        try: exec(compile(ast.Module([n],[]),'sim','exec'),sn)
        except Exception: pass
ns['simulation'].ARENAS=sn['ARENAS']; TS,Sm=ns['terrain_support'],ns['terrain_sample']; xs=np.arange(128)-63.5; RR=np.hypot(*np.meshgrid(xs,xs,indexing='ij'))
def board(a):
    ns['simulation'].CURRENT_ARENA=a
    if a=='flat': h=np.where(RR<=44,0.,-1000.); e=np.zeros((128,128))
    else: h,e=np.array(sn['terrain_height_grid'](a),float),np.array(sn['terrain_height_grid'](a,extended=True),float)
    ns['floor_height_np'],ns['floor_height_ext_np'],ns['TERRAIN_ON']=h,e,True
_HORN={}
def hornmask(b):        # which of the placed voxels are horn (the floor leaves it out while a beetle stands on its feet, as the game does)
    k=ns['_drawn_shape_key'](b)
    if k not in _HORN: _HORN[k]=np.concatenate([np.full(len(v),n!='body' and v[:,0].mean()>2) for n,v in ns['_shell_parts'](b)])
    return _HORN[k]
def low(b,horn=True,only=False):
    v=PV(b,True); v=v[hornmask(b)] if only else v if horn else v[~hornmask(b)]
    if not len(v): return 99.
    fx,fz=v[:,0]+63.5,v[:,2]+63.5; i=np.clip(np.floor(fx).astype(int),0,126); k=np.clip(np.floor(fz).astype(int),0,126); u,w=fx-i,fz-k; E,M=ns['floor_height_ext_np'],ns['floor_height_np']
    h=(E[i,k]*(1-u)+E[i+1,k]*u)*(1-w)+(E[i,k+1]*(1-u)+E[i+1,k+1]*u)*w; ok=M[i,k]>-500; return float((v[:,1]-h)[ok].min()) if ok.any() else 99.
def ground(b):      # the floor block of the main loop, as in slope_speed.py, for every type
    if ns.get('_legs_on_slope'): ns['_legs_on_slope'](b,DT)
    s=TS(b)
    if s is None and Sm(b.x,b.z)>-500: h_=float(Sm(b.x,b.z)); s=(h_,0.,0.,h_); b._ts_ok=True      # (a path narrower than its stance: the body stands on it, the edge code's job in the game)
    if s is None: return False
    b._stood_gx,b._stood_gz=s[1],s[2]; b.slope_gx,b.slope_gz=s[1],s[2]; p,q=math.atan(s[1]),-math.atan(s[2]); b.slope_pitch,b.slope_roll=p,q; f=getattr(b,'_f',None); far=math.hypot(b.pitch-f[0],b.roll-f[1]) if f else 0.; b._tr_rear=('',0.,0); b.floor_h=s[0]; b._slope_follow_prev=f
    if b.on_ground and far<=ns['HORN_TERRAIN_MAX_TILT']: ns['horn_terrain_contact'](b,s[3]+.5+getattr(b,'_y_above_low',.9))      # the horn rests on mounds
    else: b._rear_off=(0.,0.); b._horn_chk=False
    p,q=b.slope_pitch,b.slope_roll; f=f or (p,q)
    if b.on_ground and not ns['_flying'](b) and far<=ns['HORN_TERRAIN_MAX_TILT']: b.pitch+=p-f[0]; b.roll+=q-f[1]
    if ns.get('_bend_legs'): ns['_bend_legs'](b)
    b._f=(p,q); own,b._leg_whole=getattr(b,'_leg_whole',None),None; c=low(b,not b.on_ground or math.hypot(b.pitch-p,b.roll-q)>ns['HORN_TERRAIN_MAX_TILT']); own is not None and setattr(b,'_leg_whole',own);      # (the body stands on its straight legs)
    b._y_above_low=b.y if c>90 else b.y-c-s[3]; b.air_gap=max(0.,c-.5); b.ground_vy=ns['_ground_rise'](b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
    reach=b.y-c; la=getattr(b,'_rl',None); turned=max(0.,min(reach-float(Sm(b.x,b.z))-la[0],16.*(abs(b.pitch-la[1])+abs(b.roll-la[2])))) if la else 0.; b._rl=(reach-float(Sm(b.x,b.z)),b.pitch,b.roll)      # what turning added comes out at once
    if c<.5: b.y+=min(.5-c,1.2+turned); c=c+min(.5-c,1.2+turned); b.vy=max(b.vy,ns['_ground_rise'](b)); b.on_ground=True
    b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2; b.sunk=max(0.,-c); b.horn_in=max(0.,.5-low(b,only=True)); return True
def one(types,seed):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'):
        if k in ns: ns[k].clear()
    rng=random.Random(seed); w=rng.uniform(0,2*PI); d=22.; B=[mk(t,d*math.cos(w+i*PI),d*math.sin(w+i*PI),w+PI+i*PI,5+i) for i,t in enumerate(types)]
    for b in B: b.y=float(Sm(b.x,b.z))+1.2; b.slope_gx=b.slope_gz=0.
    for b in B:       # stand ON the slope at the start (level, they began up to 13 voxels in the hill: that was most of 'in the ground')
        for _ in range(4):
            t_=TS(b)
            if t_: b.pitch,b.roll=math.atan(t_[1]),-math.atan(t_[2]); b.y+=.6-low(b)
    ns['beetles']=B; ns['active_player_count']=2; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; M=[dict(next=0,aim=0.,back=False,up=0,yaw=0,hold=0.) for _ in B]; touch=False
    r=dict(steps=0,touch=0,speed=0.,wild=0,high=0.,inside=0,run=0,longest=0,sunk=0.,sunkn=0,horn=0.,hornn=0,jit=0,off=None,back=0,brun=0); pv=[None]*2
    for s in range(int(SECS*60)):
        ns['physics_frame']+=1
        for i,b in enumerate(B):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; b._own_v0=(b.vx,b.vz)
            if b.air_gap<=.5: g=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*g; b.vz-=b.slope_gz*g
            drive(b,B[1-i],M[i],rng,s,touch,False)
        for b in B:
            b.rotation+=b.angular_velocity*DT; b.update_physics(DT); b.in_horn_collision=False
            if not ground(b): r['off']=s
        if r['off'] is not None: break
        q=[(b.vx,b.vy,b.vz) for b in B]; ns['beetle_hit'](*B,P,None,None); touch=q!=[(b.vx,b.vy,b.vz) for b in B]; r['steps']+=1; r['touch']+=touch
        for i,b in enumerate(B):
            r['speed']=max(r['speed'],math.hypot(b.vx,b.vz)); r['high']=max(r['high'],b.air_gap); r['sunk']=max(r['sunk'],b.sunk); r['sunkn']+=b.sunk>1.; r['horn']=max(r['horn'],b.horn_in); r['hornn']+=b.horn_in>1.
            m=(b.x-b.prev_x,b.z-b.prev_z); L=math.hypot(*m)
            if pv[i] and L>.25 and math.hypot(*pv[i])>.25 and m[0]*pv[i][0]+m[1]*pv[i][1]<-.7*L*math.hypot(*pv[i]): r['jit']+=1
            pv[i]=m
        on=any(ns['physics_frame']-getattr(b,'on_back_frame',-9999)<=1 for b in B); r['brun']=r['brun']+1 if on else 0; r['back']=max(r['back'],r['brun'])
        A,W=PV(B[0]),PV(B[1]); lo,hi=np.maximum(A.min(0),W.min(0))-1,np.minimum(A.max(0),W.max(0))+1; k=0
        if (hi>lo).all():
            A,W=A[((A>=lo)&(A<=hi)).all(1)],W[((W>=lo)&(W<=hi)).all(1)]; k=int((((A[:,None]-W[None])**2).sum(2)<.36).sum()) if len(A) and len(W) else 0
        r['inside']+=k>4; r['run']=r['run']+1 if k>4 else 0; r['longest']=max(r['longest'],r['run'])
    return r
if __name__=='__main__':
    for a in(WHICH or ('flat','crater','koth','tilt','dunes','ridge','saddle','funnel','halfpipe')):
        board(a); R=[]; W=[]
        for f in range(NF):
            ty=(NAMES[f%8],NAMES[(f*3+1+f//8)%8])
            try: q=one(ty,500+f); R.append(q); W+=[(ty,500+f,round(q['speed']))]*(q['speed']>70)
            except Exception as e: print('ERROR',a,ty,repr(e)[:200],__import__('traceback').format_exc()[-300:])
        if not R: continue
        st=max(1,sum(q['steps'] for q in R)); g=lambda k:np.array([q[k] for q in R],float)
        print('%-8s %2d fights %4.0f s (touching %2.0f%%) | top speed usual %.0f 90%% %.0f most %.0f | height usual %.1f most %.1f | inside each other %.2f%%, longest %.2f s | in the ground: most %.1f, >1 voxel %.2f%%, horn most %.1f, >1 %.2f%% | back and forth %.2f%% | on a back longest %.1f s | reached the edge %d %s'%(a,len(R),st*DT,100*g('touch').sum()/st,np.median(g('speed')),np.percentile(g('speed'),90),g('speed').max(),np.median(g('high')),g('high').max(),100*g('inside').sum()/st,g('longest').max()*DT,g('sunk').max(),50*g('sunkn').sum()/st,g('horn').max(),50*g('hornn').sum()/st,50*g('jit').sum()/st,g('back').max()*DT,sum(q['off'] is not None for q in R),W[:3]),flush=True)
