# Beetle against ball, all 8 types, the same moves every time (plans/ball_hit_plan.md B0). Flat floor. Drive / turn / horn as the input code does it,
# the real beetle and ball physics, the DRAWN voxels to say if they touch and how deep the ball is in.
# Run from repo root: python plans/combat_audit_tools/ball_grid.py [types] [radius=4] [rule=old]
import sys; ARG=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/hit_surface_speed.py').read().split('# ---- the drawing itself')[0])
import types as _ty
KV=dict(q.split('=') for q in ARG if '=' in q); WHO=[q for q in ARG if '=' not in q] or list(NAMES); RAD=float(KV.get('radius',4)); RULE=KV.get('rule','old')
st_=ast.parse(open('simulation.py',encoding='utf-8').read()); sn_={}
for n in st_.body:
    if isinstance(n,ast.Assign) and getattr(n.targets[0],'id','')=='ARENAS': exec(compile(ast.Module([n],[]),'s','exec'),sn_)
SIM=ns['simulation']; SIM.ARENAS={**sn_['ARENAS'],'ballbowl':{**sn_['ARENAS']['ballbowl'],'goal_x0':900.,'goal_x1':950.}}; SIM.CURRENT_ARENA='flat'; SIM.BALL=9
P.update({k:float(v) for k,v in KV.items() if k in('BALL_WEIGHT','BALL_HIT_BOUNCE','BALL_HIT_GRIP','BALL_HIT_LIFT')})
Z=np.zeros((128,128),np.float32); ns.update(floor_height_np=Z,floor_height_ext_np=Z.copy(),TERRAIN_ON=False,physics_frame=1000)
for k in('ball_cross_sign_prev','ball_cross_fire_frame'): ns.setdefault(k,{})
for k in('spawn_ball_bounce_dust','spawn_ball_roll_dust','spawn_collision_debris','spawn_impact_sparks'): ns.setdefault(k,lambda *a,**k:None)

PI=math.pi; MF=ns['MOVE_FORCE']; RS=ns['ROTATION_SPEED']; PV=ns['_placed_voxels']
def beetle(t,x=0.,z=0.,r=0.,c=5):
    b=ns['Beetle'](x,z,r,c); b.horn_type=t; b.horn_type_id=TID[t]; b.horn_pitch=REST[t]; b.y=1.; b.active=True; b.on_ground=True; b.is_falling=False; b.turn_input_rate=0.
    I=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[TID[t]]['weight']; b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=I; floor(b,True); return b
REST={t:ns.get('HORN_DEFAULT_PITCH_'+t.upper(),ns.get('HORN_DEFAULT_PITCH',0.) if t=='rhino' else 0.) for t in NAMES}
def floor(b,place=False):
    low=float(PV(b,True)[:,1].min()); g=low-.5
    if place: b.y-=g; g=0.
    b.air_gap=max(0.,g); b._y_above_low=b.y-low
    if g<0.: b.y+=min(-g,1.2); b.vy=max(b.vy,0.); b.on_ground=True
    b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
    b.feet_y=low
def ball(x,y,z,vx=0.,vy=0.,vz=0.):
    b=ns['Beetle'](x,z,0.,9); b.horn_type='ball'; b.radius=RAD; b.index=0; b.y=y; b.vx,b.vy,b.vz=vx,vy,vz; b.on_ground=y<=RAD+.51; b.active=True; b.has_exploded=False; b.is_bomb=False; b.scored_this_fall=False; b.squash_amount=b.squash_timer=b.squash_yaw=0.; b.squash_horiz=False; b.spin=(0.,0.,0.); return b
def ballstep(b):
    b.save_previous_state(); b.update_physics(DT); b.vy-=P['GRAVITY']*(P['BALL_GRAVITY_MULTIPLIER']-1)*DT
    if b.on_ground:
        f=P['BALL_ROLLING_FRICTION']; b.vx*=f; b.vz*=f; b.pitch_velocity+=(-b.vx/b.radius-b.pitch_velocity)*.15; b.roll_velocity+=(-b.vz/b.radius-b.roll_velocity)*.15
    else: b.vx*=P.get('BALL_AIR_DRAG',.99); b.vz*=P.get('BALL_AIR_DRAG',.99)
    if RULE!='old' and b.on_ground: w=b.spin; b.spin=(w[0]+(b.vz/b.radius-w[0])*.15,w[1]*.98,w[2]+(-b.vx/b.radius-w[2])*.15)
    b.pitch+=b.pitch_velocity*DT; b.roll+=b.roll_velocity*DT; b.rotation+=b.angular_velocity*DT
def ballfloor(b): ns['_ball_on_bowl'](b,P)
def depth(a,b):       # how far the drawn beetle sticks into the round ball (voxel = small ball of half a voxel), nearest part
    v=PV(a); d=np.sqrt(((v-(b.x,b.y,b.z))**2).sum(1)); i=int(d.argmin()); return b.radius+.5-float(d[i]),v[i]
def hit(a,b,dep):
    if RULE=='old':
        x,y,z=b.x,b.y,b.z; ns['beetle_collision'](a,b,P,precomputed_collision=1 if dep>0. else 0); d=math.dist((x,y,z),(b.x,b.y,b.z))
        if d>1.5: k=1.5/d; b.x,b.y,b.z=x+(b.x-x)*k,y+(b.y-y)*k,z+(b.z-z)*k
    else: return ns['ball_hit'](a,b,P)
def energy(b): return .5*(b.vx**2+b.vy**2+b.vz**2)+P['GRAVITY']*P['BALL_GRAVITY_MULTIPLIER']*(b.y-RAD-.5)
def run(t,b,walk=0,charge=0,turn=0,scoop=0,sweep=0,n=120,a=None,rot=0.,after=60,v0=None,sc0=None):
    """walk: drive forward. charge: at full charge speed. turn: +-1. scoop / sweep: horn up / sideways once the ball is within reach."""
    for k in('ball_cross_sign_prev','ball_cross_fire_frame','horn_cross_sign_prev'):
        if k in ns: ns[k].clear()
    a=a or beetle(t,r=rot); st=ST[TID[t]]; ns['beetles']=[a]; ns['beetle_ball']=b; ns['balls']=[b]; ns['active_player_count']=1; acc=MF*st['accel']/st['weight']; ch=st['charge'] if charge else 0.
    if charge or v0: s=v0 or P['FORWARD_SPEED']*st['fwd']*(1+ch); a.vx,a.vz=s*math.cos(a.rotation),s*math.sin(a.rotation)
    R=[]; first=None; hi=math.radians(st['yaw_max']); a.horn_yaw=-hi*sweep if sweep else 0.; a.horn_pitch=math.radians(st['pitch_dn']) if scoop else a.horn_pitch; e0=energy(b); 
    for s in range(n+after):
        ns['physics_frame']+=1; a.save_previous_state(); a.horn_engagement=getattr(a,'horn_engagement',0.)*.85; a.horn_burial=getattr(a,'horn_burial',0.)*.85; a.forward_bonus=ch; on=s<n
        w=turn*RS*st['turn']*(1. if walk or charge else 1.3) if on else 0.; a.rotation+=w*DT; a.turn_input_rate=w; f=acc*(1+ch) if (walk or charge) and on else 0.
        if f: a.apply_force(f*math.cos(a.rotation),f*math.sin(a.rotation),DT)
        a.horn_pitch_velocity=a.horn_yaw_velocity=0.; near=first is not None or depth(a,b)[0]>-.5 and not (walk or charge)
        if scoop and (near if sc0 is None else s>=sc0) and on:
            sp=2.*st['tilt']*(1-min(a.horn_pitch_damping,P['HORN_DAMPING_CAP'])); q=min(math.radians(st['pitch_up']),a.horn_pitch+sp*DT)
            if q-a.horn_pitch>.001: a.horn_pitch_velocity=sp
            a.horn_pitch=q
        if sweep and on:
            sp=ns['HORN_YAW_SPEED']*st['yaw']*(1-min(a.horn_yaw_damping,P['HORN_DAMPING_CAP'])); q=max(-hi,min(hi,a.horn_yaw+sweep*sp*DT))
            if abs(q-a.horn_yaw)>.001: a.horn_yaw_velocity=sweep*sp
            a.horn_yaw=q
        a.rotation+=a.angular_velocity*DT; a.update_physics(DT); floor(a); ballstep(b)
        va=math.hypot(a.vx,a.vz); p0=(b.x,b.y,b.z); u0=(b.vx,b.vy,b.vz); a.in_horn_collision=False; d,at=depth(a,b); d=max(d,.001) if hit(a,b,d) else d; ballfloor(b); d2=depth(a,b)[0]
        if d>0. and first is None: first=s; va0=va; a0=(a.x,a.z)
        R.append((b.x,b.y,b.z,b.vx,b.vy,b.vz,d,d2,math.hypot(a.vx,a.vz),math.dist(p0,(b.x,b.y,b.z)),a.x,a.z,energy(b)-e0,math.dist(u0,(b.vx,b.vy,b.vz)),a.y,math.hypot(a.pitch,a.roll)))
        if not (np.isfinite(R[-1]).all()): raise SystemExit(f'NOT A NUMBER {t} step {s}')
    if first is None: return None
    E=np.array(R,float); T=E[first:]; c=T[:,6]>0; mv=np.diff(T[:,:3],axis=0)*60; sp=np.hypot(mv[:,0],mv[:,2]); lo=int(T[:20,1].argmin())   # speeds as MOVED (after the speed limit)
    return dict(E=E,mv=mv,raw=np.hypot(T[:,3],T[:,5]).max(),first=first,speed=sp[:60].max(),up=T[lo:,1].max()-T[lo,1],touch=c[:90].mean()*100,deep=T[:,7].max(),jump=T[:,9].max(),slow=va0-T[:12,8].min(),slide=math.hypot(T[min(20,len(T)-1),10]-a0[0],T[min(20,len(T)-1),11]-a0[1]),gain=T[:,12].max(),vy=T[:,5].max(),tilt=math.degrees(T[:,15].max()),va=va0,end=T[-1])
def side(t,s,ang,gap):   # a ball on the floor, first touch at angle ang (0 = straight ahead), gap voxels before touching
    a=beetle(t); d=2.
    while True:
        b=ball(d*math.cos(ang),RAD+.5,d*math.sin(ang))
        if depth(a,b)[0]<-gap and d>6: return b
        d+=.25
def scoops(t,**k):   # the same scoop started at different moments around the first touch, as a player would try: height of each
    f=run(t,side(t,1,0.,3.),n=60,scoop=0,**k)['first']; o=[]
    for d in(-6,-3,-1,1,5,15,30):
        r=run(t,side(t,1,0.,3.),n=60+max(0,d),scoop=1,sc0=max(0,f+d),**k); o.append((r['E'][:,1].max()-RAD-.5,r['deep'],r['speed']) if r else (0,0,0))
    return np.array(o)
if __name__=='__main__':
    print(f'rule {RULE}, ball radius {RAD}')
    for t in WHO:
        o=[]
        def say(nm,r,f): o.append(f"   {nm:26}"+('no touch' if r is None else f(r)))
        base=lambda r:f"ball speed {r['speed']:4.1f} (before the limit {r['raw']:3.0f}) up {r['up']:4.1f} | touching {r['touch']:3.0f}% deepest inside {r['deep']:.1f} biggest shove {r['jump']:.1f} | beetle {r['va']:.0f} loses {r['slow']:.1f} tips {r['tilt']:.0f}"
        say('walk into it',run(t,side(t,1,0.,3.),walk=1),base); say('charge into it',run(t,side(t,1,0.,3.),charge=1,n=60),base)
        say('charge, 2.5 off center',(lambda b:(setattr(b,'z',2.5),run(t,b,charge=1,n=60))[1])(side(t,1,0.,3.)),base)
        for g in(.6,PI-.6): say('turn: '+('horn side' if g<1 else 'butt side'),run(t,side(t,1,g,.6),turn=1,n=60),base)
        say('horn sweep, standing',run(t,side(t,1,.35,.3),sweep=1,n=40),base)
        for nm,k in(('walk + scoop',dict(walk=1)),('charge + scoop',dict(charge=1))): say(nm,scoops(t,**k),lambda q:'up, scoop started 6 3 1 steps before touch / 1 5 15 30 after: '+' '.join(f'{h:4.1f}' for h in q[:,0])+f' | best {q[:,0].max():.1f} deepest inside {q[:,1].max():.1f}')
        def vol(sc): 
            b=side(t,1,0.,-1.5); b.y=22.; return run(t,b,scoop=sc,n=70)
        say('falls on the horn, still',vol(0),lambda r:base(r)+f" | energy won {r['gain']:.0f}"); say('falls on the horn + scoop',vol(1),base)
        r=run(t,ball(-4.,RAD+(32. if t=='scorpion' else 20.),0.),n=100); say('falls on the back',r,lambda r:base(r)+f" | energy won {r['gain']:.0f}")
        b=side(t,1,0.,6.); b.vx=-30.; say('ball at 30 into its face',run(t,b,n=60),lambda r:f"comes back at {max(0.,r['mv'][:30,0].max()):4.1f} | beetle pushed {r['slide']:.1f} | energy won {r['gain']:.0f} | "+base(r))
        b=side(t,1,PI/2,6.); b.vz=-30.; say('ball at 30 into its side',run(t,b,n=60),lambda r:f"comes back at {max(0.,r['mv'][:30,2].max()):4.1f} | beetle pushed {r['slide']:.1f} | energy won {r['gain']:.0f} | "+base(r))
        print(f"== {t} (weight {ST[TID[t]]['weight']})"); print('\n'.join(o),flush=True)
