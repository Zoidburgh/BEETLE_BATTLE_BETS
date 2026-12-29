# THE GIRAFFE'S NECK GIVES (NECK_GIVE 0 / 1): other types charge / walk into it from the front, side and at an angle, horn low / lifting. How far does the neck turn, how fast,
# how far does the body tip, how far is it pushed? Then: does it hold against leaning, do its keys still work, does it lift as before? Run from repo root.
import sys; ARG=sys.argv[1:]; sys.argv=['x','C:/tmp_unused']
exec(open('plans/combat_audit_tools/eight_types_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0].replace("OUT_=sys.argv[1]","OUT_=''"))
ns['HORN_PITCH_LIMITS']=[(math.radians(s["pitch_up"]),math.radians(s["pitch_dn"])) for s in ST]; ns['HORN_YAW_LIMITS']=[(math.radians(s["yaw_max"]),math.radians(s["yaw_min"])) for s in ST]
NM=ns.get('_neck_moves'); D=math.degrees
def keys(b,ky,kp):   # as in the game
    st=ST[b.horn_type_id]; o=[]
    for k,at,dmp,sp,(hi,lo) in((ky,'horn_yaw',b.horn_yaw_damping,ns['HORN_YAW_SPEED']*st['yaw'],ns['HORN_YAW_LIMITS'][b.horn_type_id]),(kp,'horn_pitch',b.horn_pitch_damping,ns['HORN_TILT_SPEED']*st['tilt'],ns['HORN_PITCH_LIMITS'][b.horn_type_id])):
        q=getattr(b,at); n=max(lo,min(hi,q+k*sp*(1-min(dmp,P['HORN_DAMPING_CAP']))*DT)) if k else q; setattr(b,at+'_velocity',(n-q)/DT if abs(n-q)>.001 else 0.); setattr(b,at,n)
    if NM: NM(b,DT)
def meet(ta,face,off,sp,lift=0,push=.4,ky=0,kp=0,gp=0.,secs=1.2,own=0.):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'):
        if k in ns: ns[k].clear()
    a=mk(ta,-45.,off,0.,5); v=mk('giraffe',0.,0.,face,6); a.horn_pitch=REST[a.horn_type_id]; v.horn_pitch=gp; ns['beetles']=[a,v]; ns['active_player_count']=2; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; st=ST[a.horn_type_id]
    r=dict(neck=0.,rate=0.,tip=0.,went=0.,up=0.,atip=0.,step=0.); first=None
    for s in range(400):
        ns['physics_frame']+=1; k=0 if first is None else s-first
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85
        if first is None: a.vx=sp
        elif k*DT<push and not a.airborne_h: f=120.*st['accel']/st['weight']; a.apply_force(f,0.,DT)
        if own and not v.airborne_h: f=own*120.*ST[7]['accel']/ST[7]['weight']; v.apply_force(f*math.cos(v.rotation),f*math.sin(v.rotation),DT)
        keys(a,0,lift if first is not None else 0); keys(v,ky if first is not None else 0,kp if first is not None else 0); n0=(v.horn_yaw,v.horn_pitch)
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        ns['beetle_hit'](a,v,P,None,None)
        if first is None:
            if abs(v.vx)+abs(v.vy)+abs(v.vz)+abs(v.pitch_velocity)>.3: first=s; x0,z0=v.x,v.z; y0,p0=v.horn_yaw,v.horn_pitch
            elif a.x>60: return None
            continue
        nr=getattr(v,'neck_rate',(0.,0.)); r['neck']=max(r['neck'],D(math.hypot(v.horn_yaw-y0,v.horn_pitch-p0))); r['step']=max(r['step'],D(math.hypot(v.horn_yaw-v.prev_horn_yaw,v.horn_pitch-v.prev_horn_pitch))); r['up']=max(r['up'],v.air_gap); r['aup']=max(r.get('aup',0.),a.air_gap)
        for q,b in(('tip',v),('atip',a)): r[q]=max(r[q],D(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))))
        if k*DT>=secs: break
    if first is None: return None
    r['went']=math.hypot(v.x-x0,v.z-z0); r['yaw'],r['pit']=D(v.horn_yaw-y0),D(v.horn_pitch-p0); return r
if __name__=='__main__':
    G=[float(q) for q in ARG] or [0.,1.]
    T=('rhino','stag','hercules','atlas','spider')
    for nm,faces,off,sp,li in(('front, bump 5/s',(PI,),(-2.,0.,2.),5.,0),('front, charge',(PI,),(-2.,0.,2.),16.,0),('front, charge + lift',(PI,),(-2.,0.,2.),16.,1),('side of the neck, bump',(PI/2,-PI/2),(-14.,14.,-10.,10.),5.,0),('side of the neck, charge',(PI/2,-PI/2),(-14.,14.,-10.,10.),16.,0),('side of the neck + lift',(PI/2,-PI/2),(-14.,14.,-10.,10.),16.,1),('angled',(2.3,-2.3),(-8.,0.,8.),12.,0)):
        for g in G:
            P['NECK_GIVE']=g; R=[r for t in T for f in faces for o in off for gp in(0.,-.5) for r in[meet(t,f,o,sp,li,gp=gp)] if r]
            m=lambda k,f=np.mean: f([q[k] for q in R]); print('%-26s give %.1f | %2d hits | neck turned %4.1f (most %4.1f), fastest step %3.1f deg | body tipped %4.1f (most %3.0f) | pushed %4.1f | up %4.1f | attacker tipped %4.1f up %4.1f'%(nm,g,len(R),m('neck'),m('neck',max),m('step',max),m('tip'),m('tip',max),m('went'),m('up'),m('atip'),m('aup')))
