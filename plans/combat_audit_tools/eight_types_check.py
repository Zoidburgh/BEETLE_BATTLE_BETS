# ALL 8 TYPES against each other: each charges each one (its butt / side / face), without and with lifting. Looks for: dead hits, crazy hits, bodies left inside
# each other, attackers thrown harder than what they hit, lifts, weight. Run from repo root: ... eight_types_check.py <out file> [type ...] (attackers)
import sys,json; OUT_=sys.argv[1]; ATT=sys.argv[2:]
src=open('plans/combat_audit_tools/hit_clip_where.py').read().split("LOG=[]; bh=ns")[0]; sys.argv=['x','1','1']; exec(src)
P['HIT_SYSTEM']=1; ns.setdefault('drop_anchor',[None]*4); ns.setdefault('network_manager',None); MF=120.; ATT=ATT or NAMES
REST=[ns[k] for k in('HORN_DEFAULT_PITCH','HORN_DEFAULT_PITCH_STAG','HORN_DEFAULT_PITCH_HERCULES','HORN_DEFAULT_PITCH_SCORPION','HORN_DEFAULT_PITCH_ATLAS')]+[0.,0.,0.]
def charge(ta,tv,face,off,lift,after=.5,secs=1.2,trace=False):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'):
        if k in ns: ns[k].clear()
    a=mk(ta,-62.,off,0.,5); v=mk(tv,0.,0.,face,6); a.horn_pitch=REST[a.horn_type_id]; v.horn_pitch=REST[v.horn_type_id]; st=ST[a.horn_type_id]
    ns['beetles']=[a,v]; ns['active_player_count']=2; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; a.forward_bonus=st['charge']; first=None
    r=dict(a=ta,v=tv,face=round(math.degrees(face)),lift=lift,speed=0.,back=0.,recoil=0.,up=0.,high=0.,ahigh=0.,tilt=0.,atilt=0.,spin=0.,onback=0,inside=0,deep=0,went=0.,awent=0.)
    for s in range(330):
        ns['physics_frame']+=1; k=-1 if first is None else s-first
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.horn_pitch_velocity=b.horn_yaw_velocity=0.
        if k*DT<after and not a.airborne_h: f=MF*(1+a.forward_bonus)*st['accel']/st['weight']; a.apply_force(f*math.cos(a.rotation),f*math.sin(a.rotation),DT)
        if lift and k>=0:
            sp=2.*st['tilt']*(1-min(a.horn_pitch_damping,P['HORN_DAMPING_CAP'])); ny=max(a.horn_pitch,min(math.radians(st['pitch_up']),a.horn_pitch+sp*DT))
            if ny-a.horn_pitch>.001: a.horn_pitch_velocity=sp
            a.horn_pitch=ny
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        if first is None and a.x<-45: continue
        sa=a.vx; ns['beetle_hit'](a,v,P,None,None)
        if first is None:
            if abs(v.vx)+abs(v.vy)+abs(v.vz)>.5: first=s; k=0; r['speed']=sa; x0,z0,ax0,r0=v.x,v.z,a.x,v.rotation
            else: continue
        if k<=15: r['back']=max(r['back'],math.hypot(v.vx,v.vz)); r['recoil']=max(r['recoil'],-a.vx); r['up']=max(r['up'],v.vy)
        r['high']=max(r['high'],v.air_gap); r['ahigh']=max(r['ahigh'],a.air_gap)
        for q,b in(('tilt',v),('atilt',a)): r[q]=max(r[q],math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))))
        r['onback']+=ns['physics_frame']-getattr(v,'on_back_frame',-9999)<=1
        A,V=PV(a),PV(v); lo,hi=np.maximum(A.min(0),V.min(0))-1,np.minimum(A.max(0),V.max(0))+1
        if (hi>lo).all():
            A,V=A[((A>=lo)&(A<=hi)).all(1)],V[((V>=lo)&(V<=hi)).all(1)]
            n=int((((A[:,None]-V[None])**2).sum(2)<.36).sum()) if len(A) and len(V) else 0; r['inside']+=n>4; r['deep']=max(r['deep'],n)
        if trace and k%3==0: print('  t%.2f lifter x %5.1f vx %4.0f up %3.0f h %4.1f | other x %5.1f vx %4.0f up %3.0f h %4.1f tilt %3.0f turn %4.0f'%(k*DT,a.x,a.vx,a.vy,a.air_gap,v.x,v.vx,v.vy,v.air_gap,math.degrees(math.hypot(v.pitch,v.roll)),math.degrees(v.rotation-r0)))
        if k*DT>=secs: break
    if first is None: r['miss']=True; return r
    r['went']=math.hypot(v.x-x0,v.z-z0); r['awent']=a.x-ax0; r['spin']=abs(math.degrees(v.rotation-r0)); return {k:(float(x) if isinstance(x,(float,np.floating)) else x) for k,x in r.items()}
if __name__=='__main__':
    with open(OUT_,'a') as f:
        for ta in ATT:
            for tv in NAMES:
                for face in(0.,PI/2,PI):
                    for lift in((0,1) if ST[TID[ta]]['pitch_up']>0 and ta!='spider' else (0,)):
                        try: r=charge(ta,tv,face,1.5,lift)
                        except Exception as e: r=dict(a=ta,v=tv,face=round(math.degrees(face)),lift=lift,err=repr(e)[:200])
                        f.write(json.dumps(r)+'\n'); f.flush()
