# TURN / SWEEP / WALK / SCOOP grid, old or new hit rule (plans/hit_system_plan.md).
# Run from repo root: python plans/combat_audit_tools/hit_grid.py [rhino stag hercules] [old | new | both]   (default old)
import sys; RULES=[r for w in sys.argv[1:] for r in {'old':[0],'new':[1],'both':[0,1]}.get(w,[])] or [0]
WHO=[w for w in sys.argv[1:] if w not in('old','new','both')] or ['rhino','stag','hercules']; HIT_SYSTEM=RULES[0]
exec(open('plans/combat_audit_tools/hit_sweep.py').read().split("if __name__")[0])
import time as T0
exec(compile(open('plans/combat_audit_tools/hit_rule.py').read(),'hit_rule.py','exec'),ns)   # new rule, inside the game's namespace
RS=ns['ROTATION_SPEED']; MF=120.
def surf(a,cp,vx,vz,w):   # real velocity (x,z,y) of a's surface at cp
    rx,rz=cp[0]-a.x,cp[2]-a.z; u,wz,uy=vx-rz*w,vz+rx*w,0.
    c,s=math.cos(a.rotation),math.sin(a.rotation); lx=rx*c+rz*s; lz=rz*c-rx*s; ly=cp[1]-a.y
    if lx>=3:
        q=a.horn_yaw_velocity; p=a.horn_pitch_velocity; hx=hz=0.
        if a.horn_type=='rhino': hx,hz=q*lz,-q*(lx-3)
        elif a.horn_type=='stag':
            k=-1 if lz>0 else 1; hx,hz=k*q*lz,-k*q*(lx-3)
        else: hz=q*(ly-2); uy+=-q*lz
        hx-=p*(ly-2); uy+=p*(lx-3); u+=hx*c-hz*s; wz+=hx*s+hz*c
    return u,wz,uy
def go(ta,part,act,face,d,sg,steps=50,tv='rhino'):
    for k in ('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    REST={'rhino':ns.get('HORN_DEFAULT_PITCH',0.),'stag':ns['HORN_DEFAULT_PITCH_STAG'],'hercules':ns['HORN_DEFAULT_PITCH_HERCULES']}
    a=mk(ta,0,0,0.,5); a.horn_pitch=REST[ta]; st=ST[TID[ta]]; hi,lo=math.radians(st['yaw_max']),math.radians(st['yaw_min'])
    turn=1 if 'T' in act else 0; sw=1 if 'S' in act else -1 if 'O' in act else 0; walk='W' in act; sc='U' in act
    # sg=+1: turning moves front toward +z. rhino yaw + moves tip toward -z
    hd=-sg*sw if ta!='stag' else (1 if sw else 0)*(1 if sw>0 else -1)
    if sw: a.horn_yaw=(lo if hd>0 else hi)
    base={'horn':0.,'side':PI/2*sg,'butt':PI}[part]
    if (turn or sw):
        dl=0.
        while dl<1.7:
            an=base+sg*(1 if turn or sw>0 else -1)*dl; v=mk(tv,d*math.cos(an),d*math.sin(an),face,6); v.horn_pitch=REST[tv]
            if not isinstance(oc(a,v)[3],tuple) and oc(a,v)[3]>1.6: break
            dl+=.05
    else:
        x=d+8
        while True:
            v=mk(tv,x,(face%1.7-.8)*3*sg,face,6); v.horn_pitch=REST[tv]; r=oc(a,v)[3]
            if not isinstance(r,tuple) and r>1.6: break
            x+=1
    ns['beetles']=[a,v]; ns['active_player_count']=2; last=0; J=np.zeros(3); seen=real=0.; nc=0; first=None; x0=(v.x,v.z); mxy=0; tl=0; y0=None; a_x=0; f0=v.rotation; wmax=0; nseen=[]
    for s in range(120):
        ns['physics_frame']+=1
        for b in(a,v):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.horn_burial=getattr(b,'horn_burial',0.)*.85
        lk=1.
        if a.in_horn_collision:
            e=min(1.,a.horn_engagement); fl=P.get('HORN_LOCK_TURN_FACTOR',.35); lk=fl+(1-fl)*(1-e)
            if a.horn_burial>1.5: lk*=max(0.,1-(a.horn_burial-1.5)/4)
        w=turn*sg*RS*st['turn']*(1. if walk else 1.3)*lk; a.rotation+=w*DT; a.turn_input_rate=w; v.turn_input_rate=0.   # the new rule reads the controlled turn here
        if walk: a.apply_force(MF*st['accel']/st['weight']*math.cos(a.rotation),MF*st['accel']/st['weight']*math.sin(a.rotation),DT)
        a.horn_yaw_velocity=a.horn_pitch_velocity=0.; grind=0
        if sw:
            sp=YS*st['yaw']*(1-min(a.horn_yaw_damping,P['HORN_DAMPING_CAP'])); ny=max(lo,min(hi,a.horn_yaw+hd*sp*DT))
            if abs(ny-a.horn_yaw)>.001: a.horn_yaw_velocity=hd*sp; grind=last
            a.horn_yaw=ny
        if sc and first is not None and s-first<25:
            sp=2.*st['tilt']*(1-min(a.horn_pitch_damping,P['HORN_DAMPING_CAP'])); ny=min(math.radians(st['pitch_up']),a.horn_pitch+sp*DT)
            if ny-a.horn_pitch>.001: a.horn_pitch_velocity=sp
            a.horn_pitch=ny
        if grind and not HIT_SYSTEM:   # the fixed shove belongs to the old rule
            fx,fz=math.cos(a.rotation),math.sin(a.rotation); q=P['YAW_GRIND_PUSH']*DT; v.vx+=fx*q; v.vz+=fz*q
            v.pending_lift+=P['YAW_GRIND_LIFT']*DT; g=P['YAW_GRIND_TILT']/DT*.71; v.pitch_velocity-=fx*g; v.roll_velocity+=fz*g
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b)
        a.in_horn_collision=v.in_horn_collision=False
        pk,sf,ov=con(a,v); last=pk is not None
        if last and first is None: first=s; x0=(v.x,v.z); y0=v.y; a0=(a.x,a.z); f0=v.rotation
        if last and sf and s-first<15:
            n=np.array([-sf[4],-sf[6]]); L=np.linalg.norm(n); u,wz,uy=surf(a,sf[:3],a.vx,a.vz,w+a.angular_velocity)
            J+=(u,wz,uy); nc+=1
            if L>.05:
                n/=L; rx,rz=sf[0]-a.x,sf[2]-a.z; real+=max(0,u*n[0]+wz*n[1]); seen+=max(0,a.vx*n[0]+a.vz*n[1])
        if HIT_SYSTEM: ns['beetle_hit'](a,v,P,pk,sf)
        else: bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        if first is not None:
            mxy=max(mxy,v.y-y0); tl=max(tl,math.hypot(v.pitch,v.roll)); wmax=max(wmax,abs(v.angular_velocity))
            if s-first>=25: break
    if first is None or nc==0: return None
    lost=0; vx1,vz1=v.x,v.z
    for q_ in range(26,150):
        v.save_previous_state(); v.rotation+=v.angular_velocity*DT; v.update_physics(DT); floorstep(v); mxy=max(mxy,v.y-y0); tl=max(tl,math.hypot(v.pitch,v.roll))
        if v.airborne_h or math.hypot(v.pitch,v.roll)>math.radians(18): lost=q_
    end=math.hypot(v.x-x0[0],v.z-x0[1]); v.x,v.z=vx1,vz1
    if first is None or nc==0: return None
    J/=nc; mv=np.array([v.x-x0[0],v.z-x0[1]]); m=np.linalg.norm(J[:2])
    if m<.3: along=side=0.
    else: e=J[:2]/m; along=mv@e; side=abs(mv[0]*-e[1]+mv[1]*e[0])
    return dict(real=real/nc,seen=seen/nc,spd=m,along=along,side=side,up=mxy,tilt=math.degrees(tl),turn=math.degrees(abs(v.rotation-f0)),ctl=lost*DT,end=end,rec=(math.hypot(a.x-a0[0],a.z-a0[1]) if not walk else float('nan')))
JOB=[('horn','T','turn only'),('horn','S','sweep only'),('horn','TS','turn + sweep same way'),('horn','TO','turn + sweep opposite'),('horn','W','walk'),('horn','WT','walk + turn'),('horn','WTS','walk+turn+sweep'),('horn','WU','walk + scoop'),('horn','TU','turn + scoop'),('side','T','turn, legs/side'),('butt','T','turn, butt')]
if __name__=='__main__':
    for ta in WHO:
        print('=====',ta,'attacker, rhino victim',flush=True)
        for (part,act,nm),HIT_SYSTEM in ((j,r) for j in JOB for r in RULES):
            if len(RULES)>1: nm=('NEW ' if HIT_SYSTEM else 'old ')+nm
            t0=T0.time(); q=[]
            for i,f in enumerate((0.,PI/2,PI,-PI/2)):
                for k,d in enumerate({'horn':(15,19,23),'side':(12,14,16),'butt':(14,17,20)}[part]):
                    r=go(ta,part,act,f,d,1 if (i+k)%2 else -1)
                    if r: q.append(r)
            if not q: print(nm,'no touch'); continue
            m={k:np.nanmean([r[k] for r in q]) for k in q[0]}; bad=sum(r['along']<.3 for r in q)
            print(f"{nm:{28 if len(RULES)>1 else 24}} n{len(q):2} real speed into victim {m['real']:5.1f} formula sees {m['seen']:5.1f} | victim goes with motion {m['along']:5.2f} off to side {m['side']:5.2f} up {m['up']:4.2f} tilt {m['tilt']:4.1f} turn {m['turn']:5.1f} | no full control {m['ctl']:4.2f}s (worst {max(r['ctl'] for r in q):4.2f}) total travel {m['end']:5.2f} | attacker slides {m['rec']:4.2f} | not pushed/wrong way {bad}/{len(q)} ({T0.time()-t0:.0f}s)",flush=True)
