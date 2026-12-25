"""Blasts, comet, spray and winds: does the beetle tip the way it is pushed, for every facing? python hazard_tip.py"""
_src=open('plans/combat_audit_tools/splash.py',encoding='utf-8').read().split("def go(")[0]; exec(_src)
N=ns; N['active_player_count']=1; N['comet_shove_effects']=[]; N['spawn_spray_explosion']=lambda *a:None; N['note_touch']=lambda *a:None
def run(t,rot,ang,start=None,steps=None,n=90,first=0.):
    """push direction = ang; start(b,dx,dz) once, steps(b,dx,dz,i) every step. -> (deg off course while leaning 15-80, peak tilt, moved, highest)"""
    b=mk(t,first*math.cos(ang),first*math.sin(ang),rot,6); b.y=1.; b.on_ground=True; N['beetles']=[b]; b.active=True; b.is_falling=False
    b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; dx,dz=math.cos(ang),math.sin(ang); off=None; pk=hi=0.; x0,z0=b.x,b.z; av=[]
    for i in range(n):
        N['physics_frame']+=1
        if i==5 and start: start(b,dx,dz)
        if steps and i>=5: steps(b,dx,dz,i-5)
        b.rotation+=b.angular_velocity*DT; b.update_physics(DT); r=raw(b); low=math.trunc(b.y)+r.min(); b.air_gap=max(0.,low-.5)
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,0.); b.on_ground=True
        elif low<1.: b.on_ground=True
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        a=math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))); pk=max(pk,a); hi=max(hi,b.air_gap); av.append(a)
        if off is None and a>15: off=abs(math.degrees(math.atan2(-b.pitch*dz-b.roll*dx,-b.pitch*dx+b.roll*dz)))
    return off if off is not None else np.nan,pk,(b.x-x0)*dx+(b.z-z0)*dz,hi,np.mean(av)
g=N.get; TIP=lambda b,x,z,m:N['_tip_away'](b,x,z,m,P['HAZARD_TIP'])
def blast(w): return lambda b,dx,dz:N['apply_radial_blast'](b.x-dx*6,1.,b.z-dz*6,g(w+'_BLAST_RADIUS'),g(w+'_BLAST_PUSH'),g(w+'_BLAST_LIFT'),g(w+'_BLAST_POP'),g(w+'_BLAST_TIP'),0.)
def comet(b,dx,dz): N['apply_comet_knockback'](b.x-dx*4,b.z-dz*4,12.)
def spray(b,dx,dz,i):
    if i<17:
        rng=np.random.default_rng(i)
        for _ in range(3):
            kw=dict(target_beetle=b,hit_x=b.x-dx*3+rng.uniform(-2,2),hit_y=34+b.y+rng.uniform(0,5),hit_z=b.z-dz*3+rng.uniform(-2,2),spray_vx=60*dx,spray_vz=60*dz,spray_vy=8.,color_r=.2,color_g=.9,color_b=.2,fx_out=[]); F(*[kw[q] if q in kw else 0. for q in SIG])
def wind(push,lift,tip,dur):
    def f(b,dx,dz,i):
        if i<dur: h=N['hazard_weight'](b); b.vx+=dx*push*DT/h; b.vz+=dz*push*DT/h; b.vy+=lift*DT/h; TIP(b,dx,dz,tip*DT)
    return f
def tornado(b,dx,dz,i):
    d=math.hypot(b.x,b.z); R=g('TORNADO_RADIUS')
    if d>=R or d<.1: return
    ux,uz=b.x/d,b.z/d; f=1-d/R; h=N['hazard_weight'](b)
    if b.y>g('TORNADO_EJECT_HEIGHT'): b.vx+=ux*g('TORNADO_EJECT_FORCE')*DT/h; b.vz+=uz*g('TORNADO_EJECT_FORCE')*DT/h
    else: q=g('TORNADO_PULL_FORCE')*d/R*DT/h; b.vx-=ux*q; b.vz-=uz*q; b.vy+=g('TORNADO_LIFT_FORCE')*f*DT/h
    q=g('TORNADO_SPIN_FORCE')*f*DT/h; b.vx-=uz*q; b.vz+=ux*q; b.rotation+=g('TORNADO_YAW_STRENGTH')*f*DT; TIP(b,ux,uz,g('TORNADO_TIP_STRENGTH')*(g('TORNADO_TIP_SHARE') if P['HAZARD_TIP']>0 else 1.)*f*DT)
S=g('SANDSTORM_FORCE'),g('SANDSTORM_LIFT'),g('SANDSTORM_TIP')
CASES=(('bomb',blast('BOMB'),None,0),('mine',blast('MINE'),None,0),('comet',comet,None,0),('spray',None,spray,0),('sandstorm gust',None,wind(S[0]*2.2,S[1]*2.2,S[2]*2.2,30),0),
       ('UFO',None,wind(g('UFO_PUSH_FORCE'),g('UFO_LIFT_FORCE'),g('UFO_TIP_STRENGTH'),2),0),('respawn wind',None,wind(g('DOWNWASH_PUSH_FORCE')*.7,g('DOWNWASH_LIFT_FORCE')*.7,g('DOWNWASH_TIP_STRENGTH')*.7,40),0),('tornado',None,tornado,9.))
for nm,a,s,first in CASES:
    for t in ('rhino','hercules'):
        for v in (0.,1.):
            P['HAZARD_TIP']=P['VENOM_TIP']=v; q=np.array([run(t,r,h,a,s,first=first,n=150 if nm=='tornado' else 90) for r in np.arange(0,6.28,.785) for h in np.arange(0,6.28,.785)])
            print('%-15s %-9s %s | off course: middle %4.0f worst %4.0f deg | tilt peak: middle %4.0f max %4.0f, average %3.0f | moved %5.1f | height %4.1f'%(nm,t,('old','NEW')[int(v)],np.nanmedian(q[:,0]) if np.isfinite(q[:,0]).any() else -1,np.nanmax(q[:,0]) if np.isfinite(q[:,0]).any() else -1,np.median(q[:,1]),q[:,1].max(),q[:,4].mean(),np.median(q[:,2]),np.median(q[:,3])))
