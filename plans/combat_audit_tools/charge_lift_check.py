# CHARGE + LIFT at full speed, attacker keeps driving: how fast do both go after the hit, does the lifted one end up on the lifter's back? Run from repo root.
import sys; ARGS=sys.argv[1:]; sys.argv=['x','new','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
P['HIT_SYSTEM']=1; N=ns
def charge(ta,tv,face,off=0.,drive=True,lift=True,trace=False,secs=1.5,start=-55.):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs','_pair_tip_blend','horn_cross_fire_frame'):
        if k in N: N[k].clear()
    REST={'rhino':N.get('HORN_DEFAULT_PITCH',0.),'stag':N['HORN_DEFAULT_PITCH_STAG'],'hercules':N['HORN_DEFAULT_PITCH_HERCULES']}
    a=mk(ta,start,off,0.,5); v=mk(tv,0.,0.,face,6); a.horn_pitch=REST.get(ta,0.); v.horn_pitch=REST.get(tv,0.); N['beetles']=[a,v]; N['active_player_count']=2; N['drop_anchor']=[None]*4; st=ST[a.horn_type_id]
    first=None; r=dict(before=0.,a1=0.,v1=0.,vup=0.,high=0.,back=0,tilt=0.,cut=None); a.forward_bonus=st['charge']
    for s in range(230):
        N['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.horn_pitch_velocity=b.horn_yaw_velocity=0.
        if (drive or first is None) and not a.airborne_h:
            f=MF*(1+a.forward_bonus)*st['accel']/st['weight']; a.apply_force(f*math.cos(a.rotation),f*math.sin(a.rotation),DT)
        if lift and a.x>v.x-34.:
            sp=2.*st['tilt']*(1-min(a.horn_pitch_damping,P['HORN_DAMPING_CAP'])); ny=min(math.radians(st['pitch_up']),a.horn_pitch+sp*DT) if first is not None else a.horn_pitch
            if ny-a.horn_pitch>.001: a.horn_pitch_velocity=sp
            a.horn_pitch=ny
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b)
        sa,sv=a.vx,v.vx; a.in_horn_collision=v.in_horn_collision=False; pk,sf,_=con(a,v); N['beetle_hit'](a,v,P,pk,sf)
        if first is None:
            r['before']=sa
            if abs(v.vx)+abs(v.vz)+abs(v.vy)>1.: first=s; x0=v.x
        if first is not None:
            k=s-first
            if k==6: r['a1'],r['v1']=a.vx,v.vx
            r['vup']=max(r['vup'],v.vy); r['high']=max(r['high'],v.air_gap); r['tilt']=max(r['tilt'],math.degrees(math.hypot(v.pitch,v.roll)))
            if N['physics_frame']-getattr(v,'on_back_frame',-9999)<=1: r['back']+=1
            if trace and k%4==0 and k<70: print('   t%.2f | lifter x %5.1f speed %3.0f | lifted x %5.1f forward %3.0f up %3.0f height %4.1f tilt %3.0f | gap between them %5.1f %s'%(k*DT,a.x,a.vx,v.x,v.vx,v.vy,v.air_gap,math.degrees(math.hypot(v.pitch,v.roll)),v.x-a.x,'ON BACK' if N['physics_frame']-getattr(v,'on_back_frame',-9999)<=1 else ''))
            if k*DT>secs: break
    r['ax'],r['vx']=a.x,v.x-x0 if first is not None else 0.; r['past']=a.x>v.x; return r
if __name__=='__main__':
    print('rhino charges a rhino head on, keeps driving'); charge('rhino','rhino',PI,trace=True)
    for lab,kw in(('keeps driving',{}),('lets go of forward',dict(drive=False))):
        q=[charge(t,u,f,o,**kw) for t,u in(('rhino','rhino'),('rhino','hercules'),('stag','rhino'),('hercules','rhino')) for f in(0.,1.57,PI) for o in(1.5,)]; g=lambda k:np.array([float(x[k]) for x in q])
        print('%-19s %d hits | lifter speed before %2.0f, just after %2.0f | lifted: forward %2.0f, up %2.0f | height %4.1f | ends on its back %d times, usual %.2f s'%(lab,len(q),np.median(g('before')),np.median(g('a1')),np.median(g('v1')),np.median(g('vup')),np.median(g('high')),(g('back')>3).sum(),np.median(g('back')[g('back')>3])*DT if (g('back')>3).any() else 0))
