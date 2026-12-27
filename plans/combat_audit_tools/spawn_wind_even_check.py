# LANDING WIND on one standing beetle: how even is it (distance, facing)? Run from repo root.
import sys; s=open('plans/combat_audit_tools/spawn_drop_check.py',encoding='utf-8').read().rsplit("if __name__",1)[0]
sys.argv=['x']; exec(s)
def solo(t,d,f,walk=0.,trace=False,h=0.):
    """h: starts that high and falls, let go so that it is still in the air at the gust"""
    v=mk(t,d,0.,f,6); far=mk('rhino',500.,500.,0.,5); N['beetles']=[far,v]; N['active_player_count']=2; N['drop_anchor']=[None]*4; N['hovering']=[False]*4
    N['assembling']=[True]+[False]*3; N['downwash_active']=[False]*4; N['spawn_wind']=[[0.,0.,0.] for _ in range(4)]; N['downwash_fade_timer']=[0.]*4; N['downwash_dust_timer']=[0.]*4; N['downwash_strength']=[0.]*4; N['_wind_starts'](0,0.,0.)
    v.moment_of_inertia=v.pitch_inertia=v.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[v.horn_type_id]['weight']; o={}; tl=0.; top=0.
    for k in range(-72,110):
        N['physics_frame']+=1; N['respawn_timers']=[max(0.,-k*DT)]+[0.]*3
        if k==0: N['assembling'][0]=False
        if h and k<=-20: v.y=1.+h; v.vy=0.; v.vx=v.vz=0.; v.on_ground=False; v.airborne_h=True; v.air_gap=h
        v.save_previous_state(); v.turn_input_rate=0.
        if walk and not v.airborne_h: w=walk*120*ST[v.horn_type_id]['accel']/ST[v.horn_type_id]['weight']; v.apply_force(w*math.cos(v.rotation),w*math.sin(v.rotation),DT)
        v.rotation+=v.angular_velocity*DT; v.update_physics(DT); floorstep(v)
        if N['downwash_active'][0]:
            w=N['_spawn_wind_step'](0,DT)
            if w>1 and 'near' not in o: q=N['_placed_voxels'](v); o.update(x=v.x,near=float(np.hypot(q[:,0],q[:,2]).min()),air=bool(v.airborne_h),gap=round(float(v.air_gap),1),t=round(math.degrees(math.hypot(v.pitch,v.roll))),v0=round(math.hypot(v.vx,v.vz)))
            if w>0: N['_downwash_push_others'](0,w)
        sp=math.hypot(v.vx,v.vz); top=max(top,sp); tl=max(tl,math.degrees(math.hypot(v.pitch,v.roll)))
        if trace and -20<k<30 and k%3==0: print('   t%+.2f speed %3.0f gap %.1f air %d slip %.2f tilt %.0f'%(k*DT,sp,v.air_gap,v.airborne_h,getattr(v,'slip_timer',0.),math.degrees(math.hypot(v.pitch,v.roll))))
    return dict(o,after=math.hypot(v.x-o['x'],v.z),top=top,tilt=tl,moved=math.hypot(v.x-d,v.z))
def table(lab,t,ds,fs,h=0.):
    """how far it goes, by distance (rows of facings): a sweet spot = one number far above its neighbours"""
    a=np.array([[(lambda r:(r['moved'],r['top'],r['tilt']))(solo(t,d,f,h=h)) for f in fs] for d in ds])
    print('%-20s distance %s'%(lab+' '+t,' '.join('%7.0f'%d for d in ds)))
    print('%-20s moved    %s   most %.0f'%('',' '.join('%3.0f-%3.0f'%(q.min(),q.max()) for q in a[:,:,0]),a[:,:,0].max()))
    print('%-20s speed    %s   most %.0f'%('',' '.join('%3.0f-%3.0f'%(q.min(),q.max()) for q in a[:,:,1]),a[:,:,1].max()))
    print('%-20s tilt     %s   average %.0f'%('',' '.join('%3.0f-%3.0f'%(q.min(),q.max()) for q in a[:,:,2]),a[:,:,2].mean()),flush=True)
if __name__=='__main__':
    D_=(0.,3.,6.,9.,12.,16.)
    table('standing','rhino',D_,(0.,1.1,2.1,3.1)); table('standing','hercules',D_[::2],(0.,1.6,3.1)); table('in the air','rhino',D_[::2],(0.,1.6,3.1),h=5.)
