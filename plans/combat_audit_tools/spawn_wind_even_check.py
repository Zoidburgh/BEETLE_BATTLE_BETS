# LANDING WIND on one standing beetle: how even is it (distance, facing)? Run from repo root.
import sys; s=open('plans/combat_audit_tools/spawn_drop_check.py',encoding='utf-8').read().rsplit("if __name__",1)[0]
sys.argv=['x']; exec(s)
def solo(t,d,f,walk=0.,trace=False):
    v=mk(t,d,0.,f,6); far=mk('rhino',500.,500.,0.,5); N['beetles']=[far,v]; N['active_player_count']=2; N['drop_anchor']=[None]*4; N['hovering']=[False]*4
    N['assembling']=[True]+[False]*3; N['downwash_active']=[False]*4; N['spawn_wind']=[[0.,0.,0.] for _ in range(4)]; N['downwash_fade_timer']=[0.]*4; N['downwash_dust_timer']=[0.]*4; N['downwash_strength']=[0.]*4; N['_wind_starts'](0,0.,0.)
    v.moment_of_inertia=v.pitch_inertia=v.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[v.horn_type_id]['weight']; o={}; tl=0.; top=0.
    for k in range(-72,110):
        N['physics_frame']+=1; N['respawn_timers']=[max(0.,-k*DT)]+[0.]*3
        if k==0: N['assembling'][0]=False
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
if __name__=='__main__':
    for t in('rhino','hercules'):
        for d in(4.,8.,12.):
            for f in(0.,.8,1.6,3.1):
                r=solo(t,d,f); print('%-8s %2.0f away facing %.1f | at the gust: nearest bit %4.1f, in the air %d gap %.1f, tilt %2d, speed %2d | top speed %3.0f, slides on %3.0f, total %3.0f, tilt max %2.0f'%(t,d,f,r['near'],r['air'],r['gap'],r['t'],r['v0'],r['top'],r['after'],r['moved'],r['tilt']))
    solo('rhino',4.,1.6,trace=True)
