# ONE SAND WALL over a beetle standing on a slope, wind from 4 sides: how high, how far, how tilted. Level wind against wind along the slope, and flat. Run from repo root.
import sys; sys.argv=['x','1','1']; exec(open('plans/combat_audit_tools/slope_fights_check.py',encoding='utf-8').read().split("if __name__=='__main__':")[0])
ns['hazard_targets']=lambda:[b for b in ns['beetles'] if b.active]; ns['hovering']=[False]*4; ns['assembling']=[False]*4; ns['OLD_HAZARDS']=(); ns['_is_net_guest']=lambda:False
def blow(t,x,z,w,face):
    b=mk(t,x,z,face,5); b.y=float(Sm(x,z))+1.2; b.slope_gx=b.slope_gz=0.; ns['beetles']=[b]; ns['active_player_count']=1; hi=tl=0.; dx,dz=math.cos(w),math.sin(w)
    for s in range(150):
        ns['physics_frame']+=1; b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; b._own_v0=(b.vx,b.vz)
        if b.air_gap<=.5: g=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*g; b.vz-=b.slope_gz*g
        if 40<=s<63: ns['sandstorm_air'](dx,dz,1.,math.sin(math.pi*(s-40)/23)**2,DT,P)
        if s==40: x0,z0=b.x,b.z
        b.update_physics(DT)
        if not ground(b): return hi,99.,tl
        if s>=40: hi=max(hi,b.air_gap); tl=max(tl,math.degrees(math.hypot(b.pitch-b.slope_pitch,b.roll-b.slope_roll)))
    return hi,math.hypot(b.x-x0,b.z-z0),tl
for a,spots in dict(flat=[(0,0)],koth=[(16,0),(0,18)],ridge=[(8,0),(0,8)],halfpipe=[(0,28),(0,-24)],dunes=[(10,10)]).items():
    board(a); full=ns['_smooth_grounds'](ns['floor_height_np'],ns['floor_height_ext_np'])[0]
    for lab in (('level','along the slope') if a!='flat' else ('flat',)):
        ns['air_ground_np']=full if lab[0]=='a' else None; q=np.array([blow(t,x,z,w,f) for t in ('rhino','hercules','spider') for x,z in spots for w in (0,1.57,3.14,4.71) for f in (.3,2.)])
        off=q[:,1]>90; k=q[~off]; print('%-9s %-16s height usual %4.1f most %4.1f | moved usual %4.1f most %4.1f | tilt usual %3.0f most %3.0f | blown off %d of %d'%(a,lab,np.median(q[:,0]),q[:,0].max(),np.median(k[:,1]),k[:,1].max(),np.median(q[:,2]),q[:,2].max(),off.sum(),len(q)),flush=True)
