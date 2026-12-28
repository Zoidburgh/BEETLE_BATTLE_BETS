# A STANDING BEETLE (nobody at the controls) with a ball resting at its horn / body in the BALL BOWL: does it shake? Counts moves that are undone again right after.
# Run from repo root. args: [types] [trace=N: print the worst case]. BP_SRC=<source> to compare
import sys; _A=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/bowl_pulse_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
P['BALL_SYSTEM']=P['HIT_SYSTEM']=1; ST=ns['BEETLE_TYPE_STATS']; ns['network_manager']=None; RAD=5.
for k in('ball_cross_sign_prev','ball_cross_fire_frame'): ns.setdefault(k,{})
for k in('spawn_ball_bounce_dust','spawn_ball_roll_dust','spawn_collision_debris','spawn_impact_sparks'): ns[k]=lambda *a,**k:None
def mkball(x,y,z):
    b=ns['Beetle'](x,z,0.,9); b.horn_type='ball'; b.radius=RAD; b.index=0; b.y=y; b.vx=b.vy=b.vz=0.; b.on_ground=False; b.active=True; b.has_exploded=False; b.is_bomb=False; b.squash_amount=b.squash_timer=b.squash_yaw=0.; b.squash_horiz=False; b.air_gap=0.; return b
def feetstep(b,t):
    ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
    sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
    b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
    if b.air_gap<=.5: q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
    if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,gr(b)); b.on_ground=True
    b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
def tipof(b): v=ns['_placed_voxels'](b,True); return v[TIP[0]]
TIP=[0]
def go(t,dx,dz,up,secs=4.,push=0.,toward=None):
    b=ns['Beetle'](6.3,-15.8,0.,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=1.; b.on_ground=True; b.active=True; b.is_falling=False; b.turn_input_rate=0.; b.airborne_h=False; b.air_gap=0.; b.slope_gx=b.slope_gz=0.; b._own_v0=(0.,0.)
    b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; ns['beetles']=[b]; ns['active_player_count']=1; R=[]
    for s in range(30): ns['physics_frame']+=1; b.save_previous_state(); b.update_physics(DT); feetstep(b,t)
    v=ns['_placed_voxels'](b,True); TIP[0]=int(v[:,0].argmax()); o=mkball(b.x+dx,RAD+.5+up,b.z+dz); ns['balls']=[o]; ns['beetle_ball']=o; n=0
    for s in range(int(secs*60)):
        ns['physics_frame']+=1; b.save_previous_state(); b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.in_horn_collision=False; b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
        o.save_previous_state(); ns['_ball_fly'](o,DT,P)
        if push: o.vx-=push*dx/math.hypot(dx,dz)*DT; o.vz-=push*dz/math.hypot(dx,dz)*DT       # (leans on it, like one that lies on the slope or another ball behind it)
        t_=ns['ball_hit'](b,o,P); n+=bool(t_); ns['_ball_on_bowl'](o,P); feetstep(b,t); q=tipof(b)
        R.append((*q,math.degrees(b.pitch),math.degrees(b.roll),b.y,math.degrees(b.rotation),o.x-b.x,o.y,o.z-b.z,bool(t_)))
    return np.array(R,float),n
def flips(r):     # the drawing's angle steps (0.05 rad): there and back within 6 steps
    n=0
    for i in(3,4,6):
        q=np.round(np.radians(r[:,i])/.05); k=np.where(np.diff(q))[0]; n+=sum(b-a<=6 and q[a]==q[b+1] for a,b in zip(k,k[1:]))
    return n
def shakes(v,least=.015):       # steps where a move of more than `least` voxels is undone right after
    d=np.diff(v); return int(((d[1:]*d[:-1]<0)&(np.minimum(abs(d[1:]),abs(d[:-1]))>least)).sum())
if __name__=='__main__':
    KV=dict(a.split('=') for a in _A if '=' in a); WHO=[a for a in _A if '=' not in a] or ['rhino']
    for t in WHO:
        E=[]
        for push in(0.,30.,100.,250.):
            for dx,dz,up in [(x,z,u) for x in(8.,12.,16.,20.) for z in(0.,3.,7.) for u in(0.,6.,12.)]:
                r,n=go(t,dx,dz,up,push=push); k=60; E.append((max(shakes(r[k:,i]) for i in range(3)),abs(np.diff(r[k:,:3],axis=0)).max(),r[k:,10].mean(),(dx,dz,up,push),r,flips(r[k:])))
        q=np.array([e[:3] for e in E]); print('%-10s %d resting balls | horn tip shakes: in %d, typical %.0f most %.0f times in 3 s, biggest step %.2f voxels | touching %.0f%% of the time'%(t,len(E),(q[:,0]>3).sum(),np.median(q[:,0]),q[:,0].max(),q[q[:,0]>3,1].max() if (q[:,0]>3).any() else 0.,100*q[:,2].mean()),'| drawn step flips there and back: in %d, most %d'%(sum(e[5]>1 for e in E),max(e[5] for e in E)))
        for pu in(0.,30.,100.,250.): z=[e for e in E if e[3][3]==pu]; print('      lean %3d: shakes in %d of %d, median %.0f, typical size %.3f'%(pu,sum(e[0]>3 for e in z),len(z),np.median([e[0] for e in z]),np.median([e[1] for e in z])))
        for e in sorted(E,key=lambda e:-e[0])[:5]: print('    shakes %d step %.2f touching %.0f%% ball (ahead, beside, up, lean) %s'%(e[0],e[1],e[2]*100,e[3]))
        if 'trace' in KV:
            for a in sorted(E,key=lambda e:-e[0])[0][4][60:60+int(KV['trace'])]: print('   tip %.2f %.2f %.2f | nose %.2f side %.2f y %.3f turn %.2f | ball %.2f %.2f %.2f %s'%(*a[:10],'touch' if a[10] else ''))
