# Horn against the ground on every sloped arena (real slope block): how deep does the horn go in, how often / how hard does the body kick up and down?
import sys
LIST=sys.argv[1:] or ['halfpipe','koth','crater','saddle','dunes','ridge']; sys.argv=['x','1',LIST[0]]
exec(open('plans/combat_audit_tools/run_up_wall.py').read().split("\nty={")[0].replace("('rhino','hercules','stag')","('rhino','stag','hercules','spider','atlas')"))
_S=ns['simulation']; _S.ARENAS=sn['ARENAS']
for a in LIST:
    _S.CURRENT_ARENA=a
    ns['floor_height_np']=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float)
    for t in('rhino','stag','hercules','spider','atlas'):
        rng=np.random.default_rng(4); dep=[]; stp=[]; flips=0; n=0
        for run in range(8):
            w=rng.uniform(0,6.28); b=ns['Beetle'](12*math.cos(w),12*math.sin(w),rng.uniform(0,6.28),5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True; st=ns['BEETLE_TYPE_STATS'][b.horn_type_id]; acc=st['accel']/st['weight']; ch=1.5*(run%2); N=[]
            for s in range(200):
                if Sm(b.x,b.z)<-500: break
                b._own_v0=(b.vx,b.vz); b.forward_bonus=ch; b.rotation+=.02*math.sin(s*.03+run)
                f=ns['MOVE_FORCE']*acc*(1+ch)*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
                ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
                if fy<-100 or not b._ts_ok: break
                sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
                b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
                if b.air_gap<=.5: q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
                if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,gr(b))
                b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
                if s>12: dep.append(max(0.,.5-clear(b,G[t][1]))); N.append(math.degrees(math.hypot(*getattr(b,'_rear_off',(0,0)))))
            d=np.diff(N) if len(N)>1 else np.zeros(1); stp+=list(np.abs(d)); flips+=int((d>1.5).sum()); n+=len(N)
        print(f"{a:9} {t:9} horn in the ground: mean {np.mean(dep):.2f} worst 1% {np.percentile(dep,99):.1f} max {max(dep):.1f} | kicks up (>1.5 deg in a step) {flips*60/max(n,1):.1f}/s, biggest {max(stp):.0f} deg")
