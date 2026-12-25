# Running up a wall at 8 angles, EDGE_FEET old vs new, 4 types, real slope block + horn. args: 1 arena 1(horn rule on)
import sys; HORN=sys.argv[3]=='1'; exec(open('plans/combat_audit_tools/run_up_wall.py').read().split("ty={'rhino'")[0])
P=ns['physics_params']; IDS={'rhino':0,'stag':1,'hercules':2,'bombardier':5}
GEO={t:ns['generate_beetle_geometry'](horn_type=t) for t in IDS}
def split(t):
    g=GEO[t]; b=np.array([q[:3] for q in g[0]],float); body=b[b[:,0]<3]; return np.vstack([body,np.array([q[:3] for k in(1,2) for l in g[k] for q in l],float)]),b[b[:,0]>=3]
GG={t:split(t) for t in IDS}
hc0=ns['horn_terrain_contact']
if not HORN: ns['horn_terrain_contact']=lambda b,y:None
def go(t,off,ch,k,show=False):
    P['EDGE_FEET']=k; b=ns['Beetle'](-14.,8.,math.pi/2-math.radians(off),5); b.horn_type=t; b.horn_type_id=IDS[t]; b.active=True; b.on_ground=True; b.y=float(Sm(b.x,b.z))+1.; st=ns['BEETLE_TYPE_STATS'][IDS[t]]; acc=st['accel']/st['weight']; R=[]
    for s in range(220):
        b._own_v0=(b.vx,b.vz); b.forward_bonus=ch; f=ns['MOVE_FORCE']*acc*(1+ch)*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
        if fy<-100 or not b._ts_ok: break
        c=clear(b,GG[t][0]); ro=getattr(b,'_rear_off',(0,0)); b._y_above_low=b.y-(fy+c); b.air_gap=max(0.,c-.5); b.ground_vy=ns['_ground_rise'](b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
        if b.air_gap<=.5: q=.5*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        push=0.
        if c<.5: push=min(.5-c,1.2); b.y+=push; b.vy=max(b.vy,ns['_ground_rise'](b))
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        if s>15: R.append((b.z,push,b.air_gap,math.degrees(b.pitch),math.degrees(b.roll),b._ts_real,math.degrees(ro[0]),math.degrees(ro[1]),math.degrees(-math.atan(b.slope_gz)),clear(b,GG[t][1])))
    if show:
        for q in R[::3]: print('   z %.1f push %.2f gap %.2f pitch %.0f roll %.0f feet %d rear %.0f/%.0f plane roll %.0f horn clear %.1f'%q)
    return R
if __name__=='__main__':
    for t in IDS:
        for ch in(0.,1.):
            ch*=ns['BEETLE_TYPE_STATS'][IDS[t]]['charge']; o=[]
            for k in(0.,1.):
                A=[go(t,off,ch,k) for off in(0,15,25,35,45,55,-25,-45)]; pu=np.array([q[1] for R in A for q in R if q[0]>15]); dT=np.array([max(abs(R[i][3]-R[i-1][3]),abs(R[i][4]-R[i-1][4])) for R in A for i in range(1,len(R)) if R[i][0]>15]); ga=np.array([q[2] for R in A for q in R if q[0]>15])
                o.append(f"pushes>.5 {(pu>.5).sum():3d} max {pu.max():.2f}, tilt jumps>4 {(dT>4).sum():3d} max {dT.max():3.0f}, off ground>.3 {(ga>.3).sum():3d} max {ga.max():.1f} (of {len(pu)})")
            print(f'{t:10s} charge {ch:.1f} old {o[0]}\n{"":22s} new {o[1]}')
