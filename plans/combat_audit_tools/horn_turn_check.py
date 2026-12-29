# TURNING THE HORN INTO CLIFFS AND CORNERS (real slope block, real drawn voxels): stand next to steep ground, turn / drive + turn into it. How deep does
# the horn go in, how hard do nose and body jump, how far is it shoved, can it get out again? BP_SRC=<source> to compare. Run from repo root: horn_turn_check.py [arena ...]
import sys
LIST=sys.argv[1:] or ['slope_test','koth','halfpipe','funnel']; sys.argv=['x','1',LIST[0]]
exec(open('plans/combat_audit_tools/run_up_wall.py').read().split("\nty={")[0].replace("('rhino','hercules','stag')","('rhino','stag','hercules','scorpion','atlas')"))
_S=ns['simulation']; _S.ARENAS=sn['ARENAS']; RS=ns['ROTATION_SPEED']; TY=('rhino','stag','hercules','scorpion','atlas')
def deep(b,X):
    """how far the drawn horn is in the ground, straight into its surface"""
    c,s=math.cos(b.rotation),math.sin(b.rotation); x,z,y=X[:,0]*c-X[:,2]*s,X[:,0]*s+X[:,2]*c,X[:,1]; c,s=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*s,x*s+y*c; c,s=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*s,y*s+z*c
    E=ns['floor_height_ext_np']; M=ns['floor_height_np']; fx,fz=b.x+x+63.5,b.z+z+63.5; i0=np.clip(np.floor(fx).astype(int),0,126); k0=np.clip(np.floor(fz).astype(int),0,126); tx,tz=fx-i0,fz-k0
    h=(E[i0,k0]*(1-tx)+E[i0+1,k0]*tx)*(1-tz)+(E[i0,k0+1]*(1-tx)+E[i0+1,k0+1]*tx)*tz; gx=(E[i0+1,k0]-E[i0,k0])*(1-tz)+(E[i0+1,k0+1]-E[i0,k0+1])*tz; gz=(E[i0,k0+1]-E[i0,k0])*(1-tx)+(E[i0+1,k0+1]-E[i0+1,k0])*tx
    ok=M[i0,k0]>-500; return float(max(0.,((h+.5-b.y-y)/np.sqrt(1+gx*gx+gz*gz))[ok].max())) if ok.any() else 0.
def step(b,t,drive,turn):
    st=ns['BEETLE_TYPE_STATS'][b.horn_type_id]; b._own_v0=(b.vx,b.vz); b.save_previous_state(); b.turn_input_rate=turn*RS*st['turn']*(1. if drive else 1.3); b.rotation+=b.turn_input_rate*DT+b.angular_velocity*DT; b.angular_velocity*=.95
    if drive: f=drive*ns['MOVE_FORCE']*st['accel']/st['weight']*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
    ns['physics_frame']+=1; b.update_physics(DT); ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
    if fy<-100 or not b._ts_ok: return False
    sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
    b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
    b._walks=(drive*math.cos(b.rotation),drive*math.sin(b.rotation)) if drive else None
    if b.air_gap<=.5 and '_weight_on_slope' in ns: ns['_weight_on_slope'](b,DT)
    elif b.air_gap<=.5: q=(ns['_slope_pull'](b.slope_gx,b.slope_gz) if '_slope_pull' in ns else P['SLOPE_GRAVITY'])*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
    if low<.5:
        pen=.5-low
        if '_wall_push' in ns and P.get('WALL_PUSH',1.)>=.5 and hit<=CAP: clear(b,G[t][0]); pen=ns['_wall_push'](b,*b._deep_at,pen,DT)
        met=None
        if '_meets_ground' in ns and P.get('GROUND_HITS',1.)>=.5: (clear(b,G[t][0]) if hit<=CAP or body<=horn else clear(b,G[t][1])); met=ns['_meets_ground'](b,*b._deep_at,min(pen,1.2))
        b.y+=min(pen,1.2) if met is None else met
        if met is None: b.vy=max(b.vy,gr(b))
    b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
    return True
if __name__=='__main__':
  for a in LIST:
    _S.CURRENT_ARENA=a; H=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_np']=H; ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](a,extended='feet'),float)
    E=ns['floor_height_ext_np']; gx,gz=np.gradient(E); g=np.hypot(gx,gz); on=H>-500
    # spots: flat enough to stand, a cliff within horn reach. CORNER = cliffs there facing different ways (> 50 deg apart)
    wall=[];corner=[]
    for i,k in np.argwhere(on&(g<.8)):
        if not(12<i<115 and 12<k<115): continue
        I,K=np.mgrid[i-13:i+14,k-13:k+14]; d=np.hypot(I-i,K-k); m=(d<13)&(d>5)&(g[i-13:i+14,k-13:k+14]>1.6)&on[i-13:i+14,k-13:k+14]&(E[i-13:i+14,k-13:k+14]>E[i,k]+3)
        if m.sum()<12: continue
        an=np.arctan2(gz[i-13:i+14,k-13:k+14][m],gx[i-13:i+14,k-13:k+14][m]); c=np.exp(1j*an).mean(); sp=np.degrees(np.abs(np.angle(np.exp(1j*(an-np.angle(c))))))
        (corner if (sp>25).mean()>.35 else wall).append((i-63.5,k-63.5,float(np.angle(c))))
    for lab,spots in(('wall',wall),('corner',corner)):
        if len(spots)<5: print('%-10s %-6s only %d spots'%(a,lab,len(spots))); continue
        for what,dr in(('turn',0),('drive + turn',1),('swing l/r',0)):
            for t in TY:
                rng=np.random.default_rng(6); dep=[];dn=[];dy=[];dx=[];stuck=0;n=0;last=[]
                for r in range(10):
                    x,z,w=spots[rng.integers(len(spots))]; sg=1 if r%2 else -1; b=ns['Beetle'](x,z,w-sg*2.,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(x,z))+1.; b.on_ground=True; b.active=True; ok=True
                    for s in range(20): ok=ok and step(b,t,0,0)
                    x0,z0=b.x,b.z; dd=[]
                    for s in range(110):
                        if not ok: break
                        tn=sg*(1 if what!='swing l/r' or (s//25)%2==0 else -1); q=(math.hypot(b.pitch,b.roll),b.rotation,b.x,b.z,b.pitch,b.roll,b.vx,b.vz); tr=0
                        ok=step(b,t,dr,tn)
                        if not ok: break
                        dd.append(deep(b,G[t][1])); dn.append(math.degrees(math.hypot(b.pitch-q[4],b.roll-q[5]))); dy.append(math.degrees(abs(b.rotation-q[1]-b.turn_input_rate*DT))); dx.append(math.hypot(b.x-q[2]-q[6]*DT,b.z-q[3]-q[7]*DT))
                    dep+=dd; n+=1
                    if dd: last.append(max(dd))
                    if ok:                                  # out again: back up
                        x1,z1=b.x,b.z
                        for s in range(60): ok=ok and step(b,t,-1,0)
                        stuck+=ok and math.hypot(b.x-x1,b.z-z1)<4.
                if dep: print('%-10s %-6s %-12s %-9s horn in the ground: mean %.2f, worst 1%% %4.1f, max %4.1f | nose steps: worst 1%% %4.1f, max %4.1f deg | turned back max %4.1f deg, shoved max %.2f | cannot back out %d of %d'%(a,lab,what,t,np.mean(dep),np.percentile(dep,99),max(dep),np.percentile(dn,99),max(dn),max(dy),max(dx),stuck,n),flush=True)
