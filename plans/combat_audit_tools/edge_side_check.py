# A BEETLE LYING TIPPED AT THE RIM: does it bob (floor lifts it, edge pulls it down, again and again) before it falls or gets back on its feet?
# Board = everything with x < LIP. Real edge / movement functions; the voxel scans (taichi) are rebuilt here with the drawn voxels. BP_SRC=<source> to compare. Run from repo root.
import io,contextlib,os
with contextlib.redirect_stdout(io.StringIO()): exec(open('plans/combat_audit_tools/hazard_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
LIP=20.; F=np.zeros((128,128),np.float32); F[int(LIP+64):]=-1000.; N['floor_height_np']=F
RY=N['RENDER_Y_OFFSET']; STR=float(N.get('EDGE_TIPPING_STRENGTH',.51)); RAD=math.radians
def vox(b): return N['_posed_voxels'](b)[1]+(math.floor(b.x),math.floor(b.y),math.floor(b.z))
def tip(b,dt):
    v=vox(b); v=v[(v[:,1]+RY>=0)]
    if len(v)==0: return (0.,)*6
    c=v[:,[0,2]].mean(0); o=v[v[:,0]>=LIP][:,[0,2]]; out=[0.,0.,0.,c[0],c[1],1.]
    if len(o):
        L=o-c; d=np.hypot(L[:,0],L[:,1]); i=np.argsort(-d)[:3]; f=len(o)*STR
        for q in i:
            if d[q]>d.max()*.9 and d[q]>0: out[0]-=f*dt; out[1]-=L[q,0]*f/b.pitch_inertia*dt; out[2]+=L[q,1]*f/b.roll_inertia*dt
    return tuple(out)
def lip(x,y,z,r,p,ro,cx,cz,out):
    b=N['beetles'][0]; v=vox(b); leg=np.asarray(N['_is_leg'](b,N['_placed_voxels'](b))); on=v[:,0]<LIP; out[:]=0.; out[0]=9999.; out[3]=-1000.; out[4]=on.sum()
    if not on.any(): return
    w=v[on]; q=w[w[:,1].argmin()]; out[0],out[1],out[2],out[3]=q[1],q[0]-b.x,q[2]-b.z,0.
    for a in v[on&leg]: out[5+int((math.atan2(a[2]-b.z-cz,a[0]-b.x-cx)+PI)/(2*PI)*16)%16]=1.
    low=v[on&leg&(v[:,1]<=2.)]                                   # (legs told apart by where they stand)
    for a in {(int((math.atan2(a[2]-b.z,a[0]-b.x)+PI)/(2*PI)*8)%8) for a in low}: out[22+a]=1.
def grid(b,slot):
    v=vox(b); on=v[:,0]<LIP
    if not on.any(): return None
    w=v[on]; q=w[w[:,1].argmin()]; s=w[(w[:,1]<.5)&(w[:,1]>-1.5)]; m=s.mean(0) if len(s) else (0.,0.,0.)
    return (float(q[1]),q[0]-b.x,q[2]-b.z,0.,int(on.sum()),len(s),float(m[0]),float(m[2]))
N.update(lip_point_kernels=[lip]*4,lip_grid_read=grid,TIP_TRACE=False,hovering=[False]*4,spawn_immunity=[0.]*4,edge_tip_cog_py=[(0.,0.,0.)]*4,edge_lip_time=[0.]*4,edge_scramble_mult=[1.]*4,edge_live=[None]*4,
    edge_hardfloor_total=[0.]*4,edge_hardfloor_prev=[False]*4,edge_noenter_total=[0.]*4,edge_bridged=[False]*4,board_break_active=False,shrink_radius=None,hole_mode=False)
for k in('_on_ball_bowl','_down_a_goal'): N[k]=lambda *a:False
def go(t,d,yaw,pitch,roll,y=None,vx=0.,vy=0.,secs=4.,walk=0.):
    """center d voxels inside the rim. -> path [(y, tilt, floor?, state)]"""
    b=beetle(t,LIP-d,0.,yaw); b.pitch,b.roll=pitch,roll; N['beetles']=[b]; N['active_player_count']=1; b.on_ground=False; b.fall_ref=0.
    b.y=(0.5-N['_posed_voxels'](b)[1][:,1].min() if y is None else y); b.vx,b.vy=vx,vy; N['edge_lip_time'][0]=0.; cog=None; P_=[]
    for k in range(int(secs*60)):
        N['physics_frame']+=1; b.save_previous_state(); b.update_physics(DT); y0=b.y
        fl=0. if b.x<LIP else -1000.
        if cog is not None: fl=cog
        if fl>-100. and N['edge_lip_time'][0]>0. and not N['edge_bridged'][0]:
            ti_=math.degrees(math.acos(max(-1.,min(1.,math.cos(b.pitch)*math.cos(b.roll)))))
            if RESUP(b,ti_): fl=-1000.
        if fl>-100.:
            low=math.floor(b.y)+N['_posed_voxels'](b)[1][:,1].min(); pose=low
            if low<.5 and N['_edge_near'](b.x,b.z):
                h=N['_hangs_below'](b)
                if h is not None: low+=h
                else: low=1.; fl=-1000.
            b.air_gap=max(0.,low-.5); N['_update_feet_off'](b,False); r=math.floor(b.y)-pose; t_=getattr(b,'_fr',None); turned=0. if t_ is None else max(0.,r-t_); b._fr=r
            if low<.5 and cog is not None and N['_is_pole_support'](b,low): pass
            elif low<.5:
                b.y+=min(.5-low,1.2+turned); b.vy=max(b.vy,0.); b.on_ground=True
            elif low<1.: b.on_ground=True
        else: b._fr=None
        if b.airborne_h: b.airborne_h=b.air_gap>.8
        elif b.air_gap>1.2: b.airborne_h=True
        b.no_floor_below=fl<=-100.; st='floor'
        if b.no_floor_below:
            tp=tip(b,DT); N['edge_tip_cog_py'][0]=tp[3:]; N['_edge_lip_hinge'](0,b,*tp[:3]); st=N['edge_live'][0][0]
        else: N['edge_lip_time'][0]=0.; b._edge_push=None; N['edge_noenter_total'][0]=N['edge_hardfloor_total'][0]=0.; N['edge_hardfloor_prev'][0]=False
        if N['physics_frame']%2==0:
            if not N['_edge_near'](b.x,b.z): cog=None
            else:
                c=tip(b,DT)[3:]; N['edge_tip_cog_py'][0]=c; N['edge_bridged'][0]=False
                cog=-1000. if c[2]<.5 else N['_cog_floor_height'](c[0],c[1])
                if cog<=-100.:
                    o=np.empty(30); lip(0,0,0,0,0,0,c[0]-b.x,c[1]-b.z,o)
                    if o[4]>=N['EDGE_LIP_MIN_VOXELS'] and (o[22:30]>.5).sum()>=N['EDGE_BRIDGE_LEGS'] and N['_straddle_score'](o)>=N['EDGE_BRIDGE_SCORE']: cog=0.; N['edge_bridged'][0]=True
        P_.append((b.y,math.degrees(math.acos(max(-1.,min(1.,math.cos(b.pitch)*math.cos(b.roll))))),st,b.vy,b.x,math.degrees(b.roll),math.degrees(b.pitch)))
        if b.y<-5.: break
    return P_
def RESUP(b,tilt): return b.y<N['EDGE_RESUPPORT_MIN_Y'] or (tilt>N['EDGE_RESUPPORT_MAX_TILT'] and (b.y<1. or (N['_hangs_below'](b) or 0.)>1.2))
def bobs(P_,least=1.):
    """times it came up again by more than `least` after going down"""
    n=0; lo=hi=P_[0][0]; up=False
    for q in P_:
        y=q[0]
        if up:
            hi=max(hi,y)
            if y<hi-least: up=False; lo=y
        else:
            lo=min(lo,y)
            if y>lo+least: up=True; hi=y; n+=1
    return n
if __name__=='__main__':   # SEED, NN = how many, SHIFT = further onto the board
    rg=random.Random(int(os.environ.get("SEED","5"))); R=[]; SH=float(os.environ.get("SHIFT","0"))
    for i in range(int(os.environ.get('NN','900'))):
        t=rg.choice(('rhino','rhino','hercules','stag')); a=(t,SH+rg.uniform(-5,9),rg.uniform(-PI,PI),rg.uniform(-PI,PI),rg.uniform(-PI,PI)); vy=rg.choice((0.,-20.,-50.)); vx=rg.choice((-10.,0.,10.)); 
        P_=go(*a,vy=vy,vx=vx,secs=3.); nb=bobs(P_,1.5); ends=P_[-1][0]<-5
        turned=max(abs(p[5]) for p in P_)>100 and max(abs(p[6]) for p in P_)>100
        top=max([0]+[y2-y1 for (y1,s1),(y2,s2) in [((P_[j][0],P_[j][2]),(P_[min(len(P_)-1,j+12)][0],0)) for j in range(len(P_))]])
        # is it leveled the long way round while standing on its feet?
        wrong=sum(p[2]=='floor' and p[1]<45 and max(abs(p[5]),abs(p[6]))>120 for p in P_)
        R.append((nb,top,len(P_)/60,ends,wrong,(a,vy,vx),[round(p[1]) for p in P_[::10]]))
    n=len(R); print('%d random tumbles at the rim | came up 2+ times: %d, 1: %d | lifted >4 voxels in 0.2 s: %d, most %.1f | fell %d, >1.5 s to fall: %d | upright but leveled the long way: %d'%(n,sum(r[0]>1 for r in R),sum(r[0]==1 for r in R),sum(r[1]>4 for r in R),max(r[1] for r in R),sum(r[3] for r in R),sum(r[3] and r[2]>1.5 for r in R),sum(r[4]>0 for r in R)))
    print('of the 2+: upright-long-way %d'%sum(r[0]>1 and r[4]>0 for r in R),'| of the lifted: %d'%sum(r[1]>4 and r[4]>0 for r in R))
    for r in sorted(R,key=lambda r:-r[0]*10-r[1])[:7]: print(r[0],round(r[1],1),round(r[2],1),bool(r[3]),r[4],r[5][0][0],[round(float(x),2) for x in r[5][0][1:]],r[5][1:],r[6])
