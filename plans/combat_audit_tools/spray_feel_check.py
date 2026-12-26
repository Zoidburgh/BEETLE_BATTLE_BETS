# How smooth venom / bombardier hits are: biggest change per step in tilting, push, lift. BP_SRC=<source> to compare. Run from repo root.
"""Splash vs direct burst: tilt, distance moved, height. BP_SRC=<source> python splash.py"""
import sys; T='plans/combat_audit_tools'; sys.argv=['x',T]; exec(open(T+'/venom_sink.py').read().split("if __name__")[0])
P['WEAPON_SPLASH']=.25; ns['_slot_body_dims']=lambda s:(12,6); ns['TERRAIN_ON']=False
class Off: active=False
ns['balls']=[]; ns['bomb_ball']=Off(); ns['mine_mode']=ns['chain_mine_mode']=False
TURN=[0.]; TR=[]; NDROP=[None]
def go(t,kind,mode,dist=0.,rot=0.,k=.25,ang=0.,off=0.):
    P['WEAPON_SPLASH']=k; ns['active_player_count']=1; ns['_splash_used'].clear(); rng=np.random.default_rng(1); b=mk(t,0.,0.,rot,6); b.y=1.; b.on_ground=True; ns['beetles']=[b]; b.knock_dir=(math.cos(ang),math.sin(ang)); r0=b.rotation; TURN[0]=0.
    b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; left=NDROP[0] or (50 if kind else 20); TR.clear(); per=2 if kind else 3; hw=ns['hazard_weight'](b); tilt=up=0.; dx,dz=math.cos(ang),math.sin(ang); tp=0
    for s in range(150):
        ns['physics_frame']+=1; n=min(per,left) if s>5 else 0; left-=n; col=(.2,.9,.2) if kind else (.9,.6,.2)
        if mode=='direct':
            for _ in range(n):
                kw=dict(target_beetle=b,hit_x=b.x-dx*3+rng.uniform(-3,3),hit_y=34+b.y+rng.uniform(0,5),hit_z=b.z-dz*3+off+rng.uniform(-3,3),spray_vx=60*dx,spray_vz=60*dz,spray_vy=-3.,color_r=col[0],color_g=col[1],color_b=col[2],fx_out=[]); F(*[kw[q] if q in kw else 0. for q in SIG])
        elif n:
            pk=np.zeros((n,12)); pk[:,0]=2<<8; back=8.+dist+rng.uniform(-1,1,n); pk[:,1]=-dx*back; pk[:,2]=33.; pk[:,3]=-dz*back+off+rng.uniform(-3,3,n); pk[:,7:10]=col; pk[:,11]=2; fx=[]; ns['_spray_landings'](pk,1,fx); assert len(fx)==n
        b.rotation+=b.angular_velocity*DT; b.update_physics(DT); r=raw(b); low=math.trunc(b.y)+r.min(); b.air_gap=max(0.,low-.5)
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,0.); b.on_ground=True
        elif low<1.: b.on_ground=True
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        a=math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll)))))
        if a>tilt: tilt=a; tp=(-b.pitch*dx+b.roll*dz)
        TR.append((a,math.hypot(b.vx,b.vz),b.vy,b.y,b.angular_velocity)); up=max(up,b.air_gap); TURN[0]=math.degrees(b.rotation-r0)
    return tilt,b.x*dx+b.z*dz,up,tp>0


P['HIT_SYSTEM']=1
def smooth():
    q=np.array(TR); w=np.diff(q[:,0]); return 'tilt speed jump %.1f deg/step, push jump %.1f u/s, up jump %.1f'%(abs(np.diff(w)).max(),np.diff(q[:,1]).max(),np.diff(q[:,2])[q[1:,2]>0].max() if (q[1:,2]>0).any() else 0)
def show(kind,t,mode,off,n,rot=PI/2):
    NDROP[0]=n; r=go(t,kind,mode,0.,rot=rot,off=off); q=np.array(TR); weak=(q[:,0]>18).sum()*DT
    return '%2d drops off %d: moved %4.1f tilt %3.0f up %3.1f turn %4.0f tipped %.1fs | %s | tilt by step %s'%(n,off,r[1],r[0],r[2],TURN[0],weak,smooth(),q[5:30:3,0].round().astype(int).tolist())
if __name__=='__main__':
    for kind,nm in((0,'venom'),(1,'bombardier')):
        for t in('rhino','hercules'):
            for n in((3,8,20) if not kind else (8,25,50)): print(nm,t,show(kind,t,'direct',0.,n))
            print(nm,t,show(kind,t,'direct',6.,20 if not kind else 50)); print(nm,t,'GROUND',show(kind,t,'splash',0.,20 if not kind else 50))
