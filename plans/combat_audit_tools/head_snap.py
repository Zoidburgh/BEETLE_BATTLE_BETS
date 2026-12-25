"""What one hit does to the victim's HEAD (tilt) and HEIGHT over the next 0.5 s, and how alike hits are."""
import sys,os; exec(open('plans/combat_audit_tools/snap_cycle.py').read().split("def run(")[0])
TRACK.update({'pitch','roll'}); H=[]; clampn=0; src_=collections.Counter()
def SF(pack,inf):   # the measured touch point + direction, like the game's surface row
    if not pack: return None
    cp,n=inf; n=n if n is not None else (0.,0.,0.); return [*cp,1. if inf[1] is not None else 0.,*n,0.]
def floorstep(b):   # the game's flat floor since e47f19c: what turning pushed in is lifted fully
    w=vox(b); low=w[:,1].min(); fs=.5; r=math.floor(b.y)-low; t=max(0.,r-getattr(b,'_fr',r)); b._fr=r; b.air_gap=max(0.,low-fs)
    if low<fs: b.y+=min(fs-low,1.2+t); b.vy=max(b.vy,0.); b.on_ground=True
    if b.airborne_h: b.airborne_h=b.air_gap>.8
    elif b.air_gap>1.2: b.airborne_h=True
def nose(b):   # nose up (+) / down (-) and sideways lean, in the beetle's own frame, degrees
    f=(math.cos(b.rotation),math.sin(b.rotation)); p,r=b.pitch,b.roll
    y=f[0]*math.sin(p)*math.cos(r)-f[1]*math.sin(r); return D(math.asin(max(-1,min(1,y))))
def go(ta,tv,mode,rng,steps=130):
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    off=rng.uniform(-5,5); a=mk(ta,-46,off,0.,5); v=mk(tv,0,0,PI+rng.uniform(-.6,.6),6); a.vx=rng.uniform(8,28); a.horn_pitch=math.radians(rng.uniform(5,25)); v.horn_pitch=math.radians(rng.uniform(5,25)); ns['beetles']=[a,v]; ns['active_player_count']=2; tr=[]; hit=None
    for s in range(steps):
        ns['physics_frame']+=1; i_=P['MOMENT_OF_INERTIA_FACTOR']*16; v0=(v.vx,v.vz)
        for b in(a,v):
            b.save_previous_state(); st=ST[b.horn_type_id]; b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=i_*st['weight']; b.forward_bonus=st['charge'] if b is a else 0.
            if (b is a and hit is None) or (mode=='both' and b is v): f=120*(1+b.forward_bonus)*st['accel']/st['weight']*(0. if b.airborne_h else 1.); b.apply_force(f*math.cos(b.rotation),f*math.sin(b.rotation),DT)
        for b in(a,v): b.rotation+=b.angular_velocity*DT; pv=max(abs(b.pitch_velocity),abs(b.roll_velocity)) if b is v else 0; b.update_physics(DT)
        pvv=pv
        for b in(a,v): floorstep(b)
        pack,_,_,inf=contact(a,v); LOG.clear(); TB.on=True; bc(a,v,P,precomputed_collision=1 if pack else 0,precomputed_pack=pack,surface=SF(pack,inf)); TB.on=False
        dv=math.hypot(v.vx-v0[0],v.vz-v0[1])
        if hit is None and pack and dv>8: hit=s; up=v.vy
        tr.append((nose(v),v.y,pvv,D(math.acos(max(-1,min(1,math.cos(v.pitch)*math.cos(v.roll))))),dv,v.airborne_h))
        if hit is not None and s>hit+60: break
    if hit is None: return None
    q=np.array(tr[max(0,hit-1):hit+60],float); return dict(nose=q[:,0]-q[0,0],y=q[:,1]-q[0,1],pv=q[:,2],tilt=q[:,3],dv=q[1,4],up=up,air=q[:,5].any())
if __name__=='__main__':
    P['HIT_TILT']=float(os.environ.get('TILT','1')); P['HIT_POP_LIMIT']=float(os.environ.get('LIM','45')); rng=np.random.default_rng(3)
    for mode in('still','both'):
        A=[r for ta in TID for tv in TID for k in range(int(os.environ.get("K","4"))) if (r:=go(ta,tv,mode,rng))]
        n=lambda f:np.round(np.percentile([f(r) for r in A],[10,25,50,75,90]),1)
        print('victim',mode,'hits',len(A)); print('  thrown back speed        ',n(lambda r:r['dv'])); print('  thrown up speed          ',n(lambda r:r['up'])); print('  height gained (voxels)   ',n(lambda r:r['y'].max())); print('  biggest nose change deg  ',n(lambda r:r['nose'][abs(r['nose']).argmax()])); print('  biggest tilt deg         ',n(lambda r:r['tilt'].max())); print('  steps to biggest tilt    ',n(lambda r:r['tilt'].argmax())); print('  steps until <2 deg again ',n(lambda r:next((i for i in range(r['tilt'].argmax(),len(r['tilt'])) if r['tilt'][i]<2),40)))
        print('  tilt speed ran into its limit (8/10 rad per s): %.0f%% of hits'%(100*np.mean([r['pv'].max()>=7.99 for r in A])))
        lo=[r for r in A if r['dv']<15]; hi=[r for r in A if r['dv']>30]
        for nm,g in(('soft hits',lo),('hard hits',hi)):
            if g: print(f"  {nm} ({len(g)}): back {np.median([r['dv'] for r in g]):.0f}, height {np.median([r['y'].max() for r in g]):.1f}, tilt {np.median([r['tilt'].max() for r in g]):.0f} deg")
        print('  nose up / nose down hits: %d / %d'%(sum(r['nose'][abs(r['nose']).argmax()]>2 for r in A),sum(r['nose'][abs(r['nose']).argmax()]<-2 for r in A)),'| fastest one-step turn deg p50/90/max',np.round(np.percentile([abs(np.diff(r['tilt'])).max() for r in A],[50,90,100]),1))
        for r in sorted(A,key=lambda r:r['dv'])[::len(A)//4][1:4]: print('   example back %.0f: nose'%r['dv'],np.round(r['nose'][:56:4]).astype(int).tolist(),'height',np.round(r['y'][:56:4],1).tolist())
        for lo_,hi_ in((8,14),(14,20),(20,28),(28,36),(36,60)):
            g=[r for r in A if lo_<=r['dv']<hi_]
            if g: print(f"   thrown back {lo_}-{hi_} ({len(g):2d} hits): up speed {np.median([r['up'] for r in g]):4.1f}, height {np.median([r['y'].max() for r in g]):.1f} voxels, in the air {np.median([(r['y']>.5).sum() for r in g])/60:.2f} s, tilt {np.median([r['tilt'].max() for r in g]):4.1f} deg, up speed at its limit in {100*np.mean([r['up']>=19.9 for r in g]):.0f}%")
