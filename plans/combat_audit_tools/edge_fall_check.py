# HOW A BEETLE GOES OVER AN EDGE (baseline for the edge rework, 2026-12-29): real edge / movement functions, voxel scans rebuilt from the drawn voxels (edge_side_check.py).
# Walk off forward / backward / sideways / slanted, shoved, corner, over a gap, standing with the weight d voxels past the lip. Per type and way: how far the weight was
# out when it lost the floor, time from there to the no-return line, which way it tips, how fast it turns, how much of it goes through the board, does it come up again.
# (0.15-0.29 s to fall off a straight edge, 3 falls in the game's own tip_trace.csv: 0.13-0.18.) ONLY=shoved: just those ways. BP_SRC=<source> to compare. Run from repo root: edge_fall_check.py [type ...]
import sys,os; ONLY=os.environ.get('ONLY',''); TY=sys.argv[1:] or ['rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe']; sys.argv=['x']
_s=open('plans/combat_audit_tools/edge_side_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0]
for a,b in (("v[v[:,0]>=LIP]","v[~ON(v)]"),("on=v[:,0]<LIP;","on=ON(v);"),("on=v[:,0]<LIP\n","on=ON(v)\n"),("fl=0. if b.x<LIP else -1000.","fl=0. if ON(np.array([[b.x,0.,b.z]]))[0] else -1000."),
            ("b.save_previous_state();","b.save_previous_state(); DRIVE(b,walk);"),("        P_.append((","        LOOK(b,st,fl); P_.append((")):
    assert a in _s,a; _s=_s.replace(a,b)
_s=_s.replace("low=math.floor(b.y)+N['_posed_voxels'](b)[1][:,1].min(); pose=low","low=math.floor(b.y)+N['_posed_voxels'](b)[1][:,1].min(); pose=low; LE=not TERRAIN and getattr(b,'_leans',False); q=N['_lean_low'](b) if LE else 0.; low=q if LE and q is not None else low; pose=low-(b.y-math.floor(b.y)) if LE else pose").replace("if low<.5 and N['_edge_near'](b.x,b.z):","if low<.5 and not LE and N['_edge_near'](b.x,b.z):").replace("_update_feet_off'](b,False)","_update_feet_off'](b,LE)")
_a="turned=0. if t_ is None else max(0.,r-t_); b._fr=r"; assert _a in _s     # (as in the game: turning adds at most angle x 16. OLD_TURN=1: without)
_s=_s.replace(_a,"turned=0. if t_ is None or t_[1]!=LE else max(0.,r-t_[0]); turned=min(turned,16.*(abs(b.pitch-t_[2])+abs(b.roll-t_[3]))) if LE and turned and not os.environ.get('OLD_TURN') else turned; b._fr=(r,LE,b.pitch,b.roll)")
TERRAIN=False
_s=_s.replace("        if cog is not None: fl=cog\n","        if NEW() and '_lean_on_flat' in N: N['_lean_on_flat'](b,DT)\n        if cog is not None: fl=cog\n")
_s=_s.replace("            tp=tip(b,DT); N['edge_tip","            if NEW(): N['edge_scramble_mult'][0]=N['_edge_fall'](b,DT); N['edge_live'][0]=('new',)\n            else: tp=tip(b,DT); N['edge_tip").replace("        if N['physics_frame']%2==0:","        if NEW(): cog=N['_edge_floor'](b) if N['_edge_near'](b.x,b.z) else None\n        elif N['physics_frame']%2==0:").replace("else: N['edge_lip_time'][0]=0.;","else: N['edge_scramble_mult'][0]=1.; N['edge_lip_time'][0]=0.;")
def NEW(): return '_edge_fall' in N and N['_new_edges']()
exec(_s)
N.setdefault('_STEP_IN',np.linspace(1.,0.,9)); N.setdefault('_FOOT_CELLS',np.array([.5,1.5,2.5])); N.setdefault('_EDGE_WAYS',np.array([(math.cos(q*PI/24),math.sin(q*PI/24)) for q in range(48)]))
N['_floor_there']=lambda x,z,immune=False: ON(np.column_stack((x,x,z)))     # (hazard_check.py has board everywhere)
GX,GZ=np.meshgrid(np.arange(128)-63.5,np.arange(128)-63.5,indexing='ij')
def board(kind):
    if kind=='edge': m=GX<LIP
    elif kind=='corner': m=(GX<LIP)&(GZ<LIP)
    elif kind[0]=='b': m=np.abs(GX-LIP)<float(kind[1:])/2          # a bridge that wide along z, its middle at LIP
    else: m=(GX<LIP)|(GX>LIP+float(kind))          # a gap that wide
    N['floor_height_np']=np.where(m,0.,-1000.).astype(np.float32); N.get('edge_reset',lambda:None)()
def ON(v): i=np.clip(np.floor(v[:,0]+64).astype(int),0,127); k=np.clip(np.floor(v[:,2]+64).astype(int),0,127); return N['floor_height_np'][i,k]>-100.
def DRIVE(b,walk):
    if not walk: return
    # (the game: less grip in the air and while tipping)
    g=(1. if b.air_gap<1. else .3)*N['edge_scramble_mult'][0]; dx,dz=math.cos(b.rotation)*walk,math.sin(b.rotation)*walk; top=12.
    if b.vx*dx+b.vz*dz<top*abs(walk): b.apply_force(dx*N['MOVE_FORCE']*g,dz*N['MOVE_FORCE']*g,DT)
REC=[]
def LOOK(b,st,fl):
    v=N['_placed_voxels'](b,True); on=ON(v); w=v.mean(0); y=v[:,1]
    REC.append((b.x,b.y,b.z,b.pitch,b.roll,w[0],w[2],b.no_floor_below,float(((y<-.2)&(y>-3.)&on).mean()),float(np.clip(.5-y[on&(y>-3.)],0,9).max()) if (on&(y>-3.)).any() else 0.,b.vx,b.vy,b.vz))
def run(t,kind,d,yaw,walk=0.,vx=0.,vz=0.,secs=5.,z=0.):
    board(kind); REC.clear(); N['edge_scramble_mult'][0]=1.; N['edge_noenter_total'][0]=N['edge_hardfloor_total'][0]=0.; bz=N.get('beetle'); 
    global beetle
    own=beetle
    def beetle(t_,x_,z_,yw,*a,**k):
        b=own(t_,x_,z,yw,*a,**k); b.vz=vz; return b
    try: P_=go(t,d,yaw,0.,0.,vx=vx,walk=walk,secs=secs)
    finally: beetle=own
    return np.array(REC,float),P_
def rate(R,P_,straight=0.):
    lost=np.nonzero(R[:,7]>.5)[0]; fell=P_[-1][0]<-5.
    if not len(lost): return None
    # the last time it lost the floor for good
    i=lost[0]; tilt=np.array([p[1] for p in P_]); wr=lambda q:(np.diff(q)+PI)%(2*PI)-PI; w=np.hypot(wr(R[:,3]),wr(R[:,4]))*60*57.3; e=len(R)
    # which way it leans, against straight out over the lip (+x): dy = x*pitch - z*roll, so it goes down toward (-pitch, roll)
    k=min(e-1,i+max(3,(e-1-i)*2//3)); way=abs((math.degrees(math.atan2(R[k,4],-R[k,3]))-straight+180)%360-180)
    y=R[i:,1]; bob=float(max(0.,(y-np.minimum.accumulate(y)).max()))
    return dict(out=R[i,5]-LIP,secs=(e-i)/60 if fell else float('nan'),way=way,turn=float(np.percentile(w[i:],95)) if len(w)>i+2 else 0.,end=tilt[-1],clip=100*R[i:,8].mean(),deep=R[i:,9].max(),bob=bob,fell=fell)
if __name__=='__main__':
    H=math.pi/2
    WAYS=[('walk forward','edge',14.,0.,1.),('walk backward','edge',14.,math.pi,-1.),('slanted 45','edge',16.,H/2,1.)]
    for name,kind,d,yaw,walk in WAYS+[('shoved sideways','edge',0.,H,0.),('shoved forward','edge',0.,0.,0.),('corner','corner',12.,H/2,1.)]:
        if ONLY not in name: continue
        print('--',name)
        for t in TY:
            q=[]
            for j in range(3):
                kw=dict(vx=[25.,40.,55.][j]) if walk==0. else {}
                r=rate(*run(t,kind,d+j*.37,yaw+(j-1)*.06,walk,z=LIP-d if kind=='corner' else 0.,**kw),straight=45. if kind=='corner' else 0.); q.append(r)
            g=[r for r in q if r]; f=[r for r in g if r['fell']]
            if not g: print('   %-10s never lost the floor'%t); continue
            m=lambda k,L=g:float(np.mean([r[k] for r in L])) if L else float('nan')
            print('   %-10s fell %d/3 | weight out %4.1f | %.2f s to the no-return line (%s) | off straight out %3.0f deg | turns %4.0f deg/s, %3.0f deg at the end | in the board: %4.1f%% of it, deepest %.1f | came up %.1f'%(t,len(f),m('out'),m('secs',f),' '.join('%.2f'%r['secs'] for r in f),m('way'),m('turn'),m('end'),m('clip'),m('deep'),m('bob')))
    if ONLY: sys.exit()
    print('-- standing still: how far can the weight be out before it falls (forward / backward / sideways)')
    for t in TY:
        o=[]
        for yaw in(0.,math.pi,H):
            far=None
            for d in np.arange(8.,-8.1,-.5):
                R,P_=run(t,'edge',d,yaw,secs=1.5)
                if P_[-1][0]<-1.: break
                far=R[0,5]-LIP
            o.append('%5.1f'%far if far is not None else '-')
        print('   %-10s'%t,' / '.join(o))
    print('-- gaps, walking over: fell in?')
    for t in TY:
        o=[]
        for g in(4,8,12,16):
            R,P_=run(t,str(g),14.,0.,1.,secs=4.); o.append('%d wide: %s'%(g,'FELL' if P_[-1][0]<-5 else 'sank %.1f'%max(0.,-(R[:,1].min()-R[0,1]))))
        print('   %-10s'%t,' | '.join(o))
