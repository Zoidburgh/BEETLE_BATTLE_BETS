# LEGS BENDING TO THE GROUND (real _bend_legs in the real slope block): feet off the ground, clicks of a foot per second standing / driving, does the body
# move EXACTLY as with straight legs, do bent legs stay in one piece (all types), cost. Run from repo root with PYTHONPATH=plans/combat_audit_tools
import sys; LIST=sys.argv[1:] or ['slope_test','koth','dunes','ridge']; sys.argv=['x','slope_test']
_L=LIST; exec(open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read().split("if __name__")[0]); LIST=_L
import time as T_
ALL=list(ns['HORN_TYPE_IDS'])
class _F(float):
    def __getitem__(s,k): return float(s)
ns['generate_beetle_geometry'](horn_type='giraffe'); _pv=ns['generate_beetle_geometry']._giraffe_pivot; ns['beetle_geo']=[dict(giraffe_pivot_x=_F(_pv[0]),giraffe_pivot_y=_F(_pv[1]))]*4
for t in ALL:
    if t not in G:
        g=ns['generate_beetle_geometry'](horn_type=t); q=np.array([v[:3] for v in g[0]],float); L=np.array([v[:3] for k in(1,2) for l in g[k] for v in l],float); G[t]=(np.vstack([q[q[:,0]<3],L]),q[q[:,0]>=3])
def mk(t,x,z,r):
    b=ns['Beetle'](x,z,r,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(x,z))+1.; b.on_ground=True; b.active=True; return b
ns['TERRAIN_ON']=True; PP=ns['physics_params']
for t in ALL:       # one piece? (voxels of a leg connect through faces, edges or corners)
    b=mk(t,0.,0.,0.); cells,which=ns['_leg_cells'](b); feet,most,_sh,*_g=ns['_leg_joints'](b); bad=[]
    for d in range(0,9):
        b._leg_bend=[min(d,int(round(o))) for o in most]; b._leg_whole=np.floor(np.array(b._leg_bend,float)[:,None]*_sh+.5); V=np.rint(ns['_bent'](b,cells,which))
        for n in range(8):
            Q=V[which==n]
            if not len(Q): continue
            seen={0}; todo=[0]; D=np.abs(Q[:,None]-Q[None]).max(2)<=1.01
            while todo:
                for k in np.nonzero(D[todo.pop()])[0]:
                    if k not in seen: seen.add(int(k)); todo.append(int(k))
            if len(seen)<len(Q): bad.append((d,n,len(Q)-len(seen)))
    print('%-10s foot bends down at most %s | torn: %s'%(t,[int(round(o)) for f,o in zip(feet,most) if f],bad[:4] or 'never'))
def off(b,t):
    m=ns['_turns'](('y',b.rotation),('z',b.pitch),('x',b.roll)); dr=b._leg_bend if PP['LEGS_BEND'] and hasattr(b,'_leg_bend') else [0]*8; q=[]
    for f,d in zip(ns['_leg_joints'](b)[0],dr):
        if f is None: continue
        w=m@np.array([f[0],f[1]-d,f[2]]); h=ns['_foot_ground_now'](b,b.x+w[0],b.z+w[2])
        if h>-500: q.append(b.y+w[1]-h)
    return q
for a in LIST:
    _S.CURRENT_ARENA=a; H=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_np']=H; ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); on=np.argwhere(H>-500); real=ns['_bend_legs']; tt=[0.,0]
    for what in('stand','drive'):
        R={}
        for sw in(0.,1.):
            PP['LEGS_BEND']=sw; path=[];gap=[];under=[];cl=0;sec=0;fk=0
            def tim(b): q=T_.perf_counter(); real(b); tt[0]+=(T_.perf_counter()-q)*sw; tt[1]+=int(sw)
            ns['_bend_legs']=tim
            for r in range(32):
                rng=np.random.default_rng(r); i,k=on[rng.integers(len(on))]; b=mk(ALL[r%8],i-63.5,k-63.5,rng.uniform(-3,3)); tn=0; last={}
                for s in range(150):
                    if s%40==0: tn=rng.choice([0,0,1,-1])
                    old=list(getattr(b,'_leg_bend',[0]*8))
                    if not step(b,b.horn_type,0 if what=='stand' else 1,0 if what=='stand' else tn): break
                    path+=[b.x,b.y,b.z,b.pitch,b.roll,b.rotation]
                    if s<70: continue
                    q=off(b,b.horn_type)
                    if q and not b.airborne_h: lo=min(off(b,b.horn_type) if not sw else q); gap+=[v-.5 for v in q]
                    for n,(u,v) in enumerate(zip(old,b._leg_bend)):
                        if u!=v: fk+=(n in last and last[n][1]==v and s-last[n][0]<=12); last[n]=(s,u)
                    cl+=sum(u!=v for u,v in zip(old,b._leg_bend)); sec+=1/60.
            R[sw]=(np.array(path),np.array(gap),cl/max(sec,.01),fk/max(sec,.01))
        g0,g1=R[0.][1],R[1.][1]
        print('%-10s %-5s feet over 1 off: %2.0f%% -> %2.0f%%, over 3: %2.0f%% -> %2.0f%% | in the ground over .6: %.1f%% -> %.1f%%, worst %.1f -> %.1f | a foot clicks %.1f/s a beetle, there and back within .2 s %.2f/s | body path %s'%(a,what,100*(g0>1).mean(),100*(g1>1).mean(),100*(g0>3).mean(),100*(g1>3).mean(),100*(g0<-.6).mean(),100*(g1<-.6).mean(),g0.min(),g1.min(),R[1.][2],R[1.][3],'EXACTLY the same' if len(R[0.][0])==len(R[1.][0]) and (R[0.][0]==R[1.][0]).all() else 'CHANGED'),flush=True)
    ns['_bend_legs']=real; print('           %.0f us per beetle and step'%(tt[0]/max(1,tt[1])*1e6))
