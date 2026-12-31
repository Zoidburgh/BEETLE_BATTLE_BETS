# THE DRAWN HORN AGAINST THE GROUND on sloped arenas (horn_slope_check / horn_turn_check / horn_rim_check measure it at angle 0, it is drawn 10-18 deg higher). Run from repo root with
# PYTHONPATH=plans/combat_audit_tools: horn_drawn_check.py [arena ...], BP_SRC=<source> to compare
# beetles drive / turn over sloped arenas, horn low / rest / high: the DRAWN horn against the ground, and how high the nose is held for nothing
import sys,os,time
ARGS=sys.argv[1:]; sys.argv=['x','slope_test']
exec(open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read().split("if __name__")[0])
_v,_px,_py=ns['generate_giraffe_weevil_neck'](12,5); ns.setdefault('beetle_geo',[dict(giraffe_pivot_x={None:float(_px)},giraffe_pivot_y={None:float(_py)})]*4)
for q in ('spray_aim','spider_aim','spawn_immunity'): ns.setdefault(q,[0.]*4)
TY=('rhino','stag','hercules','scorpion','atlas','giraffe'); ns['HORN_TYPE_IDS']
for t in TY:
    if t not in G:
        g=ns['generate_beetle_geometry'](horn_type=t); bb=np.array([q[:3] for q in g[0]],float); L=np.array([q[:3] for k in(1,2) for l in g[k] for q in l],float); G[t]=(np.vstack([bb[bb[:,0]<3],L]),bb[bb[:,0]>=3])
import json
for t_,q in zip(ns['BEETLE_TYPE_STATS'],json.load(open('beetle_tuning.json'))): t_.update({k:v for k,v in q.items() if k in t_})
LIM=ns['HORN_PITCH_LIMITS']=[(math.radians(s['pitch_up']),math.radians(s['pitch_dn'])) for s in ns['BEETLE_TYPE_STATS']]
def drawn(b):
    out=[]; legs={tuple(q) for q in np.rint(ns['_leg_cells'](b)[0]).astype(int).tolist()}
    for nm,v in ns['_shell_parts'](b):
        f=(v[:,0]>=2)&(abs(v[:,2])>2) if b.horn_type=='scorpion' else v[:,0]>=3
        if nm=='body': f=f&np.array([tuple(q) not in legs for q in np.rint(v).astype(int).tolist()])
        px,py,j,_d=ns['_part_joints'](b,nm); v=v[f]
        if len(v): out.append((v-(px,py,0.))@ns['_turns'](*((a,q) for a,q,_r in j)).T+(px,py,0.))
    return np.vstack(out)
for a in ARGS or ('koth','crater','saddle','dunes'):
    _S.CURRENT_ARENA=a; ns['floor_height_np']=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](a,extended='feet'),float)
    for t in TY:
        rng=np.random.default_rng(4); D={0:[],1:[],2:[]}; ST=[]; UP=[]; V=[]; T0=0.; nT=0; SN=[]
        for run in range(15):
            w,r=rng.uniform(0,6.28),rng.uniform(4,22); b=ns['Beetle'](r*math.cos(w),r*math.sin(w),rng.uniform(0,6.28),5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]
            if Sm(b.x,b.z)<-100: continue
            b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True; b._walks=None; h=run%3; hi,lo=LIM[b.horn_type_id]; dflt=b.horn_pitch; ph=rng.uniform(0,6)
            for s in range(170):
                goal=(max(lo,-1.) if h==0 else dflt if h==1 else hi); b.horn_pitch+=max(-.03,min(.03,goal-b.horn_pitch)); q=(b.pitch,b.roll,b.y)
                ns['beetles']=[b]; ns['_neck_moves'](b,DT); t0=time.perf_counter()
                if not step(b,t,1 if s%80<60 else 0,round(math.sin(s*.04+ph))): break
                T0+=time.perf_counter()-t0; nT+=1
                if s>25:
                    D[h].append(deep(b,drawn(b))); st=math.degrees(math.hypot(b.pitch-q[0],b.roll-q[1])); ST.append(st); up=math.degrees(math.hypot(*getattr(b,'_rear_off',(0,0)))); UP.append(up); V.append(math.hypot(b.vx,b.vz))
                    X=drawn(b); gap=None
                    if up>.5:
                        c,q_=math.cos(b.rotation),math.sin(b.rotation); x,z,y=X[:,0]*c-X[:,2]*q_,X[:,0]*q_+X[:,2]*c,X[:,1]; c,q_=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*q_,x*q_+y*c; c,q_=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*q_,y*q_+z*c
                        SN.append(min(b.y+yy-Sm(b.x+xx,b.z+zz) for xx,yy,zz in zip(x[::3],y[::3],z[::3])))
        al=np.concatenate([D[k] for k in D if D[k]])
        print(f"{a:8}{t:9} horn in ground >0.5: {100*(al>.5).mean():4.1f}%  worst1% {np.percentile(al,99):.2f} max {al.max():.1f} (low/rest/high {' '.join('%.1f'%max(D[k] or [0]) for k in D)}) | nose lifted {100*(np.array(UP)>.5).mean():3.0f}% of steps, by {np.mean(UP):.1f} deg, gap under the horn then {np.median(SN) if SN else 0:.2f} | tilt step worst1% {np.percentile(ST,99):.1f} max {max(ST):.1f} | speed {np.mean(V):.1f} | {T0/nT*1000:.2f} ms",flush=True)
