# BALL BOWL: does the ball stay in, roll up the curve and come back, drop in the goals, and never sink into the drawn ground?
# Run from repo root: python plans/combat_audit_tools/bowl_ball_check.py
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/h.py').read())
st=ast.parse(open('simulation.py',encoding='utf-8').read()); sn={'CURRENT_ARENA':'ballbowl','TERRAIN_FOOT_MASK':{}}
for n in st.body:
    if isinstance(n,ast.Assign) and getattr(n.targets[0],'id','') in('ARENAS','TERRAIN_MIN_H','TERRAIN_MAX_H') or isinstance(n,ast.FunctionDef) and n.name in('terrain_height_grid','_smooth01','_hex_edge_dist','shape_params'): exec(compile(ast.Module([n],[]),'sim','exec'),sn)
_Sim.ARENAS=sn['ARENAS']; _Sim.CURRENT_ARENA='ballbowl'
G=sn['terrain_height_grid']('ballbowl'); ns.update(TERRAIN_ON=True,floor_height_np=G,floor_height_ext_np=sn['terrain_height_grid']('ballbowl',extended=True))
P=ns['physics_params']; dt=ns['PHYSICS_TIMESTEP']; A=_Sim.ARENAS['ballbowl']
I,K=np.nonzero(G>-500); C=np.stack([I-63.5,G[I,K]+.5,K-63.5],1)
def ball(x,y,z,vx=0.,vy=0.,vz=0.):
    b=TB(x,z,0.,5); b.horn_type='ball'; b.radius=4.; b.x,b.y,b.z,b.vx,b.vy,b.vz=x,y,z,vx,vy,vz; b.on_ground=False; b.active=True; return b
def step(b):
    b.save_previous_state(); b.update_physics(dt); b.vy-=P['GRAVITY']*(P['BALL_GRAVITY_MULTIPLIER']-1)*dt
    f=P['BALL_ROLLING_FRICTION'] if b.on_ground else P.get('BALL_AIR_DRAG',.99); b.vx*=f; b.vz*=f
    d0=math.hypot(b.x,b.z); ns['apply_bowl_slide'](b,P); lip=math.hypot(b.x,b.z)<d0-1e-9; ns['_ball_on_bowl'](b,P); return lip
def rest(x,z): return ns['_bowl_ground'](x,z)[0]+4.
def go(b,n=600):
    top=0.; far=0.; lip=0; sunk=0.; jump=0.
    for i in range(n):
        p=(b.x,b.y,b.z); sp=math.sqrt(b.vx**2+b.vy**2+b.vz**2); lip+=step(b); far=max(far,math.hypot(b.x,b.z)); top=max(top,b.y)
        if b.y<-3: return dict(end='GOAL' if ns['_in_goal_lane'](b.x,b.z) else 'LOST',t=i*dt,top=top,far=far,lip=lip,sunk=sunk,jump=jump,b=b)
        d=math.sqrt(((C-(b.x,b.y,b.z))**2).sum(1).min()); sunk=max(sunk,4.-d) ; jump=max(jump,math.dist(p,(b.x,b.y,b.z))-max(sp,math.sqrt(b.vx**2+b.vy**2+b.vz**2),4.)*dt)
    return dict(end='in',t=n*dt,top=top,far=far,lip=lip,sunk=sunk,jump=jump,b=b)
def show(t,r): print(f"{t:34} {r['end']:5} {r['t']:4.1f}s  top {r['top']:5.1f}  out to {r['far']:4.1f}  lip hits {r['lip']:2}  sunk {r['sunk']:.2f}  jump {r['jump']:.2f}  ends at ({r['b'].x:.0f},{r['b'].z:.0f}) speed {math.hypot(r['b'].vx,r['b'].vz):.1f}")
if __name__=='__main__':
    for v in(10,20,30,40): show(f'rolls at the rim, speed {v}',go(ball(0.,4.5,10.,0.,0.,v)))
    for v in(10,20,30,40): show(f'rolls at the goal, speed {v}',go(ball(10.,4.5,3.,v)))
    for h in(12.,22.5): show(f'dropped from {h} in the middle',go(ball(0.,h,0.)))
    for r_,a_ in((40.,90.),(48.,60.),(44.,20.)): show(f'dropped on the curve r {r_:.0f} at {a_:.0f} deg',go(ball(r_*math.cos(math.radians(a_)),30.,r_*math.sin(math.radians(a_)))))
    show('high shot over the goal',go(ball(0.,8.,0.,35.,35.,0.)))
    random.seed(1); R=[]
    for _ in range(300):
        a,s=random.uniform(0,2*PI) if 'PI' in globals() else random.uniform(0,6.283),random.uniform(5,40); x,z=random.uniform(-20,20),random.uniform(-20,20)
        R.append(go(ball(x,4.5+random.uniform(0,10),z,s*math.cos(a),random.uniform(0,45),s*math.sin(a)),420))
    print('300 random shots:',collections.Counter(r['end'] for r in R),'| touched the lip stop',sum(r['lip']>0 for r in R),'| deepest sunk',round(max(r['sunk'] for r in R),2),'| biggest jump',round(max(r['jump'] for r in R),2))
    R=[go(ball(random.uniform(-5,20),random.uniform(4.5,14),random.uniform(-14,14),random.uniform(25,40),random.uniform(0,35),random.uniform(-12,12)),420) for _ in range(150)]
    print('150 shots at a goal:',collections.Counter(r['end'] for r in R),'| lip stop',sum(r['lip']>0 for r in R),'| sunk',round(max(r['sunk'] for r in R),2),'| biggest jump',round(max(r['jump'] for r in R),2))
