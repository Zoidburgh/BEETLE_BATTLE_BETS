# Bots against bots with the game's own hit physics: the brain in beetle_physics.py against the one in OLD=<source> (or itself), same beetle on both sides.
# Who gets lifted, tipped, turned, thrown off. No shots, no silk. Run from repo root: OLD=<file> python plans/combat_audit_tools/bot_duel_check.py [seconds] [fights] [board,board] [type ...]
import sys,os; ARG=sys.argv[1:]
exec(open('plans/combat_audit_tools/slope_fights_check.py').read().split("def one(types")[0])
A_=ARG; SEC=float(A_[0]) if A_ else 15.; NF=int(A_[1]) if len(A_)>1 else 2; BO=A_[2].split(',') if len(A_)>2 else ['flat','bridge']; TY=A_[3:] or ['rhino','stag','hercules','scorpion','atlas','giraffe']      # (after: the loaded tools have names like these)
import time as T0_
ns['HORN_PITCH_LIMITS']=[(math.radians(q['pitch_up']),math.radians(q['pitch_dn'])) for q in ST]; ns['HORN_YAW_LIMITS']=[(math.radians(q['yaw_max']),math.radians(q['yaw_min'])) for q in ST]
class G(dict):
    def __missing__(s,k): return ns[k]
def brain(path):
    g=G(__builtins__=__builtins__,random=random,time=T0_,math=math,np=np,copy=__import__('copy'),BOT_AI_MODE='seek',shrink_radius=None,board_break_active=False,hole_mode=False,hovering=[False]*4,spray_charges=[0]*4,spray_cooldown=[1]*4,venom_charges=[0]*4,venom_cooldown=[1]*4,ROTATION_SPEED=2.5,PHYSICS_TIMESTEP=DT)
    for q in ast.parse(open(path,encoding='utf-8').read()).body:
        nm=[q.name] if isinstance(q,ast.FunctionDef) else [t.id for t in q.targets if isinstance(t,ast.Name)] if isinstance(q,ast.Assign) else []
        if any(k.startswith(('_bot_','_get_bot','get_bot','_BOT_','BOT_','INPUT_')) or k=='_wrap_pi' for k in nm) and nm not in (['_bot_type_choices'],['BOT_TYPES']) and 'BOT_AI_MODE' not in nm:
            try: exec(compile(ast.Module([q],[]),path,'exec'),g)
            except Exception as e: print('skip',nm,e)
    return g
NEW=brain('beetle_physics.py'); OLD=brain(os.environ['OLD']) if os.environ.get('OLD') else brain('beetle_physics.py')
X_,Z_=np.meshgrid(xs,xs,indexing='ij'); OWN={'bridge':(np.abs(Z_)<9)&(np.abs(X_)<48),'ring':(RR<=38)&(RR>=20),'donut':(RR<=44)&(RR>=20),'figure8':(np.abs(np.hypot(X_-24,Z_)-24)<=8)|(np.abs(np.hypot(X_+24,Z_)-24)<=8),'x_stage':(RR<=46)&((np.abs(X_)<16)|(np.abs(Z_)<16)),'square_bridge':(np.abs(X_)<44)&(np.abs(Z_)<40)&~((np.abs(X_)<32)&(np.abs(Z_)<28)&(np.abs(X_)>7))}
def put(a):
    board('flat' if a in OWN else a)
    if a in OWN: ns['floor_height_np']=np.where(OWN[a],0.,-1000.)
def keys(b,q,i):
    st=ST[b.horn_type_id]; ok=not b.airborne_h; k=ns['_knock_tilt_frac'](b); fw=(q&1)-(q>>1&1); t=(q>>3&1)-(q>>2&1); b.air_no_traction=not ok
    b._h=(getattr(b,'_h',0.)+DT) if fw>0 and ok else 0.; b.forward_bonus=min(st['charge'],b._h/max(.1,2*st['ramp_time'])*st['charge']); E=P.get('HORN_LOCK_TURN_FACTOR',.35)
    b._turn_rate=RS*st['turn']*(1. if fw else 1.3)*max(1-st['turn_nerf'],1-st['turn_nerf']*b.forward_bonus/max(.01,st['charge']))*(1. if not b.in_horn_collision else E+(1-E)*(1-min(1.,getattr(b,'horn_engagement',0.)))); b.horn_engagement=getattr(b,'horn_engagement',0.)*.85
    w=t*b._turn_rate; b.rotation+=w*DT; b.turn_input_rate=w; b._walks=(fw*math.cos(b.rotation),fw*math.sin(b.rotation)) if fw else None
    f=1. if ok else max(0.,1-(b.air_gap-1)/1.5); f*=1-min(1,max(0,(k-.2)/.8)); f*=MF*(1+b.forward_bonus)*st['accel']/st['weight']*(1 if fw>0 else -.7*1.2 if fw<0 else 0); f*=getattr(b,'silk_speed_mult',1.); b.apply_force(f*math.cos(b.rotation),f*math.sin(b.rotation),DT)
    b.horn_pitch_velocity=b.horn_yaw_velocity=0.; cap=P['HORN_DAMPING_CAP']
    if b.horn_type_id in(5,6): return
    d=(q>>4&1)-(q>>5&1); v=min(ns['HORN_PITCH_LIMITS'][b.horn_type_id][0],max(ns['HORN_PITCH_LIMITS'][b.horn_type_id][1],b.horn_pitch+d*2.*st['tilt']*(1-min(b.horn_pitch_damping,cap))*DT)); b.horn_pitch_velocity=(v-b.horn_pitch)/DT; b.horn_pitch=v
    if b.horn_type_id==3: v=max(-25.,min(20.,b.tail_rotation_angle+(-50 if q&64 else 35)*(1-min(b.aim_damping,1.))*DT)); b.tail_vel=math.radians(v-b.tail_rotation_angle)/DT; b.tail_rotation_angle=v; return
    d=(q>>7&1)-(q>>6&1); v=min(ns['HORN_YAW_LIMITS'][b.horn_type_id][0],max(ns['HORN_YAW_LIMITS'][b.horn_type_id][1],b.horn_yaw+d*YS*st['yaw']*(1-min(b.horn_yaw_damping,cap))*DT)); b.horn_yaw_velocity=(v-b.horn_yaw)/DT; b.horn_yaw=v
def duel(a,types,seed,hook=None):
    """[(what happened TO bot 0), (to bot 1)]: falls, steps lifted > 3, steps tipped > 45 deg, degrees turned while touching, keys. Bot seed%2 has the NEW brain."""
    random.seed(seed); rng=random.Random(seed); new=seed%2; BR=[NEW if i==new else OLD for i in(0,1)]; NEW['_bot_ai_state'].clear(); OLD['_bot_ai_state'].clear()
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'):
        if k in ns: ns[k].clear()
    def start(i):
        r=dict(ring=29.,donut=32.,figure8=48.,square_bridge=38.).get(a,24.); b=mk(types[i],(-r,r)[i],rng.uniform(-3,3),(0.,PI)[i],5+i); b.y=float(Sm(b.x,b.z))+1.3; b.slope_gx=b.slope_gz=0.; b._walks=None; b.turn_input_rate=0.; b.is_falling=False; b.no_floor_below=False; BR[i]['_bot_ai_state'].pop(i,None); return b
    B=[start(0),start(1)]; ns['beetles']=B; ns['active_player_count']=2; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; ns['pair_collision_last']={}; R=[dict(fell=0,lift=0,tip=0,spin=0.,keys=[]) for _ in B]; touch=False; since=99
    for s in range(int(SEC*60)):
        ns['physics_frame']+=1; ns['pair_collision_last'][(0,1)]=int(touch); Q=[BR[i]['get_bot_inputs'](i) for i in(0,1)]
        for i,b in enumerate(B):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b._own_v0=(b.vx,b.vz)
            if b.air_gap<=.5: ns['_weight_on_slope'](b,DT)
            keys(b,Q[i],i); R[i]['keys'].append(Q[i])
        off=[]
        for i,b in enumerate(B):
            w=b.angular_velocity; b.rotation+=w*DT; b.update_physics(DT); b.in_horn_collision=False; R[i]['spin']+=abs(math.degrees(w*DT))
            if not ground(b): off.append(i)
        if hook: hook(B,Q,touch,BR)
        for i in off: R[i]['fell']+=1; B[i]=start(i)
        if off: touch=False; continue
        q=[(b.vx,b.vy,b.vz) for b in B]; ns['beetle_hit'](*B,P,None,None); hit=q!=[(b.vx,b.vy,b.vz) for b in B]; since=0 if hit else since+1; touch=since<=2
        for i,b in enumerate(B): R[i]['lift']+=b.air_gap>3; R[i]['tip']+=math.hypot(b.pitch,b.roll)>.785
    return R,new
def pace(k,m):
    c=np.nonzero(np.diff(np.array(k)&m))[0]; return len(c)*60/len(k),np.histogram(c,bins=np.arange(0,len(k)+1,60))[0].max()
if __name__=='__main__':
    t0=T0_.time(); print('what the NEW brain does to the other | what it takes. per minute: falls, s lifted > 3, s tipped > 45 deg, turns (360) by hits'); S={}
    for a in BO:
        put(a)
        for t in TY:
            W=np.zeros((2,4)); K=[[],[]]
            for f in range(NF):
                R,new=duel(a,(t,t),f)
                for who in(0,1): r=R[1-new if who==0 else new]; W[who]+=(r['fell'],r['lift']/60,r['tip']/60,r['spin']/360)
                k=R[new]['keys']; K[0].append(pace(k,48)); K[1].append(pace(k,192)); K+=[pace(k,3),pace(k,12)]
            W*=60/SEC/NF; S.setdefault(a,[]).append(W); g=lambda z:'%4.1f %4.1f %4.1f %4.1f'%tuple(z)
            print('%-7s %-9s gives %s | takes %s | keys/s (worst): up-down %.1f (%d) sideways %.1f (%d)'%(a,t,g(W[0]),g(W[1]),np.mean([q[0] for q in K[0]]),max(q[1] for q in K[0]),np.mean([q[0] for q in K[1]]),max(q[1] for q in K[1])),flush=True)
        W=np.mean(S[a],0); print('%-7s ALL       gives %4.1f %4.1f %4.1f %4.1f | takes %4.1f %4.1f %4.1f %4.1f   (%.0f s)'%(a,*W[0],*W[1],T0_.time()-t0),flush=True)
