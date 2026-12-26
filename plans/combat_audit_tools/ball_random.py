# The new ball rule thrown at everything: random beetle poses, moves and balls (3 kinds of ball), 40 steps each. Run from repo root.
# Looks for: errors, speed from nowhere (nobody drives, so energy may only go down), jumps, ball left inside the beetle, holding still.
import sys; A=sys.argv[1:]; sys.argv=['x','rule=new']; exec(open('plans/combat_audit_tools/ball_grid.py').read().split("if __name__=='__main__'")[0])
import time as T0
N=int(A[0]) if A else 20; BALLS=dict(small=(2.5,.1,.85),today=(4.,.3,.6),big=(7.,1.2,.3)); rng=np.random.default_rng(3)
def kin(a,b,w):
    m=ST[a.horn_type_id]['weight']; return .5*m*(a.vx**2+a.vy**2+a.vz**2)+.5*w*(b.vx**2+b.vy**2+b.vz**2)+.2*w*b.radius**2*sum(q*q for q in ns['_ball_spin'](b))+.5*(lambda s:s[2]*(a.angular_velocity)**2+s[3]*a.pitch_velocity**2+s[4]*a.roll_velocity**2)(ns['_body_spread'](a))*m
for nm,(RAD,w,e) in BALLS.items():
    P['BALL_WEIGHT'],P['BALL_HIT_BOUNCE']=w,e; P['BALL_HIT_LIFT']=1.; J=[];D=[];T=[];G=[];bad=[];hits=0
    for i in range(N*8):
        t=NAMES[i%8]; a=beetle(t,r=rng.uniform(-3,3)); st=ST[TID[t]]; a.horn_pitch=math.radians(rng.uniform(st['pitch_dn'],st['pitch_up'])); a.horn_yaw=math.radians(rng.uniform(st['yaw_min'],st['yaw_max'])); mv=i%16>=8
        an=rng.uniform(0,6.28); el=rng.uniform(0,1.4) if i%3 else 0.; d=8.; 
        while True:
            b=ball(a.x+d*math.cos(an)*math.cos(el),RAD+.5+d*math.sin(el),a.z+d*math.sin(an)*math.cos(el))
            if depth(a,b)[0]<-.5: break
            d+=.5
        s=rng.uniform(5,45); q=(a.x-b.x,2.+a.y-b.y,a.z-b.z); l=math.dist(q,(0,0,0)); b.vx,b.vy,b.vz=(s*k/l for k in q); b.on_ground=el==0.; b.vy=0. if el==0. else b.vy
        if mv: a.vx,a.vz=rng.uniform(-20,20,2); a.turn_input_rate=rng.uniform(-5,5)
        ns['beetles']=[a]; ns['beetle_ball']=b; ns['balls']=[b]
        for k in range(40):
            ns['physics_frame']+=1
            if mv: a.rotation+=a.turn_input_rate*DT
            a.rotation+=a.angular_velocity*DT; a.update_physics(DT); floor(a); ballstep(b); p=(b.x,b.y,b.z); e0=kin(a,b,w); t0=T0.perf_counter(); h=ns['ball_hit'](a,b,P); t0=T0.perf_counter()-t0; T+=[t0] if h else []
            if h:
                hits+=1; J.append(math.dist(p,(b.x,b.y,b.z))); D.append(depth(a,b)[0])
                if not mv: G.append(kin(a,b,w)-e0)
                if not np.isfinite([b.x,b.y,b.z,b.vx,b.vy,b.vz,a.x,a.vx,*ns['_ball_spin'](b)]).all(): bad.append(t)
            ballfloor(b)
    print(f"{nm:6} r {RAD} weight {w}: {hits} touches, errors {len(bad)} | shove usual {np.percentile(J,50):.2f} 99% {np.percentile(J,99):.2f} most {max(J):.2f} | left inside 99% {np.percentile(D,99):.2f} most {max(D):.2f} | energy won standing beetle most {max(G):.1f} | time {np.median(T)*1e3:.2f} ms, 99% {np.percentile(T,99)*1e3:.2f} ms",flush=True)
# holding still: ball in the open claws / on the back / between horn and floor, nobody moves
RAD=4.; P['BALL_WEIGHT'],P['BALL_HIT_BOUNCE']=.3,.6
for t in NAMES:
    o=[]
    for nm,b in (('front',side(t,1,0.,-.3)),('back',ball(-4.,RAD+(32. if t=='scorpion' else 14.),0.))):
        r=run(t,b,n=200,after=0)
        if r is None: o.append(f'{nm}: no touch'); continue
        E=r['E'][-60:]; o.append(f"{nm}: last second wobble {np.ptp(E[:,:3],axis=0).max():.2f} speed {np.hypot(E[:,3],E[:,5]).max():.2f}")
    print(t,' | '.join(o))
