# S2 CHECK: beetle_hit against numbers worked out by hand. Made-up clean touches, one step, no grid.
# (tipping off here: it has its own check, hit_tip_check.py) Run from repo root: python plans/combat_audit_tools/hit_push_check.py
import sys; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
P['NEW_FOOTING']=0.; P['NEW_HIT_STRENGTH']=1.; ns['_move_apart']=ns['_way_out']=ns['_touch_direction']=lambda *a,**k:None; hit=ns['beetle_hit']; w1=lambda t:ST[TID[t]]['weight']; pk=[0,0,0,5,0,0,0,0,1]
def two(ta,rot=0.):
    a=mk(ta,0,0,rot,5); v=mk('rhino',0,0,0.,6); a.turn_input_rate=v.turn_input_rate=0.; return a,v
def place(a,v,lx,lz,nx,nz,rot,face=0.):    # touch at attacker-local (lx,lz), victim's middle straight behind it along the push
    R=lambda x,z:(x*math.cos(rot)-z*math.sin(rot),x*math.sin(rot)+z*math.cos(rot)); c=R(lx,lz); n=R(nx,nz); v.rotation=face; f=ns['_body_spread'](v)[0]
    v.x=c[0]-n[0]*4-f*math.cos(face); v.z=c[1]-n[1]*4-f*math.sin(face); return [c[0],a.y+2.,c[1],5,n[0],0.,n[1],0.]
print('ONE CLEAN HIT on a standing rhino through its middle: rule against hand calculation (HIT_GRIP 0, no bounce)')
P['NEW_HIT_TIP']=0.; P['HIT_GRIP']=0.; keep=P['RESTITUTION']; P['RESTITUTION']=0.; bad=0
for t in TID:
    X=np.vstack(GEO[t]); m=X.mean(0); k2=((X[:,0]-m[0])**2+(X[:,2]-m[2])**2).mean(); tip,butt=X[:,0].max(),X[:,0].min(); st=ST[TID[t]]; w=RS*st['turn']*1.3; fw=P['FORWARD_SPEED']*st['fwd']
    for nm,lx,(nx,nz),set_ in(('walk',tip,(-1,0),dict(vx=fw)),('full charge',tip,(-1,0),dict(vx=fw*(1+st['charge']))),('turn, tip',tip,(0,-1),dict(turn_input_rate=w)),('turn, butt',butt,(0,1),dict(turn_input_rate=w))):
        q=[]
        for rot in(0.,.7,2.,-2.6):
            a,v=two(t,rot); s=place(a,v,lx,0,nx,nz,rot)
            for k,x in set_.items(): setattr(a,k,x)
            if 'vx' in set_: a.vz=a.vx*math.sin(rot); a.vx*=math.cos(rot)
            p0=(a.vx*w1(t),a.vz*w1(t)); hit(a,v,P,pk,s); q.append(math.hypot(v.vx,v.vz)); mom=math.hypot(a.vx*w1(t)+v.vx-p0[0],a.vz*w1(t)+v.vz-p0[1])
            c=(s[0],s[1],s[2]); u,z=ns['_surface_speed'](a,*c),ns['_surface_speed'](v,*c); left=-((u[0]-z[0])*s[4]+(u[2]-z[2])*s[6]); v1=math.hypot(v.vx,v.vz); hit(a,v,P,pk,s); again=math.hypot(v.vx,v.vz)-v1
            bad+=mom>1e-6 or abs(left)>1e-6 or abs(again)>1e-6
        sp=set_.get('vx',abs(w*lx)); share=1/(1+(lx-m[0])*lx*(nz!=0)/k2)   # turned about the drawn center, so lever from the middle x lever from the center
        want=sp*share*w1(t)/(share*w1(t)+1); bad+=max(q)-min(q)>1e-6 or abs(q[0]-want)>.05; print(f"{t:9}{nm:12} rule {q[0]:5.1f} by hand {want:5.1f} | spread over 4 headings {max(q)-min(q):.6f} | attacker left with turn {a.angular_velocity:+.2f} rad/s against its own {a.turn_input_rate:+.2f}")
P['HIT_GRIP']=.5; P['RESTITUTION']=keep
rng=random.Random(1); mir=0.; drop=0
for _ in range(500):               # mirrored left / right, slots swapped, never more energy than before (nobody drives)
    vals=[rng.uniform(-1,1) for _ in range(12)]; R=[]
    for mz,swap in((1,0),(-1,0),(1,1)):
        a=mk('hercules',0,0,vals[0]*3*mz,5); v=mk('rhino',12*vals[1],12*vals[2]*mz,vals[3]*3*mz,6); a.turn_input_rate=v.turn_input_rate=0.
        for b,o in((a,4),(v,7)): b.vx,b.vz,b.angular_velocity=vals[o]*15,vals[o+1]*15*mz,vals[o+2]*4*mz
        s=[6*vals[1],2.,6*vals[2]*mz,5,vals[10],0.,vals[11]*mz,.2]
        def E(b):
            f,_u,k=ns['_body_spread'](b)[:3]; c,z=math.cos(b.rotation)*f,math.sin(b.rotation)*f; return w1(b.horn_type)*((b.vx-z*b.angular_velocity)**2+(b.vz+c*b.angular_velocity)**2+k*b.angular_velocity**2)
        e0=E(a)+E(v)
        if swap: s[4],s[6]=-s[4],-s[6]; hit(v,a,P,pk,s)
        else: hit(a,v,P,pk,s)
        drop=max(drop,(E(a)+E(v))/e0-1); R.append([v.vx,v.vz*mz,v.angular_velocity*mz,v.x,v.z*mz,a.vx,a.vz*mz])
    mir=max(mir,np.abs(np.array(R[0])-R[1]).max(),np.abs(np.array(R[0])-R[2]).max())
print(f"500 random hits: mirrored or slots swapped differs by at most {mir:.6f} | energy after / before at most {1+drop:.3f}"); print('FAILED checks:',bad+(mir>1e-6))
