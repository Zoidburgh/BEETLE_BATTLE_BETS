# Spinning about the weight + turning in the air. Is the weight where the drawing has it, does it keep a clean path, where does the beetle come down? Run from repo root.
import sys; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
load('slope_test'); slope(0.); W=ns['_weight_from_middle']; rng=np.random.default_rng(1)
for t in TY:
    b=mk(t,0.,0.,0.); worst=0
    for _ in range(20):
        y,p,r=rng.uniform(-3,3,3); f,u=ns['_body_spread'](b)[:2]; b.rotation,b.pitch,b.roll=y,p,r
        c,s=math.cos(y),math.sin(y); v=np.vstack([q[1] for q in ns['_drawn_parts'](b)]); x,z,h=v[:,0]*c-v[:,2]*s,v[:,0]*s+v[:,2]*c,v[:,1]
        x,h=x*math.cos(p)-h*math.sin(p),x*math.sin(p)+h*math.cos(p); h,z=h*math.cos(r)-z*math.sin(r),h*math.sin(r)+z*math.cos(r)
        worst=max(worst,np.abs(np.array(W(b,y,p,r))-(x.mean(),h.mean(),z.mean())).max())
    o=[]
    for w in(0.,1.):
        P['SPIN_WEIGHT']=w; b=mk(t,0.,0.,.4); [step(b,t,0,0) for _ in range(20)]; fly(b,10.,16.,1.); b.pitch_velocity=7.; b.roll_velocity=2.; b.angular_velocity=2.; way=[]; ys=[]; k=0
        for s in range(200):
            b.save_previous_state(); b.rotation+=b.angular_velocity*DT; ns['physics_frame']+=1; b.update_physics(DT); ns['_spin_about_weight'](b)
            d=W(b,b.rotation,b.pitch,b.roll); way.append((b.x+d[0],b.y+d[1],b.z+d[2])); ys.append(b.y)
            v=ns['_placed_voxels'](b,True)
            if v[:,1].min()<.5 and s>4: k=s; break
        a=np.array(way); j=np.diff(a,n=2,axis=0)/DT/DT; o.append('air %.2f s, weight pulled off its path %3.0f/s2, lands at %5.1f %5.1f'%(k*DT,np.abs(j[:,[0,2]]).max(),b.x,b.z))
    print('%-9s weight right to %.3f | about middle: %s | about weight: %s'%(t,worst,*o))
at=ns['_air_turn']; b=mk('rhino',0.,0.,0.); P['AIR_TURN']=0.
r=[]
for s in range(40):
    b.feet_off=10<=s<30; b.feet_lift=min(3.,.3*(s-9)) if b.feet_off else 0.; r.append(at(b,2.5 if s<20 else -2.5))
print('turn: right key, thrown up at step 10, left key from 20, down at 30:',' '.join('%.1f'%q for q in r[8:32]))
