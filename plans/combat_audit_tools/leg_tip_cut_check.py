# LEG TIPS CUT OFF in the picture (user 2026-12-27): the stamp skips a voxel whose cell holds floor, and two voxels can round into the same cell while turning. How often, per type?
# Same steps as place_animated_beetle (yaw / tilt in 0.05 rad steps, gait). Flat floor in grid row 33. Run from repo root.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/h.py').read())
R=lambda a:np.sign(a)*np.floor(np.abs(a)+.5)
def draw(P3,yaw,pitch,roll,y):
    x,h,z=P3.T; c,s=math.cos(yaw),math.sin(yaw); x,z=x*c-z*s,x*s+z*c; c,s=math.cos(pitch),math.sin(pitch); x,h=x*c-h*s,x*s+h*c; c,s=math.cos(roll),math.sin(roll); h,z=h*c-z*s,h*s+z*c
    return np.stack([R(x),int(y+33.)+R(h),R(z)],1)
low=[]
for t in('rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe'):
    g=ns['generate_beetle_geometry'](horn_type=t); body=np.array([q[:3] for q in g[0]],float); legs=[np.array([q[:3] for q in l],float) for l in g[1]]; tips=[np.array([q[:3] for q in l],float) if len(l) else np.zeros((0,3)) for l in g[2]]
    T=np.concatenate([q for q in tips if len(q)]); m0=min(T[:,1].min(),min(q[:,1].min() for q in legs if len(q))); out=[]
    for lab,tilts,y in(('level y 1.0',((0,0),),1.-m0),('level y 0.99',((0,0),),.99-m0),('tilt 3 deg',((.05,0),(-.05,0),(0,.05),(0,-.05)),None),('tilt 6 deg',((.1,0),(-.1,0),(0,.1),(0,-.1)),None)):
        fl=mg=n=0; most=0
        for yaw in np.arange(0,2*PI if 'PI' in globals() else 6.283,.05):
            for p,r in tilts:
                yy=y
                if yy is None:     # held up like the floor check does: unrounded lowest bit at 0.5
                    A=np.concatenate([T]+[q for q in legs if len(q)]); c,s=math.cos(yaw),math.sin(yaw); x,z=A[:,0]*c-A[:,2]*s,A[:,0]*s+A[:,2]*c; h=x*math.sin(p)+A[:,1]*math.cos(p); h=h*math.cos(r)-z*math.sin(r); yy=math.ceil(.5-h.min()-1e-6)
                D=draw(T,yaw,p,r,yy); f=D[:,1]<=33; k=len(D)-len({tuple(q) for q in D}); fl+=f.sum(); mg+=k; n+=len(D); most=max(most,int(f.sum()))
        out.append('%s: in floor %.0f%% (most %d of %d), merged %.0f%%'%(lab,100*fl/n,most,len(T),100*mg/n))
    print('%-10s tips lowest at %g, body y for standing %.1f | '%(t,m0,1-m0)+' | '.join(out))
