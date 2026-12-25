# Low-ground clamp in beetle_collision: does it lift a beetle that is simply standing? Real shapes, real feet support.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0]); TS,Sm=ns['terrain_support'],ns['terrain_sample']; rng=np.random.default_rng(1)
G={}
for t in('rhino','stag','hercules','scorpion','spider'):
    g=ns['generate_beetle_geometry'](horn_type=t); b=np.array([q[:3] for q in g[0]],float); G[t]=np.vstack([b[b[:,0]<3],np.array([q[:3] for k in(1,2) for l in g[k] for q in l],float)])
def world(X,yaw,p,r):
    c,s=math.cos(yaw),math.sin(yaw); x,z,y=X[:,0]*c-X[:,2]*s,X[:,0]*s+X[:,2]*c,X[:,1]; c,s=math.cos(p),math.sin(p); x,y=x*c-y*s,x*s+y*c; c,s=math.cos(r),math.sin(r); return x,y*c-z*s,y*s+z*c
for a in('crater','dunes','saddle','funnel','koth'):
    g=ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True; c=np.argwhere(g>-500); n=o=w=0; lo=[];ln=[]
    for i in range(400):
        q=c[rng.integers(len(c))]; t=list(G)[i%5]; b=ns['Beetle'](float(q[0]-63.5),float(q[1]-63.5),rng.uniform(-3,3),5); b.horn_type=t; r=TS(b)
        if r is None: continue
        x,y,z=world(G[t],b.rotation,math.atan(r[1]),-math.atan(r[2])); h=[(Sm(b.x+X,b.z+Z),Y) for X,Y,Z in zip(x,y,z)]
        rest=max((H+.5-Y for H,Y in h if H>-500),default=None)      # height where its worst voxel just touches the ground
        if rest is None: continue
        n+=1; lo.append(max(0,.5-rest)); ln.append(max(0,.5+min(0,r[0])-rest))
    lo,ln=np.array(lo),np.array(ln); print(f'{a:7s} standing spots {n} | lifted by a touch: old {100*(lo>.02).mean():.0f}% (up to {lo.max():.1f}) new {100*(ln>.02).mean():.0f}% (up to {ln.max():.1f})')
