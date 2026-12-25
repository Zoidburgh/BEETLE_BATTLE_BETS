"""LEGS + BODY part of the shape audit: physics feet / body spine vs drawn."""
import os; exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'shape_audit.py')).read().split("if __name__")[0].replace("os.path.abspath(__file__)","'plans/combat_audit_tools/x'"))
def setw(bl,bb,bw,ll):
    for k,v in dict(body_length=bl,back_body_height=bb,body_width=bw,leg_length=ll).items(): setattr(_W,'blue_%s_value'%k,v)
for t in NAMES:
    for (bl,bb,bw,ll) in((12,6,7,8),(9,4,5,6),(14,8,9,10)):
        setw(bl,bb,bw,ll); B,L,tips=geo(t,12,5,back_body_height=bb,body_length=bl,body_width=bw,leg_length=ll)
        b=beetle(t,12,5,0.,0.); st=ns['_leg_strut_capsules'](b)
        F=np.array([s[3:6] for s in st]); D=[]
        for q in tips:
            if len(q): 
                lo=q[q[:,1]<=q[:,1].min()+.5].mean(0); D.append(lo)
        D=np.array(D); near=[(np.hypot(*(F-d)[:,[0,2]].T).min()) for d in D]
        sp=ns['_body_spine_capsule'](b); body=B[(B[:,0]<3)]; body=body if t!='scorpion' else body[body[:,1]<bb+4+1]
        d,_=dseg(body,sp); P=np.linspace(0,1,15)[:,None]; pts=np.array(sp[:3])*(1-P)+np.array(sp[3:6])*P
        print(f"{t:10s} body {bl}/{bb}/{bw} leg {ll}: drawn feet {len(D)}, physics feet {len(F)} | each drawn foot to nearest physics foot {np.round(near,1)}")
        if bl==12: print('      drawn feet (x,y,z)',[tuple(np.round(q,1)) for q in D if q[2]>0],'physics',[tuple(np.round(q,1)) for q in F if q[2]>0]); print(f"      body box drawn x {body[:,0].min():.0f}..{body[:,0].max():.0f} y {body[:,1].min():.0f}..{body[:,1].max():.0f} z {abs(body[:,2]).max():.0f}, spine y {sp[1]:.1f}->{sp[4]:.1f} radius {sp[6]:.1f}; body voxels outside radius by p95 {np.percentile(d,95)-sp[6]:.1f} max {d.max()-sp[6]:.1f}")
