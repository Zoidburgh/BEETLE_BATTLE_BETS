# CLIPPING IN MOCK FIGHTS as it is drawn: how close do voxel centers of two beetles get (1 = side by side, 0 = same place)?
# Run from repo root: python plans/combat_audit_tools/hit_clip_check.py new|old   (BP_SRC=other beetle_physics.py to compare)
import sys; NEW=(sys.argv[1:] or ['new'])[0]!='old'
src=open('plans/combat_audit_tools/hit_chase.py').read().split(chr(10)+'if __name__')[0]; sys.argv=['x','1','8']; exec(src)
oc_=con; R=[]
def con(a,v):
    r=oc_(a,v)
    if r[0] is not None:
        d=((vox(a)+frac(a))[:,None]-(vox(v)+frac(v))[None]); d=(d**2).sum(2); R.append((math.sqrt(d.min()),(d<.36).sum()))
    return r
q=[fight(a,b,100*i+10*j,int(NEW)) for i,a in enumerate(TID) for j,b in enumerate(TID)]; r=np.array(R)
print(f"touching steps {len(r)} | clearly inside (closer than 0.6): {100*(r[:,0]<.6).mean():.0f}% of them | voxel pairs inside when it happens avg {r[r[:,0]<.6,1].mean():.1f} most {r[:,1].max():.0f} | 5+ pairs {100*(r[:,1]>4).mean():.1f}%",flush=True)
