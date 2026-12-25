"""Slope ground check: results + time. BP_SRC=<source.py> python slope_ab.py <out.npy>, then compare two outputs."""
import sys; OUT=sys.argv[1]; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
TS,TF,HC,SA=(ns[k] for k in('terrain_support','terrain_feet_tilt','horn_terrain_contact','terrain_sample')); R=[]; T={'heights':[],'feet':[],'horn':[]}; rng=np.random.default_rng(3)
def clock(k,f):
    t=time.perf_counter(); r=f(); T[k].append((time.perf_counter()-t)*1e6); return r
for a in sn['TERRAIN_PROTOTYPES']:
    g=ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True; cells=np.argwhere(g>-500)
    for i in range(400):
        c=cells[rng.integers(len(cells))]; b=ns['Beetle'](float(c[0]-64+rng.random()),float(c[1]-64+rng.random()),float(rng.uniform(-3.1,3.1)),5); b.horn_type=('rhino','stag','hercules')[i%3]; b.horn_type_id=i%3; b.y=5.
        q=[SA(float(x),float(z)) for x,z in rng.uniform(-66,66,(6,2))]; clock('heights',lambda:SA(b.x,b.z)); s=clock('feet',lambda:TS(b)); f=TF(b); q+=list(s or [-9]*4)+list(f or [-9]*2)
        if s:
            b.slope_gx,b.slope_gz=s[1],s[2]; b.slope_pitch=math.atan(s[1]); b.slope_roll=-math.atan(s[2]); h=rng.uniform(-.2,.2,2); b.pitch=b.slope_pitch+float(h[0]); b.roll=b.slope_roll+float(h[1]); b._slope_follow_prev=(b.slope_pitch,b.slope_roll); b._horn_chk=True; b.vx,b.vz=5.,3.
            clock('horn',lambda:HC(b,s[3]+1.4))
        q+=[b.slope_pitch,b.slope_roll,b.pitch,b.roll,b.x,b.y,b.z,b.vx,b.vz] if s else [0.]*9; R.append(q)
np.save(OUT,np.array(R,float)); print(len(R),'beetle poses |',' '.join('%s %.1f us'%(k,np.median(v)) for k,v in T.items()))
