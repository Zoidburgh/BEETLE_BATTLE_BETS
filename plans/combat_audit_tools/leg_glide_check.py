# BENT LEGS AS DRAWN (real place kernel + real extract): legs bend slowly 0 -> 4 in random tilted poses; how far does a foot move on screen per step, and does
# the body stay where it is? "popping" = without the leftover (whole voxels only). Run from repo root: python plans/combat_audit_tools/leg_glide_check.py
import sys; _s=open('plans/combat_audit_tools/stamp_ab.py',encoding='utf-8').read(); sys.argv=['x','beetle_physics.py','beetle_physics.py']
_s=_s[:_s.index('A,B=load(OLD)')].replace("'clear_beetles')","'clear_beetles','_leg_rest','_leg_table','_leg_joints','_turns','Beetle')"); exec(_s)
B=load('beetle_physics.py'); B['TERRAIN_ON']=True; R=np.random.default_rng(3); T=B['HORN_TYPE_IDS']; worst=0
for name,hid in T.items():
    B['rebuild_beetle'](0,12,5,4,6,12,7,8,name); ids=[int(i) for i in D.PLAYER_VOXEL_IDS[0][:3]]; b=B['Beetle'](0.,0.,0.,D.BEETLE_BLUE); b.horn_type=name; b.horn_type_id=hid; b.is_falling=False
    try: feet,most,share,*_g=B['_leg_joints'](b)
    except Exception as e: print(name,'skipped',repr(e)[:80]); continue
    out={True:[],False:[]}; body=0.; lost=[]; off=[]; tm=[]; tr=[]; J={True:0,False:0}
    for pose in range(6):
        yaw,pit,rol=[round(q/.05)*.05 for q in(R.uniform(-3,3),R.uniform(-.5,.5),R.uniform(-.5,.5))]; m=B['_turns'](('y',yaw),('z',pit),('x',rol))
        base=[0.,12.,0.,yaw,pit,rol,0.,0.,0.,hid,0.,*ids,4.7,0,0.,12,6,0,0,0.,0.,1e9,0.,0.]; renderer.owner_rot_pivot_np[0]=(0.,12.+B['RENDER_Y_OFFSET'],0.); renderer.owner_rot_residual_np[0]=0; renderer.owner_frac_np[0]=0; renderer.flush_owner_transforms()
        for glide in(True,False):
            last=None; b._leg_way=([0.]*8,[0.]*8); b._leg_bend=[0]*8
            for g in np.arange(0,4.01,.1):
                for n in range(8):
                    q=min(g,most[n]); b._leg_way[1][n]=q
                    if abs(q-b._leg_bend[n])>.65: b._leg_bend[n]=int(round(q))
                b._leg_deep=np.array(b._leg_way[1])[:,None]*share; b._leg_whole=np.floor(np.array(b._leg_bend,float)[:,None]*share+.5); w=B['_leg_table'](b); D.voxel_type.fill(0); B['place_beetle_kernels'][0](np.array([*base,*([0.]*128 if w is None else w.ravel())],dtype=np.float32))
                t0=time.perf_counter(); r=B['_leg_rest'](b) if glide else None; tr.append(time.perf_counter()-t0); renderer.set_leg_rest(0,None if r is None else m.astype(np.float32),r); tm.append(time.perf_counter()-t0)
                renderer.num_voxels[None]=0; renderer.extract_voxels(D.voxel_type,128,0,1); N_=int(renderer.num_voxels[None]); P_=renderer.voxel_positions.to_numpy()[:N_]; C_=np.round(renderer.voxel_colors.to_numpy()[:N_],4)
                loc=(P_-renderer.owner_rot_pivot_np[0])@m; f=[]
                for n,F in enumerate(feet):
                    if F is None: f.append(0.); continue
                    k=(abs(loc[:,0]-F[0])<2.1)&(np.sign(loc[:,2])==np.sign(F[2]))&(abs(loc[:,2])>abs(F[2])-.6); f.append(loc[k,1].min() if k.any() else 99.)
                f=np.array(f); first=f if last is None else first
                if glide: off+=[f[n]-first[n]+min(g,most[n]) for n,F in enumerate(feet) if F is not None]
                if last is not None: out[glide].append(abs(f-last).max()); J[glide]+=int((abs(f-last)>.4).sum())
                last=f
    print('%-10s a foot moves per step of .1: popping up to %.2f, now up to %.2f (typical %.2f) | off its true place: typical %.2f most %.2f | jumps over .4: %d -> %d | %.0f us (working it out %.0f)'%(name,max(out[False]),max(out[True]),np.median(out[True]),np.median(np.abs(off)),np.abs(off).max(),J[False],J[True],np.median(tm)*1e6,np.median(tr)*1e6),flush=True)
