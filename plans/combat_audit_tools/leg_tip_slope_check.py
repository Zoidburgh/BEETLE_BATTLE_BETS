# FOOT TIPS LEFT OUT OF THE STAMP ON SLOPES: beetles walk / turn / stand in the simulator, every pose is stamped by the REAL place kernel into the real ground layer,
# old row (int of the height) against _row_on_slope. How many leg voxels are missing, how often does it blink? args: arena x z radius
import sys; A_=sys.argv[1:]; AR=A_[0] if A_ else 'slope_test'; CX,CZ,RAD=[float(q) for q in A_[1:4]] if len(A_)>3 else (-3.,-7.,6.)
src=open('plans/combat_audit_tools/leg_ground_check.py',encoding='utf-8').read().split("def off(b,t)")[0]; sys.argv=['x','slope_test']; exec(src)
_S.CURRENT_ARENA=AR; H=np.array(sn['terrain_height_grid'](AR),float); ns['floor_height_np']=H; ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](AR,extended=True),float); PO={}
for t in ALL:
    PO[t]=[]
    for r in range(8):
        rng=np.random.default_rng(r); b=mk(t,CX+rng.uniform(-RAD,RAD),CZ+rng.uniform(-RAD,RAD),rng.uniform(-3.1,3.1)); dr,tn=[(0,0),(1,0),(0,1),(1,1)][r%4]; w=0.
        for s in range(70):
            if not step(b,t,dr,tn): break
            w+=.15*(dr or tn)
            if s>20: PO[t].append((r,s,b.x,b.y+1.,b.z,b.rotation,b.pitch,b.roll,w,list(b._leg_bend),[list(b._leg_way[0]),list(b._leg_way[1])],b.floor_h))
_s=open('plans/combat_audit_tools/stamp_ab.py',encoding='utf-8').read(); sys.argv=['x','beetle_physics.py','beetle_physics.py']; _s=_s[:_s.index('A,B=load(OLD)')].replace("'clear_beetles')","'clear_beetles','_stamp_row','_leg_table','_leg_joints','_turns','Beetle')"); exec(_s)
B=load('beetle_physics.py'); B['TERRAIN_ON']=True; B['floor_height_np']=H; V0=np.zeros((128,)*3,np.int32); on=np.argwhere(H>-500); V0[on[:,0],33+np.rint(H[on[:,0],on[:,1]]).astype(int),on[:,1]]=D.CONCRETE; q5=lambda a:round(a/.05)*.05
for t in ALL:
    B['rebuild_beetle'](0,12,5,4,6,12,7,8,t); ids=[int(i) for i in D.PLAYER_VOXEL_IDS[0][:3]]; b=B['Beetle'](0.,0.,0.,D.BEETLE_BLUE); b.horn_type=t; b.horn_type_id=B['HORN_TYPE_IDS'][t]; b.is_falling=False; B['beetles']=[b]; o={0:[],1:[]}; up=[]; tm=[]
    for (r,s,x,y,z,ya,pi,ro,w,bend,way,fh) in PO[t]:
        b.x,b.y,b.z,b._leg_bend,b._leg_way,b.floor_h=x,y-1.,z,bend,way,fh; tb=B['_leg_table'](b); full=None
        for new in(0,1):
            t0=time.perf_counter(); row=B['_stamp_row'](0,y,q5(ya),q5(pi),q5(ro),x,z) if new else int(y+33.); tm.append(time.perf_counter()-t0) if new else None
            a=[x,row-33.,z,q5(ya),q5(pi),q5(ro),0.,0.,0.,b.horn_type_id,0.,*ids,w,0,0.,12,6,0,0,0.,0.,1e9,0.,0.,*([0.]*128 if tb is None else tb.ravel())]; n=[]
            for ground in(0,1):
                D.voxel_type.from_numpy(V0) if ground else D.voxel_type.fill(0); B['place_beetle_kernels'][0](np.array(a,dtype=np.float32)); v=D.voxel_type.to_numpy(); n.append(int(((v==ids[1])|(v==ids[2])).sum()))
            o[new].append(n[0]-n[1])
        up.append(row-int(y+33.))
    f=lambda v:(np.mean(np.array(v)>0)*100,np.mean(v),max(v),(np.abs(np.diff(v))>0).sum()/max(1,len(v)/60))
    print('%-10s leg voxels missing: before %.0f%% of frames (mean %.1f, most %d, blinks %.0f/s) | now %.0f%% (mean %.2f, most %d, blinks %.1f/s) | rows up: 0 %.0f%% 1 %.0f%% 2 %.0f%% | %.0f us'%(t,*f(o[0]),*f(o[1]),*[100*np.mean(np.array(up)==k) for k in range(3)],np.median(tm)*1e6),flush=True)
