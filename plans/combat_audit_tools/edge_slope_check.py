# new edge rule on the sloped arenas: walk outward to the rim, does the look give sane answers, when does the board let go
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
ns['beetle_ball']=type('B',(),{'active':False})(); ns['physics_params'].setdefault('EDGE_SYSTEM',1.)
W=[(math.cos(q*math.pi/24),math.sin(q*math.pi/24)) for q in range(48)]; ns['_EDGE_WAYS']=np.array(W); ns['_FOOT_CELLS']=np.array([.5,1.5,2.5]); ns['_STEP_IN']=np.linspace(1.,0.,9); f=0
for k,v in dict(hovering=[False]*4,spawn_immunity=[0.]*4,shrink_radius=None,hole_mode=False,board_break_active=False).items(): ns[k]=v
for a in ('slope_test','halfpipe','koth','tilt','crater','saddle','dunes'):
    try: g=sn['terrain_height_grid'](a); e=sn['terrain_height_grid'](a,extended=True)
    except Exception as x: print(a,'-',x); continue
    ns['simulation'].CURRENT_ARENA=a; ns['floor_height_np']=g; ns['floor_height_ext_np']=e; ns['TERRAIN_ON']=True; far=[]; deep=[]; bad=0; hold=0; n=0
    for t in ('rhino','scorpion','spider'):
        for h in np.linspace(0,6.283,16,endpoint=False):
            b=ns['Beetle'](0.,0.,float(h),5); b.horn_type=t; b.index=0; ns['beetles']=[b]; edge=None; cx=cz=0.
            for q in np.arange(5.,62.,.5):
                x,z=q*math.cos(h),q*math.sin(h); i,j=int(x+64),int(z+64)
                if not(0<=i<128 and 0<=j<128): break
                b.x,b.z=x,z; f+=1; ns['physics_frame']=f
                if g[i,j]>-500: edge=q
                b._lean_now=None; b._stood=None
                s=ns['terrain_support'](b)
                if s is not None: b.y=float(s[0])+1.; b.pitch=math.atan(s[1]); b.roll=-math.atan(s[2]); y0=b.y
                elif edge is None: break
                v=ns['_placed_voxels'](b,True); on=v[ns['_floor_there'](v[:,0],v[:,2],False)]
                if len(on): b.y+=.5-float((on[:,1]-ns['_ground_heights'](on[:,0],on[:,2])).min())
                b._edge_seen=None; o=ns['_edge_look'](b); fl=ns['_edge_floor'](b); n+=1
                if g[i,j]>-500 and q<(edge or 0)-1 and fl<-500: pass
                if s is not None and fl<-500 and ns['floor_height_np'][max(0,i-9):i+10,max(0,j-9):j+10].min()>-500: bad+=1    # let go far from any edge
                if edge and q>edge and fl<-500: far.append(q-edge); break
    print('%-10s looks %4d | let go in the middle of the board %d | lets go %.1f voxels past the edge (%.1f to %.1f, %d ways)'%(a,n,bad,np.mean(far) if far else -1,min(far or [0]),max(far or [0]),len(far)))
