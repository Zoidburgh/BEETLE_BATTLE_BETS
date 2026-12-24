# Center past the edge: height held by the old flat lip floor vs by the real ground, tilt as the game keeps it.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
exec(open('plans/combat_audit_tools/sim.py').read().split('from h import *')[1].split('SPD=[]')[0].replace("bc=ns['beetle_collision']",'bc=None'))
ns['beetle_ball']=type('B',(),{'active':False})(); TS,TF,Sm,C=ns['terrain_support'],ns['terrain_feet_tilt'],ns['terrain_sample'],ns['_cog_floor_height']
for a in sn['TERRAIN_PROTOTYPES']:
    g=ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True
    for nm,ux,uz,r0 in(('+z',0,1,20),('-z',0,-1,20),('+x',1,0,20))+((('hole',-1,0,30),) if a=='funnel' else ()):
        for face in('along','out'):
            b=ns['Beetle'](0.,0.,math.atan2(uz,ux)+(math.pi/2 if face=='along' else 0),5); b.horn_type='rhino'; tgt=(0.,0.); fl=[];lift=0
            for q in range(120):
                d=r0+q*.25; b.x,b.z=(ux*d,uz*d) if nm!='hole' else (30-q*.25,0.); i,j=int(b.x+64),int(b.z+64)
                s=TS(b); tgt=(s[1],s[2]) if s else (TF(b) or tgt); b.pitch=math.atan(tgt[0]); b.roll=-math.atan(tgt[1]); b.y=0.; V=vox(b); cg=V.mean(0); f=C(float(cg[0]),float(cg[2]))
                if s or f<-500 : continue
                y=V[:,1]; real=[Sm(x,z)+.5-yy for x,yy,z in V if 0<=int(x+64)<128 and 0<=int(z+64)<128 and g[int(x+64),int(z+64)]>-500]
                if real: fl.append(max(f+.5-y.min(),max(real))-max(real))
            print(f'{a:9s}{nm:5s}{face:6s} steps past edge {len(fl):3d} | invisible floor lifted it by: mean {np.mean(fl) if fl else 0:4.1f} max {max(fl) if fl else 0:4.1f}')
