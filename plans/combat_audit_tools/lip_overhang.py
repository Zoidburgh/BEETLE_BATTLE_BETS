# Body past the lip when support is lost, measured ALONG the wall from the pivot (between the legs); weight height above the feet per type.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
exec(open('plans/combat_audit_tools/sim.py').read().split('from h import *')[1].split('SPD=[]')[0].replace("bc=ns['beetle_collision']",'bc=None'))
ns['beetle_ball']=type('B',(),{'active':False})(); TS,TF,C=ns['terrain_support'],ns['terrain_feet_tilt'],ns['_cog_floor_height']; W=ns.get('_weight_over_feet')
for t in TID:
    b=mk0=ns['Beetle'](0.,0.,0.,5); b.horn_type=t; b.y=0.; V=vox(b); print(t,'level pose: weight ahead of pivot %.1f, above feet %.1f'%(V[:,0].mean(),V[:,1].mean()-V[:,1].min()))
for on in(0.,1.):
  ns['EDGE_SLOPE_ALLOW']=on; print('slider',on)
  for a,sides in(('halfpipe',(('high',0,1),('low',0,-1))),('saddle',(('+x',1,0),('+z',0,1))),('koth',(('+x',1,0),)),('tilt',(('+z',0,1),('-z',0,-1))),('crater',(('+x',1,0),))):
      g=ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True
      for nm,ux,uz in sides:
          res=[]
          for face in(0,math.pi/2,math.pi):
              b=ns['Beetle'](0.,0.,math.atan2(uz,ux)+face,5); b.horn_type='rhino'; tgt=(0.,0.); edge=None; sl=0; far=0
              for q in range(160):
                  d=20+q*.25; b.x,b.z=ux*d,uz*d; on=g[int(b.x+64),int(b.z+64)]>-500
                  if on: edge=d
                  s=TS(b); tgt=(s[1],s[2]) if s else (TF(b) or tgt); b.slope_pitch=b.pitch=math.atan(tgt[0]); b.slope_roll=b.roll=-math.atan(tgt[1]); b.y=0.; cg=vox(b).mean(0); cx,cz=float(cg[0]),float(cg[2])
                  b.slope_gx,b.slope_gz=tgt; b.horn_type_id=0
                  if C(cx,cz)<-500 or (W and C(*W(b,cx,cz))<-500): break
                  far=d-edge; sl=tgt[0]*ux+tgt[1]*uz
              res.append((round(far,1),round(far*math.hypot(1,sl),1)))
          print(f'{a:9s}{nm:5s} past lip (across, along wall): facing out {res[0]} | sideways {res[1]} | backing out {res[2]}')
