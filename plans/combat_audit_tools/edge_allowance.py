# How far past the edge the weight (COG) may go before support is lost: across the map and along the ground.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
C=ns['_cog_floor_height']; ns['beetle_ball']=type('B',(),{'active':False})()
for a in ('halfpipe','koth','tilt','crater','saddle','funnel'):
    ns['floor_height_np']=g=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=e=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True
    for nm,dx,dz in(('+z',0,1),('-z',0,-1),('+x',1,0)):
        out=[]
        for on in(0.,1.):
            ns['EDGE_SLOPE_ALLOW']=on; k=0; inside=True
            x0=30.5 if a=='funnel' and dx else .5; edge=None; far=0
            for q in range(0,1400):
                x,z=x0+dx*q*.05,.5+dz*q*.05
                if a=='funnel' and not dx: x=.5; z=(30.5+q*.05)*dz
                i,j=int(x+64),int(z+64)
                if not(0<=i<128 and 0<=j<128): break
                if g[i,j]>-500: edge=q*.05
                elif edge is not None:
                    if C(x,z)>-500: far=q*.05-edge
                    else: break
            i,j=int((x0+dx*edge if not(a=='funnel' and not dx) else .5)+64),int(((30.5+edge)*dz if a=='funnel' and not dx else .5+dz*edge)+64); sl=abs(float(e[i,j]-e[i-dx,j-dz])); out.append((round(far,1),round(far*math.hypot(1,sl),1)))
        print(f'{a:9s}{nm} slope at edge {math.degrees(math.atan(sl)):4.0f} deg | overhang across/along body: old {out[0]} new {out[1]}')
