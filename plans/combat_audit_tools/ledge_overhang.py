# Walk a beetle over the top of a ramp toward the steep side: tilt + how much of it hangs past the ledge. BP_SRC picks the code.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
TS=ns['terrain_support']; samp=lambda x,z:ns['terrain_sample'](x,z)
def path(a,x0,z0,ang,t='rhino',n=46):
    ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True
    print(a,t,'heading',round(math.degrees(ang)))
    for k in range(0,n,2):
        x,z=x0+k*math.cos(ang),z0+k*math.sin(ang); b=ns['Beetle'](x,z,ang,5); b.horn_type=t; b.y=samp(x,z)+1; s=TS(b); h=samp(x,z)
        if s is None: print('  step',k,'ground',round(h,1),'NO SUPPORT'); continue
        c,gx,gz,cy=s; nose=math.degrees(math.atan(gx*math.cos(ang)+gz*math.sin(ang)))
        print('  step',k,'pos',round(x,1),round(z,1),'ground under center',round(h,1),'held at',round(c,1),'gap',round(c-h,1),'nose tilt',round(nose,1),'feet on board',b._ts_real,'held up by',b._ts_lift_src)
if __name__=='__main__':
    d=math.pi/4; path('koth',-26*math.cos(d),-26*math.sin(d),d); path('ridge',-22.,-35.,0.); path('tilt',0.,20.,math.pi/2,n=30)
