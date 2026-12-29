# On top of and on the sides of the steep block of slope_test: placed at each distance from its crest, facing along / toward / away from the drop, no keys: does it stay, slip or tip over, how far is its weight past the crest then?
import sys,os; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
load('slope_test'); H=ns['floor_height_np']
for x in(16,24,30,36): print('ground at x',x,'across z:',' '.join('%d:%s'%(k,'--' if H[x+64,k+64]<-500 else '%.0f'%H[x+64,k+64]) for k in range(0,62,3)))
if __name__=='__main__':
    P['CLAW_GRIP']=float(os.environ.get('CLAW','0'))
    for t in('rhino','hercules'):
        for nm,yaw in(('toward -z',-HP),('along +x',0.),('along -x',math.pi),('toward +z',HP)):
            o=[]
            for z in range(12,40,2):
                x=20.
                if H[int(x+64),int(z+64)]<-500: break
                b=mk(t,x,float(z),yaw); y0=b.y; r='stay'; l=0
                for s in range(100):
                    if not step(b,t,0,0): r='OFF'; break
                o.append('%d:%s'%(z,r if r=='OFF' else '%+.0f/%.0f'%(b.z-z,math.degrees(math.hypot(b.pitch,b.roll)))))
            print('%-9s %-9s start z: moved/tilt '%(t,nm),' '.join(o))
