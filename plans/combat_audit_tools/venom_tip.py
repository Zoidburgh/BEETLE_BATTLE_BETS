"""Direct venom burst: which way does the victim tip, for every facing and shot direction? python venom_tip.py"""
import re; _src=open('plans/combat_audit_tools/splash.py',encoding='utf-8').read().split("for kind,nm in")[0]
_src=_src.replace("tp=(-b.pitch*dx+b.roll*dz)","tp=math.degrees(math.atan2(-b.pitch*dz-b.roll*dx,-b.pitch*dx+b.roll*dz))").replace("up,tp>0","up,tp")
exec(_src)
for v,nm in ((0.,'old'),(1.,'new'),(2.,'new x2')):
    P['VENOM_TIP']=v
    for t in ('rhino','stag','hercules'):
        q=[go(t,0,'direct',rot=r,ang=a) for r in np.arange(0,6.28,.785) for a in np.arange(0,6.28,.785)]
        off=np.abs([x[3] for x in q]); print('%-7s %-9s tips off course by: middle %3.0f, worst %3.0f deg | biggest tilt: middle %.0f, max %.0f | moved %.1f | off the ground %.1f'%(nm,t,np.median(off),off.max(),np.median([x[0] for x in q]),max(x[0] for x in q),np.median([x[1] for x in q]),max(x[2] for x in q)))
