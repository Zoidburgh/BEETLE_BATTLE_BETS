# Does it matter which way a beetle faces on a slope? Standing 1.5 s, and walking across, at each facing: how far it slips down, how far it leans away from the ground, feet down. CLAW=0/.8. Run from repo root.
import sys,os; TT=sys.argv[1:] or ['rhino','hercules']; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
load('slope_test')
if 'CLAW' in os.environ: P['CLAW_GRIP']=float(os.environ['CLAW'])
def lean(b): return math.degrees(math.hypot(b.slope_pitch-math.atan(M),b.slope_roll))
for t in TT:
    print(t,'| slipped down in 1.5 s (speed at the end), lean off the slope, in the air | facing 0 = uphill, 90 = across, 180 = downhill')
    for M in(.18,.36,.7,1.2,1.73,2.4):
        slope(M); o=[]
        for a in(0,45,90,135,180):
            b=mk(t,20.,0.,math.radians(a)); [step(b,t,0,0) for _ in range(5)]; b.vx=b.vz=0.; x0=b.x; l=0; air=0
            for s in range(90):
                if not step(b,t,0,0): break
                l=max(l,lean(b)); air=max(air,b.air_gap)
            o.append('%3d: %4.1f (%4.1f) %2.0f %.1f'%(a,x0-b.x,-b.vx,l,air))
        b=mk(t,20.,0.,HP); [step(b,t,0,0) for _ in range(5)]; b.vx=b.vz=0.; x0,z0=b.x,b.z
        for s in range(90):
            if not step(b,t,1,0): break
        print('  %2.0f deg | %s || walks across: %4.1f along, %4.1f down'%(math.degrees(math.atan(M)),' | '.join(o),b.z-z0,x0-b.x))
