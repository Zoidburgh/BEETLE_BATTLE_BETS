# LIFT KICK BACK: rhino lifts rhino 24 ways (side / angle / offset / speed). Other = the flipped one, me = the lifter: does its body throw me up?
# Run from repo root: ... lift_kickback_check.py <lift tip values, e.g. 17,25>   (BP_SRC=<old source> for before / after)
import sys
tips=[float(x) for x in sys.argv[1].split(',')]; sys.argv=['x','out','rhino']
exec(open('plans/combat_audit_tools/eight_types_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
for tip in tips:
    P['NEW_LIFT_TIP']=tip; T=[];A=[];H=[];AT=[];W=[]
    for face in(H_ for H_ in(0.,math.pi/2,2.4,math.pi)):
        for off in(0.,5.):
            for sp in(.5,.75,1.):
                MF=120.*sp; r=charge('rhino','rhino',face,off,1,after=.3,secs=.9)
                if r.get('miss'): continue
                T.append(r['tilt']);A.append(r['ahigh']);H.append(r['high']);AT.append(r['atilt']);W.append(r['went'])
    n=len(T); a=lambda L:sum(L)/n
    print('lift tip %2.0f | %d lifts | other: tilt avg %2.0f, over 45 deg %d, high %.1f, moved %2.0f | me: high avg %.1f, over 2 voxels %d, tilt avg %2.0f max %2.0f'%(tip,n,a(T),sum(t>45 for t in T),a(H),a(W),a(A),sum(x>2 for x in A),a(AT),max(AT)))
