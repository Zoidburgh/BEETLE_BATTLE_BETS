# Standing / walking along a bridge with the middle of the body d voxels from its side: how far does it lean, when does it fall? BP_SRC=<source> to compare. Run from repo root.
import sys; A=sys.argv[1:]; sys.argv=['x','rhino']; exec(open('plans/combat_audit_tools/edge_fall_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
W=float(os.environ.get('WIDE','16')); TY=A or ['rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe']
print('bridge',W,'wide | middle of the body this far from the side: lean in degrees after 1.5 s, - = fell')
for t in TY:
    for nm,yaw in(('along',PI/2),('across',0.)):
        o=[]
        for d in (8,7,6,5,4,3,2,1,.5,0,-.5,-1,-2):
            R,P_=run(t,'b%g'%W,W/-2+d,yaw,secs=1.5); o.append('%g:%s'%(d,'-' if P_[-1][0]<-1.5 else '%.0f'%P_[-1][1]))
        print('  %-10s %-6s'%(t,nm),' '.join(o))
