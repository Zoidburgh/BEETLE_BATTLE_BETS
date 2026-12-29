# CLAWING BACK: the weight d voxels past the edge, it tips, after a moment the player presses toward the board (facing it: forward, back to it: backward). Saved = standing on the board 3 s later.
# For every start: SAVED / fell, how long. CLAW=0 = without claws. NOKEY=1: never presses. `show <type> <face 0/1> <d>` = trace. Run from repo root.
import sys,os; A=sys.argv[1:]; sys.argv=['x','rhino']; exec(open('plans/combat_audit_tools/edge_fall_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
import json
for q in json.load(open('beetle_tuning.json')):
    for s in N['BEETLE_TYPE_STATS']:
        if s['name']==q['name']: s['weight']=q['weight']
PP=N['physics_params']; PP['CLAW_GRIP']=float(os.environ.get('CLAW','.88')); PP['EDGE_SYSTEM']=1.; WAIT=float(os.environ.get('WAIT','.1'))
_dr=DRIVE; STEP=[0]
def DRIVE(b,walk):
    STEP[0]+=1; w=walk if STEP[0]/60>WAIT and not os.environ.get('NOKEY') else 0.
    b._walks=(math.cos(b.rotation)*w,math.sin(b.rotation)*w) if w else None; b.turn_input_rate=0.; N['active_player_count']=1
    b.slip_timer=getattr(b,'slip_timer',0.); _dr(b,w)
def one(t,face,past,secs=3.):
    yaw,w=((PI,1.),(0.,-1.))[face]; STEP[0]=0; ah=N['_body_spread'](beetle(t,0.,0.,0.))[0]*math.cos(yaw)
    return run(t,'edge',-past+ah,yaw,w,secs=secs)
if __name__=='__main__':
    if A[:1]==['show']:
        R,P_=one(A[1],int(A[2]),float(A[3]))
        for i in range(0,len(R),3): r=R[i]; print('%.2f s weight out %5.1f | x %5.1f y %5.1f pitch %4.0f roll %4.0f v %5.1f %5.1f | in the board %.2f'%(i/60,r[5]-LIP,r[0]-LIP,r[1],math.degrees(r[3]),math.degrees(r[4]),r[10],r[11],r[9]))
        sys.exit()
    for face,nm in((0,'facing the board'),(1,'back to the board')):
        print('--',nm,'| weight past the edge at the start, grip',PP['CLAW_GRIP'],'pressing after',WAIT,'s')
        for t in('rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe'):
            o=[]
            for p in(.5,1.,2.,3.,4.,5.,6.):
                R,P_=one(t,face,p); fell=P_[-1][0]<-4.9; o.append('%.1f: %s'%(p,'fell %.1fs'%(len(R)/60) if fell else 'SAVED' if R[-1,5]<LIP and R[-1,1]>R[0,1]-1.5 else 'hangs y%+.0f out %.0f'%(R[-1,1],R[-1,5]-LIP)))
            print('   %-10s'%t,' | '.join(o))
