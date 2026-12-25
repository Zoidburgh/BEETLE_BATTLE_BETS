"""How far each drawn horn's underside hangs below its physics lines (HORN_UNDERSIDE_HANG tables)."""
import os; exec(open('plans/combat_audit_tools/shape_audit.py').read().split("if __name__")[0].replace("os.path.abspath(__file__)","'plans/combat_audit_tools/x'"))
def hang(t,sh,pr,hp):
    B,_,_=geo(t,sh,pr); X,m=pose(t,B,hp,0.); H=X[m]; S=ns['horn_collision_segments'](beetle(t,sh,pr,hp,0.))
    if t=='atlas': S=S[:1]
    if t=='scorpion': S=S[:2]
    if t=='giraffe': S=S[1:]
    P=np.concatenate([np.array(s[:3])+np.linspace(.2,1,9)[:,None]*(np.array(s[3:6])-np.array(s[:3])) for s in S])
    # ground rising ahead at slope g touches the lowest (y - g*x): how much lower the drawn horn gets than its line
    V=H[H[:,0]>5]; return [ (P[:,1]-g*P[:,0]).min()-(V[:,1]-g*V[:,0]).min() for g in(0.,.3,.6,1.)]
for t in('rhino','stag','hercules','scorpion','atlas','giraffe'):
    st=ns['BEETLE_TYPE_STATS'][NAMES.index(t)]; o=[]
    for pr in(3,4,5,6):
        v=np.array([hang(t,sh,pr,math.radians(p)) for sh in(8,12,15) for p in np.linspace(st['pitch_dn'],min(st['pitch_up'],30),12)]); o.append(np.median(v.max(1)))
        if pr==5: by=np.median(v,0)
    print(f'{t:9s} needed at prong 3/4/5/6: ',np.round(o,1),' by slope 0/17/31/45 deg (prong 5)',np.round(by,1),' code uses',[round(ns['HORN_UNDERSIDE_HANG'].get(NAMES.index(t),2.5)+ns['HORN_UNDERSIDE_HANG_PER_PRONG'].get(NAMES.index(t),0)*(q-3),1) for q in(3,4,5,6)])
