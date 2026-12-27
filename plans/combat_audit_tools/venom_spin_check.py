# Venom hits on a standing beetle: how fast it turns, step by step (new hit rule). BP_SRC=<source> to compare. Run from repo root.
exec(open('plans/combat_audit_tools/spray_feel_check.py',encoding='utf-8').read().rsplit("if __name__",1)[0])
def rep(lab,t,off,n,ch=None):
    if ch: ns.update(ch)
    NDROP[0]=n; r=go(t,0,'direct',0.,rot=PI/2,off=off); w=np.array(TR)[:,4]; d=np.degrees(w*DT)
    print('%-16s %-8s %2d drops at %2d | turned %4.0f deg, most %4.1f deg/step, biggest jump in one step %4.1f, moving for %.2f s | tilt %2.0f moved %.1f\n     deg per step: %s'%(lab,t,n,off,TURN[0],abs(d).max(),abs(np.diff(d)).max(),(abs(d)>.3).sum()*DT,r[0],r[1],d[5:34].round(1).tolist()),flush=True)
if __name__=='__main__':
    for t in('rhino','hercules'):
        for off,n in((8.,1),(8.,5),(8.,20),(3.,20)): rep('now',t,off,n)
