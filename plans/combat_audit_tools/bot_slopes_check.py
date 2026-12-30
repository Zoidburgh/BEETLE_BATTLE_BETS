# Bots on the hilly arenas, the game's own drive, slope pull, claws and hits: what goes wrong (falls untouched, stuck, no contact) and does standing higher / lower win a clash?
# OLD=<source> for the brain before (same beetle on both sides, NEW against OLD). Run from repo root: ... [seconds] [fights] [board,board] [type ...]
import sys; SL_ARGV=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/bot_duel_check.py').read().split("if __name__=='__main__'")[0]); SEC=float(SL_ARGV[0]) if SL_ARGV else 30.; NF=int(SL_ARGV[1]) if len(SL_ARGV)>1 else 2; BO=SL_ARGV[2].split(',') if len(SL_ARGV)>2 else ['crater','koth','tilt','dunes','ridge','saddle','funnel','halfpipe']; TYS=SL_ARGV[3:] or ['rhino','stag','hercules','scorpion','atlas','giraffe']
def watch(new):
    M=dict(untouched=[0,0],stuck=[0,0],touch=0,n=0,clash=[],last=-999,s=0,pend=None,px=[[],[]],air=[0,0])
    def hook(B,Q,touch,BR):
        M['s']+=1; M['n']+=1; M['touch']+=touch
        if touch: M['last']=M['s']
        for i,b in enumerate(B):
            M['px'][i].append((b.x,b.z)); w=M['px'][i][-60:]
            if len(w)==60 and math.hypot(w[-1][0]-w[0][0],w[-1][1]-w[0][1])<2 and M['s']-M['last']>60: M['stuck'][i]+=1
            if b.no_floor_below and not getattr(b,'_was_nf',False) and M['s']-M['last']>45: M['untouched'][i]+=1
            b._was_nf=b.no_floor_below
        if touch and M['pend'] is None: g=[float(Sm(b.x,b.z)) for b in B]; M['pend']=[M['s'],g[0]-g[1],0.,0.] if min(g)>-500 else None
        p=M['pend']
        if p:
            for i,b in enumerate(B): p[2+i]=max(p[2+i],b.air_gap)
            if M['s']-p[0]>60: M['clash'].append(p[1:]); M['pend']=None
    return M,hook
if __name__=='__main__':
    t0=T0_.time(); ALL=[]
    for a in BO:
        put(a); Z=np.zeros(9); W=np.zeros((2,4)); C_=[]; kk=[]
        for t in TYS:
            for f in range(NF):
                M,h=watch(f%2); R,new=duel(a,(t,t),f,h); o=1-new; Z+=(M['untouched'][new],M['untouched'][o],M['stuck'][new]/60,M['stuck'][o]/60,M['touch']/M['n'],R[new]['fell'],R[o]['fell'],0,1)
                for who,i in((0,o),(1,new)): W[who]+=(R[i]['fell'],R[i]['lift']/60,R[i]['tip']/60,R[i]['spin']/360)
                C_+=M['clash']; kk.append((pace(R[new]['keys'],3)[1],pace(R[new]['keys'],12)[1],pace(R[new]['keys'],48)[1]))
        m=SEC*Z[8]/60; ALL+=C_; c=np.array(C_) if C_ else np.zeros((0,3)); hi=[(p[1:] if p[0]>0 else p[:0:-1]) for p in c if abs(p[0])>2]; hi=np.array(hi) if hi else np.zeros((1,2))
        print('%-8s NEW: walked off untouched %.1f, stuck %4.1f s | OLD: %.1f, %4.1f s | touching %2.0f%% | NEW gives (falls, s lifted, s tipped, turns) %4.1f %4.1f %4.1f %4.1f takes %4.1f %4.1f %4.1f %4.1f (per min) | clashes > 2 apart in height %d: the higher one thrown %.1f up, the lower one %.1f | worst keys/s %s'%(a,Z[0]/m,Z[2]/m,Z[1]/m,Z[3]/m,100*Z[4]/Z[8],*(W[0]/m),*(W[1]/m),len(hi),hi[:,0].mean(),hi[:,1].mean(),np.max(kk,0)),flush=True)
    print('%.0f s'%(T0_.time()-t0))
