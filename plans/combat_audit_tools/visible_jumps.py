import sys,warnings,collections; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
hd=open(sys.argv[2]+'/hd6.py').read(); a0=hd.index('def contact('); a1=hd.index('for k in(KK,)'); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[a0:a1])
Ls=src.split('\n'); rng=np.random.default_rng(int(sys.argv[3])); M=[];SRC=collections.Counter(); N=collections.Counter(); V=[]; YV=[]; acc=[]
for m in('ram','lift','both'):
    for ta in TID:
        for i in range(4):
            ns['physics_frame']+=100; rows,a,v=fight(rng,ta,'rhino',m,55); pr=None; pv=None
            for r in rows:
                jump=collections.defaultdict(float); by=collections.defaultdict(lambda:[0.,0.,0.])
                for c,q,l,d in r['log']:
                    if c==6 and q in'xyz' and len(q)==1 and l>22000: jump[q]+=d; by[l//6]['xyz'.index(q)]+=d; by[l//6].append(l)
                if pr is not None:
                    st=math.dist(r['v'],pr); M.append((st,math.sqrt(sum(d*d for d in jump.values())),abs(r['v'][1]-pr[1])))
                    if pv is not None: acc.append(math.dist(np.subtract(r['v'],pr),pv))
                    pv=np.subtract(r['v'],pr)
                for q,w in by.items():
                    h=math.sqrt(w[0]**2+w[1]**2+w[2]**2)
                    if h>.25: SRC[w[3]]+=h; N[w[3]]+=1
                pr=r['v']
M=np.array(M); acc=np.array(acc); big=M[:,0]>.5
print('steps',len(M),'| victim moves >0.5 voxel in one step:',big.sum(),'of which mostly a direct position push:',(M[big][:,1]>.5*M[big][:,0]).sum(),'| max step',M[:,0].max().round(2),'| max vertical',M[:,2].max().round(2),'| sudden change of motion per step p99/max',np.percentile(acc,99).round(2),acc.max().round(2))
for l,t in SRC.most_common(6): print('  ',N[l],'x avg',round(t/N[l],2),'L',l,Ls[l-1].strip()[:90])
