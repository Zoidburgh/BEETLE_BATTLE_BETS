# What does a spider bot do with its silk? Real hit physics (bot_duel_check.py) + the silk worked out here like the game's kernels (flight, spacing, sticking, 12 s, speed effects).
# Where the strands end up, how slow the others get, how much of the time it walks on silk. OLD=<source> for the brain before. Run from repo root: ... [seconds] [fights] [board,board] [foe ...]
import sys; SILK_ARGV=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/bot_duel_check.py').read().split("if __name__=='__main__'")[0]); SEC=float(SILK_ARGV[0]) if SILK_ARGV else 40.; NF=int(SILK_ARGV[1]) if len(SILK_ARGV)>1 else 4; BO=SILK_ARGV[2].split(',') if len(SILK_ARGV)>2 else ['flat','bridge','crater']; FOE=SILK_ARGV[3:] or ['rhino','bombardier']
for q in ast.parse(open('beetle_physics.py',encoding='utf-8').read()).body:
    if isinstance(q,ast.FunctionDef) and q.name=='get_spinneret_position' or isinstance(q,ast.Assign) and any(isinstance(t,ast.Name) and (t.id.startswith('SILK_') or t.id=='RENDER_Y_OFFSET') for t in q.targets): exec(compile(ast.Module([q],[]),'bp','exec'),ns)
I={k:getattr(v,'__class__') and v for k,v in ns.items() if k.startswith('SILK_')}; RY=ns['RENDER_Y_OFFSET']
class W: pass
w=W()
def reset(): w.p=np.zeros((0,3)); w.v=np.zeros((0,3)); w.life=np.zeros(0); w.on=np.zeros(0,int); w.own=np.zeros(0,int); w.age=0; ns['silk_charge']=[100.]*4; ns['silk_slowdown']=[1.]*4; ns['silk_might_exist']=False; w.ph=0.; w.shot=[0,0]; w.end=dict(player=0,floor=0,double=0,gone=0); w.slow=0.; w.boost=0.; w.n=0; w.tank=0.; w.hits=[]; w.aimk=[]
def fmap(out):
    out[:]=0; m=(w.on==1)&(w.life>2.)
    np.add.at(out,(np.clip(((w.p[m,0]+64)/4).astype(int),0,31),np.clip(((w.p[m,2]+64)/4).astype(int),0,31)),1.)
ns['floor_silk_map_kernel']=fmap
def floor(x,z): i=np.clip(np.floor(x+64).astype(int),0,127); k=np.clip(np.floor(z+64).astype(int),0,127); return ns['floor_height_np'][i,k]
def silk(B,Q,touch,BR,me=None):
    for i,b in enumerate(B):
        if b.horn_type_id!=6: continue
        q=Q[i]; sa=ns['spider_aim']; d=(q>>7&1)-(q>>6&1); was=sa[i]; sa[i]=max(-1.,min(0.,sa[i]+d*ns['SPIDER_AIM_SPEED']*DT*(1-min(b.aim_damping,1.)))); b.spider_aim_vel=(sa[i]-was)*ns['SPIDER_AIM_MAX']/DT
        up,dn=q&16,q&32; ch=ns['silk_charge']; cost=.2 if up else .1
        if (up or dn) and ch[i]>=cost:
            o=ns['get_spinneret_position'](b,sa[i],12); c,s=-math.cos(b.rotation),-math.sin(b.rotation); sp=17. if up else 70.; w.shot[0 if up else 1]+=2
            for _ in range(2):
                a,e=math.cos(w.ph),math.sin(w.ph); w.p=np.vstack((w.p,[(o[0]-s*a*.3,o[1]-RY+e*.3,o[2]+c*a*.3)])); w.v=np.vstack((w.v,[(c*sp+s*e*2.5,-sa[i]*15+5+a*2.5,s*sp-c*e*2.5)])); w.life=np.append(w.life,3.); w.on=np.append(w.on,0); w.own=np.append(w.own,i); w.ph+=.4; ch[i]-=cost
        elif not(up or dn): ch[i]=min(100.,ch[i]+3.9*DT)
        w.tank+=ch[i]
    if len(w.life):
        w.life-=DT; f=w.on==0; w.v[f,1]-=20*DT; w.p[f]+=w.v[f]*DT; g=floor(w.p[:,0],w.p[:,2]); land=np.flatnonzero(f&(g>-500)&(w.p[:,1]<g)&(w.p[:,1]>g-3))
        for n in land:
            m=w.on==1
            if m.any() and (((w.p[m][:,[0,2]]-w.p[n,[0,2]])**2).sum(1)<.25).any(): w.life[n]=0; w.end['double']+=1
            else: w.on[n]=1; w.life[n]=12.; w.p[n,1]=g[n]; w.end['floor']+=1
        for i,b in enumerate(B):
            m=np.flatnonzero((w.on==0)&(w.own!=i)&(w.life>0)&(np.abs(w.p-(b.x,b.y+2,b.z)).max(1)<14))
            if len(m):
                v=PV(b); d=((w.p[m,None]-v[None])**2).sum(2); near=np.flatnonzero(d.min(1)<2.25)
                for k in near:
                    vi=(i,int(d[k].argmin()))
                    if any(h[0]==vi and w.life[h[1]]>0 for h in w.hits): w.life[m[k]]=0; w.end['double']+=1
                    else: w.on[m[k]]=2+i; w.life[m[k]]=12.; w.end['player']+=1; b._sn=getattr(b,'_sn',[])+[12.]
        w.end['gone']+=int(((w.life<=0)&(w.on==0)&(w.p[:,1]<floor(w.p[:,0],w.p[:,2])-3)).sum()); k=(w.life>0)&~((w.on==0)&(w.p[:,1]<-20)); w.end['gone']+=int(((w.on==0)&(w.life>0)&(w.p[:,1]<-20)).sum()); w.p,w.v,w.life,w.on,w.own=w.p[k],w.v[k],w.life[k],w.on[k],w.own[k]
    ns['silk_might_exist']=len(w.life)>0; w.n+=1
    for i,b in enumerate(B):
        b._sn=[t-DT for t in getattr(b,'_sn',[]) if t>DT]; ns['silk_slowdown'][i]=sl=max(.4,1-.015*len(b._sn)); under=int(((w.on==1)&(((w.p-(b.x,b.y,b.z))**2).sum(1)<64)).sum()) if len(w.life) else 0
        fl=1. if b.airborne_h else 1+min(.8,.09*under) if b.horn_type_id==6 else max(.4,1-.015*under); b.silk_speed_mult=max(.3,min(1.8,sl*fl))
        if b.horn_type_id==6: w.boost+=fl
        else: w.slow+=sl*fl
def fightsilk(a,foe,seed,extra=None):
    reset(); new=seed%2; ty=[None,None]; ty[new]='spider'; ty[1-new]=foe
    return duel(a,ty,seed,silk if extra is None else lambda *q:(silk(*q),extra(*q)))
if __name__=='__main__':
    t0=T0_.time()
    for who in(('OLD','NEW') if os.environ.get('OLD') else ('NEW',)):
        keep=NEW
        if who=='OLD': NEW,OLD=OLD,NEW
        for a in BO:
            put(a)
            for foe in FOE:
                Z=np.zeros(12); kk=[]
                for f in range(NF):
                    R,new=fightsilk(a,foe,f); t=max(1,sum(w.end.values())); Z+=np.array([sum(w.shot),w.shot[0],w.end['player'],w.end['floor'],w.end['double'],w.end['gone'],w.slow/w.n,w.boost/w.n,R[1-new]['fell'],R[new]['fell'],w.tank/w.n,(R[1-new]['lift']+R[1-new]['tip'])/60])/NF; kk.append((pace(R[new]['keys'],3),pace(R[new]['keys'],12),pace(R[new]['keys'],240)))
                n=max(1,Z[2]+Z[3]+Z[4]+Z[5]); print('%s %-7s vs %-10s strands %3.0f (lobs %3.0f) -> player %2.0f%% floor %2.0f%% on others %2.0f%% void %2.0f%% | foe speed x%.2f, spider x%.2f | foe fell %.1f spider %.1f, foe up/tipped %.1f s | tank %2.0f | keys/s worst: drive %d turn %d abdomen+fire %d'%(who,a,foe,Z[0],Z[1],*(100*Z[2:6]/n),Z[6],Z[7],Z[8],Z[9],Z[11],Z[10],*[max(q[j][1] for q in kk) for j in(0,1,2)]),flush=True)
        if who=='OLD': NEW,OLD=OLD,NEW
    print('%.0f s'%(T0_.time()-t0))
