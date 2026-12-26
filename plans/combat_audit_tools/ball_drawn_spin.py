# What the screen shows of a turning ball, frame by frame (in-between angles + the renderer's leftover turn) against the true turn. Run from repo root.
import sys; sys.argv=['x','rule=new']; exec(open('plans/combat_audit_tools/ball_grid.py').read().split("if __name__=='__main__'")[0])
def Ry(a): c,s=math.cos(a),math.sin(a); return np.array(((c,0,-s),(0,1,0),(s,0,c)))
def Rz(a): c,s=math.cos(a),math.sin(a); return np.array(((c,-s,0),(s,c,0),(0,0,1)))
def ax(y,p): return np.array((math.cos(y)*math.cos(p),-math.sin(p),-math.sin(y)*math.cos(p)))
def shown(y,p,mode):
    qy,qp=round(y/.05)*.05,round(p/.05)*.05; n=ax(qy,qp); ry,rp=y-qy,p-qp
    if mode=='now': return Rz(rp)@Ry(ry)@n
    if mode=='flipped': return Rz(-rp)@Ry(-ry)@n
    if mode=='exact':   # stamp -> true: smallest turn between the two axes
        t=ax(y,p); return t
rng=np.random.default_rng(2)
for nm,w in (('rolls east',(0,0,-8)),('rolls south',(8,0,0)),('diagonal',(5,0,-6)),('diagonal + upright',(4,4,-5)),('slow',(0.7,0,-1))):
    for mode in('flipped',):
        b=ball(0,5,0); b.rotation,b.pitch=.6,.3; ns['_set_ball_spin'](b,w); prev=None; D=[]; E=[]
        for f in range(400):
            y0,p0=b.rotation,b.pitch; ns['_ball_turn'](b,DT); al=rng.uniform(0,1) if False else .5
            L=lambda a,c:a+((c-a+PI)%(2*PI)-PI)*al
            y,p=L(y0,b.rotation),L(p0,b.pitch); n=shown(y,p,mode); true=ax(y0,p0)+ax(b.rotation,b.pitch)*(1 if ax(y0,p0)@ax(b.rotation,b.pitch)>0 else -1); true/=np.linalg.norm(true)
            E.append(math.degrees(math.acos(min(1,abs(n@true)))))
            if prev is not None: D.append(math.degrees(math.acos(min(1,abs(n@prev)))))
            prev=n
        print(f'{nm:20}{mode:8} turn per frame seen: usual {np.median(D):.1f} most {max(D):.1f} least {min(D):.1f} deg | off from the truth usual {np.median(E):.2f} most {max(E):.1f}')
