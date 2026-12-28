# How much of a shadow does the ground poke through? Terrain arenas, shadows of every size at random spots, by number of rings.
import ast, sys, numpy as np
src=open('simulation.py',encoding='utf-8').read(); t=ast.parse(src)
g={'np':np,'math':__import__('math'),'__name__':'x'}
keep=[]
for n in t.body:
    if isinstance(n,(ast.Import,ast.ImportFrom)): continue
    if isinstance(n,ast.FunctionDef) and n.decorator_list: continue
    if isinstance(n,(ast.FunctionDef,ast.Assign)): keep.append(n)
for n in keep:
    try: exec(compile(ast.Module([n],[]),'s','exec'),g)
    except Exception: pass
names=[k for k,v in g['ARENAS'].items() if isinstance(v,dict) and 'terrain' in v]
LIFT=0.16; SEG=32; rng=np.random.default_rng(1)
def surf(H,x,z):
    fx=np.clip(x+64,0,126.999); fz=np.clip(z+64,0,126.999); i=fx.astype(int); k=fz.astype(int); tx=fx-i; tz=fz-k
    return (H[i,k]*(1-tx)+H[i+1,k]*tx)*(1-tz)+(H[i,k+1]*(1-tx)+H[i+1,k+1]*tx)*tz
u=np.sqrt(rng.random(1500)); a=rng.random(1500)*2*np.pi      # even over the disc
def drawn(H,cx,cz,R,rings,seg=SEG):
    """height of the drawn disc at the sample points (triangles between the rings)"""
    da=2*np.pi/seg; s=np.floor(a/da); px=u*np.cos(a); pz=u*np.sin(a)
    # which ring: distance measured along the chord
    mid=(s+.5)*da; q=(px*np.cos(mid)+pz*np.sin(mid))/np.cos(da/2); inside=q<1; q=np.minimum(q,.9999)
    r0=np.floor(q*rings)/rings; r1=r0+1/rings
    P=lambda r,k:(r*np.cos(k*da),r*np.sin(k*da)); out=np.full(len(u),np.nan)
    def tri(A,B,C):
        d=(B[1]-C[1])*(A[0]-C[0])+(C[0]-B[0])*(A[1]-C[1]); d=np.where(abs(d)<1e-12,1e-12,d)
        l1=((B[1]-C[1])*(px-C[0])+(C[0]-B[0])*(pz-C[1]))/d; l2=((C[1]-A[1])*(px-C[0])+(A[0]-C[0])*(pz-C[1]))/d
        y=sum(l*surf(H,cx+R*V[0],cz+R*V[1]) for l,V in ((l1,A),(l2,B),(1-l1-l2,C)))
        return y,(l1>=-1e-6)&(l2>=-1e-6)&(l1+l2<=1+1e-6)
    A,B,C,D=P(r0,s),P(r1,s),P(r1,s+1),P(r0,s+1)
    y1,i1=tri(A,B,C); y2,i2=tri(A,C,D)
    out=np.where(i1,y1,np.where(i2,y2,np.nan)); out[~inside]=np.nan
    return out+LIFT
if __name__=='__main__':
    grids={}
    for n in names:
        H=g['terrain_height_grid'](n,extended=True); F=g['terrain_height_grid'](n)
        if H is None: continue
        grids[n]=(np.asarray(H,float),np.asarray(F,float))
    print(len(grids),'arenas',list(grids))
    for rings,seg in ((1,32),(3,32),(4,32),(6,32),(8,32),(10,32),(8,24)):
        row=[];worst=0;gap=[]
        for n,(H,F) in grids.items():
            rng2=np.random.default_rng(2); bad=[]
            while len(bad)<60:
                cx,cz=rng2.uniform(-50,50,2); R=rng2.uniform(2,10); i,k=int(cx+64.5),int(cz+64.5)
                if F[i,k]<-500: continue
                x=cx+R*u*np.cos(a); z=cz+R*u*np.sin(a); ok=F[(x+64.5).astype(int).clip(0,127),(z+64.5).astype(int).clip(0,127)]>-500
                d=drawn(H,cx,cz,R,rings,seg)-surf(H,x,z); d=d[ok&~np.isnan(d)]
                if len(d)<50: continue
                bad.append((d<0).mean()); worst=max(worst,-d.min()); gap.append(d.max())
            row.append(100*np.mean(bad))
        print('rings %2d seg %d: hidden %% per arena'%(rings,seg),' '.join('%5.1f'%r for r in row),'| deepest %.2f, highest above ground %.2f'%(worst,max(gap)))
