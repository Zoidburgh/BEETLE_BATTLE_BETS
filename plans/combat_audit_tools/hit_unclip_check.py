# ANTI-CLIPPING alone: real poses pushed 0.3-1.5 voxels into each other. Is the measured way out right, as short as possible, the same with
# slots swapped, and what does it cost? Judge = no two voxel centers closer than 0.9 afterwards. Run from repo root.
import sys; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
ns.setdefault('network_manager',None); rng=random.Random(5); way=ns['_way_out']; PV=ns['_placed_voxels']; mind=lambda A,B:float(np.sqrt(((A[:,None]-B[None])**2).sum(2).min()))
tm=[];left=[];sw=[];L=[];up=0;n=0; worst=[]
while n<40:
    ta,tv=rng.choice(list(TID)),rng.choice(list(TID)); a,v=mk(ta,0,0,rng.uniform(-3,3),5),mk(tv,0,0,rng.uniform(-3,3),6); a.horn_pitch,v.horn_pitch=rng.uniform(0,.5),rng.uniform(0,.5); h=rng.uniform(-3,3); D=48.
    A,V=PV(a),PV(v); c,s=math.cos(h),math.sin(h)
    B_=(A[:,None]-V[None]).reshape(-1,3); al=B_[:,0]*c+B_[:,2]*s; h_=al*al-((B_**2).sum(1)-.81); D=float((al[h_>0]+np.sqrt(h_[h_>0])).max()) if (h_>0).any() else 0.   # first touch coming from far
    if D<=5: continue
    D-=rng.uniform(.3,1.5); v.x,v.z=D*c,D*s; V=PV(v); t0=T0.perf_counter(); w=way(a,v,h+PI); tm.append(T0.perf_counter()-t0)
    if w is None: continue
    n+=1; L.append(w[1]); up+=abs(w[0][1])>.5; left.append(mind(A+w[0]*w[1],V)); z=way(v,a,h); sw.append(abs(z[1]-w[1]))
print(f"{n} clips: way out avg {np.mean(L):.2f} most {max(L):.2f} voxels, up/down {up} | after: closest avg {np.mean(left):.2f}, still inside (< 0.85) {sum(x<.85 for x in left)} | slots swapped differs at most {max(sw):.4f} | cost usual {1e3*np.median(tm):.2f} ms worst {1e3*max(tm):.2f} ms")
