"""Scorpion venom on a flat board: how deep does the drawn victim go into the floor, and which rule lets it?
Floor code copied step for step from the flat branch of the main loop."""
import sys,re; T='plans/combat_audit_tools'; sys.argv=['x',T]; exec(open(T+'/sim.py').read().replace("TID={'rhino':0,'stag':1,'hercules':2}","TID={'rhino':0,'stag':1,'hercules':2}"))
fn=re.search(r'\ndef (\w+)\([^)]*\):(?:(?!\ndef ).)*?VENOM: Low push',src,re.S).group(1); F=ns[fn]; import inspect; SIG=list(inspect.signature(F).parameters)
def raw(b):  # drawn voxel heights before rounding
    B0,Lg=GEO[b.horn_type]; X=np.vstack([B0,Lg]); th=b.rotation; c,s=math.cos(th),math.sin(th); x=X[:,0]*c-X[:,2]*s; z=X[:,0]*s+X[:,2]*c; y=X[:,1]; c,s=math.cos(b.pitch),math.sin(b.pitch); y=x*s+y*c; c,s=math.cos(b.roll),math.sin(b.roll); return y*c-z*s
def shot(t,ang,seed,pole=True,cap=1.2,turn=False,full=1.,n=20,show=False):
    ns['active_player_count']=1; P['LAND_FULLY']=full; rng=np.random.default_rng(seed); b=mk(t,0.,0.,0.,6); b.y=1.; b.on_ground=True; ns['beetles']=[b]; i_=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=i_; out=[]; left=n
    dx,dz=math.cos(ang),math.sin(ang)
    for s in range(120):
        ns['physics_frame']+=1
        for _ in range(3 if left>0 and s>5 else 0):
            if left<=0: break
            left-=1; hx=b.x-dx*3+rng.uniform(-3,3); hz=b.z-dz*3+rng.uniform(-3,3); hy=33+b.y+rng.uniform(1,6)
            kw=dict(target_beetle=b,hit_x=hx,hit_y=hy,hit_z=hz,spray_vx=42*dx,spray_vz=42*dz,spray_vy=-5.,color_r=.9,color_g=.6,color_b=.2,fx_out=[]); F(*[kw[p] if p in kw else 0. for p in SIG])
        b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
        r=raw(b); low=math.trunc(b.y)+r.min(); b.air_gap=max(0.,low-.5); blocked=False; last=getattr(b,'_fr',-r.min()); reach=-r.min(); b._fr=reach
        if low<.5 and pole and ns['_is_pole_support'](b,low): blocked=True
        elif low<.5:
            b.y+=min(.5-low,cap+(max(0.,reach-last) if turn else 0.))
            if b.vy<0: b.vy=0.
            b.on_ground=True
        elif low<1.: b.on_ground=True
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        d=math.trunc(b.y)+rnd(r); out.append((max(0.,1-d.min()),(d<.5).sum(),blocked,math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))),b.y))
    if show:
        for s in range(5,80,4): print('   step %d sunk %d voxels (%d of them) floor off %s tilt %.0f y %.1f'%((s,)+out[s]))
    return np.array(out,float)
if __name__=='__main__':
    print('venom function',fn,SIG)
    for nm,kw in(('before',{}),('FIX (in the game)',dict(pole=False,turn=True)),('old landing (LAND_FULLY 0)',dict(full=0.)),('floor never switched off',dict(pole=False)),('no lift limit',dict(cap=99.)),('no limits at all',dict(pole=False,cap=99.))):
        for t in('rhino','stag','hercules'):
            A=[shot(t,a,k,**kw) for k,a in enumerate(np.linspace(0,2*PI,16,endpoint=False))]; Q=np.vstack(A)
            print(f'{nm:28s} {t:9s} deepest per shot p50/90/max {np.percentile([a[:,0].max() for a in A],[50,90,100])} | steps >=3 in: {100*(Q[:,0]>=3).mean():3.0f}% | floor switched off {100*Q[:,2].mean():3.0f}% | tilt max {Q[:,3].max():.0f}')
    shot('rhino',PI/4,0,show=True,pole=False,turn=True)
