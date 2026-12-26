# JITTER next to someone: how much does each beetle shake (moves that are undone again right after), as drawn (hit glide included)? Two rhinos / mixed.
# Run from repo root: python plans/combat_audit_tools/hit_jitter_check.py [new|old|both] [trace]
import sys; ARGS_=sys.argv[1:]; sys.argv=['x','1','1']
exec(open('plans/combat_audit_tools/hit_clip_where.py').read().split("LOG=[]; bh=ns")[0]); ARGS=ARGS_
def press(ta,tv,face,mode,new,trace=False,secs=2.):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs','_pair_tip_blend','horn_cross_fire_frame'): 
        if k in ns: ns[k].clear()
    P['HIT_SYSTEM']=new; a,v=mk(ta,0,0,{'side by side':PI/2,'slide past':1.}.get(mode,0.),5),mk(tv,0,0,face,6); ns['beetles']=[a,v]; ns['active_player_count']=2; st=ST[a.horn_type_id]
    A,V=PV(a),PV(v); d=A[:,None]-V[None]; h=d[...,0]**2-((d**2).sum(2)-.95**2); ok=h>0; v.x=float((d[...,0][ok]+np.sqrt(h[ok])).max())+.1   # just touching, victim in +x
    G=[[0.]*3 for _ in range(4)],[[0.]*3 for _ in range(4)]; ns['hit_glide'],ns['hit_glide_prev']=G; X=[]
    for s in range(int(secs/DT)):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85
        if mode in('walk into','side by side'): a.apply_force(120*st['accel']/st['weight']*math.cos(a.rotation),120*st['accel']/st['weight']*math.sin(a.rotation),DT)
        if mode in('slide past','both push','walk + turn'):
            for b,k in((a,0),(v,1)):
                if k and mode!='both push': continue
                S_=ST[b.horn_type_id]; an=b.rotation; b.apply_force(120*S_['accel']/S_['weight']*math.cos(an),120*S_['accel']/S_['weight']*math.sin(an),DT)
        if mode in('turn into','walk + turn'): w=RS*st['turn']*(1.3 if mode=='turn into' else 1.)*(1. if not a.in_horn_collision else .35+.65*(1-min(1.,a.horn_engagement))); a.rotation+=w*DT; a.turn_input_rate=w
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        pk,sf,ov=con(a,v); be=[ns['_hit_glide_snapshot'](b) for b in(a,v)]
        if new: ns['beetle_hit'](a,v,P,pk,sf)
        else: bc(a,v,P,precomputed_collision=1 if pk is not None else 0,precomputed_pack=pk,surface=sf)
        for b,q in zip((a,v),be): ns['_hit_glide_step'](b,ns['_slot_of'](b),q)
        X.append([c for b in(a,v) for c in(b.x+G[0][ns['_slot_of'](b)][0],b.y+G[0][ns['_slot_of'](b)][1],b.z+G[0][ns['_slot_of'](b)][2],10*b.rotation,10*b.pitch,10*b.roll)])
        if trace and 60<=s<84: print(f"  {s} touch {'-' if sf is None else int(sf[3])} A x {a.x:.3f} v {a.vx:6.2f} | V x {v.x:.3f} z {v.z:.3f} v {v.vx:6.2f} {v.vz:6.2f} | pushed {a.x-be[0][0]:+.3f} {a.z-be[0][2]:+.3f} / {v.x-be[1][0]:+.3f} {v.z-be[1][2]:+.3f} | w {a.angular_velocity:.2f} {v.angular_velocity:.2f} tilt {math.degrees(math.hypot(a.pitch,a.roll)):.1f} {math.degrees(math.hypot(v.pitch,v.roll)):.1f}")
    X=np.array(X)[20:]; D=np.diff(X,axis=0); back=np.where(D[1:]*D[:-1]<0,np.minimum(abs(D[1:]),abs(D[:-1])),0.)   # moved one way, then back
    st2=np.abs(np.diff(D,axis=0)); return np.stack([back.reshape(len(back),2,6),st2.reshape(len(back),2,6)],3)
if __name__=='__main__':
    for new in {'new':(1,),'old':(0,)}.get((ARGS or ['both'])[0],(0,1)):
        for mode in(('turn into','walk + turn') if 'turns' in ARGS else ('walk into','turn into','slide past','both push','walk + turn')):
            B=np.concatenate([press(ta,tv,f,mode,new) for ta,tv in(('rhino','rhino'),('stag','hercules')) for f in(0.,1.6,3.1)]); M=B[:,:,:3].max(2); T=B[:,:,3:].max(2)
            print(f"{'NEW' if new else 'OLD'} {mode:13} | back and forth over 0.05: YOU {100*(M[:,0,0]>.05).mean():.1f}% THEM {100*(M[:,1,0]>.05).mean():.1f}% of steps | stutter (speed jump over 0.1 voxel per step): YOU {100*(M[:,0,1]>.1).mean():.1f}% THEM {100*(M[:,1,1]>.1).mean():.1f}%, biggest {M[:,:,1].max():.2f} | turn / tilt stutter {100*(T[:,0,1]>.1).mean():.1f}% / {100*(T[:,1,1]>.1).mean():.1f}%",flush=True)
    if 'trace' in ARGS: print('walk into, traced'); press('rhino','rhino',1.6,'walk into',1,True,1.5); print('walk + turn'); press('rhino','rhino',1.6,'walk + turn',1,True,1.5)
