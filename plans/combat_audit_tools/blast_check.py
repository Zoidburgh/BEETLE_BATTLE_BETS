# Bomb / mine blast on a beetle, by distance and by which side faces it: moved, height, tilt, turn. BP_SRC=<source> to compare. Run from repo root.
_s=open('plans/combat_audit_tools/splash.py',encoding='utf-8').read().split("def go(")[0]; exec(_s)
N=ns; N['active_player_count']=1; N['TERRAIN_ON']=False; N['note_touch']=lambda *a:None; P['HIT_SYSTEM']=1; P['BALL_SYSTEM']=1
def go(t,kind,dist,side=0.,off=0.,by=5.,secs=2.):
    """blast dist away in -x; side = b's heading; off = blast shifted sideways"""
    b=mk(t,0.,0.,side,6); b.y=1.; b.on_ground=True; b.active=True; b.is_falling=False; N['beetles']=[b]; N['comet_shove_effects']=[]
    b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; hi=tl=sp=0.; g=N.get; r0=b.rotation; down=None
    for i in range(int(secs/DT)):
        N['physics_frame']+=1
        if i==3: N['apply_radial_blast'](-dist,by if kind=='BOMB' else .5,off,g(kind+'_BLAST_RADIUS')*(1.2 if kind=='BOMB' else 1),g(kind+'_BLAST_PUSH'),g(kind+'_BLAST_LIFT'),g(kind+'_BLAST_POP'),g(kind+'_BLAST_TIP'),g(kind+'_SHOVE_FORCE'),edge_floor=.2 if kind=='BOMB' else 0.)
        for s in N['comet_shove_effects']:
            if s[3]>0: k=s[4]*s[3]/N['COMET_SHOVE_DURATION']*DT/N['hazard_weight'](b); b.vx+=s[1]*k; b.vz+=s[2]*k; s[3]-=DT
        b.rotation+=b.angular_velocity*DT; b.update_physics(DT); r=raw(b); low=math.trunc(b.y)+r.min(); b.air_gap=max(0.,low-.5)
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,0.); b.on_ground=True
        elif low<1.: b.on_ground=True
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        a=math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))); tl=max(tl,a); hi=max(hi,b.air_gap); sp=max(sp,math.hypot(b.vx,b.vz))
        if i>8 and down is None and not b.airborne_h: down=i*DT
    return 'moved %5.1f high %4.1f tilt %3.0f turn %4.0f speed %3.0f'%(math.hypot(b.x,b.z),hi,tl,math.degrees(b.rotation-r0),sp)
if __name__=='__main__':
    for kind,ds in(('BOMB',(10.,18.,30.)),('MINE',(3.,9.))):
        for t in('rhino','hercules'):
            for d in ds: print('%s %-8s %2.0f away | from behind %s | at its side %s | beside its butt %s'%(kind,t,d,go(t,kind,d),go(t,kind,d,PI/2),go(t,kind,d,PI/2,off=-7.)))
    print('BOMB above in the air, 12 up:',go('rhino','BOMB',3.,by=14.))
