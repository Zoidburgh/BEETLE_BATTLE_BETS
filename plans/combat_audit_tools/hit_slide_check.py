# How long and how far a standing beetle slides after one hit, by how hard it was. HIT_SLIDE 0 (old: 0.7 s for all) against 0.9. Then bot fights: falls. Run from repo root.
exec(open('plans/combat_audit_tools/charge_run_check.py').read().split("if __name__=='__main__':\n    def two")[0])
def hit(a,c,h):      # a runs into c, which stands; after the first touch a stops. -> speed given, slip time, how far c goes, s until it is under 2/s
    board('flat'); ns['floor_height_np']=ns['floor_height_ext_np']=np.zeros((128,128)); B=[new(a,-60.,0.,5),new(c,-20.,PI,6)]; begin(B); full=2*ST[TID[a]]['ramp_time']; first=None; g=slip=0.; x0=0; end=None
    for s in range(500):
        ns['physics_frame']+=1; B[0]._h=h*full; drive(B[0],1 if first is None else 0); drive(B[1],0); [step(b) for b in B]; v=(B[1].vx,B[1].vz); ns['beetle_hit'](*B,P,None,None); d=math.hypot(B[1].vx-v[0],B[1].vz-v[1])
        if d>.5 and first is None: first=s; x0=B[1].x
        if first is not None:
            g=max(g,d); slip=max(slip,getattr(B[1],'slip_timer',0.))
            if abs(B[1].vx)<2 and s>first+3: end=(s-first)/60; break
    return '%2.0f: slips %.2f s, goes %4.1f, stops after %.1f'%(g,slip,B[1].x-x0,end or 9)
if __name__=='__main__':
    for a,c in(('rhino','rhino'),('hercules','rhino'),('rhino','hercules'),('atlas','rhino')):
        for h in(0.,.5,1.):
            r=[]
            for k in(0.,.9): P['HIT_SLIDE']=k; r.append(hit(a,c,h))
            print('%-8s into %-8s charge %3.0f%%  old %s | NEW %s'%(a,c,h*100,*r),flush=True)
