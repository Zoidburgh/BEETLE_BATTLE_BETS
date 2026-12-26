# Bomb / mine blast on a ball and on the bomb. BP_SRC=<source> to compare. Run from repo root.
_s=open('plans/combat_audit_tools/shot_ball_check.py',encoding='utf-8').read(); exec(_s[:_s.index('if __name__')])
ns['comet_shove_effects']=[]
for kind in('BOMB','MINE'):
    for lab,w,bomb,d in(('ball, near',.3,False,9.),('ball, far',.3,False,25. if kind=='BOMB' else 14.),('heavy ball (1.0), near',1.,False,9.),('the bomb, near',.3,True,9.),('the bomb, right on it',.3,True,2.)):
        if bomb and kind=='BOMB': continue
        P['BALL_WEIGHT']=w; b=ball(0.,5.,0.); b.radius=5.; b.is_bomb=bomb; g=ns.get; top=hop=0.
        ns['apply_radial_blast'](-d,5. if kind=='BOMB' else .5,0.,g(kind+'_BLAST_RADIUS')*(1.2 if kind=='BOMB' else 1),g(kind+'_BLAST_PUSH'),g(kind+'_BLAST_LIFT'),g(kind+'_BLAST_POP'),g(kind+'_BLAST_TIP'),0.,edge_floor=.2 if kind=='BOMB' else 0.,only=b)
        for s in range(180):
            ns['physics_frame']+=1; ns['_ball_fly'](b,DT,P); top=max(top,math.hypot(b.vx,b.vz)); hop=max(hop,b.y-5.); b.on_ground=b.y<=5.01
            if b.y<=5.: b.y=5.; ns['_ball_on_ground'](b,0.,1.,0.,P)
        print('%s on %-24s speed %3.0f, thrown up %4.1f, after 3 s %4.0f away'%(kind,lab,top,hop,b.x))
