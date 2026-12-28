# The bomb on the new explosion rule (new) against its blast before (old), beetles and ball, on the floor, on top, in the air. Run from repo root.
import os
exec(open('plans/combat_audit_tools/burst_check.py',encoding='utf-8').read().split("if __name__")[0])
G=N.get
def boom(new,x,y,z):
    if new: N['air_burst'](x,y-5.,z,*N['BOMB_BURST'],'bomb',flight=(3.,0.),rise=N['BOMB_BURST_RISE'],on_ball=N['BOMB_BURST_BALL'],sparks=2)
    else: N['queue_blast_wave'](x,y,z,G('BOMB_BLAST_RADIUS')*G('BOMB_VISUAL_RATIO'),G('BOMB_BLAST_PUSH'),G('BOMB_BLAST_LIFT'),G('BOMB_BLAST_POP'),G('BOMB_BLAST_TIP'),G('BOMB_SHOVE_FORCE'),edge_floor=G('BOMB_EDGE_FLOOR'))
if __name__=='__main__':
    for t in os.environ.get('WHOM','rhino hercules ball').split():
        ball=t=='ball'
        for lab,p in (('floor, 12 behind',(-18.,5.,0.)),('floor, 20 behind',(-26.,5.,0.)),('floor, 30 behind',(-36.,5.,0.)),('floor, 12 beside',(0.,5.,18.)),('floor, 20 beside',(0.,5.,26.)),('in front',(24.,5.,0.)),
                      ('lies on the back',(0.,15.,0.)),('on the horn tip',(16.,17.,0.)),('air, 12 over it',(0.,24.,0.)),('air, 12 up 15 off',(-15.,17.,0.))):
            if ball and lab in('on the horn tip',): continue
            L=[]
            for new in(0,1):
                top=[0.]
                def step(k,b):
                    if k==2: boom(new,*p)
                    top[0]=max(top[0],b.y); return []
                o=run(WHAT,2.,lambda:ball_(0.,0.) if ball else beetle(t,0.,0.,0.),step); L.append('moved %5.1f rise %4.1f tilt %3.0f turn %4.0f speed %3.0f'%(o['moved'],top[0]-(5. if ball else 1.),o['tilt'],o['turn'],o['top']))
            print('%-9s %-18s old %s | new %s'%(t,lab,*L))
