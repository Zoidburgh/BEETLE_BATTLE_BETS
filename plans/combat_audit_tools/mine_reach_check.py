# Mine blast by where the mine lies: the push, height and tilt it gives. BP_SRC=<source> to compare, POWER=<MINE_POWER>. Run from repo root.
import os
exec(open('plans/combat_audit_tools/bomb_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
if os.environ.get('POWER'): N['MINE_POWER']=float(os.environ['POWER'])
def mine(x,z): N['queue_blast_wave'](x,.5,z,G('MINE_BLAST_RADIUS'),G('MINE_BLAST_PUSH'),G('MINE_BLAST_LIFT'),G('MINE_BLAST_POP'),G('MINE_BLAST_TIP'),G('MINE_SHOVE_FORCE'),wave_time=G('MINE_WAVE_TIME'))
def hit(t,x,z):
    top=[0.]
    def step(k,b):
        if k==2: mine(x,z)
        top[0]=max(top[0],b.y); return []
    o=run(WHAT,2.,lambda:ball_(0.,0.) if t=='ball' else beetle(t,0.,0.,0.),step); return '%3.0f/%4.1f/%3.0f'%(o['moved'],top[0]-(5. if t=='ball' else 1.),o['tilt'])
if __name__=='__main__':
    print('moved / height / tilt')
    for t in os.environ.get('WHOM','rhino hercules scorpion ball').split():
        for lab,way in (('ahead',(1,0)),('behind',(-1,0)),('beside',(0,1)),('beside, front leg',(0,1))):
            if t=='ball' and lab!='beside': continue
            ox=5. if 'leg' in lab else 0.
            print('%-9s %-18s'%(t,lab),' '.join('%d: %s'%(d,hit(t,ox+way[0]*d,way[1]*d)) for d in (0,3,6,9,12,15,18,22)))
