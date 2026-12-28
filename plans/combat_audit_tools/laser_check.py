# UFO laser on a beetle: where the beam comes down / is walked into -> moved, height, tilt, turn (+ = to its left). BP_SRC=<source> to compare. Run from repo root.
exec(open('plans/combat_audit_tools/burst_check.py',encoding='utf-8').read().split("if __name__")[0])
if os.environ.get('PRESS'): N['UFO_LASER_PRESS']=float(os.environ['PRESS'])
BEAM=N['UFO_LASER_BURST']
def zap(t,x,z,head):
    """beam at (x, z), its tip at height head (0 = down on the floor, None = comes down on it)"""
    def step(k,b):
        if k==2:
            y=head
            if y is None:
                v=N['_placed_voxels'](b,True); r=np.hypot(v[:,0]-x,v[:,2]-z); y=float(v[r<max(2.,r.min()+.5)][:,1].max())
            N['air_burst'](x,y+.5,z,*BEAM,'laser',7)
        return []
    o=run(WHAT,2.2,lambda:beetle(t,0.,0.,0.),step); return 'moved %5.1f high %4.1f tilt %3.0f turned %5.0f speed %3.0f'%(o['moved'],o['high'],o['tilt'],o['turn'],o['top'])
if __name__=='__main__':
    for t in os.environ.get('WHOM','rhino hercules').split():
        for lab,a in (('on the back, middle',(0,0,None)),('on the back, 2 left',(0,-2,None)),('on the rear, 2 left',(-7,-2,None)),('on the head, 2 right',(7,2,None)),('on the horn, 1 left',(14,-1,None)),
                      ('walks in: head',(12,2,0)),('walks in: front left leg',(5,-9,0)),('walks in: back right leg',(-5,9,0)),('walks in: butt left',(-11,-3,0)),('beside the middle',(0,-9,0)),('floor, 6 off its side',(0,-16,0)),('floor under the belly',(2,2,0))):
            print('%-8s %-26s'%(t,lab),zap(t,*a))
