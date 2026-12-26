# What the screen shows of the ball: turns smoothly and as far as it really turns, and squeezes along the hit. Uses the game's own pose /
# squash functions and the renderer's own drawing kernel (offline, no window). Run from repo root.
import sys; sys.argv=['x','rule=new','radius=5']; exec(open('plans/combat_audit_tools/ball_grid.py').read().split("if __name__=='__main__'")[0])
import taichi as ti
sys.path.insert(0,'.'); ti.init(arch=ti.cpu,log_level=ti.ERROR); import renderer, simulation
R=5; cells=np.array([(x,y,z) for x in range(-R,R+1) for y in range(-R,R+1) for z in range(-R,R+1) if x*x+y*y+z*z<=R*R])
simulation.voxel_type.fill(0); f=simulation.voxel_type.to_numpy(); f[tuple((cells+(64,40,64)).T)]=16; simulation.voxel_type.from_numpy(f)
def drawn(b,al,sq=None):
    """middle-based positions of every ball voxel as the renderer draws them, in the order of cells"""
    renderer.owner_rot_residual_np[4]=ns['_ball_pose'](b,al); renderer.owner_rot_pivot_np[4]=(0,40,0); renderer.owner_frac_np[4]=(0,0,0); renderer.flush_owner_transforms()
    if sq: renderer.set_owner_squash(4,*sq)
    else: renderer.set_owner_squash(4,1.,1.)
    renderer.num_voxels[None]=0; renderer.extract_voxels(simulation.voxel_type,128,0,0); n=renderer.num_voxels[None]
    return renderer.voxel_positions.to_numpy()[:n]-(0,40,0)
def rot(v,t):   # true turn about v by |v|*t (right-handed)
    a=np.linalg.norm(v); k=np.array(v)/a; K=np.array(((0,-k[2],k[1]),(k[2],0,-k[0]),(-k[1],k[0],0))); return np.eye(3)+math.sin(a*t)*K+(1-math.cos(a*t))*K@K
def near(A,B): return max(np.linalg.norm(B-a,axis=1).min() for a in A)
for nm,w in (('rolls east',(0,0,-6)),('rolls south',(6,0,0)),('diagonal',(3,0,-4)),('spins upright',(0,5,0)),('all at once',(2,3,-4))):
    b=ball(0,5.5,0); ns['_set_ball_spin'](b,w); bad=0.
    for s in range(1,91):
        b.save_previous_state(); ns['_ball_turn'](b,DT)
        if s%15==0:
            for al in(0.,.4,1.): bad=max(bad,near(drawn(b,al),cells@rot(w,(s-1+al)*DT).T))
    print(f'{nm:14} voxels farthest from where they belong: {bad:.4f}')
b=ball(0,5.5,0); b.turn=(1.,0.,0.,0.)
for nm,n,g in (('flat floor',(0,1,0),False),('slope 31 deg',(-.52,.854,0),False),('from the side, on the floor',(1,0,0),True),('from below at 45 deg',(.707,.707,0),False)):
    b.squash_timer=b.squash_amount=0.; b.squash_axis=None; b.on_ground=g; b.floor_n=(0.,1.,0.); ns['_ball_squash'](b,n,40.); a=1-b.squash_amount; c=1/math.sqrt(a)
    p=drawn(b,1.,(a,c,b.squash_axis,ns['_squash_place'](b,a,c))); h=p@np.array(n)
    print(f'squeezed {nm:28}: {a:.2f} | thickness along the hit {np.ptp(h):.1f} of 10 | side that was hit at {h.min():+.1f} (round: -5) | lowest point {p[:,1].min():+.1f}')
