exec(open('plans/combat_audit_tools/bowl_ball_check.py').read().split("if __name__")[0])
# a beetle dropping down a goal while pushed any way: does it stay in the chute?
random.seed(3); out=0
for _ in range(200):
    b=TB(random.uniform(36,51),random.uniform(-15,15),0.,5); b.y=ns['_bowl_ground'](b.x,b.z)[0]-3; a=random.uniform(0,6.28); vx,vz=15*math.cos(a),15*math.sin(a); vy=0.
    for i in range(60):
        b.prev_x,b.prev_z=b.x,b.z; b.vx,b.vz=vx,vz; vy-=112/60; b.x+=vx/60; b.z+=vz/60; b.y+=vy/60; ns['apply_bowl_slide'](b,P)
        if b.y<-16: break
    out+=ns['_goal_edge'](b.x,b.z) is None
print('beetles that drifted out of the chute under the floor:',out,'of 200')
