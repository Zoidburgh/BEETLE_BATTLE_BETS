# BALL BOWL: a beetle over a goal (any spot, any tumble, pushed any way): does it go down, stay inside the hole's walls and never get lifted?
# The floor's part (up to 1.2 up per step for any piece under the wall) is applied wherever the game would still give it floor.
exec(open('plans/combat_audit_tools/bowl_ball_check.py').read().split("if __name__")[0])
random.seed(3); T=collections.Counter(); high=0.; tmax=0
for _ in range(400):
    x,z=random.uniform(35,52),random.uniform(-17,17)
    if ns['_goal_edge'](x,z) is None: continue
    b=TB(x*random.choice((-1,1)),z,0.,5); b.y=y0=ns['_bowl_ground'](b.x,b.z)[0]+random.uniform(-2,6); b.pitch=random.uniform(-2.,2.); b.roll=random.uniform(-3.,3.); b.is_falling=False
    a=random.uniform(0,6.28); s=random.uniform(0,20); b.vx,b.vz,b.vy=s*math.cos(a),s*math.sin(a),0.; top=b.y
    for i in range(240):
        b.prev_x,b.prev_z=b.x,b.z; b.vy-=112/60; b.x+=b.vx/60; b.z+=b.vz/60; b.y+=b.vy/60; b.roll+=.15; ns['apply_bowl_slide'](b,P)
        g=ns['_bowl_ground'](b.x,b.z)[0]; hole=ns['_goal_edge'](b.x,b.z) is not None
        if hole and not ns['_down_a_goal'](b): pass          # still above the hole, upright: the normal edge rules
        elif not hole and b.y<g+1.: b.y+=min(1.2,g+1.-b.y); b.vy=max(b.vy,0.); T['ended up back on the ground']+=1; break
        top=max(top,b.y)
        if b.y<-6: T['down']+=1; tmax=max(tmax,i); T['outside the walls']+=not hole; break
    else: T['stuck']+=1
    high=max(high,top-y0)
print(dict(T),'| most lifted',round(high,1),'| slowest',round(tmax/60,1),'s')
