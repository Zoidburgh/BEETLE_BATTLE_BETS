# Turning on the spot next to a steep wall (full slope step of horn_turn_check): how fast does the body / the butt go up, how high, how far is it shoved, how much of the turn is left?
# Then climbing straight and at an angle. WALL=0/1 = the switch. Run from repo root.
import sys,os; exec(open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
ns['_FOOT_CELLS']=np.array([.5,1.5,2.5]); ns['_STEP_IN']=np.linspace(1.,0.,9); ns['_EDGE_WAYS']=np.array([(math.cos(q*math.pi/24),math.sin(q*math.pi/24)) for q in range(48)]); ns['spawn_immunity']=[0.]*4
def load(a):
    _S.CURRENT_ARENA=a; ns['floor_height_np']=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](a,extended='feet'),float)
def mk(t,x,z,y):
    b=ns['Beetle'](x,z,y,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(x,z))+1.; b.on_ground=True; b.active=True; return b
def butt(b): return b.y+(math.sin(b.pitch)*math.cos(b.rotation)*-8*math.cos(b.roll)+8*math.sin(b.rotation)*math.sin(b.roll))
def turn(t,x,z,y0,sg,n=150,show=False):
    b=mk(t,x,z,y0); [step(b,t,0,0) for _ in range(25)]; x0,z0,r0=b.x,b.z,b.rotation; o=[]
    for s in range(n):
        q=(b.y,butt(b),b.rotation)
        if not step(b,t,0,sg): break
        o.append(((b.y-q[0])/DT,(butt(b)-q[1])/DT,b.y-float(Sm(b.x,b.z)),math.hypot(b.x-x0,b.z-z0),butt(b)-float(Sm(b.x,b.z)),b.air_gap))
        if show and s%5==0: print('   yaw %4.0f x %5.1f z %5.1f | body %4.1f up, %5.1f/s | butt %5.1f up, %5.1f/s | gap %.1f | tilt %3.0f %3.0f | rise %.1f'%(math.degrees(b.rotation),b.x,b.z,o[-1][2],o[-1][0],o[-1][4],o[-1][1],b.air_gap,math.degrees(b.pitch),math.degrees(b.roll),getattr(b,'_turn_rise',0) or 0))
    return np.array(o),abs(b.rotation-r0)/(RS*ns['BEETLE_TYPE_STATS'][b.horn_type_id]['turn']*1.3*DT*max(1,len(o)))
def climb(t,x,z,y,n=110):
    b=mk(t,x,z,y); b_=b.y
    for s in range(n):
        if not step(b,t,1,0): break
        b_=max(b_,b.y)
    return b_,s
if __name__=='__main__':
    load('slope_test'); SP=[(8.18,4.03,6.067),(10.96,5.15,6.197),(24.63,1.92,5.69)]
    if 'show' in LIST: P['WALL_PUSH']=float(os.environ.get('WALL','1')); turn(LIST[1],*SP[int(LIST[2])],float(LIST[3]),show=True); sys.exit()
    # clean starts: next to the wall (it rises toward +z), standing low, no part in it
    def starts(t):
        o=[]
        for x in(9.,16.,24.,30.):
            for z in(-3.,-1.,1.,3.,5.,7.):
                for y in(0.,PI2,-PI2,math.pi):
                    P['WALL_PUSH']=0.; b=mk(t,x,z,y); ok=all(step(b,t,0,0) for _ in range(25))
                    if ok and b.y-float(Sm(b.x,b.z))<2.2 and b.air_gap<.3: o.append((x,z,y))
        return o
    PI2=math.pi/2
    for t in TY:
        st=starts(t)
        for w in(0.,1.):
            o=[];l=[]
            for q in st:
                for sg in(1,-1): P['WALL_PUSH']=w; a,k=turn(t,*q,sg,n=75); o.append(a); l.append(k)
            A=np.vstack(o); up=np.array([a[:,2].max() for a in o]); print('%-9s %s | %d turns | body up: worst 1%% %3.0f/s, highest: middle %4.1f worst %4.1f, over 4: %2d | butt up: worst 1%% %3.0f/s, highest %4.1f | shoved %4.1f (most %4.1f) | turn left %3.0f%% (least %3.0f%%) | in the air %4.1f%%'%(t,'new' if w else 'old',len(o),np.percentile(A[:,0],99),np.median(up),up.max(),(up>4).sum(),np.percentile(A[:,1],99),A[:,4].max(),np.mean([a[-1,3] for a in o]),max(a[:,3].max() for a in o),100*np.mean(l),100*min(l),100*(A[:,5]>.8).mean()))
    # an even slope: nothing may change
    H=ns['floor_height_np'].copy(); X=np.arange(128)-63.5
    for m in(.5,1.2,2.4):
        for n in('floor_height_np','floor_height_ext_np','terrain_feet_np'): ns[n]=np.repeat((m*X)[:,None],128,1)
        o=[]
        for w in(0.,1.):
            P['WALL_PUSH']=w; e=[]
            for t in TY:
                for dr in(0,1):
                    b=mk(t,-10.,0.,.3); [step(b,t,0,0) for _ in range(20)]; [step(b,t,dr,1) for _ in range(90)]; e.append((b.x,b.y,b.z,b.rotation))
            o.append(np.array(e))
        d=np.abs(o[1]-o[0]); print('even slope %.1f, turning (and walking) 1.5 s, biggest difference new - old: place %.2f, turn %.1f deg'%(m,d[:,:3].max(),math.degrees(d[:,3].max())))
    load('slope_test')
    for w in(0.,1.):
        P['WALL_PUSH']=w; print('climbing the wall, highest y (steps), %s:'%('new' if w else 'old'),' '.join('%s %s'%(t,'/'.join('%.1f(%d)'%climb(t,16.,2.,math.pi/2-a) for a in(0.,.5,-.8))) for t in TY))
