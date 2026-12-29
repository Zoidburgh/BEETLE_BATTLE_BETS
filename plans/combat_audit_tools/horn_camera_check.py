# WHAT THE 3RD PERSON CAMERA FEELS (it sits on the beetle's turn and position): 30 players driving / turning around the slope test's steep corners.
# Any argument = also list each jerk. BP_SRC=<source> to compare. Run from repo root with PYTHONPATH=plans/combat_audit_tools
import sys,collections; A=sys.argv[1:]; sys.argv=['x','slope_test']
exec(open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read().split("if __name__")[0])
a='slope_test'; _S.CURRENT_ARENA=a; H=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_np']=H; ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](a,extended='feet'),float)
real=ns['horn_terrain_contact']; I={}
def wrap(b,ry,**kw):
    q=(b.x,b.z,b.rotation); f=getattr(b,'_slope_follow_prev',None); I['hit']=math.degrees(math.hypot(b.pitch-f[0],b.roll-f[1])) if f else 0; real(b,ry,**kw); I['p']=(math.degrees(b.rotation-q[2]),math.hypot(b.x-q[0],b.z-q[1]))
if real: ns['horn_terrain_contact']=wrap
V=len(A)>0
yj=[];pj=[];tj=[];cause=collections.Counter(); n=0; ex=[]
for r in range(30):
    rng=np.random.default_rng(r); t='rhino' if r%3 else 'stag'; x,z=[(-2.,4.),(24.,8.),(30.,14.),(5.,6.),(34.,22.)][r%5]; b=ns['Beetle'](x,z,rng.uniform(-3,3),5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(x,z))+1.; b.on_ground=True; b.active=True
    pr=None; dr=tn=0
    for s in range(420):
        if s%35==0: dr=rng.choice([1,1,1,0,-1]); tn=rng.choice([1,-1,1,-1,0])
        I['p']=(0,0); q=(b.rotation,b.x,b.z,b.pitch,b.roll,b.slope_gx if hasattr(b,'slope_gx') else 0,getattr(b,'slope_gz',0),b._tr_rear[2] if len(getattr(b,'_tr_rear',()))>2 else 0)
        if not step(b,t,dr,tn): break
        if s<25 or s%35<2: pr=None; fl=ns['_flying'](b); continue
        w=math.degrees(b.rotation-q[0]); v=(b.x-q[1],b.z-q[2]); fs=math.degrees(math.hypot(math.atan(b.slope_gx)-math.atan(q[5]),math.atan(b.slope_gz)-math.atan(q[6])))
        tl=math.degrees(math.hypot(b.pitch-q[3],b.roll-q[4]))
        if pr:
            n+=1; dy=abs(w-pr[0]); dp=math.hypot(v[0]-pr[1][0],v[1]-pr[1][1]); yj.append(dy); pj.append(dp); tj.append(tl)
            fl2=ns['_flying'](b)
            if dy>1.5 or dp>.12:
                c='feet tilt jumped' if max(fs,pr[2])>6 else ('at its limit <-> not' if b._tr_rear[2]!=q[7] else 'at its limit' if b._tr_rear[2] else 'horn, rest'); cause[c]+=1
                ex.append((r,s,t,dr,tn,'yaw step %.1f was %.1f'%(w,pr[0]),'push turn %.1f shove %.2f'%I['p'],'feet %.0f'%fs,'rear %.0f'%math.degrees(math.hypot(*getattr(b,'_rear_off',(0,0)))),'cap',b._tr_rear[2],'air',b.airborne_h,'pos %.0f %.0f'%(b.x,b.z),'vy %.0f'%b.vy,'fly %s>%s'%(fl,fl2),'gap %.1f'%b.air_gap,'slack %.1f'%b.__dict__.get('_horn_slack',0),'hit %.0f'%I.get('hit',0)))
        pr=(w,v,fs); fl=ns['_flying'](b)
yj,pj,tj=map(np.array,(yj,pj,tj)); print('steps',n,'| yaw jerk (deg/step change): 99%% %.1f 99.9%% %.1f max %.1f, over 1.5: %d | position jerk: 99%% %.2f max %.2f, over .12: %d | tilt over 6 deg/step: %d'%(np.percentile(yj,99),np.percentile(yj,99.9),yj.max(),(yj>1.5).sum(),np.percentile(pj,99),pj.max(),(pj>.12).sum(),(tj>6).sum()),dict(cause))
if V:
    for e in ex[::max(1,len(ex)//40)]: print(*e)
