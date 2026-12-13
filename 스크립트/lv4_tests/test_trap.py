import math, random, sys
import numpy as np
sys.path.insert(0, sys.argv[1])
from trap_detector import scan_points, consistency, best_match, Grid, relative
random.seed(1)
# 임의로 만든 시험용 미로 (선분), 칸 0.8 m 정도
W=[((0,0),(6,0)),((6,0),(6,5)),((6,5),(0,5)),((0,5),(0,0)),((0.8,0),(0.8,3.2)),((1.6,1.6),(1.6,5)),
   ((2.4,0),(2.4,2.4)),((2.4,2.4),(4,2.4)),((3.2,3.2),(6,3.2)),((4.8,0.8),(4.8,2.4)),((3.2,4.0),(3.2,5))]
def cast(x,y,a,rmax=3.5):
    best=math.inf; dx,dy=math.cos(a),math.sin(a)
    for (x1,y1),(x2,y2) in W:
        ex,ey=x2-x1,y2-y1; den=dx*ey-dy*ex
        if abs(den)<1e-9: continue
        t=((x1-x)*ey-(y1-y)*ex)/den; u=((x1-x)*dy-(y1-y)*dx)/den
        if t>0 and 0<=u<=1: best=min(best,t)
    return best if best<=rmax else math.inf
inc=2*math.pi/360
def scan(x,y,th):
    r=[cast(x,y,th+i*inc) for i in range(360)]
    r=[v+random.gauss(0,0.03) if v<math.inf else v for v in r]
    r=[math.inf if random.random()<0.02 else v for v in r]
    if random.random()<0.3:                     # 시험에선 부채꼴 빠짐을 실제(1%)보다 훨씬 자주
        s=random.randrange(360); w=random.randint(10,40)
        for k in range(w): r[(s+k)%360]=math.inf
    return scan_points(r,0.0,inc,0.12,3.5)
ok=True
def check(name,cond):
    global ok; ok&=cond; print('[%s] %s'%('통과' if cond else '실패',name))
start=(0.4,0.4,math.pi/2)
ref=Grid(np.concatenate([scan(*start) for _ in range(5)]),0.10)
# (a) 정상 주행: 직진 + 회전, odom 에 1% 오차
x,y,th=start; ox,oy,oth=start; prev=None; mins=1.0; k=0
path=[(0.0,0.6)]*8+[(0.2,0)]*12+[(0,-0.8)]*10+[(0.2,0)]*15+[(0,1.0)]*8+[(0.22,0.3)]*15
for v,w in path:
    dt=0.2; th+=w*dt; x+=v*math.cos(th)*dt; y+=v*math.sin(th)*dt
    oth+=w*dt*1.016; ox+=v*1.008*math.cos(oth)*dt; oy+=v*1.008*math.sin(oth)*dt
    p=scan(x,y,th)
    if prev is not None:
        c=consistency(prev[0],p,*relative(prev[1],(ox,oy,oth))); mins=min(mins,c)
    prev=(p,(ox,oy,oth))
check('정상 주행 %d 스캔: 앞 스캔 겹침 최소 %.2f (기준 0.45 이상이어야)'%(len(path),mins), mins>=0.45)
# (b) 출발점으로 순간이동 (odom 은 그대로)
p_jump=scan(*start)
c=consistency(prev[0],p_jump,0,0,0); sm=best_match(ref,p_jump)
check('출발점으로 순간이동: 앞 스캔 겹침 %.2f (<0.45), 출발점 겹침 %.2f (>=0.70)'%(c,sm), c<0.45 and sm>=0.70)
# (c) 출발점이 아닌 곳으로 튐
p_other=scan(4.0,4.0,0.0)
c2=consistency(prev[0],p_other,0,0,0); sm2=best_match(ref,p_other)
check('다른 곳으로 튐: 앞 스캔 겹침 %.2f, 출발점 겹침 %.2f (<0.70 이라 함정 아님)'%(c2,sm2), c2<0.45 and sm2<0.70)
# (d) 출발점 근처를 정상적으로 지나감 → 끊김 없음
q=(0.4,0.6,math.pi/2); a=scan(0.4,0.4,math.pi/2); b=scan(*q)
c3=consistency(a,b,0.2,0,0)
check('출발점 근처 정상 통과: 앞 스캔 겹침 %.2f (끊김 아님)'%c3, c3>=0.45)
print('\n전체', '통과' if ok else '실패')
