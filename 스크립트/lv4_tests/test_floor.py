import math, sys
sys.path.insert(0, sys.argv[1])
from floor_detector import FloorTracker, forward_z_and_tilt
def q_pitch(deg):  # ROS: 코를 들면 pitch 음수
    th=math.radians(-deg); return (0.0, math.sin(th/2), 0.0, math.cos(th/2))
def run(segs, tr=None):
    tr=tr or FloorTracker(); t=0; dt=0.01; ev=[]; prev=0
    for dur, ang_fn, v in segs:
        n=int(dur/dt)
        for k in range(n):
            a=ang_fn(k*dt); fz,tilt=forward_z_and_tilt(*q_pitch(a))
            gyro=abs(math.radians(a-prev))/dt; prev=a
            e=tr.update(t,fz,tilt,v,gyro,dt); t+=dt
            if e: ev.append(e[2])
    return tr, ev
flat=lambda s:0.0
def shake(amp,dur): return lambda s: amp*math.exp(-s/(dur/4))*math.sin(2*math.pi*1.2*s)
ok=True
def check(name,cond):
    global ok; ok&=cond; print('[%s] %s'%('통과' if cond else '실패',name))
# 1) 8도 오르막 2m 를 0.15m/s 로, 꼭대기에서 17도 흔들림 20초
tr,ev=run([(3,flat,0.15),(0.3,lambda s:8*s/0.3,0.15),(2/0.15,lambda s:8,0.15),(20,shake(17,20),0.0),(3,flat,0.0)])
check('오르막 → 2층 (dz %.3f, 기대 %.3f)'%(ev[0]['dz'],2*math.sin(math.radians(8))) , tr.floor==2 and len(ev)==1 and abs(ev[0]['dz']-2*math.sin(math.radians(8)))<0.03)
check('흔들림이 끝나고 settled', tr.settled)
# 2) 이어서 15도 내리막 (로봇 앞이 아래로)
tr,ev=run([(0.3,lambda s:-15*s/0.3,0.15),(1.5/0.15,lambda s:-15,0.15),(15,shake(12,15),0.0),(3,flat,0)],tr)
check('내리막 → 1층', tr.floor==1 and ev[0]['dz']<0)
# 2b) allow_down=False 면 같은 내리막에서 층 그대로 (레벨 4: 내려가는 경사로에서 밀려난다고 함)
tr2,_=run([(3,flat,0.15),(0.3,lambda s:8*s/0.3,0.15),(2/0.15,lambda s:8,0.15),(20,shake(17,20),0.0),(3,flat,0.0)])
tr2.allow_down=False
tr2,ev2=run([(0.3,lambda s:-15*s/0.3,0.15),(1.5/0.15,lambda s:-15,0.15),(15,shake(12,15),0.0),(3,flat,0)],tr2)
check('allow_down=False: 내리막이어도 2층 그대로', tr2.floor==2 and not ev2 and tr2.rejected and tr2.rejected[-1].get('why')=='down')
# 3) 후진으로 오르막 (뒤로 올라감: 앞이 아래를 향함, v<0)
tr,ev=run([(0.3,lambda s:-8*s/0.3,-0.1),(2/0.1,lambda s:-8,-0.1),(10,shake(10,10),0),(3,flat,0)],tr)
check('후진으로 올라가도 → 2층', tr.floor==2)
# 4) 경사로 앞까지 갔다가 조금 오르고 되돌아 내려옴 (층 안 바뀜)
tr,ev=run([(0.3,lambda s:8*s/0.3,0.1),(2,lambda s:8,0.1),(2,lambda s:8,-0.1),(0.3,lambda s:8-8*s/0.3,-0.1),(3,flat,0)],tr)
check('살짝 올랐다 되돌아옴 → 층 그대로', tr.floor==2 and not ev)
# 5) 흔들림만 (v=0) → 층 그대로
tr,ev=run([(20,shake(17,20),0.0),(3,flat,0)],tr)
check('제자리 흔들림만 → 층 그대로', tr.floor==2 and not ev)
# 6) 경사로 중간에 멈춤 → 아직 settled 아님
tr,_=run([(0.3,lambda s:8*s/0.3,0.15),(3,lambda s:8,0.15),(5,lambda s:8,0.0)],tr)
check('경사로 위에 멈춰 있으면 settled=False, 상태 RAMP', (not tr.settled) and tr.state=='RAMP')
print('\n전체', '통과' if ok else '실패')
