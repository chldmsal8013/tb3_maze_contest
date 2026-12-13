import math, time, random, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
# 방 A: 4x3 사각형, 방 B: 2x5 + 안쪽 기둥
A=[((0,0),(4,0)),((4,0),(4,3)),((4,3),(0,3)),((0,3),(0,0)),((1.5,1.0),(2.5,1.0))]
B=[((0,0),(2,0)),((2,0),(2,5)),((2,5),(0,5)),((0,5),(0,0)),((0.8,2.0),(1.2,2.0)),((1.2,2.0),(1.2,3.0))]
def cast(walls,x,y,a,rmax=3.5):
    best=math.inf; dx,dy=math.cos(a),math.sin(a)
    for (x1,y1),(x2,y2) in walls:
        ex,ey=x2-x1,y2-y1; den=dx*ey-dy*ex
        if abs(den)<1e-9: continue
        t=((x1-x)*ey-(y1-y)*ex)/den; u=((x1-x)*dy-(y1-y)*dx)/den
        if t>0 and 0<=u<=1: best=min(best,t)
    return best if best<=rmax else math.inf
class F(Node):
    def __init__(s):
        super().__init__('fake_robot'); s.t0=time.time()
        s.pi=s.create_publisher(Imu,'/imu',10); s.po=s.create_publisher(Odometry,'/odom',10); s.ps=s.create_publisher(LaserScan,'/scan',10)
        s.tb=TransformBroadcaster(s); st=StaticTransformBroadcaster(s)
        a=TransformStamped(); a.header.frame_id='base_footprint'; a.child_frame_id='base_link'; a.transform.translation.z=0.01; a.transform.rotation.w=1.0
        b=TransformStamped(); b.header.frame_id='base_link'; b.child_frame_id='base_scan'; b.transform.translation.z=0.17; b.transform.rotation.w=1.0
        st.sendTransform([a,b]); s.ox=s.oy=s.oth=0.0; s.x,s.y,s.th=1.0,0.5,0.0; s.last=time.time(); s.k=0
        s.create_timer(0.01,s.step)
    def step(s):
        now=time.time(); dt=now-s.last; s.last=now; T=now-s.t0
        if T<16: room=A; v,w=0.15, (0.6 if (int(T)%5)<2 else 0.0); ang=0
        elif T<20: room=None; v,w=0.2,0.0; ang=10
        elif T<27: room=B; v,w=0.0,0.0; ang=8*math.exp(-(T-20))*math.sin(9*T)
        else: room=B; v,w=0.12,(0.7 if (int(T)%6)<2 else 0.0); ang=0
        if T>=20 and getattr(s,'inB',False) is False: s.inB=True; s.x,s.y,s.th=1.0,0.6,math.pi/2
        if room is not None and v>0:  # 벽 앞이면 회전
            if cast(room,s.x,s.y,s.th)<0.45: v,w=0.0,0.8
        s.th+=w*dt; s.x+=v*math.cos(s.th)*dt; s.y+=v*math.sin(s.th)*dt
        s.oth+=w*dt; s.ox+=v*math.cos(s.oth)*dt; s.oy+=v*math.sin(s.oth)*dt
        st=s.get_clock().now().to_msg()
        tf=TransformStamped(); tf.header.stamp=st; tf.header.frame_id='odom'; tf.child_frame_id='base_footprint'
        tf.transform.translation.x=s.ox; tf.transform.translation.y=s.oy; tf.transform.rotation.z=math.sin(s.oth/2); tf.transform.rotation.w=math.cos(s.oth/2); s.tb.sendTransform(tf)
        o=Odometry(); o.header.stamp=st; o.header.frame_id='odom'; o.child_frame_id='base_footprint'; o.pose.pose.position.x=s.ox; o.pose.pose.position.y=s.oy
        o.pose.pose.orientation=tf.transform.rotation; o.twist.twist.linear.x=v; o.twist.twist.angular.z=w; s.po.publish(o)
        th=math.radians(-ang); m=Imu(); m.header.stamp=st; m.header.frame_id='imu_link'; m.orientation.y=math.sin(th/2); m.orientation.w=math.cos(th/2); s.pi.publish(m)
        s.k+=1
        if s.k%20==0:
            sc=LaserScan(); sc.header.stamp=st; sc.header.frame_id='base_scan'; sc.angle_min=0.0; sc.angle_increment=2*math.pi/360; sc.angle_max=sc.angle_increment*359
            sc.range_min=0.12; sc.range_max=3.5; sc.scan_time=0.2; sc.time_increment=0.0
            walls=room if room is not None else []
            r=[cast(walls,s.x,s.y,s.th+i*sc.angle_increment) for i in range(360)]
            sc.ranges=[(v+random.gauss(0,0.01)) if (v<math.inf and random.random()>0.02) else math.inf for v in r]; s.ps.publish(sc)
rclpy.init(); rclpy.spin(F())
