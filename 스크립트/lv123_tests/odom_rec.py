"""/odom 속도 기록: python3 odom_rec.py <출력.csv> <초>"""
import sys, time, math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
rclpy.init(); n = Node('odom_rec'); f = open(sys.argv[1], 'w'); f.write('t,x,y,v,w,cmd_v,cmd_w\n')
cmd = [0.0, 0.0]
def cc(m): cmd[0], cmd[1] = m.linear.x, m.angular.z
def oc(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    f.write('%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n' % (t, m.pose.pose.position.x, m.pose.pose.position.y,
            m.twist.twist.linear.x, m.twist.twist.angular.z, cmd[0], cmd[1]))
n.create_subscription(Odometry, '/odom', oc, 50); n.create_subscription(Twist, '/cmd_vel', cc, 50)
t0 = time.time()
try:
    while time.time() - t0 < float(sys.argv[2]): rclpy.spin_once(n, timeout_sec=0.2)
except Exception: pass
f.close()
