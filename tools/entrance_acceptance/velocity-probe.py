import json,sys,threading,time
from pathlib import Path
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
rospy.init_node('entrance_velocity_probe',anonymous=True)
f=open(Path(sys.argv[1])/'velocity.jsonl','w',buffering=1)
lock=threading.Lock()
def record(k,v):
 with lock: f.write(json.dumps({'t':rospy.get_time(),'wall':time.time(),k:v})+'\n')
def cmd(m): record('cmd',[m.linear.x,m.linear.y,m.angular.z])
def odom(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation
 record('pose',[p.x,p.y,q.z,q.w])
subs=[rospy.Subscriber('/cmd_vel',Twist,cmd,queue_size=100),rospy.Subscriber('/odom',Odometry,odom,queue_size=100),rospy.Subscriber('/sim_collab/status',String,lambda m:record('status',m.data),queue_size=100)]
rospy.spin()
