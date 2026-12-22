"""Actual ROS 2 node/message transport smoke; run after package build."""
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from indoor_nav_lab.ros_node import PlannerNode
rclpy.init()
planner=PlannerNode()
node=Node("nav_smoke")
executor=SingleThreadedExecutor()
executor.add_node(planner);executor.add_node(node)
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
               reliability=ReliabilityPolicy.RELIABLE)
mp=node.create_publisher(OccupancyGrid,'map',qos)
pp=node.create_publisher(PoseStamped,'planner_pose',10)
gp=node.create_publisher(PoseStamped,'planner_goal',10)
paths=[];states=[]
node.create_subscription(Path,'research_path',lambda msg:paths.append(msg),10)
node.create_subscription(String,'planner_status',lambda msg:states.append(msg.data),10)
m=OccupancyGrid();m.header.frame_id="map"
m.info.width=7;m.info.height=7;m.info.resolution=1.0;m.info.origin.orientation.w=1.0
m.data=[0]*49
p=PoseStamped();p.header.frame_id="map";p.pose.position.x=2.5;p.pose.position.y=2.5;p.pose.orientation.w=1.0
g=PoseStamped();g.header.frame_id="map";g.pose.position.x=4.5;g.pose.position.y=2.5;g.pose.orientation.w=1.0
try:
    end=time.monotonic()+12
    while time.monotonic()<end:
        mp.publish(m);pp.publish(p);gp.publish(g)
        executor.spin_once(timeout_sec=0.1)
        if paths and len(paths[-1].poses)==3 and states and states[-1]=='route':
            break
    else: raise AssertionError('No valid three-cell path')
    assert paths[-1].header.frame_id=="map"
    assert paths[-1].poses[-1].pose.position.x==4.5
    end=time.monotonic()+5
    while time.monotonic()<end:
        mp.publish(m)
        executor.spin_once(timeout_sec=0.1)
        if paths and not paths[-1].poses and states and states[-1]=='stale_input':
            break
    else: raise AssertionError('No stale-pose empty path')
    print("ROS2 path and stale pose smoke passed")
finally:
    executor.shutdown();planner.destroy_node();node.destroy_node();rclpy.shutdown()
