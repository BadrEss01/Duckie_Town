"""ROS 2 Jazzy adapter. Publishes a research Path, never commands a motor."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from .planner import plan_if_fresh

class PlannerNode(Node):
    def __init__(self):
        super().__init__('indoor_grid_planner')
        self.declare_parameter('map_timeout', 10.0)
        self.declare_parameter('pose_timeout', 1.0)
        self.declare_parameter('inflation_cells', 1)
        self.map_msg=self.pose=self.goal=None
        self.map_at=self.pose_at=0.0
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'map',self.on_map,qos)
        self.create_subscription(PoseStamped,'planner_pose',self.on_pose,10)
        self.create_subscription(PoseStamped,'planner_goal',self.on_goal,10)
        self.pub=self.create_publisher(Path,'research_path',10)
        self.state=self.create_publisher(String,'planner_status',10)
        self.create_timer(0.5,self.tick)

    def on_map(self,msg): self.map_msg=msg;self.map_at=time.monotonic()
    def on_pose(self,msg): self.pose=msg;self.pose_at=time.monotonic()
    def on_goal(self,msg): self.goal=msg

    def tick(self):
        path=Path()
        path.header.stamp=self.get_clock().now().to_msg()
        reason='missing_input'
        if self.map_msg:
            path.header.frame_id=self.map_msg.header.frame_id
        if self.map_msg and self.pose and self.goal:
            m,p,g=self.map_msg,self.pose,self.goal
            info=m.info
            o=info.origin
            reason='invalid_map_or_frame'
            if (m.header.frame_id and p.header.frame_id==g.header.frame_id==m.header.frame_id
                and math.isfinite(info.resolution) and info.resolution>0
                and info.width>0 and info.height>0 and len(m.data)==info.width*info.height
                and info.width*info.height<=40000
                and abs(o.orientation.x)<1e-6 and abs(o.orientation.y)<1e-6
                and abs(o.orientation.z)<1e-6 and abs(abs(o.orientation.w)-1)<1e-6):
                try:
                    def cell(pos):
                        return (math.floor((pos.x-o.position.x)/info.resolution),
                                math.floor((pos.y-o.position.y)/info.resolution))
                    grid=[list(m.data[i:i+info.width]) for i in range(0,len(m.data),info.width)]
                    now=time.monotonic()
                    mt=float(self.get_parameter('map_timeout').value)
                    pt=float(self.get_parameter('pose_timeout').value)
                    radius=int(self.get_parameter('inflation_cells').value)
                    if mt<=0 or pt<=0 or not 0<=radius<=5:
                        raise ValueError('invalid parameters')
                    cells,reason=plan_if_fresh(grid,cell(p.pose.position),cell(g.pose.position),
                                               (now-self.map_at)/mt,(now-self.pose_at)/pt,1.0,radius)
                    for x,y in cells:
                        s=PoseStamped()
                        s.header=path.header
                        s.pose.position.x=o.position.x+(x+0.5)*info.resolution
                        s.pose.position.y=o.position.y+(y+0.5)*info.resolution
                        s.pose.orientation.w=1.0
                        path.poses.append(s)
                except (ValueError,OverflowError,TypeError):
                    reason='invalid_input';path.poses=[]
        self.pub.publish(path)
        self.state.publish(String(data=reason))

def main():
    rclpy.init()
    node=PlannerNode()
    try: rclpy.spin(node)
    finally: node.destroy_node();rclpy.shutdown()
