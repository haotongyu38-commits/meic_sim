"""Publish live diagnostics only. Never supply control commands or map TF."""
from .field_consistency import collision_mjc, ray_height, is_obstacle
from .terrain_plan import plan_ramp_lane


def plans(route):
    model,data = collision_mjc()
    def height(x,y):
        z,name = ray_height(model,data,x,-y)
        return None if is_obstacle(name) else z
    astar, terrain = plan_ramp_lane(route,height)
    return astar, terrain, [p[:3] for p in route.path()]


class LivePaths:
    def __init__(self,route,judge=False):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from nav_msgs.msg import Path
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Header
        from .br_ros import Publisher
        self.rclpy = rclpy
        self.path, self.terrain, self.center = plans(route)
        self.source = Publisher(display=True)
        self.header = Header(frame_id=route.frame)
        self.estimate = Path(header=self.header)
        self.actual = Path(header=self.header) if judge else None
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        types = dict(astar=Path,center=Path,estimate=Path,terrain=PointCloud2,scan=PointCloud2)
        if judge:
            types["actual"]=Path
        self.pub = {key:self.source.node.create_publisher(cls,"/meic/debug/"+key,qos)
                    for key,cls in types.items()}
        self.static_sent=False

    def pose(self, point):
        from geometry_msgs.msg import PoseStamped
        p=PoseStamped(header=self.header)
        p.pose.orientation.w=1.
        p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,point[:3])
        return p

    def update(self,f,ns):
        from builtin_interfaces.msg import Time
        from nav_msgs.msg import Path
        from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
        from std_msgs.msg import Header
        self.header=Header(frame_id=self.header.frame_id,stamp=Time(sec=ns//10**9,nanosec=ns%10**9))
        if not self.static_sent:
            for name,points in (("astar",self.path),("center",self.center)):
                self.pub[name].publish(Path(header=self.header,poses=[self.pose(p) for p in points]))
            self.pub["terrain"].publish(create_cloud_xyz32(self.header,self.terrain))
            self.static_sent=True
        self.estimate.header=self.header
        self.estimate.poses.append(self.pose(f["est"]))
        self.pub["estimate"].publish(self.estimate)
        if self.actual is not None:
            self.actual.header=self.header
            self.actual.poses.append(self.pose([f["x"],f["y"],f["z"]]))
            self.pub["actual"].publish(self.actual)
        if f["scan_cloud"] is not None:
            self.pub["scan"].publish(create_cloud_xyz32(self.header,f["scan_cloud"].tolist()))

    def idle(self):
        self.rclpy.spin_once(self.source.node,timeout_sec=0.)
