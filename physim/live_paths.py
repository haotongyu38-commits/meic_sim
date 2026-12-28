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


def support_points(route, window):
    """Cell centres in map coordinates. Unknown and hazard cells are projected onto the nominal grade."""
    import math
    for s,row,z in zip(window["s"],window["cells"],window["z"]):
        for j,status in enumerate(row):
            y=(j-3.5)*route.limit/4
            xy=route.origin[:2]+route.axes.T @ [s,y]
            h=z[j] if status==1 and math.isfinite(z[j]) else route.surface(s)
            yield float(xy[0]),float(xy[1]),float(h)+.025,status


class LivePaths:
    def __init__(self,route,judge=False):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from nav_msgs.msg import Path
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Header
        from .br_ros import Publisher
        from visualization_msgs.msg import Marker
        self.route=route
        self.rclpy = rclpy
        self.path, self.terrain, self.center = plans(route)
        self.source = Publisher(display=True)
        self.header = Header(frame_id=route.frame)
        self.estimate = Path(header=self.header)
        self.actual = Path(header=self.header) if judge else None
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        types = dict(astar=Path,center=Path,estimate=Path,terrain=PointCloud2,scan=PointCloud2,support=Marker)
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
        window=f.get("support_window")
        if window:
            from geometry_msgs.msg import Point
            from std_msgs.msg import ColorRGBA
            from visualization_msgs.msg import Marker
            m=Marker(header=self.header,ns="safety",id=0,type=Marker.CUBE_LIST)
            m.pose.orientation.w=1.
            m.scale.x=m.scale.y=float(min(window["ds"],self.route.limit/4)*.86)
            m.scale.z=.012
            m.color.a=1.
            colors=[ColorRGBA(r=r,g=g,b=b,a=.85) for r,g,b in
                    ((.93,.63,.14),(.18,.86,.6),(1.,.14,.19))]
            for x,y,z,status in support_points(self.route,window):
                m.points.append(Point(x=x,y=y,z=z))
                m.colors.append(colors[status])
            if not m.points:
                m.action=Marker.DELETE
            self.pub["support"].publish(m)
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
