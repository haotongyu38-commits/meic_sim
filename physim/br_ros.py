"""Optional ROS 2 output only. No pose, truth cloud or command authority."""
import rclpy
from builtin_interfaces.msg import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import Header
from .sensor_extrinsics import load_sensor_extrinsics


class Publisher:
    def __init__(self, *, display=False):
        try:
            from livox_ros_driver2.msg import CustomMsg, CustomPoint
        except ImportError:
            if not display:
                raise
            CustomMsg = CustomPoint = None
        self.cloud_type, self.point_type = CustomMsg, CustomPoint
        camera_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL) if display else 5
        rclpy.init(args=[])
        self.node = rclpy.create_node("br_sensor_source")
        pub = self.node.create_publisher
        self.clock = pub(Clock, "/clock", 1)
        self.rgb = pub(Image, "/camera/front/color/image_raw", camera_qos)
        self.depth = pub(Image, "/camera/front/aligned_depth_to_color/image_raw", camera_qos)
        self.info = pub(CameraInfo, "/camera/front/color/camera_info", camera_qos)
        self.imu = pub(Imu, "/livox/imu", 100)
        self.lidar = pub(CustomMsg, "/livox/lidar", 10) if CustomMsg else None
        if not self.lidar:
            self.node.get_logger().warning("livox_ros_driver2 unavailable: no CustomMsg output")
        ext = load_sensor_extrinsics()
        self.frames = dict(camera=ext["cameras"]["d455_848x480"]["frame"],
                           lidar=ext["lidar"]["frame"], imu=ext["imu"]["frame"])

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def __call__(self, kind, ns, data):
        stamp = Time(sec=ns//10**9, nanosec=ns%10**9)
        if kind == "clock":
            self.clock.publish(Clock(clock=stamp))
            rclpy.spin_once(self.node, timeout_sec=0.)
            return
        header = Header(stamp=stamp, frame_id=self.frames[kind])
        if kind == "camera":
            fx, fy, cx, cy = map(float, data["K"])
            h, w = data["depth_mm"].shape
            self.info.publish(CameraInfo(header=header, height=h, width=w, distortion_model="plumb_bob",
                d=[0.]*5, k=[fx,0.,cx,0.,fy,cy,0.,0.,1.], r=[1.,0.,0.,0.,1.,0.,0.,0.,1.],
                p=[fx,0.,cx,0.,0.,fy,cy,0.,0.,0.,1.,0.]))
            for pub, key, enc in [(self.rgb,"rgb","rgb8"),(self.depth,"depth_mm","16UC1")]:
                a = data[key]
                pub.publish(Image(header=header, height=h, width=w, encoding=enc,
                                  step=a.nbytes//h, data=a.tobytes()))
        elif kind == "imu":
            msg = Imu(header=header)
            msg.orientation_covariance[0] = -1.
            for v, key in [(msg.angular_velocity,"gyro"),(msg.linear_acceleration,"accel")]:
                v.x, v.y, v.z = map(float, data[key])
            self.imu.publish(msg)
        elif kind == "lidar" and self.lidar is not None:
            msg = self.cloud_type(header=header, timebase=ns)
            for xyz, t in zip(data["xyz"], data["offset_ns"]):
                x, y, z = map(float, xyz)
                msg.points.append(self.point_type(x=x, y=y, z=z, offset_time=int(t),
                                              reflectivity=100, tag=0x10, line=0))
            msg.point_num = len(msg.points)
            self.lidar.publish(msg)
