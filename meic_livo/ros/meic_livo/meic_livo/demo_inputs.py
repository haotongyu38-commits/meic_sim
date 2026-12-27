"""Publish static synthetic towers with time-stamped TF for a sensor-free ROS smoke test."""
from array import array

from geometry_msgs.msg import TransformStamped
from meic_livo_msgs.msg import RobotState
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class Demo(Node):
    def __init__(self):
        super().__init__("demo_inputs")
        self.world = self.declare_parameter("world_frame", "map").value
        self.base = self.declare_parameter("base_frame", "base_link").value
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        optical = TransformStamped()
        optical.header.frame_id = self.base
        optical.child_frame_id = "front_color_optical_frame"
        optical.transform.translation.z = 0.45
        q = optical.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        self.static.sendTransform(optical)
        self.cloud = self.create_publisher(PointCloud2, "/cloud_registered", 2)
        self.rgb = self.create_publisher(Image, "/camera/front/color/image_raw", 2)
        self.depth = self.create_publisher(Image, "/camera/front/aligned_depth_to_color/image_raw", 2)
        self.info = self.create_publisher(CameraInfo, "/camera/front/color/camera_info", 2)
        self.state = self.create_publisher(RobotState, "/meic/robot_state", 2)
        self.create_timer(1 / 60, self.publish_tf)
        self.create_timer(1 / 30, self.publish_camera)
        self.create_timer(1 / 20, self.publish_lidar)

    def publish_tf(self):
        world = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.world)
        pose = TransformStamped(header=world, child_frame_id=self.base)
        pose.transform.rotation.w = 1.0
        self.tf.sendTransform(pose)

    def publish_camera(self):
        camera = Header(stamp=self.get_clock().now().to_msg(), frame_id="front_color_optical_frame")
        self.info.publish(CameraInfo(header=camera, width=160, height=120, distortion_model="plumb_bob",
                                    k=[100., 0., 80., 0., 100., 60., 0., 0., 1.]))
        image = np.full((120, 160, 3), [22, 32, 45], dtype=np.uint8)
        image[36:81, 70:90] = [38, 104, 236]
        image[59:81, 70:90] = [225, 63, 61]
        image[48:75, 39:57] = [225, 63, 61]
        image[64:75, 39:57] = [38, 104, 236]
        self.rgb.publish(Image(header=camera, width=160, height=120, encoding="rgb8",
                               step=480, data=array("B", image.tobytes())))
        z = np.full((120, 160), 4200, dtype="<u2")
        z[36:81, 70:90] = 2000
        z[48:75, 39:57] = 2800
        self.depth.publish(Image(header=camera, width=160, height=120, encoding="16UC1",
                                 step=320, data=array("B", z.tobytes())))
    def publish_lidar(self):
        world = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.world)
        y, h = np.meshgrid(np.linspace(-0.175, 0.175, 17), np.linspace(0.05, 0.9, 40))
        tower = np.column_stack((np.full(y.size, 2.0), y.ravel(), h.ravel()))
        y2, h2 = np.meshgrid(np.linspace(0.66, 1.11, 19), np.linspace(0.06, 0.76, 32))
        far_tower = np.column_stack((np.full(y2.size, 2.8), y2.ravel(), h2.ravel()))
        xyz = np.vstack((tower, far_tower)).astype("<f4")
        self.cloud.publish(PointCloud2(
            header=world, height=1, width=len(xyz), point_step=12, row_step=len(xyz)*12,
            fields=[PointField(name=axis, offset=i * 4, datatype=7, count=1)
                    for i, axis in enumerate("xyz")], is_dense=True,
            data=array("B", xyz.tobytes()),
        ))
        self.state.publish(RobotState(header=world, ready=True, remaining_s=150))


def main():
    rclpy.init()
    node = Demo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
