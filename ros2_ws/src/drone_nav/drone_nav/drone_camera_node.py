"""Camera RGB simulada no topo do drone, com imagem e CameraInfo ROS.

    entra : /drone/odom (nav_msgs/Odometry)
    sai   : /drone/camera/image_raw   (sensor_msgs/Image, rgb8)   so se houver assinante
            /drone/camera/camera_info (sensor_msgs/CameraInfo)    so se houver assinante
            TF estatico base_link -> camera_optical_frame (publicado uma vez)

A imagem e o CameraInfo levam o carimbo de tempo do odom usado para renderizar. O
renderizador e Python puro (lento): sem ninguem assinando, o no nao renderiza nada.

Parametros: width, height, horizontal_fov_deg, rate_hz, base_frame, optical_frame
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from . import scene_config as cfg
from .camera_render import OPTICAL_FROM_BODY_QUAT, check_params, intrinsics, render_rgb


class DroneCameraNode(Node):
    def __init__(self):
        super().__init__("drone_camera_node")
        self.declare_parameter("width", 80)
        self.declare_parameter("height", 60)
        self.declare_parameter("horizontal_fov_deg", 90.0)
        self.declare_parameter("rate_hz", 5.0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("optical_frame", "camera_optical_frame")
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fov = float(self.get_parameter("horizontal_fov_deg").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.optical_frame = str(self.get_parameter("optical_frame").value)
        hz = float(self.get_parameter("rate_hz").value)
        # falha logo na partida (e nao no primeiro quadro, dentro do timer)
        check_params(self.width, self.height, self.fov)
        if hz <= 0.0:
            raise ValueError("rate_hz deve ser positivo")

        self.pose = None   # (posicao, quaternion xyzw, carimbo de tempo do odom)
        self.image_pub = self.create_publisher(Image, "/drone/camera/image_raw", 10)
        self.info_pub = self.create_publisher(CameraInfo, "/drone/camera/camera_info", 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self._publish_static_tf()
        self.create_subscription(Odometry, "/drone/odom", self._on_odom, 10)
        self.create_timer(1.0 / hz, self._publish_frame)
        self.get_logger().info("camera simulada pronta; aguardando /drone/odom")

    def _publish_static_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.base_frame
        tf.child_frame_id = self.optical_frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = cfg.CAMERA_OFFSET
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = OPTICAL_FROM_BODY_QUAT
        self.static_tf.sendTransform(tf)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), msg.header.stamp)

    def _publish_frame(self):
        if self.pose is None:
            return
        want_image = self.image_pub.get_subscription_count() > 0
        want_info = self.info_pub.get_subscription_count() > 0
        if not (want_image or want_info):
            return   # ninguem assistindo: nao gasta CPU renderizando
        position, body_q, stamp = self.pose

        if want_image:
            rgb, _fx, _fy, _cx, _cy = render_rgb(
                self.width, self.height, self.fov, position, body_q)
            image = Image()
            image.header.stamp = stamp
            image.header.frame_id = self.optical_frame
            image.height, image.width = self.height, self.width
            image.encoding = "rgb8"
            image.is_bigendian = 0
            image.step = self.width * 3
            image.data = rgb
            self.image_pub.publish(image)

        if want_info:
            fx, fy, cx, cy = intrinsics(self.width, self.height, self.fov)
            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = self.optical_frame
            info.height, info.width = self.height, self.width
            info.distortion_model = "plumb_bob"
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            info.binning_x = info.binning_y = 0
            self.info_pub.publish(info)


def main(args=None):
    rclpy.init(args=args)
    node = DroneCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
