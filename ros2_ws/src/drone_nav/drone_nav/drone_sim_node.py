"""
drone_sim_node - Drone simplificado (massa pontual) que fecha o laco no RViz.

    entra : /drone/cmd_vel (geometry_msgs/Twist)  velocidade desejada, eixos do mapa
    sai   : /drone/odom    (nav_msgs/Odometry)
            /drone/trail   (nav_msgs/Path)        por onde o drone realmente voou
            TF  map -> base_link

Este e o no que sera SUBSTITUIDO quando formos para o Gazebo / Isaac Sim: la quem publica
/drone/odom e le o comando e o proprio simulador.

Parametros: frame_id, child_frame, rate_hz, cmd_timeout, start (lista x,y,z)
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from . import scene_config as cfg
from .drone_dynamics import PointMassDrone


def quat_from_rpy(roll_deg, pitch_deg, yaw_deg):
    """Quaternion (x, y, z, w) de R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    r, p, y = (math.radians(a) / 2.0 for a in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (
        sr * cp * cy - cr * sp * sy,   # x
        cr * sp * cy + sr * cp * sy,   # y
        cr * cp * sy - sr * sp * cy,   # z
        cr * cp * cy + sr * sp * sy,   # w
    )


def clearance(p):
    return min((o.distance(p) for _, o in cfg.OBSTACLES), default=float("inf"))


class DroneSimNode(Node):
    def __init__(self):
        super().__init__("drone_sim_node")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("child_frame", "base_link")
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("start", [float(c) for c in cfg.START])

        self.frame = self.get_parameter("frame_id").value
        self.child = self.get_parameter("child_frame").value
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)

        self.drone = PointMassDrone(list(self.get_parameter("start").value))
        self.v_cmd = [0.0, 0.0, 0.0]
        self.t_cmd = None
        self.warned_collision = False
        self.warned_bounds = False

        self.trail = Path()
        self.trail.header.frame_id = self.frame

        self.odom_pub = self.create_publisher(Odometry, "/drone/odom", 10)
        self.trail_pub = self.create_publisher(Path, "/drone/trail", 10)
        self.tf_pub = TransformBroadcaster(self)
        self.create_subscription(Twist, "/drone/cmd_vel", self._on_cmd, 10)

        self.create_timer(self.dt, self._step)
        self.create_timer(0.2, self._publish_trail)
        self.get_logger().info(f"drone_sim_node pronto em {tuple(self.drone.pos)}")

    def _on_cmd(self, msg: Twist):
        self.v_cmd = [msg.linear.x, msg.linear.y, msg.linear.z]
        self.t_cmd = self.get_clock().now()

    def _step(self):
        now = self.get_clock().now()
        stale = self.t_cmd is None or (now - self.t_cmd).nanoseconds * 1e-9 > self.cmd_timeout
        self.drone.step_velocity([0.0, 0.0, 0.0] if stale else self.v_cmd, self.dt)

        # chao e colisoes: avisa (nao muda o voo; o planejador deve evitar)
        if self.drone.pos[2] < 0.0:
            self.drone.pos[2] = 0.0
            if self.drone.vel[2] < 0.0:
                self.drone.vel[2] = 0.0
        if clearance(tuple(self.drone.pos)) <= cfg.DRONE_RADIUS and not self.warned_collision:
            self.get_logger().warn("COLISAO: o drone encostou num obstaculo")
            self.warned_collision = True

        for k in range(3):                       # fisica simples: parede invisivel nos limites do mapa
            lo, hi = cfg.BOUNDS_MIN[k], cfg.BOUNDS_MAX[k]
            if self.drone.pos[k] < lo or self.drone.pos[k] > hi:
                self.drone.pos[k] = min(max(self.drone.pos[k], lo), hi)
                self.drone.vel[k] = 0.0
                if not self.warned_bounds:
                    self.get_logger().warn("drone encostou no limite do mapa (posicao limitada; "
                                           "se voltar a aparecer sem desvio, ha 2 drone_sim_node rodando?)")
                    self.warned_bounds = True

        stamp = now.to_msg()
        roll, pitch, yaw = self.drone.attitude_deg()
        qx, qy, qz, qw = quat_from_rpy(roll, pitch, yaw)
        px, py, pz = self.drone.pos

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame
        odom.child_frame_id = self.child
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = px, py, pz
        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y = qx, qy
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = self.drone.vel
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.frame
        tf.child_frame_id = self.child
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = px, py, pz
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self.tf_pub.sendTransform(tf)

        # trilha: um ponto a cada 10 cm
        if not self.trail.poses or math.dist(
                (px, py, pz),
                (self.trail.poses[-1].pose.position.x,
                 self.trail.poses[-1].pose.position.y,
                 self.trail.poses[-1].pose.position.z)) > 0.1:
            ps = PoseStamped()
            ps.header.frame_id = self.frame
            ps.header.stamp = stamp
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = px, py, pz
            ps.pose.orientation.w = 1.0
            self.trail.poses.append(ps)
            if len(self.trail.poses) > 5000:
                self.trail.poses = self.trail.poses[-5000:]

    def _publish_trail(self):
        self.trail.header.stamp = self.get_clock().now().to_msg()
        self.trail_pub.publish(self.trail)


def main(args=None):
    rclpy.init(args=args)
    node = DroneSimNode()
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
