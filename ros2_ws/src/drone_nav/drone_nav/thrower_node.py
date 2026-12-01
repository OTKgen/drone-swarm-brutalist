"""
thrower_node - Lanca bolas contra o drone (simulacao de objetos arremessados).

    entra : /drone/odom    (nav_msgs/Odometry)       para mirar
    sai   : /drone/dynamic_obstacle_markers (MarkerArray) mesmo formato do obstacle_launcher_node:
            ns='dynamic_obstacles', SPHERE, scale = diametro, id estavel, DELETE quando a bola some.
            Diferenca: arco balistico (gravidade). Use planner_node com threat_gravity:=9.81.
            /drone/threat_stats (std_msgs/String) 'lancadas=N acertos=M' (latched)

O RViz mostra /drone/threats direto (bolas vermelhas). Quem desvia e o planner_node.
Liga/desliga: ros2 topic pub --once /drone/throw_enable std_msgs/msg/Bool "{data: false}"
Ritmo: so lanca com nenhuma bola em voo e drone em CRUISE ha rest_time s (wait_for_return).
Parametros: enabled, period (so se wait_for_return=false), start_delay, rest_time, speed_min, speed_max, dist_min,
dist_max, ball_radius, seed, enabled, pos_noise (m, ruido da "medida" publicada), gravity
"""
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from . import scene_config as cfg
from .threats import ThrowGate, Thrower

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class ThrowerNode(Node):
    def __init__(self):
        super().__init__("thrower_node")
        self.declare_parameter("enabled", True)
        self.declare_parameter("period", 2.5)
        self.declare_parameter("start_delay", 3.0)
        self.declare_parameter("speed_min", 6.0)
        self.declare_parameter("speed_max", 9.0)
        self.declare_parameter("dist_min", 9.0)
        self.declare_parameter("dist_max", 14.0)
        self.declare_parameter("ball_radius", 0.15)
        self.declare_parameter("seed", 1)
        self.declare_parameter("pos_noise", 0.02)
        self.declare_parameter("gravity", 9.81)
        self.declare_parameter("wait_for_return", True)
        self.declare_parameter("rest_time", 1.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.enabled = bool(g("enabled"))
        self.period = float(g("period"))
        self.noise = float(g("pos_noise"))
        self.rng = random.Random(int(g("seed")) + 1000)
        self.thrower = Thrower(
            cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, [o for _, o in cfg.OBSTACLES],
            drone_radius=cfg.DRONE_RADIUS, radius=float(g("ball_radius")),
            speed_range=(float(g("speed_min")), float(g("speed_max"))),
            dist_range=(float(g("dist_min")), float(g("dist_max"))), seed=int(g("seed")),
            gravity=float(g("gravity")))

        self.dodge_state = "CRUISE"
        self.gate = ThrowGate(rest_time=float(g("rest_time")), start_delay=float(g("start_delay")),
                              wait_for_return=bool(g("wait_for_return")), interval=self.period)
        self.pos = None
        self.vel = (0.0, 0.0, 0.0)
        self.t_prev = None
        self.start_delay = float(g("start_delay"))
        self.pub = self.create_publisher(MarkerArray, "/drone/dynamic_obstacle_markers", 10)
        self._shown = set()
        self.stats_pub = self.create_publisher(String, "/drone/threat_stats", LATCHED)
        self.create_subscription(Odometry, "/drone/odom", self._on_odom, 10)
        self.create_subscription(Bool, "/drone/throw_enable", self._on_enable, 10)
        self.create_subscription(String, "/drone/dodge_state", self._on_dodge_state, LATCHED)
        self.create_timer(1.0 / 30.0, self._tick)
        self._last_stats = None
        self.get_logger().info("thrower_node pronto; espera /drone/odom")

    def _on_odom(self, msg):
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.pos, self.vel = (p.x, p.y, p.z), (v.x, v.y, v.z)

    def _on_enable(self, msg):
        self.enabled = bool(msg.data)
        self.gate.reset()
        if not self.enabled:
            self.thrower.balls = []
        self.get_logger().info("lancamento " + ("LIGADO" if self.enabled else "DESLIGADO"))

    def _on_dodge_state(self, msg):
        self.dodge_state = msg.data

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        if self.pos is None:
            return
        t = self._now()
        if self.t_prev is None:
            self.t_prev = t
        if self.gate.update(t, self.enabled, self.dodge_state, len(self.thrower.balls)):
            b = self.thrower.throw(t, self.pos, self.vel)
            if b is not None:
                self.get_logger().info(
                    f"bola {b.ident} lancada a {sum(c * c for c in b.v0) ** 0.5:.1f} m/s")
        hits = self.thrower.hits
        self.thrower.step(t, self.t_prev, self.pos)
        if self.thrower.hits > hits:
            self.get_logger().warn("BOLA ATINGIU O DRONE")
        self.t_prev = t

        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        alive = set()
        for b in self.thrower.balls:
            alive.add(b.ident)
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns, m.id, m.type, m.action = "dynamic_obstacles", b.ident, Marker.SPHERE, Marker.ADD
            x, y, z = (c + self.rng.gauss(0.0, self.noise) for c in b.pos(t))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2.0 * b.radius
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.1, 1.0
            arr.markers.append(m)
        for ident in self._shown - alive:
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns, m.id, m.action = "dynamic_obstacles", ident, Marker.DELETE
            arr.markers.append(m)
        self._shown = alive
        if arr.markers:
            self.pub.publish(arr)

        stats = f"lancadas={self.thrower.throws} acertos={self.thrower.hits}"
        if stats != self._last_stats:
            self._last_stats = stats
            self.stats_pub.publish(String(data=stats))


def main(args=None):
    rclpy.init(args=args)
    node = ThrowerNode()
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
