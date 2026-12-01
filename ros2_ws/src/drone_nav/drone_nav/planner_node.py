"""Planejador A* 3D + desvio de obstaculos lancados (DodgeController) + retorno ao ponto salvo.

Entra tambem: /drone/dynamic_obstacle_markers (MarkerArray: ADD = posicao medida, id estavel,
scale = diametro; DELETE = sumiu). Sai tambem: /drone/dodge_state (CRUISE|DODGE|RETURN),
/drone/dodge_viz (ancora, laranja). /drone/status = 'avoiding_obstacle' enquanto DODGE/RETURN.
Parametro threat_gravity: 0 para bolas em linha reta (obstacle_launcher_node), 9.81 para arco
balistico (thrower_node). Precisa ser igual ao do lancador em uso.
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray, Marker

from . import scene_config as cfg
from .drone_dynamics import DroneParams
from .dodge import CRUISE, DodgeController
from .planner3d import Planner3D, WaypointFollower, path_length

LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def _clamp_norm(v, limit):
    n = math.sqrt(sum(c * c for c in v))
    if n <= limit or n == 0.0:
        return list(v)
    return [c * limit / n for c in v]


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("goal_z", float(cfg.GOAL[2]))
        self.declare_parameter("lookahead", 2.0)
        self.declare_parameter("arrive_dist", 0.25)
        self.declare_parameter("arrive_speed", 0.30)
        self.declare_parameter("autostart", True)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("dynamic_obstacle_safety", 0.45)
        self.declare_parameter("dynamic_obstacle_timeout", 1.0)
        self.declare_parameter("avoidance_distance", 1.6)
        self.declare_parameter("threat_gravity", 0.0)
        self.declare_parameter("dodge_margin", 0.25)

        self.frame = self.get_parameter("frame_id").value
        self.lookahead = float(self.get_parameter("lookahead").value)
        self.arrive_dist = float(self.get_parameter("arrive_dist").value)
        self.arrive_speed = float(self.get_parameter("arrive_speed").value)
        self.dynamic_safety = float(self.get_parameter("dynamic_obstacle_safety").value)
        self.obstacle_timeout = float(self.get_parameter("dynamic_obstacle_timeout").value)
        self.avoidance_distance = float(self.get_parameter("avoidance_distance").value)
        self.params = DroneParams()

        self.planner = Planner3D(
            cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION,
            drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY,
        )
        for _, obstacle in cfg.OBSTACLES:
            self.planner.add_obstacle(obstacle)

        self.pos = None
        self.velocity = (0.0, 0.0, 0.0)
        self.speed = 0.0
        self.goal = None
        self.follower = None
        self.arrived = False
        self.pending_goal = tuple(cfg.GOAL) if self.get_parameter("autostart").value else None

        self.dodge = DodgeController(
            self.planner, self.params, margin=float(self.get_parameter("dodge_margin").value),
            gravity=float(self.get_parameter("threat_gravity").value))
        self._last_dodge_state = None
        self._last_target = None
        self._status_restore_at = None
        self._warned_dup = False
        self.avoidance_state = "following"
        self.active_threat_id = None

        self.cmd_pub = self.create_publisher(Twist, "/drone/cmd_vel", 10)
        self.path_pub = self.create_publisher(Path, "/drone/planned_path", LATCHED)
        self.target_pub = self.create_publisher(PointStamped, "/drone/target", 10)
        self.status_pub = self.create_publisher(String, "/drone/status", LATCHED)
        self.create_subscription(Odometry, "/drone/odom", self._on_odom, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal_pose, 10)
        self.create_subscription(MarkerArray, "/drone/dynamic_obstacle_markers",
                                 self._on_dynamic_obstacles, 10)
        self.dodge_pub = self.create_publisher(String, "/drone/dodge_state", LATCHED)
        self.viz_pub = self.create_publisher(MarkerArray, "/drone/dodge_viz", 10)
        self.create_timer(2.0, self._check_odom_publishers)

        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._control)
        self._status("waiting_for_odom")
        self.get_logger().info("planner_node pronto; desvio dinamico habilitado")

    # ------------------------------------------------------------------ entradas
    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.pos = (float(p.x), float(p.y), float(p.z))
        self.velocity = (float(v.x), float(v.y), float(v.z))
        self.speed = math.sqrt(sum(c * c for c in self.velocity))

    def _on_goal_pose(self, msg: PoseStamped):
        z = float(self.get_parameter("goal_z").value)
        gz = msg.pose.position.z if abs(msg.pose.position.z) > 1e-3 else z
        candidate = (float(msg.pose.position.x), float(msg.pose.position.y), float(gz))
        m = self.planner.margin
        lo, hi = self.planner.lo, self.planner.hi
        near_wall = any(not (lo[k] + m <= candidate[k] <= hi[k] - m) for k in range(3))
        if near_wall or not self.planner.is_free(candidate):
            self.get_logger().warn(
                f"Objetivo do RViz rejeitado: {candidate}. Destino anterior preservado."
            )
            self._status("invalid_goal")
            self._status_restore_at = self.get_clock().now().nanoseconds * 1e-9 + 2.0
            return
        self.pending_goal = candidate
        self.get_logger().info(f"Novo objetivo valido recebido: {self.pending_goal}")

    def _on_dynamic_obstacles(self, msg: MarkerArray):
        t = self.get_clock().now().nanoseconds * 1e-9
        items = []
        for m in msg.markers:
            if m.action == Marker.DELETE:
                self.dodge.tracker.drop(int(m.id))
            elif m.action == Marker.ADD:
                radius = max(m.scale.x, m.scale.y, m.scale.z) * 0.5
                if radius > 0.0:
                    items.append((int(m.id), (float(m.pose.position.x), float(m.pose.position.y),
                                              float(m.pose.position.z)), float(radius)))
        self.dodge.observe(t, items)

    def _check_odom_publishers(self):
        n = self.count_publishers("/drone/odom")
        if n > 1 and not self._warned_dup:
            self._warned_dup = True
            self.get_logger().error(
                f"{n} nos publicando /drone/odom! Provavel drone_sim_node duplicado "
                "(rode: pkill -f drone_sim_node e suba de novo).")
        elif n <= 1:
            self._warned_dup = False

    # ------------------------------------------------------------------ planejamento
    def _status(self, text: str):
        self.status_pub.publish(String(data=text))

    def _plan(self, goal):
        self._status("planning")
        self.get_logger().info(
            f"planejando de {tuple(round(c, 2) for c in self.pos)} ate {goal} ..."
        )
        try:
            path = self.planner.plan(self.pos, goal)
        except ValueError as exc:
            self.get_logger().error(f"inicio/objetivo invalido: {exc}")
            self._status("invalid_goal")
            self.follower = None
            return
        if path is None:
            self.get_logger().error("nenhum caminho encontrado")
            self._status("no_path")
            self.follower = None
            return
        self.goal = tuple(goal)
        self._last_target = None
        if self.dodge.state != CRUISE or self.dodge.anchor is not None:
            self.dodge.reset()                   # rota nova: nao tentar voltar a ancora antiga
            self._last_dodge_state = CRUISE
            self.dodge_pub.publish(String(data=CRUISE))
            self._publish_anchor()
        self.follower = WaypointFollower(path, lookahead=self.lookahead,
                                         arrive_tol=self.arrive_dist)
        self.arrived = False
        self.avoidance_state = "following"
        self.active_threat_id = None
        self._publish_path(path)
        self.get_logger().info(f"caminho com {len(path)} waypoints, {path_length(path):.1f} m")
        self._status("flying")

    def _publish_path(self, path):
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for point in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = point
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    # ------------------------------------------------------------------ controle
    def _control(self):
        if self.pos is None:
            return
        if self.pending_goal is not None:
            goal, self.pending_goal = self.pending_goal, None
            self._plan(goal)
        elif (self._status_restore_at is not None
              and self.get_clock().now().nanoseconds * 1e-9 >= self._status_restore_at):
            self._status_restore_at = None
            if self.follower is not None and self.avoidance_state == "following":
                self._status("arrived" if self.arrived else "flying")

        v_nom = [0.0, 0.0, 0.0]
        if self.follower is not None and not self.arrived:
            # Em CRUISE a rota guia. Durante DODGE/RETURN o alvo congela (a ancora manda).
            if self.dodge.state == CRUISE or self._last_target is None:
                self._last_target = self.follower.target(self.pos)
            target = self._last_target
            err = [target[k] - self.pos[k] for k in range(3)]
            v_nom = _clamp_norm([self.params.kp * e for e in err], self.params.max_speed)
            target_msg = PointStamped()
            target_msg.header.frame_id = self.frame
            target_msg.header.stamp = self.get_clock().now().to_msg()
            target_msg.point.x, target_msg.point.y, target_msg.point.z = target
            self.target_pub.publish(target_msg)

        t = self.get_clock().now().nanoseconds * 1e-9
        v, dstate = self.dodge.update(t, self.pos, self.velocity, v_nom)
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = v

        if dstate != self._last_dodge_state:
            self._last_dodge_state = dstate
            self.dodge_pub.publish(String(data=dstate))
            self._publish_anchor()
            if dstate == CRUISE:
                self.avoidance_state = "following"
                self.get_logger().info("voltou ao ponto de antes do desvio; retomando a rota")
                if self.follower is not None and not self.arrived:
                    self._status("flying")
            else:
                self.avoidance_state = "avoiding"
                self.get_logger().warn(f"desvio: {dstate}")
                self._status("avoiding_obstacle")

        if (dstate == CRUISE and self.follower is not None and not self.arrived
                and self.goal is not None and math.dist(self.pos, self.goal) < self.arrive_dist
                and self.speed < self.arrive_speed):
            self.arrived = True
            cmd = Twist()
            self._status("arrived")
            self.get_logger().info("chegou ao objetivo")
        self.cmd_pub.publish(cmd)

    def _publish_anchor(self):
        arr = MarkerArray()
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id, m.type = "dodge_anchor", 0, Marker.SPHERE
        if self.dodge.anchor is None:
            m.action = Marker.DELETE
        else:
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = self.dodge.anchor
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.3
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.5, 0.0, 0.9
        arr.markers.append(m)
        self.viz_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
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
