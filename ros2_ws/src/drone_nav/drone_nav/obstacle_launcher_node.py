"""Lanca esferas moveis em direcao ao drone para testar desvio dinamico no RViz.

Liga/desliga em tempo de execucao (a bola em voo some ao desligar):
    ros2 topic pub --once /drone/throw_enable std_msgs/msg/Bool "{data: false}"
    ros2 topic pub --once /drone/throw_enable std_msgs/msg/Bool "{data: true}"
Parametro inicial: enabled (true/false).

Ritmo (wait_for_return=true, padrao): so lanca a proxima bola quando nao ha bola em voo e o
drone voltou ao ponto de antes do desvio (/drone/dodge_state = CRUISE) ha `rest_time` s (1.0).
Primeiro lancamento: apos start_delay s. wait_for_return=false = uma bola a cada launch_interval.
"""
import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

from . import scene_config as cfg
from .threats import ThrowGate

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class ObstacleLauncherNode(Node):
    def __init__(self):
        super().__init__("obstacle_launcher_node")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("launch_interval", 3.0)
        self.declare_parameter("launch_speed", 4.0)
        self.declare_parameter("launch_distance", 5.0)
        self.declare_parameter("obstacle_radius", 0.35)
        self.declare_parameter("max_obstacles", 4)
        self.declare_parameter("seed", 7)
        self.declare_parameter("enabled", True)
        self.declare_parameter("wait_for_return", True)
        self.declare_parameter("rest_time", 1.0)
        self.declare_parameter("start_delay", 3.0)

        self.frame = str(self.get_parameter("frame_id").value)
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)
        self.launch_interval = float(self.get_parameter("launch_interval").value)
        self.launch_speed = float(self.get_parameter("launch_speed").value)
        self.launch_distance = float(self.get_parameter("launch_distance").value)
        self.radius = float(self.get_parameter("obstacle_radius").value)
        self.max_obstacles = int(self.get_parameter("max_obstacles").value)
        self.rng = random.Random(int(self.get_parameter("seed").value))

        self.enabled = bool(self.get_parameter("enabled").value)
        self.dodge_state = "CRUISE"
        self.gate = ThrowGate(rest_time=float(self.get_parameter("rest_time").value),
                              start_delay=float(self.get_parameter("start_delay").value),
                              wait_for_return=bool(self.get_parameter("wait_for_return").value),
                              interval=self.launch_interval)
        self.drone_pos = None
        self.last_launch = 0.0
        self.elapsed = 0.0
        self.next_id = 0
        self.active = {}
        self.deleted_ids = []
        self.marker_pub = self.create_publisher(MarkerArray, "/drone/dynamic_obstacle_markers", 10)
        self.collision_pub = self.create_publisher(String, "/drone/dynamic_collision", 10)
        self.create_subscription(Odometry, "/drone/odom", self._on_odom, 10)
        self.create_subscription(Bool, "/drone/throw_enable", self._on_enable, 10)
        self.create_subscription(String, "/drone/dodge_state", self._on_dodge_state, LATCHED)
        self.create_timer(self.dt, self._step)
        self.get_logger().info("lancador de obstaculos pronto")

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.drone_pos = (float(p.x), float(p.y), float(p.z))

    def _on_enable(self, msg):
        self.enabled = bool(msg.data)
        self.gate.reset()
        if not self.enabled:
            self.deleted_ids.extend(self.active.keys())
            self.active.clear()
        self.get_logger().info("lancamento " + ("LIGADO" if self.enabled else "DESLIGADO"))

    def _on_dodge_state(self, msg):
        self.dodge_state = msg.data

    def _spawn(self):
        if self.drone_pos is None or len(self.active) >= self.max_obstacles:
            return
        tx, ty, tz = self.drone_pos
        # Procura uma origem dentro do cenario, em volta da posicao atual.
        for _ in range(40):
            angle = self.rng.uniform(0.0, 2.0 * math.pi)
            sx = tx + self.launch_distance * math.cos(angle)
            sy = ty + self.launch_distance * math.sin(angle)
            sz = tz + self.rng.uniform(-0.35, 0.35)
            margin = self.radius + 0.1
            if (cfg.BOUNDS_MIN[0] + margin <= sx <= cfg.BOUNDS_MAX[0] - margin
                    and cfg.BOUNDS_MIN[1] + margin <= sy <= cfg.BOUNDS_MAX[1] - margin
                    and cfg.BOUNDS_MIN[2] + margin <= sz <= cfg.BOUNDS_MAX[2] - margin):
                start = (sx, sy, sz)
                break
        else:
            return

        delta = (tx - sx, ty - sy, tz - sz)
        norm = math.sqrt(sum(v * v for v in delta)) or 1.0
        velocity = tuple(v / norm * self.launch_speed for v in delta)
        obstacle_id = self.next_id
        self.next_id += 1
        self.active[obstacle_id] = {"position": list(start), "velocity": velocity, "age": 0.0}
        self.get_logger().info(f"obstaculo {obstacle_id} lancado em direcao ao drone")

    def _step(self):
        self.elapsed += self.dt
        if self.drone_pos is None:
            return
        if self.gate.update(self.elapsed, self.enabled, self.dodge_state, len(self.active)):
            self._spawn()

        for obstacle_id, state in list(self.active.items()):
            state["age"] += self.dt
            for axis in range(3):
                state["position"][axis] += state["velocity"][axis] * self.dt
            pos = tuple(state["position"])
            outside = not all(cfg.BOUNDS_MIN[k] <= pos[k] <= cfg.BOUNDS_MAX[k] for k in range(3))
            passed = state["age"] > 8.0
            collided = math.dist(pos, self.drone_pos) < self.radius + cfg.DRONE_RADIUS
            if collided:
                event = String(data=f"COLISAO com obstaculo dinamico {obstacle_id}")
                self.collision_pub.publish(event)
                self.get_logger().error(event.data)
            if outside or passed or collided:
                del self.active[obstacle_id]
                self.deleted_ids.append(obstacle_id)

        now = self.get_clock().now().to_msg()
        array = MarkerArray()
        for obstacle_id, state in self.active.items():
            marker = Marker()
            marker.header.frame_id = self.frame
            marker.header.stamp = now
            marker.ns = "dynamic_obstacles"
            marker.id = obstacle_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = state["position"]
            marker.pose.orientation.w = 1.0
            diameter = 2.0 * self.radius
            marker.scale.x = marker.scale.y = marker.scale.z = diameter
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.95, 0.05, 0.75, 0.95)
            array.markers.append(marker)
        for obstacle_id in self.deleted_ids:
            marker = Marker()
            marker.header.frame_id = self.frame
            marker.header.stamp = now
            marker.ns = "dynamic_obstacles"
            marker.id = obstacle_id
            marker.action = Marker.DELETE
            array.markers.append(marker)
        self.deleted_ids.clear()
        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleLauncherNode()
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
