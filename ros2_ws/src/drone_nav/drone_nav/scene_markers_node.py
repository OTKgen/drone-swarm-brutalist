"""
scene_markers_node - Desenha o cenario no RViz (obstaculos, chao, inicio/fim) e o modelo do drone.

    /drone/scene  (visualization_msgs/MarkerArray, frame 'map')       cenario fixo
    /drone/model  (visualization_msgs/MarkerArray, frame 'base_link') drone, acompanha o TF

Os obstaculos vem de scene_config.py (os mesmos que o planejador usa).
"""
import os

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from . import scene_config as cfg
from .planner3d import Box, Sphere

LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def _marker(frame, ns, mid, mtype, center, scale, rgba, frame_locked=False):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in center)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
    m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
    m.frame_locked = frame_locked
    return m


class SceneMarkersNode(Node):
    def __init__(self):
        super().__init__("scene_markers_node")
        self.declare_parameter("frame_id", "map")
        self.frame = self.get_parameter("frame_id").value
        self.scene_pub = self.create_publisher(MarkerArray, "/drone/scene", LATCHED)
        self.model_pub = self.create_publisher(MarkerArray, "/drone/model", 10)
        self.scene = self._build_scene()
        self.model = self._build_model()
        self.create_timer(1.0, self._publish)
        self._publish()

    @staticmethod
    def _box_color(i, obs):
        """Mapa brutalista: concreto, mais escuro embaixo e mais claro no alto, com variacao por bloco.
        Outros mapas: laranja de sempre."""
        if os.environ.get("DRONE_MAP", "") != "brutalista":
            return (0.80, 0.35, 0.25, 0.9)
        top = obs.hi[2] / max(cfg.BOUNDS_MAX[2], 1.0)
        g = 0.42 + 0.30 * top + 0.05 * (((i * 37) % 7) / 6.0 - 0.5)
        return (g, g * 0.98, g * 0.94, 1.0)

    def _build_scene(self):
        arr = MarkerArray()
        lo, hi = cfg.BOUNDS_MIN, cfg.BOUNDS_MAX
        arr.markers.append(_marker(
            self.frame, "ground", 0, Marker.CUBE,
            ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2] - 0.05),
            (hi[0] - lo[0] + 4, hi[1] - lo[1] + 4, 0.1),
            (0.30, 0.31, 0.30, 1.0) if os.environ.get("DRONE_MAP", "") == "brutalista" else (0.55, 0.58, 0.55, 1.0)))
        for i, (_, obs) in enumerate(cfg.OBSTACLES):
            if isinstance(obs, Box):
                center = tuple((obs.lo[k] + obs.hi[k]) / 2 for k in range(3))
                dims = tuple(obs.hi[k] - obs.lo[k] for k in range(3))
                arr.markers.append(_marker(self.frame, "obstacles", i, Marker.CUBE,
                                           center, dims, self._box_color(i, obs)))
            elif isinstance(obs, Sphere):
                d = 2 * obs.radius
                arr.markers.append(_marker(self.frame, "obstacles", i, Marker.SPHERE,
                                           obs.center, (d, d, d), (0.90, 0.60, 0.20, 0.9)))
        arr.markers.append(_marker(self.frame, "points", 0, Marker.SPHERE, cfg.START,
                                   (0.5, 0.5, 0.5), (0.1, 0.8, 0.2, 1.0)))
        arr.markers.append(_marker(self.frame, "points", 1, Marker.SPHERE, cfg.GOAL,
                                   (0.5, 0.5, 0.5), (0.9, 0.1, 0.1, 1.0)))
        return arr

    def _build_model(self):
        arr = MarkerArray()
        f = "base_link"
        arr.markers.append(_marker(f, "drone", 0, Marker.CUBE, (0, 0, 0),
                                   (0.26, 0.16, 0.07), (0.15, 0.15, 0.18, 1.0), True))
        arr.markers.append(_marker(f, "drone", 1, Marker.CUBE, (0.15, 0, 0),
                                   (0.06, 0.12, 0.05), (0.9, 0.15, 0.15, 1.0), True))   # nariz
        arr.markers.append(_marker(f, "drone", 11, Marker.CUBE, cfg.CAMERA_OFFSET,
                                   (0.10, 0.10, 0.06), (0.15, 0.65, 0.95, 1.0), True))  # camera superior
        a = 0.25
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):
            arr.markers.append(_marker(f, "drone", 2 + i, Marker.CYLINDER, (sx * a, sy * a, 0.05),
                                       (0.22, 0.22, 0.01), (0.55, 0.65, 0.8, 1.0), True))
        # bracos: duas barras em X (usando LINE_LIST)
        line = Marker()
        line.header.frame_id = f
        line.ns, line.id, line.type, line.action = "drone", 10, Marker.LINE_LIST, Marker.ADD
        line.scale.x = 0.03
        line.color.r = line.color.g = line.color.b = 0.2
        line.color.a = 1.0
        line.pose.orientation.w = 1.0
        line.frame_locked = True
        for sx, sy in ((1, 1), (1, -1)):
            for sign in (1, -1):
                p = Point()
                p.x, p.y, p.z = sign * sx * a, sign * sy * a, 0.0
                line.points.append(p)
        arr.markers.append(line)
        return arr

    def _publish(self):
        now = self.get_clock().now().to_msg()
        for m in self.scene.markers:
            m.header.stamp = now
        for m in self.model.markers:
            m.header.stamp = now
        self.scene_pub.publish(self.scene)
        self.model_pub.publish(self.model)


def main(args=None):
    rclpy.init(args=args)
    node = SceneMarkersNode()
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
