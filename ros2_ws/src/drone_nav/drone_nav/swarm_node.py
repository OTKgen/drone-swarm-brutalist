"""
swarm_node - Enxame de N drones AO VIVO no RViz, com objetivo por clique.

Roda a simulacao do enxame (swarm.py: A* por drone + desvio de bolas + desvio entre drones)
e publica:
    TF  map -> drone0, drone1, ...                (pose de cada drone)
    /swarm/models   (MarkerArray, latched)   modelo 3D de cada drone, preso ao seu frame
    /swarm/balls    (MarkerArray)            bolas lancadas
    /swarm/paths    (MarkerArray)            rota de cada drone + esfera do objetivo
    /swarm/labels   (MarkerArray)            "D0", "D1"...; amarelo = selecionado; laranja = desviando
    /swarm/status   (std_msgs/String, JSON)  chegou, estado, desvios, colisoes

Comandos:
    /goal_pose              (PoseStamped)  botao "2D Goal Pose" do RViz -> drone SELECIONADO
    /swarm/select           (Int32)        0..N-1 escolhe um drone; -1 = todos em GRADE (padrao):
                                           D0 vai ao ponto pela rota do A*, os outros seguem a trilha
                                           dele numa grade (~1,6 m entre vizinhos; fecha em passagem estreita)
    /drone<i>/goal_pose     (PoseStamped)  manda o drone i direto
    /swarm/throw_enable     (Bool)         liga/desliga as bolas (comecam DESLIGADAS: throw:=false)
    /swarm/formation        (String)       "grade" (2 colunas), "fila" (1) ou "cols:N"; vale no proximo clique
    /swarm/stop             (Bool)         true = todos param onde estao (cancela a fila)

O "2D Goal Pose" do RViz publica z = 0. Com z < 0.5 o drone mantem a altura atual
(em fila: usa a altura do GOAL padrao). Para escolher a altura, publique pelo terminal.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from . import scene_config as cfg
from .dodge import CRUISE
from .swarm import SwarmMission

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
COLORS = [(0.95, 0.35, 0.25), (0.25, 0.70, 0.95), (0.45, 0.85, 0.35),
          (0.95, 0.80, 0.20), (0.75, 0.40, 0.90), (0.95, 0.55, 0.80)]
SUBSTEP = 0.02          # passo da fisica (s)
MAX_DT = 0.05           # se o computador atrasar, a simulacao fica em camera lenta em vez de pular


def quat_from_rpy(roll_deg, pitch_deg, yaw_deg):
    """Quaternion (x, y, z, w) de R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    r, p, y = (math.radians(a) / 2.0 for a in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def _marker(frame, ns, mid, mtype, center, scale, rgba, frame_locked=False, life=0.0):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, int(mid), mtype, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in center)
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
    m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
    m.frame_locked = frame_locked
    m.lifetime.sec = int(life)
    m.lifetime.nanosec = int((life - int(life)) * 1e9)
    return m


class SwarmNode(Node):
    def __init__(self):
        super().__init__("swarm_node")
        self.declare_parameter("n", 3)
        self.declare_parameter("seed", 1)
        self.declare_parameter("throw", False)
        self.declare_parameter("hold", True)       # True: drones esperam parados no inicio
        self.declare_parameter("cols", 2)          # colunas da grade (1 = fila indiana)
        self.declare_parameter("select", -1)       # -1 = clique move o enxame todo em formacao
        self.declare_parameter("rate_hz", 50.0)
        n = int(self.get_parameter("n").value)
        self.mission = SwarmMission(
            n=n, seed=int(self.get_parameter("seed").value),
            throw=bool(self.get_parameter("throw").value),
            live=True, hold=bool(self.get_parameter("hold").value))
        self.n = n
        self.mission.form_cols = max(1, int(self.get_parameter("cols").value))
        self.selected = max(-1, min(n - 1, int(self.get_parameter("select").value)))
        self._last_ns = None
        self._paths_sig = None
        self._last_msg = ""
        self.tf = TransformBroadcaster(self)

        self.models_pub = self.create_publisher(MarkerArray, "/swarm/models", LATCHED)
        self.balls_pub = self.create_publisher(MarkerArray, "/swarm/balls", 10)
        self.paths_pub = self.create_publisher(MarkerArray, "/swarm/paths", 10)
        self.labels_pub = self.create_publisher(MarkerArray, "/swarm/labels", 10)
        self.status_pub = self.create_publisher(String, "/swarm/status", 10)

        self.create_subscription(PoseStamped, "/goal_pose", lambda m: self._on_goal(m, None), 10)
        self.create_subscription(Int32, "/swarm/select", self._on_select, 10)
        self.create_subscription(Bool, "/swarm/throw_enable", self._on_throw, 10)
        self.create_subscription(String, "/swarm/formation", self._on_formation, 10)
        self.create_subscription(Bool, "/swarm/stop", self._on_stop, 10)
        self.create_subscription(String, "/swarm/fail", self._on_fail, 10)
        for i in range(n):
            self.create_subscription(PoseStamped, f"/drone{i}/goal_pose",
                                     lambda m, i=i: self._on_goal(m, i), 10)

        self.models = self._build_models()
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)
        self.create_timer(0.1, self._viz)
        self.create_timer(1.0, self._slow)
        self._publish_tf()
        self._slow()
        self.get_logger().info(
            f"enxame com {n} drones pronto. Selecionado: " + ("todos (formacao)" if self.selected < 0 else f"drone {self.selected}") + ". "
            "Clique em '2D Goal Pose' no RViz, ou use /swarm/select e /drone<i>/goal_pose.")

    # ------------------------------------------------------------------ comandos
    def _on_select(self, msg):
        v = int(msg.data)
        if v < -1 or v >= self.n:
            self.get_logger().warn(f"/swarm/select {v} invalido (use -1 ou 0..{self.n - 1})")
            return
        self.selected = v
        self.get_logger().info("selecionado: todos (formacao)" if v < 0 else f"selecionado: drone {v}")

    def _on_throw(self, msg):
        self.mission.enabled = bool(msg.data)
        self.get_logger().info("bolas " + ("ligadas" if msg.data else "desligadas"))

    def _on_formation(self, msg):
        txt = msg.data.strip().lower()
        cols = 1 if txt == "fila" else 2 if txt == "grade" else None
        if txt.startswith("cols:") and txt[5:].isdigit():
            cols = int(txt[5:])
        if cols is None or not 1 <= cols <= self.n:
            return self._fail(f"formacao '{msg.data}' invalida (use grade, fila ou cols:N com N de 1 a {self.n})")
        self.mission.form_cols = cols
        self.get_logger().info(f"formacao: {cols} coluna(s); vale a partir do proximo clique")

    def _on_stop(self, msg):
        if msg.data:
            self.mission.stop()
            self._paths_sig = None
            self._last_msg = "parado"
            self.get_logger().info("todos parados")

    def _on_fail(self, msg):
        """Simula a falha de um drone: texto 'I' (paira) ou 'I:queda' (cai). Os outros contornam."""
        try:
            idx, _, mode = msg.data.strip().partition(":")
            i = int(idx)
            if not 0 <= i < self.n or mode not in ("", "paira", "queda"):
                raise ValueError
        except ValueError:
            return self._fail(f"falha '{msg.data}' invalida (use I ou I:queda, com I de 0 a {self.n - 1})")
        errs = self.mission.fail(i, fall=(mode == "queda"))
        self._paths_sig = None
        self._last_msg = f"drone {i} {'caiu' if mode == 'queda' else 'parou'}" + (f"; sem rota: {errs}" if errs else "")
        self.get_logger().warn(self._last_msg)

    def _fail(self, text):
        self._last_msg = text
        self.get_logger().warn(text)

    def _on_goal(self, msg, drone):
        frame = msg.header.frame_id
        if frame not in ("", "map"):
            return self._fail(f"objetivo em frame '{frame}' ignorado (use 'map')")
        p = msg.pose.position
        x, y, z = float(p.x), float(p.y), float(p.z)
        sel = self.selected if drone is None else drone
        if sel < 0:                                       # todos em fila: D0 vai ao ponto, os outros seguem
            zb = z if z >= 0.5 else cfg.GOAL[2]
            try:
                fase = self.mission.set_formation((x, y, zb))
            except ValueError as e:
                return self._fail(f"formacao: {e}")
            self._last_msg = (f"formacao: D0 -> ({x:.1f}, {y:.1f}, {zb:.1f}), os outros seguem em grade"
                              + (" (primeiro eles se reunem perto do D0)" if fase == "reunindo" else ""))
            self.get_logger().info(self._last_msg)
            self._paths_sig = None
            return
        else:
            cur = self.mission.agents[sel].drone.pos
            todo = [(sel, (x, y, z if z >= 0.5 else float(cur[2])))]
        errors = self.mission.set_goals(todo)
        for i, g in todo:
            if i in errors:
                self._fail(f"drone {i}: {errors[i]}")
            else:
                self._last_msg = f"drone {i} -> ({g[0]:.1f}, {g[1]:.1f}, {g[2]:.1f})"
                self.get_logger().info(self._last_msg)
        self._paths_sig = None

    # ------------------------------------------------------------------ laco
    def _tick(self):
        now = self.get_clock().now().nanoseconds
        if self._last_ns is None:
            self._last_ns = now
            return
        dt = min(max((now - self._last_ns) / 1e9, 0.0), MAX_DT)
        self._last_ns = now
        while dt > 1e-9:
            h = min(dt, SUBSTEP)
            self.mission.step(h)
            dt -= h
        self._publish_tf()

    def _publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        for a in self.mission.agents:
            roll, pitch, yaw = a.drone.attitude_deg()
            qx, qy, qz, qw = quat_from_rpy(roll, pitch, yaw)
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "map", f"drone{a.idx}"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
                float(c) for c in a.drone.pos)
            t.transform.rotation.x, t.transform.rotation.y = float(qx), float(qy)
            t.transform.rotation.z, t.transform.rotation.w = float(qz), float(qw)
            self.tf.sendTransform(t)

    # ------------------------------------------------------------------ desenho
    def _build_models(self):
        arr = MarkerArray()
        a = 0.25
        for i in range(self.n):
            f, c = f"drone{i}", COLORS[i % len(COLORS)]
            k = i * 20
            arr.markers.append(_marker(f, "swarm_model", k, Marker.CUBE, (0, 0, 0),
                                       (0.26, 0.16, 0.07), (c[0], c[1], c[2], 1.0), True))
            arr.markers.append(_marker(f, "swarm_model", k + 1, Marker.CUBE, (0.15, 0, 0),
                                       (0.06, 0.12, 0.05), (0.9, 0.1, 0.1, 1.0), True))      # nariz
            arr.markers.append(_marker(f, "swarm_model", k + 2, Marker.CUBE, cfg.CAMERA_OFFSET,
                                       (0.10, 0.10, 0.06), (0.15, 0.15, 0.18, 1.0), True))
            for j, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):
                arr.markers.append(_marker(f, "swarm_model", k + 3 + j, Marker.CYLINDER,
                                           (sx * a, sy * a, 0.05), (0.22, 0.22, 0.01),
                                           (0.55, 0.65, 0.8, 1.0), True))
            line = _marker(f, "swarm_model", k + 10, Marker.LINE_LIST, (0, 0, 0),
                           (0.03, 0.0, 0.0), (0.2, 0.2, 0.2, 1.0), True)
            for sx, sy in ((1, 1), (1, -1)):
                for sign in (1, -1):
                    p = Point()
                    p.x, p.y, p.z = float(sign * sx * a), float(sign * sy * a), 0.0
                    line.points.append(p)
            arr.markers.append(line)
        return arr

    def _viz(self):
        stamp = self.get_clock().now().to_msg()
        t = self.mission.t
        balls = MarkerArray()
        for b in self.mission.balls:
            d = 2.0 * b.radius
            m = _marker("map", "swarm_ball", b.ident, Marker.SPHERE, b.pos(t), (d, d, d),
                        (0.95, 0.15, 0.15, 1.0), life=0.3)
            m.header.stamp = stamp
            balls.markers.append(m)
        self.balls_pub.publish(balls)

        labels = MarkerArray()
        for a in self.mission.agents:
            sel = self.selected < 0 or a.idx == self.selected
            dodging = a.ctrl.state != CRUISE
            col = (1.0, 0.85, 0.0, 1.0) if sel else (1.0, 1.0, 1.0, 1.0)
            if dodging:
                col = (1.0, 0.45, 0.0, 1.0)
            m = _marker(f"drone{a.idx}", "swarm_label", a.idx, Marker.TEXT_VIEW_FACING,
                        (0, 0, 0.45), (0.0, 0.0, 0.4), col, True, life=0.5)
            m.text = f"D{a.idx}" + (" *" if sel else "") + (" desvia" if dodging else "")
            m.header.stamp = stamp
            labels.markers.append(m)
        self.labels_pub.publish(labels)

        sig = tuple((a.idx, a.goal, a.arrived, len(a.path)) for a in self.mission.agents)
        if sig != self._paths_sig:
            self._paths_sig = sig
            self._publish_paths(stamp)

    def _publish_paths(self, stamp):
        arr = MarkerArray()
        for a in self.mission.agents:
            c = COLORS[a.idx % len(COLORS)]
            line = _marker("map", "swarm_path", a.idx, Marker.LINE_STRIP, (0, 0, 0),
                           (0.05, 0.0, 0.0), (c[0], c[1], c[2], 0.9))
            if a.arrived or len(a.path) < 2:
                line.action = Marker.DELETE
            else:
                for q in a.path:
                    p = Point()
                    p.x, p.y, p.z = float(q[0]), float(q[1]), float(q[2])
                    line.points.append(p)
            line.header.stamp = stamp
            arr.markers.append(line)
            g = _marker("map", "swarm_goal", a.idx, Marker.SPHERE, a.goal, (0.4, 0.4, 0.4),
                        (c[0], c[1], c[2], 0.5 if a.arrived else 0.9))
            g.header.stamp = stamp
            arr.markers.append(g)
        self.paths_pub.publish(arr)

    def _slow(self):
        stamp = self.get_clock().now().to_msg()
        for m in self.models.markers:
            m.header.stamp = stamp
        self.models_pub.publish(self.models)
        mi = self.mission
        st = String()
        st.data = json.dumps({
            "t": round(mi.t, 1), "selected": self.selected,
            "arrived": [a.arrived for a in mi.agents],
            "failed": [a.idx for a in mi.agents if a.failed],
            "state": [a.ctrl.state for a in mi.agents],
            "dodges": [a.ctrl.dodges for a in mi.agents],
            "balls_thrown": mi.thrower.throws, "balls_hit_drone": mi.thrower.hits,
            "drone_collisions": mi.collisions,
            "min_pair_dist_m": None if mi.min_pair == float("inf") else round(mi.min_pair, 2),
            "grid_open": round(mi.form_w, 2), "last": self._last_msg,
        })
        self.status_pub.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmNode()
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
