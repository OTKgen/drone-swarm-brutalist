"""
test_ros_nodes_stub.py - Testa os nos ROS 2 SEM ROS instalado.

Cria um "mini ROS" falso em memoria (rclpy, mensagens, TF, timers, relogio) e roda os nos
REAIS (planner_node, drone_sim_node, scene_markers_node) conversando entre si por topicos.
Verifica a logica: planejamento, comandos, voo, chegada, replanejamento por /goal_pose.

Limite: nao testa a instalacao do ROS, o RViz nem o DDS. Isso so se testa no Ubuntu com ROS.

    python test_ros_nodes_stub.py
"""
import hashlib
import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DIR = os.path.join(HERE, "ros2_ws", "src", "drone_nav")


# ----------------------------------------------------------------------------- mini ROS
class Bag:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def vec():
    return Bag(x=0.0, y=0.0, z=0.0)


def quat():
    return Bag(x=0.0, y=0.0, z=0.0, w=1.0)


def header():
    return Bag(frame_id="", stamp=0)


def make_msgs():
    m = {}
    m["geometry_msgs.msg"] = types.ModuleType("geometry_msgs.msg")
    g = m["geometry_msgs.msg"]
    g.Point = vec
    g.Twist = lambda: Bag(linear=vec(), angular=vec())
    g.Pose = lambda: Bag(position=vec(), orientation=quat())
    g.PoseStamped = lambda: Bag(header=header(), pose=g.Pose())
    g.PointStamped = lambda: Bag(header=header(), point=vec())
    g.TransformStamped = lambda: Bag(header=header(), child_frame_id="",
                                     transform=Bag(translation=vec(), rotation=quat()))
    m["nav_msgs.msg"] = types.ModuleType("nav_msgs.msg")
    n = m["nav_msgs.msg"]
    n.Path = lambda: Bag(header=header(), poses=[])
    n.Odometry = lambda: Bag(header=header(), child_frame_id="", pose=Bag(pose=g.Pose()),
                             twist=Bag(twist=g.Twist()))
    m["std_msgs.msg"] = types.ModuleType("std_msgs.msg")
    m["std_msgs.msg"].String = lambda data="": Bag(data=data)
    m["std_msgs.msg"].Bool = lambda data=False: Bag(data=data)
    m["std_msgs.msg"].Int32 = lambda data=0: Bag(data=data)
    m["sensor_msgs.msg"] = types.ModuleType("sensor_msgs.msg")
    m["sensor_msgs.msg"].Image = lambda: Bag(header=header(), height=0, width=0,
        encoding="", is_bigendian=0, step=0, data=b"")
    m["sensor_msgs.msg"].CameraInfo = lambda: Bag(header=header(), height=0, width=0,
        distortion_model="", d=[], k=[], r=[], p=[], binning_x=0, binning_y=0)
    m["visualization_msgs.msg"] = types.ModuleType("visualization_msgs.msg")
    v = m["visualization_msgs.msg"]

    class Marker:
        ADD, DELETE, CUBE, SPHERE, CYLINDER, LINE_LIST = 0, 2, 1, 2, 3, 5
        LINE_STRIP, TEXT_VIEW_FACING = 4, 9

        def __init__(self):
            self.header = header()
            self.ns, self.id, self.type, self.action = "", 0, 0, 0
            self.pose = g.Pose()
            self.scale = vec()
            self.color = Bag(r=0.0, g=0.0, b=0.0, a=0.0)
            self.frame_locked = False
            self.points = []
            self.lifetime = Bag(sec=0, nanosec=0)
            self.text = ""

    v.Marker = Marker
    v.MarkerArray = lambda: Bag(markers=[])
    return m


class Time:
    def __init__(self, ns):
        self.ns = ns

    @property
    def nanoseconds(self):
        return self.ns

    def to_msg(self):
        return self.ns

    def __sub__(self, other):
        return Bag(nanoseconds=self.ns - other.ns)


class World:
    """Relogio + barramento de topicos + timers."""

    def __init__(self):
        self.t = 0.0
        self.subs = {}
        self.timers = []
        self.log = []
        self.published = {}
        self.tfs = []
        self.pub_count = {}
        self.static_tfs = []
        self.param_overrides = {}

    def publish(self, topic, msg):
        self.published.setdefault(topic, []).append(msg)
        for cb in list(self.subs.get(topic, [])):
            cb(msg)

    def run(self, seconds, until=None):
        end = self.t + seconds
        dt = 0.001
        while self.t < end:
            self.t += dt
            for tm in self.timers:
                if self.t + 1e-9 >= tm["next"]:
                    tm["next"] += tm["period"]
                    tm["cb"]()
            if until is not None and until():
                return True
        return until() if until else False


WORLD = World()


def install_fake_ros():
    msgs = make_msgs()
    for name, mod in msgs.items():
        sys.modules[name] = mod
        pkg = name.split(".")[0]
        if pkg not in sys.modules:
            sys.modules[pkg] = types.ModuleType(pkg)

    class Logger:
        def info(self, s):
            WORLD.log.append(("info", s))

        def warn(self, s):
            WORLD.log.append(("warn", s))

        def error(self, s):
            WORLD.log.append(("error", s))

    class Pub:
        def __init__(self, topic):
            self.topic = topic
            WORLD.pub_count[topic] = WORLD.pub_count.get(topic, 0) + 1

        def publish(self, msg):
            WORLD.publish(self.topic, msg)

        def get_subscription_count(self):
            return len(WORLD.subs.get(self.topic, []))

    class Node:
        def __init__(self, name):
            self._params = {}

        def declare_parameter(self, name, default):
            self._params[name] = WORLD.param_overrides.get(name, default)

        def get_parameter(self, name):
            return Bag(value=self._params[name])

        def create_publisher(self, _type, topic, _qos):
            return Pub(topic)

        def create_subscription(self, _type, topic, cb, _qos):
            WORLD.subs.setdefault(topic, []).append(cb)

        def create_timer(self, period, cb):
            WORLD.timers.append({"period": period, "next": WORLD.t + period, "cb": cb})

        def count_publishers(self, topic):
            return WORLD.pub_count.get(topic, 0)

        def get_clock(self):
            return Bag(now=lambda: Time(int(WORLD.t * 1e9)))

        def get_logger(self):
            return Logger()

        def destroy_node(self):
            pass

    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = Node
    rclpy_qos = types.ModuleType("rclpy.qos")
    rclpy_qos.QoSProfile = lambda **kw: Bag(**kw)
    rclpy_qos.DurabilityPolicy = Bag(TRANSIENT_LOCAL=1)
    rclpy_qos.ReliabilityPolicy = Bag(RELIABLE=1)
    tf2 = types.ModuleType("tf2_ros")

    class TransformBroadcaster:
        def __init__(self, node):
            pass

        def sendTransform(self, tf):
            WORLD.tfs.append(tf)

    class StaticTransformBroadcaster:
        def __init__(self, node):
            pass

        def sendTransform(self, tf):
            WORLD.static_tfs.append(tf)

    tf2.TransformBroadcaster = TransformBroadcaster
    tf2.StaticTransformBroadcaster = StaticTransformBroadcaster
    sys.modules.update({"rclpy": rclpy, "rclpy.node": rclpy_node, "rclpy.qos": rclpy_qos, "tf2_ros": tf2})


# ----------------------------------------------------------------------------- testes
failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


def last(topic):
    msgs = WORLD.published.get(topic, [])
    return msgs[-1] if msgs else None


def test_core_copies():
    print("\n[copias do core no pacote ROS]")
    for f in ("planner3d.py", "drone_dynamics.py", "scene_config.py", "dynamic_avoidance.py", "dodge.py", "threats.py", "scene_brutalist.py", "swarm.py"):
        a = open(os.path.join(HERE, f), "rb").read()
        b = open(os.path.join(PKG_DIR, "drone_nav", f), "rb").read()
        check(f"{f} igual ao original", hashlib.sha256(a).digest() == hashlib.sha256(b).digest(),
              "" if a == b else "(rode ./sync_core.sh)")


def test_nodes():
    print("\n[nos ROS (mini-ROS em memoria)]")
    install_fake_ros()
    sys.path.insert(0, PKG_DIR)
    from drone_nav import scene_config as cfg
    from drone_nav.drone_sim_node import DroneSimNode, quat_from_rpy
    from drone_nav.drone_camera_node import DroneCameraNode
    from drone_nav.planner_node import PlannerNode
    from drone_nav.scene_markers_node import SceneMarkersNode

    # quaternion
    q = quat_from_rpy(0, 0, 90)
    check("quaternion de yaw 90 graus", abs(q[2] - math.sqrt(0.5)) < 1e-9 and abs(q[3] - math.sqrt(0.5)) < 1e-9)
    q = quat_from_rpy(10, -20, 135)
    check("quaternion unitario", abs(sum(c * c for c in q) - 1.0) < 1e-9)

    markers = SceneMarkersNode()
    markers._publish()
    check("cenario: 1 chao + obstaculos + 2 marcadores",
          len(last("/drone/scene").markers) == 1 + len(cfg.OBSTACLES) + 2)
    check("modelo do drone publicado", len(last("/drone/model").markers) >= 7)

    sim = DroneSimNode()
    planner = PlannerNode()

    arrived = WORLD.run(60, until=lambda: last("/drone/status") is not None
                        and last("/drone/status").data == "arrived")
    odom = last("/drone/odom")
    pos = (odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z)
    check("chegou ao objetivo (status 'arrived')", arrived, f"(t = {WORLD.t:.1f} s)")
    check("posicao final perto do objetivo", math.dist(pos, cfg.GOAL) < 0.3,
          f"({tuple(round(c, 2) for c in pos)})")
    check("sem aviso de colisao", not any(l == "warn" and "COLISAO" in s for l, s in WORLD.log))
    check("rota planejada publicada", last("/drone/planned_path") is not None
          and len(last("/drone/planned_path").poses) >= 3)
    check("alvo (lookahead) publicado", last("/drone/target") is not None)
    check("trilha com varios pontos", len(last("/drone/trail").poses) > 50,
          f"({len(last('/drone/trail').poses)} pontos)")
    check("TF map->base_link", WORLD.tfs and WORLD.tfs[-1].child_frame_id == "base_link"
          and WORLD.tfs[-1].header.frame_id == "map")

    # folga minima ao longo do voo (reconstruida da trilha)
    min_clear = min(
        min(o.distance((p.pose.position.x, p.pose.position.y, p.pose.position.z))
            for _, o in cfg.OBSTACLES)
        for p in last("/drone/trail").poses)
    check("folga minima > raio do drone", min_clear > cfg.DRONE_RADIUS,
          f"({min_clear:.2f} m > {cfg.DRONE_RADIUS} m)")

    # novo objetivo vindo do RViz ("2D Goal Pose", z = 0 -> usa goal_z)
    from geometry_msgs.msg import PoseStamped
    goal = PoseStamped()
    goal.pose.position.x, goal.pose.position.y = 2.0, 18.0
    WORLD.published["/drone/status"].clear()
    WORLD.publish("/goal_pose", goal)
    ok2 = WORLD.run(60, until=lambda: last("/drone/status") is not None
                    and last("/drone/status").data == "arrived")
    odom = last("/drone/odom")
    pos = (odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z)
    check("replanejou e chegou ao novo objetivo", ok2 and math.dist(pos, (2.0, 18.0, cfg.GOAL[2])) < 0.3,
          f"({tuple(round(c, 2) for c in pos)})")

    # objetivo dentro de um obstaculo -> erro tratado, sem travar
    bad = PoseStamped()
    bad.pose.position.x, bad.pose.position.y, bad.pose.position.z = 7.5, 5.0, 3.0   # dentro da parede
    WORLD.publish("/goal_pose", bad)
    WORLD.run(1.0)
    check("objetivo dentro de obstaculo e recusado", last("/drone/status").data == "invalid_goal")

    # Desvio contínuo integrado: a velocidade evasiva é somada ao avanço nominal.
    from drone_nav.dynamic_avoidance import DynamicObstacle, continuous_avoidance_velocity
    planner.pos = (10.0, 10.0, 3.0)
    planner.velocity = (0.0, 0.0, 0.0)
    planner.speed = 0.0
    incoming = DynamicObstacle(77, (13.0, 10.0, 3.0), (-1.5, 0.0, 0.0), 0.4)
    combined, threat_id = continuous_avoidance_velocity(
        planner.pos, (2.0, 0.0, 0.0), [incoming], planner.planner,
        cfg.DRONE_RADIUS, planner.dynamic_safety, planner.params.max_speed
    )
    check("ameaça dinâmica detectada pelo desvio contínuo", threat_id == 77)
    check("drone mantém avanço enquanto desvia", combined[0] > 0.0 and abs(combined[1]) + abs(combined[2]) > 0.05,
          f"(cmd={tuple(round(c, 2) for c in combined)})")
    check("comando combinado respeita velocidade máxima",
          math.sqrt(sum(c*c for c in combined)) <= planner.params.max_speed + 1e-9)

    # sem comando por mais de cmd_timeout -> drone freia sozinho
    sim.v_cmd = [3.0, 0.0, 0.0]
    sim.t_cmd = sim.get_clock().now()
    planner.follower = None
    planner.arrived = True
    WORLD.run(0.3)
    v_run = math.sqrt(sum(c * c for c in sim.drone.vel))
    WORLD.run(3.0)   # planner publica cmd zero; o timeout tambem cobre se ele morrer
    check("drone para sem comando", math.sqrt(sum(c * c for c in sim.drone.vel)) < 0.1,
          f"(vel antes {v_run:.2f} m/s)")

    # Camera renderizada a partir da cena: contrato de imagem, calibracao e TF.
    camera = DroneCameraNode()
    from drone_nav.camera_render import OPTICAL_FROM_BODY_QUAT

    # TF estatico base_link -> camera_optical_frame, publicado uma vez na partida
    stf = WORLD.static_tfs[-1] if WORLD.static_tfs else None
    check("TF estatico base_link -> camera_optical_frame",
          stf is not None and stf.header.frame_id == "base_link"
          and stf.child_frame_id == "camera_optical_frame"
          and (stf.transform.translation.x, stf.transform.translation.y,
               stf.transform.translation.z) == tuple(cfg.CAMERA_OFFSET)
          and (stf.transform.rotation.x, stf.transform.rotation.y, stf.transform.rotation.z,
               stf.transform.rotation.w) == tuple(OPTICAL_FROM_BODY_QUAT))
    n_tf = len(WORLD.tfs)

    odom = last("/drone/odom")
    camera._on_odom(odom)

    # sem assinantes: nao renderiza nem publica nada
    camera._publish_frame()
    check("sem assinante a camera nao renderiza nem publica",
          last("/drone/camera/image_raw") is None and last("/drone/camera/camera_info") is None)

    # so camera_info assinada (ex.: `ros2 topic echo camera_info`): publica info, sem imagem
    WORLD.subs.setdefault("/drone/camera/camera_info", []).append(lambda m: None)
    camera._publish_frame()
    check("so com camera_info assinada: publica info e nao renderiza imagem",
          last("/drone/camera/camera_info") is not None and last("/drone/camera/image_raw") is None)

    # imagem assinada (ex.: RViz): renderiza
    WORLD.subs.setdefault("/drone/camera/image_raw", []).append(lambda m: None)
    camera._publish_frame()
    image = last("/drone/camera/image_raw")
    info = last("/drone/camera/camera_info")
    check("camera publica imagem RGB8 com tamanho consistente",
          image is not None and image.encoding == "rgb8"
          and len(image.data) == image.height * image.step
          and image.step == image.width * 3,
          f"({image.width}x{image.height}, {len(image.data)} bytes)")
    check("CameraInfo tem intrinsecos validos", info is not None
          and info.k[0] > 0 and info.k[4] > 0 and info.k[8] == 1.0)
    check("imagem e CameraInfo no frame optico, com o carimbo do odom",
          image.header.frame_id == "camera_optical_frame" and info.header.frame_id == "camera_optical_frame"
          and image.header.stamp == odom.header.stamp and info.header.stamp == odom.header.stamp)
    check("camera nao publica TF dinamico (so o estatico)", len(WORLD.tfs) == n_tf)

    # parametros invalidos falham na partida, nao no primeiro quadro
    for bad_param in ({"horizontal_fov_deg": 200.0}, {"width": 0}, {"rate_hz": 0.0}):
        WORLD.param_overrides = bad_param
        try:
            DroneCameraNode()
            raised = False
        except ValueError:
            raised = True
        finally:
            WORLD.param_overrides = {}
        check(f"parametro invalido {bad_param} falha ja no __init__", raised)

    # O lancador cria e publica uma esfera com ID estavel e escala positiva.
    from visualization_msgs.msg import Marker
    from drone_nav.obstacle_launcher_node import ObstacleLauncherNode
    launcher = ObstacleLauncherNode()
    launcher.drone_pos = (10.0, 10.0, 3.0)
    launcher._spawn()
    launcher._step()
    dynamic_msg = last("/drone/dynamic_obstacle_markers")
    check("lancador cria obstaculo dinamico", len(launcher.active) == 1)
    check("lancador publica marcador esferico", dynamic_msg is not None
          and any(m.type == Marker.SPHERE and m.scale.x > 0 for m in dynamic_msg.markers))


if __name__ == "__main__":
    test_core_copies()
    test_nodes()
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
