"""
smoke_swarm_ros2.py - Teste de fumaca do swarm_node em ROS 2 REAL (sem RViz). Rode com o no ja de pe:

    ros2 run drone_nav swarm_node --ros-args -p n:=4 -p throw:=false &
    python3 tools/smoke_swarm_ros2.py

Confere: topicos publicados, TF dos drones, goal por clique leva os 4 drones ate o ponto (grade),
nenhum par se encosta, objetivo ruim e recusado. Sai com codigo 1 se algo falhar.
(Usado tambem no GitHub Actions: .github/workflows/ros2.yml.)
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

N = int(sys.argv[1]) if len(sys.argv) > 1 else 4
GOAL = (17.0, 6.0, 0.0)
FAILS = []


def check(name, ok, extra=""):
    print(("  OK    " if ok else "  FALHA ") + name + (f"  ({extra})" if extra else ""), flush=True)
    if not ok:
        FAILS.append(name)


class Smoke(Node):
    def __init__(self):
        super().__init__("smoke_swarm")
        self.status = None
        self.create_subscription(String, "/swarm/status", self._st, 10)
        self.pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)

    def _st(self, m):
        self.status = json.loads(m.data)

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pos(self, i):
        try:
            t = self.buf.lookup_transform("map", f"drone{i}", rclpy.time.Time()).transform.translation
            return (t.x, t.y, t.z)
        except Exception:
            return None

    def click(self, x, y, z=0.0):
        m = PoseStamped()
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        for _ in range(3):
            self.pub.publish(m)
            self.spin_for(0.1)


def main():
    rclpy.init()
    n = Smoke()
    n.spin_for(5.0)
    print("[topicos e TF]")
    names = {t for t, _ in n.get_topic_names_and_types()}
    for t in ("/swarm/models", "/swarm/paths", "/swarm/balls", "/swarm/labels", "/swarm/status"):
        check(f"topico {t}", t in names)
    check("status chegou", n.status is not None)
    ps = [n.pos(i) for i in range(N)]
    check(f"TF dos {N} drones", all(p is not None for p in ps))
    print("[clique leva todos em grade]")
    n.click(*GOAL)
    mn, t0 = 9.0, time.time()
    while time.time() - t0 < 150:
        n.spin_for(0.2)
        ps = [n.pos(i) for i in range(N)]
        if all(p is not None for p in ps):
            mn = min(mn, min(math.dist(ps[i], ps[j]) for i in range(N) for j in range(i + 1, N)))
        if n.status and all(n.status["arrived"]) and time.time() - t0 > 5:
            break
    check("todos chegaram", bool(n.status and all(n.status["arrived"])), str(n.status and n.status["arrived"]))
    ps = [n.pos(i) for i in range(N)]
    check("lider no ponto pedido", ps[0] is not None and math.dist(ps[0][:2], GOAL[:2]) < 0.6, str(ps[0]))
    check("nenhum par se encostou (> 0.7 m)", mn > 0.7, f"menor {mn:.2f}")
    print("[objetivo ruim]")
    n.click(0.1, 0.1, 3.0)
    n.spin_for(2.0)
    check("recusado (borda do mapa)", bool(n.status and "borda" in n.status.get("last", "")), str(n.status and n.status.get("last")))
    n.destroy_node()
    rclpy.shutdown()
    print("\nTUDO OK" if not FAILS else f"\n{len(FAILS)} FALHA(S)")
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    main()
