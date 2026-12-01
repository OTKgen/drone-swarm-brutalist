#!/usr/bin/env python3
import os
import re
import math
import zipfile
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

print("1. Iniciando leitura do cenário...", flush=True)

def garantir_usda():
    if os.path.exists("voo_animado.usda"):
        return "voo_animado.usda"
    usdas = [f for f in os.listdir(".") if f.endswith(".usda")]
    if usdas:
        return usdas[0]
    usdzs = [f for f in os.listdir(".") if f.endswith(".usdz")]
    if usdzs:
        with zipfile.ZipFile(usdzs[0], 'r') as z:
            for name in z.namelist():
                if name.endswith(".usda"):
                    with z.open(name) as src, open("voo_animado.usda", "wb") as dst:
                        dst.write(src.read())
                    return "voo_animado.usda"
    raise FileNotFoundError("Nenhum arquivo .usda ou .usdz encontrado na pasta atual!")

def extrair(caminho):
    obstaculos, entidades = [], {}
    with open(caminho, "r", errors="ignore") as f:
        linhas = f.readlines()

    print(f"2. Arquivo '{caminho}' carregado ({len(linhas)} linhas). Analisando...", flush=True)

    obj, tipo, tr, sc = None, None, None, None
    modo = None

    for linha in linhas:
        s = linha.strip()
        m_def = re.match(r'^def\s+(\w+)\s+"([^"]+)"', s)
        if m_def:
            if tipo == "Cube" and tr and sc and obj not in ("ground", "blade"):
                obstaculos.append((tr, sc))
            tipo, obj = m_def.group(1), m_def.group(2).lower()
            tr, sc, modo = None, None, None
            continue

        if "xformOp:translate =" in s and "timeSamples" not in s:
            m = re.search(r'\(([^)]+)\)', s)
            if m:
                tr = [float(x) for x in m.group(1).split(",")]
        elif "xformOp:scale =" in s and "timeSamples" not in s:
            m = re.search(r'\(([^)]+)\)', s)
            if m:
                sc = [float(x) for x in m.group(1).split(",")]

        if "xformOp:translate.timeSamples" in s:
            modo = "tr"
            if obj not in entidades:
                entidades[obj] = ({}, {})
            continue
        elif "xformOp:rotateXYZ.timeSamples" in s:
            modo = "rot"
            if obj not in entidades:
                entidades[obj] = ({}, {})
            continue

        if modo and "}" in s:
            modo = None
            continue

        if modo == "tr":
            m = re.match(r'^(\d+):\s*\(([^)]+)\)', s)
            if m:
                entidades[obj][0][int(m.group(1))] = [float(x) for x in m.group(2).split(",")]
        elif modo == "rot":
            m = re.match(r'^(\d+):\s*\(([^)]+)\)', s)
            if m:
                entidades[obj][1][int(m.group(1))] = [float(x) for x in m.group(2).split(",")]

    if tipo == "Cube" and tr and sc and obj not in ("ground", "blade"):
        obstaculos.append((tr, sc))

    entidades = {k: v for k, v in entidades.items() if len(v[0]) > 0}
    return obstaculos, entidades

class DroneTrajectoryPlayer(Node):
    def __init__(self):
        super().__init__('drone_trajectory_player')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(MarkerArray, '/cenario_markers', 10)

        arquivo_usda = garantir_usda()
        self.obs, self.entidades = extrair(arquivo_usda)

        frames = set()
        for td, _ in self.entidades.values():
            frames.update(td.keys())
        self.frames = sorted(list(frames)) if frames else [0]
        self.idx = 0

        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)
        print(
            f"3. [ATIVO] Entidades animadas: {list(self.entidades.keys())} | "
            f"Obstáculos: {len(self.obs)} | Frames: {len(self.frames)}",
            flush=True
        )

    def euler_to_quat(self, roll, pitch, yaw):
        r, p, y = math.radians(roll), math.radians(pitch), math.radians(yaw)
        cy, sy = math.cos(y * 0.5), math.sin(y * 0.5)
        cp, sp = math.cos(p * 0.5), math.sin(p * 0.5)
        cr, sr = math.cos(r * 0.5), math.sin(r * 0.5)
        return [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy
        ]

    def timer_callback(self):
        f = self.frames[self.idx]
        now = self.get_clock().now().to_msg()

        if not self.entidades:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'map'
            t.child_frame_id = 'origem_cenario'
            t.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(t)
        else:
            for nome, (td, rd) in self.entidades.items():
                if f in td:
                    tr = td[f]
                    ro = rd.get(f, [0.0, 0.0, 0.0])
                    q = self.euler_to_quat(ro[0], ro[1], ro[2])

                    t = TransformStamped()
                    t.header.stamp = now
                    t.header.frame_id = 'map'
                    t.child_frame_id = nome
                    t.transform.translation.x = float(tr[0])
                    t.transform.translation.y = float(tr[1])
                    t.transform.translation.z = float(tr[2])
                    t.transform.rotation.x = q[0]
                    t.transform.rotation.y = q[1]
                    t.transform.rotation.z = q[2]
                    t.transform.rotation.w = q[3]
                    self.tf_broadcaster.sendTransform(t)

        if self.idx % 15 == 0:
            ma = MarkerArray()
            for i, (tr, sc) in enumerate(self.obs):
                m = Marker()
                m.header.frame_id = "map"
                m.header.stamp = now
                m.id = i
                m.type = Marker.CUBE
                m.action = Marker.ADD
                m.pose.position.x = float(tr[0])
                m.pose.position.y = float(tr[1])
                m.pose.position.z = float(tr[2])
                m.pose.orientation.w = 1.0
                m.scale.x = float(sc[0])
                m.scale.y = float(sc[1])
                m.scale.z = float(sc[2])
                m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.35, 0.25, 0.85
                ma.markers.append(m)
            self.marker_pub.publish(ma)

        self.idx = (self.idx + 1) % len(self.frames)

def main():
    rclpy.init()
    node = DroneTrajectoryPlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
