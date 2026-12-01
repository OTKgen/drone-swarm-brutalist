"""
test_all.py - Testes que rodam em qualquer maquina (sem Isaac Sim, sem GPU).

    pip install usd-core        # so para o teste de cena
    python test_all.py
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import scene_config as cfg
from drone_dynamics import DroneParams, PointMassDrone
from mission import Mission

DT = 1.0 / 60.0
failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


def test_dynamics():
    print("\n[dinamica]")
    d = PointMassDrone([0, 0, 0], DroneParams())
    peak_speed = peak_acc = 0.0
    for _ in range(60 * 20):
        d.step((20.0, 0.0, 0.0), DT)
        peak_speed = max(peak_speed, d.speed)
        peak_acc = max(peak_acc, math.sqrt(sum(a * a for a in d.acc)))
    check("respeita velocidade maxima", peak_speed <= d.params.max_speed + 1e-6, f"({peak_speed:.2f} m/s)")
    check("respeita aceleracao maxima", peak_acc <= d.params.max_accel + 1e-6, f"({peak_acc:.2f} m/s2)")
    check("converge para o alvo", math.dist(d.pos, (20, 0, 0)) < 0.2 and d.speed < 0.1)

    # atitude: acelerando para frente -> nariz para baixo (pitch > 0), roll ~ 0
    d = PointMassDrone([0, 0, 0], DroneParams())
    d.yaw_deg = 0.0
    d.acc = [3.0, 0.0, 0.0]
    roll, pitch, yaw = d.attitude_deg()
    check("acelerar p/ frente inclina o nariz p/ baixo", pitch > 10 and abs(roll) < 1e-6, f"(pitch={pitch:.1f})")
    d.acc = [0.0, 3.0, 0.0]   # aceleracao para a esquerda
    roll, pitch, yaw = d.attitude_deg()
    check("acelerar p/ esquerda inclina o lado esquerdo p/ baixo", roll < -10 and abs(pitch) < 1e-6, f"(roll={roll:.1f})")


def test_mission():
    print("\n[missao]")
    m = Mission()
    while not m.finished:
        m.step(DT)
    s = m.stats()
    check("chegou ao objetivo", s["success"], f"({s['reason']}, {s['flight_time_s']} s)")
    check("sem colisao", not m.collided)
    check("folga minima maior que o raio do drone", s["min_clearance_m"] > cfg.DRONE_RADIUS,
          f"({s['min_clearance_m']} m > {cfg.DRONE_RADIUS} m)")
    check("rota nao absurdamente maior que a reta", s["path_length_m"] < 1.6 * s["straight_line_m"],
          f"({s['path_length_m']} m vs {s['straight_line_m']} m)")
    return m


def test_other_goals():
    print("\n[outros destinos]")
    goals = [(18.0, 2.0, 5.0), (2.0, 18.0, 1.0), (10.0, 10.0, 7.0)]
    for g in goals:
        try:
            m = Mission(goal=g)
        except Exception as e:  # noqa: BLE001
            check(f"destino {g}", False, f"({e})")
            continue
        while not m.finished:
            m.step(DT)
        check(f"destino {g}", m.success and not m.collided,
              f"({m.stats()['flight_time_s']} s, folga {m.stats()['min_clearance_m']} m)")


def test_scene(mission):
    print("\n[cena USD]")
    try:
        from pxr import Usd, UsdGeom
    except ImportError:
        print("  (pulado: instale com `pip install usd-core`)")
        return
    import scene_builder as sb

    stage = Usd.Stage.CreateInMemory()
    sb.build_scene(stage, path_points=mission.path)
    drone = sb.DroneVisual(stage)
    trail = sb.Trail(stage)

    check("eixo Z para cima", UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z)
    for name, _ in cfg.OBSTACLES:
        if not stage.GetPrimAtPath(f"/World/Obstacles/{name}").IsValid():
            check(f"obstaculo {name} existe", False)
    check("todos os obstaculos criados",
          len(stage.GetPrimAtPath("/World/Obstacles").GetChildren()) == len(cfg.OBSTACLES))
    check("rota planejada desenhada", stage.GetPrimAtPath("/World/PlannedPath").IsValid())

    # recoloca o voo e confere que o drone acompanha a posicao
    m = Mission()
    n = 0
    while not m.finished:
        m.step(DT)
        drone.update(m.drone.pos, m.drone.attitude_deg(), DT)
        trail.add(m.drone.pos)
        n += 1
        if n % 6 == 0:
            trail.flush()
    trail.flush()
    xc = UsdGeom.XformCache()
    world = xc.GetLocalToWorldTransform(stage.GetPrimAtPath("/World/Drone")).ExtractTranslation()
    check("drone no destino", math.dist(tuple(world), cfg.GOAL) < 0.3, f"(em {tuple(round(c,2) for c in world)})")
    nose = xc.GetLocalToWorldTransform(stage.GetPrimAtPath("/World/Drone/Nose")).ExtractTranslation()
    heading = math.degrees(math.atan2(nose[1] - world[1], nose[0] - world[0]))
    diff = (heading - m.drone.yaw_deg + 180) % 360 - 180
    check("nariz aponta para o yaw", abs(diff) < 5, f"(yaw={m.drone.yaw_deg:.0f}, nariz={heading:.0f})")
    check("trilha de voo criada", trail.curve is not None and len(trail.points) > 50, f"({len(trail.points)} pontos)")

    # inclinacao: com aceleracao p/ frente (yaw 0) o nariz deve ficar MAIS BAIXO que o centro
    d2 = PointMassDrone([5, 5, 5], DroneParams())
    d2.acc = [4.0, 0.0, 0.0]
    drone.update(d2.pos, d2.attitude_deg(), DT)
    xc = UsdGeom.XformCache()
    nose = xc.GetLocalToWorldTransform(stage.GetPrimAtPath("/World/Drone/Nose")).ExtractTranslation()
    check("nariz desce quando acelera p/ frente", nose[2] < 5.0, f"(z do nariz={nose[2]:.3f})")

    out = os.path.join(tempfile.mkdtemp(prefix="drone_usd_"), "cena.usda")
    stage.GetRootLayer().Export(out)
    reopened = Usd.Stage.Open(out)
    check("USD exporta e reabre", reopened is not None and reopened.GetPrimAtPath("/World/Drone").IsValid(),
          f"({os.path.getsize(out)//1024} KB)")


if __name__ == "__main__":
    test_dynamics()
    mission = test_mission()
    test_other_goals()
    test_scene(mission)
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
