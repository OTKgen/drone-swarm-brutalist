"""
isaac_drone.py - Drone que voa de A ate B desviando de obstaculos, no Isaac Sim 6.x.

Rodar (de dentro da pasta do Isaac Sim ou do container, veja o README.md):
    ./python.sh /caminho/para/drone/isaac_drone.py                 # headless
    ./python.sh /caminho/para/drone/isaac_drone.py --gui           # com janela (precisa de tela)
    ./python.sh /caminho/para/drone/isaac_drone.py --realtime --hold 60   # para assistir por stream

Com bolas lancadas (padrao): o drone desvia e volta ao ponto de antes do desvio (mission_dodge.py).
    ./python.sh isaac_drone.py --no-balls   # so A -> B

Saidas (pasta --out, padrao ./saida): drone_scene.usda, trajectory.csv, summary.json
"""
import argparse
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def parse_args():
    ap = argparse.ArgumentParser(description="Drone com desvio de obstaculos no Isaac Sim")
    ap.add_argument("--gui", action="store_true", help="abre a janela (padrao: headless)")
    ap.add_argument("--out", default=os.path.join(os.getcwd(), "saida"), help="pasta de saida")
    ap.add_argument("--realtime", action="store_true", help="roda em tempo real (bom para stream)")
    ap.add_argument("--no-balls", action="store_true", help="sem bolas lancadas (so A -> B)")
    ap.add_argument("--straight", action="store_true", help="bolas em linha reta (padrao: arco com gravidade)")
    ap.add_argument("--seed", type=int, default=1, help="semente dos lancamentos")
    ap.add_argument("--rest", type=float, default=1.0, help="descanso (s) depois de voltar a ancora")
    ap.add_argument("--hold", type=float, default=0.0,
                    help="segundos para manter a janela/stream aberta apos o fim")
    return ap.parse_args()


args = parse_args()

# SimulationApp precisa ser criado ANTES de qualquer import omni.* / isaacsim.*
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": not args.gui})

import time  # noqa: E402

import omni.usd  # noqa: E402

from mission import Mission, MissionError  # noqa: E402
from mission_dodge import DodgeMission  # noqa: E402
import scene_builder as sb  # noqa: E402

DT = 1.0 / 60.0


def set_camera():
    """Posiciona a camera para ver a cena inteira. Tenta APIs conhecidas; se nenhuma
    existir nesta versao, so avisa (a cena funciona do mesmo jeito)."""
    eye, target = (-14.0, -12.0, 14.0), (10.0, 10.0, 2.0)
    try:
        from isaacsim.core.utils.viewports import set_camera_view
        import numpy as np
        set_camera_view(eye=np.array(eye), target=np.array(target))
        return
    except Exception as e1:  # noqa: BLE001
        err = e1
    try:
        from omni.kit.viewport.utility import get_active_viewport
        from omni.kit.viewport.utility.camera_state import ViewportCameraState
        vp = get_active_viewport()
        if vp is not None:
            ViewportCameraState(str(vp.camera_path), vp).set_position_world(eye, True)
            ViewportCameraState(str(vp.camera_path), vp).set_target_world(target, True)
            return
    except Exception as e2:  # noqa: BLE001
        err = e2
    print(f"[aviso] nao consegui posicionar a camera ({err}); use a camera padrao.")


def main() -> int:
    try:
        if args.no_balls:
            mission = Mission()
        else:
            mission = DodgeMission(seed=args.seed, ballistic=not args.straight, rest_time=args.rest)
    except MissionError as e:
        print(f"[erro] {e}")
        return 2
    print(f"[plano] {len(mission.path)} waypoints em {mission.plan_time*1000:.0f} ms")

    ctx = omni.usd.get_context()
    ctx.new_stage()
    simulation_app.update()
    stage = ctx.get_stage()
    if stage is None:
        print("[erro] nao foi possivel criar o stage")
        return 3

    sb.build_scene(stage, path_points=mission.path)
    drone_vis = sb.DroneVisual(stage)
    trail = sb.Trail(stage)
    balls_vis = None if args.no_balls else sb.BallsVisual(stage)
    for _ in range(3):
        simulation_app.update()   # deixa o renderer carregar a cena
    set_camera()

    os.makedirs(args.out, exist_ok=True)
    rows, frame = [], 0
    wall0 = time.perf_counter()

    while simulation_app.is_running() and not mission.finished:
        mission.step(DT)
        d = mission.drone
        drone_vis.update(d.pos, d.attitude_deg(), DT)
        trail.add(d.pos)
        if balls_vis is not None:
            balls_vis.update(mission.balls, mission.t, mission.anchor)
        if frame % 6 == 0:
            trail.flush()
        rows.append((round(mission.t, 3), *[round(c, 4) for c in d.pos],
                     *[round(c, 4) for c in d.vel],
                     round(mission.planner.clearance(tuple(d.pos)), 4),
                     getattr(mission, "state", "-"), len(getattr(mission, "balls", ()))))
        simulation_app.update()
        frame += 1
        if args.realtime:
            lag = frame * DT - (time.perf_counter() - wall0)
            if lag > 0:
                time.sleep(lag)
    trail.flush()

    stats = mission.stats()
    stats["frames"] = frame
    print("[resultado]", json.dumps(stats, indent=2, ensure_ascii=False))

    with open(os.path.join(args.out, "trajectory.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "vx", "vy", "vz", "clearance", "state", "balls"])
        w.writerows(rows)
    with open(os.path.join(args.out, "summary.json"), "w") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    usd_path = os.path.join(args.out, "drone_scene.usda")
    stage.GetRootLayer().Export(usd_path)
    print(f"[saida] {args.out}  (drone_scene.usda, trajectory.csv, summary.json)")

    t_end = time.perf_counter() + args.hold
    while args.hold > 0 and simulation_app.is_running() and time.perf_counter() < t_end:
        simulation_app.update()
        time.sleep(DT)

    return 0 if mission.success else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    finally:
        simulation_app.close()
    sys.exit(code)
