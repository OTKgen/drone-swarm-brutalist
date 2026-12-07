"""
isaac_swarm.py - ENXAME de N drones no Isaac Sim 6.x: cada um com rota A*, desvio de bolas e separacao ORCA.

Rodar (de dentro da pasta do Isaac Sim ou do container, veja o README.md):
    ./python.sh /caminho/para/drone/isaac_swarm.py --n 4                         # headless, 4 drones, com bolas
    ./python.sh isaac_swarm.py --n 4 --map brutalista --no-balls --gui           # so mobilidade, com janela
    ./python.sh isaac_swarm.py --n 4 --grid 17,3,4                               # voam em grade ate (17, 3, 4)
    ./python.sh isaac_swarm.py --n 4 --fail 1@5 --fail 2@9:queda                 # drone 1 paira aos 5 s, drone 2 cai aos 9 s
    ./python.sh isaac_swarm.py --n 4 --realtime --hold 60                        # para assistir por stream

Saidas (pasta --out, padrao ./saida): swarm_scene.usda, swarm_trajectory.csv, swarm_summary.json
Codigo de saida: 0 = todos os drones sem falha chegaram; 1 = nao chegaram; 2/3 = erro de argumento/cena.

A fisica (massa pontual), o ORCA e o A* sao o mesmo codigo que roda sem Isaac (swarm.py). O Isaac aqui so
DESENHA: um DroneVisual por drone, bolas e trilhas. Isto NAO foi rodado no Isaac Sim real (sem GPU);
test_isaac_swarm.py testa a fiacao com um Isaac de mentira.
"""
import argparse
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

if "--map" in sys.argv:                  # tem que valer ANTES de importar scene_config
    os.environ["DRONE_MAP"] = sys.argv[sys.argv.index("--map") + 1]

from isaac_common import parse_fail, parse_point, set_camera  # noqa: E402


def parse_args():
    ap = argparse.ArgumentParser(description="Enxame de drones no Isaac Sim")
    ap.add_argument("--n", type=int, default=3, help="numero de drones (1 a 6)")
    ap.add_argument("--map", default="", help="brutalista = mapa de espinhos (padrao: mapa simples)")
    ap.add_argument("--gui", action="store_true", help="abre a janela (padrao: headless)")
    ap.add_argument("--out", default=os.path.join(os.getcwd(), "saida"), help="pasta de saida")
    ap.add_argument("--realtime", action="store_true", help="roda em tempo real (bom para stream)")
    ap.add_argument("--no-balls", action="store_true", help="sem bolas lancadas (so mobilidade)")
    ap.add_argument("--seed", type=int, default=1, help="semente dos lancamentos")
    ap.add_argument("--rest", type=float, default=1.0, help="descanso (s) entre lancamentos")
    ap.add_argument("--grid", default="", metavar="X,Y,Z", help="voa em GRADE ate esse ponto (lider = drone 0)")
    ap.add_argument("--cols", type=int, default=2, help="colunas da grade (1 = fila)")
    ap.add_argument("--fail", action="append", default=[], metavar="I@T[:queda]",
                    help="falha do drone I no instante T (paira; ':queda' = cai). Pode repetir.")
    ap.add_argument("--max-time", type=float, default=150.0, help="limite de tempo simulado (s)")
    ap.add_argument("--hold", type=float, default=0.0, help="segundos para manter a janela/stream aberta apos o fim")
    a = ap.parse_args()
    try:
        a.fails = sorted(parse_fail(f) for f in a.fail)
        a.grid_point = parse_point(a.grid) if a.grid else None
    except ValueError as e:
        ap.error(str(e))
    if not 1 <= a.n <= 6:
        ap.error("--n entre 1 e 6")
    for i, _, _ in a.fails:
        if not 0 <= i < a.n:
            ap.error(f"--fail: drone {i} nao existe (0 a {a.n - 1})")
    return a


args = parse_args()

# SimulationApp precisa ser criado ANTES de qualquer import omni.* / isaacsim.*
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": not args.gui})

import time  # noqa: E402

import omni.usd  # noqa: E402

import scene_builder as sb  # noqa: E402
from swarm import SwarmMission  # noqa: E402

DT = 1.0 / 60.0


def build_mission():
    grid = args.grid_point is not None
    t0 = time.perf_counter()
    m = SwarmMission(n=args.n, seed=args.seed, throw=not args.no_balls, rest_time=args.rest,
                     live=grid, hold=grid)
    if grid:
        m.set_formation(args.grid_point, cols=args.cols)
    print(f"[plano] {args.n} drones em {(time.perf_counter() - t0) * 1000:.0f} ms | mapa: "
          f"{os.environ.get('DRONE_MAP') or 'padrao'} | {'grade ate ' + str(args.grid_point) if grid else 'cada um ao seu destino'}")
    return m


def is_done(m):
    if m.finished:
        return True
    if args.grid_point is None:
        return False
    lead_ok = m.pending is None and m.agents[min(1, args.n - 1)].mode == "trail" if args.n > 1 else m.pending is None
    return lead_ok and all(a.arrived or a.failed for a in m.agents) and m.t > 1.0


def main() -> int:
    try:
        mission = build_mission()
    except (RuntimeError, ValueError) as e:
        print(f"[erro] {e}")
        return 2

    ctx = omni.usd.get_context()
    ctx.new_stage()
    simulation_app.update()
    stage = ctx.get_stage()
    if stage is None:
        print("[erro] nao foi possivel criar o stage")
        return 3

    sb.build_scene(stage, path_points=None)
    visuals = [sb.DroneVisual(stage, root=f"/World/Drone{i}") for i in range(args.n)]
    trails = [sb.Trail(stage, path=f"/World/FlightTrail{i}") for i in range(args.n)]
    balls_vis = None if args.no_balls else sb.BallsVisual(stage)
    for _ in range(3):
        simulation_app.update()   # deixa o renderer carregar a cena
    set_camera()

    os.makedirs(args.out, exist_ok=True)
    rows, frame = [], 0
    pending_fails = list(args.fails)
    wall0 = time.perf_counter()
    timed_out = False

    while simulation_app.is_running() and not is_done(mission):
        while pending_fails and mission.t >= pending_fails[0][1]:
            i, _, fall = pending_fails.pop(0)
            errs = mission.fail(i, fall=fall)
            print(f"[falha] drone {i} {'caiu' if fall else 'parou'} em t={mission.t:.1f} s"
                  + (f" | sem rota para: {errs}" if errs else ""))
        mission.step(DT)
        for a, vis, tr in zip(mission.agents, visuals, trails):
            vis.update(a.drone.pos, a.drone.attitude_deg(), 0.0 if a.failed else DT)   # rotor para quando falha
            tr.add(a.drone.pos)
        if balls_vis is not None:
            balls_vis.update(mission.balls, mission.t, None)
        if frame % 6 == 0:
            for tr in trails:
                tr.flush()
        row = [round(mission.t, 3), len(mission.balls)]
        for a in mission.agents:
            row += [*[round(c, 3) for c in a.drone.pos], a.ctrl.state, int(a.arrived), int(a.failed)]
        rows.append(row)
        simulation_app.update()
        frame += 1
        if mission.t >= args.max_time:
            timed_out = True
            break
        if args.realtime:
            lag = frame * DT - (time.perf_counter() - wall0)
            if lag > 0:
                time.sleep(lag)
    for tr in trails:
        tr.flush()

    done = is_done(mission) and not timed_out
    stats = mission.stats()
    if args.grid_point is not None:
        stats["success"] = bool(done and all(a.arrived or a.failed for a in mission.agents))
        stats["reason"] = "grade chegou" if stats["success"] else ("tempo esgotado" if timed_out else "interrompido")
    stats["frames"] = frame
    stats["map"] = os.environ.get("DRONE_MAP") or "padrao"
    stats["grid"] = list(args.grid_point) if args.grid_point else None
    stats["fail_plan"] = [list(f) for f in args.fails]
    print("[resultado]", json.dumps(stats, indent=2, ensure_ascii=False))

    head = ["t", "balls"]
    for i in range(args.n):
        head += [f"d{i}_x", f"d{i}_y", f"d{i}_z", f"d{i}_state", f"d{i}_arrived", f"d{i}_failed"]
    with open(os.path.join(args.out, "swarm_trajectory.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    with open(os.path.join(args.out, "swarm_summary.json"), "w") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    usd_path = os.path.join(args.out, "swarm_scene.usda")
    stage.GetRootLayer().Export(usd_path)
    print(f"[saida] {args.out}  (swarm_scene.usda, swarm_trajectory.csv, swarm_summary.json)")

    t_end = time.perf_counter() + args.hold
    while args.hold > 0 and simulation_app.is_running() and time.perf_counter() < t_end:
        simulation_app.update()
        time.sleep(DT)

    return 0 if stats["success"] else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    finally:
        simulation_app.close()
    sys.exit(code)
