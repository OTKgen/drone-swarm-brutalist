"""
export_anim.py - Gera o VOO ANIMADO em USD, sem Isaac Sim e sem GPU (so `pip install usd-core`).

    python3 export_anim.py                  # bolas em arco, saida/voo_animado.usda e .usdz
    python3 export_anim.py --straight --seed 4 --out saida

Abra o .usda/.usdz num visualizador (Blender 4+: File > Import > USD, depois tecla Espaco; usdview;
visualizadores online de USD, veja o README). 30 quadros por segundo.
"""
import argparse
import os
import sys

if "--map" in sys.argv:       # tem que valer ANTES de importar scene_config
    os.environ["DRONE_MAP"] = sys.argv[sys.argv.index("--map") + 1]

from pxr import Usd, UsdUtils

import scene_builder as sb
from mission_dodge import DodgeMission
from swarm import SwarmMission

ap = argparse.ArgumentParser()
ap.add_argument("--out", default="saida")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--straight", action="store_true")
ap.add_argument("--rest", type=float, default=1.0)
ap.add_argument("--no-balls", action="store_true", help="so mobilidade: sem bolas lancadas (so com --swarm)")
ap.add_argument("--map", default="", help="brutalista = mapa de espinhos")
ap.add_argument("--swarm", type=int, default=0, help="N drones em enxame (bolas em linha reta)")
ap.add_argument("--grid", default="", metavar="X,Y,Z", help="enxame voa em GRADE ate esse ponto")
ap.add_argument("--fail", action="append", default=[], metavar="I@T[:queda]",
                help="enxame: falha do drone I no instante T (paira; ':queda' = cai). Pode repetir.")
ap.add_argument("--max-time", type=float, default=150.0, help="limite de tempo simulado (s)")
args = ap.parse_args()
from isaac_common import parse_fail, parse_point    # noqa: E402  (sem imports do Isaac: so texto)
try:
    fails = sorted(parse_fail(f) for f in args.fail)
    grid = parse_point(args.grid) if args.grid else None
except ValueError as err:
    ap.error(str(err))
if (fails or grid) and not args.swarm:
    ap.error("--fail e --grid so valem com --swarm N")

DT, EVERY = 1.0 / 60.0, 2          # simula a 60 Hz, grava a 30 Hz
os.makedirs(args.out, exist_ok=True)
if args.swarm:
    mission = SwarmMission(n=args.swarm, seed=args.seed, rest_time=args.rest, throw=not args.no_balls,
                           live=grid is not None, hold=grid is not None)
    if grid is not None:
        mission.set_formation(grid)
else:
    mission = DodgeMission(seed=args.seed, ballistic=not args.straight, rest_time=args.rest)
usda = os.path.join(args.out, "voo_animado.usda")
stage = Usd.Stage.CreateNew(usda)
sb.build_scene(stage, path_points=None if args.swarm else mission.path)
if args.swarm:
    visuals = [sb.DroneVisual(stage, root=f"/World/Drone{i}") for i in range(args.swarm)]
else:
    visuals = [sb.DroneVisual(stage)]
balls = sb.BallsVisual(stage)

def swarm_done():
    if mission.finished:
        return True
    if grid is None:
        return False
    n = len(mission.agents)
    ok = mission.pending is None and (n < 2 or mission.agents[1].mode == "trail")
    return ok and mission.t > 1.0 and all(a.arrived or a.failed for a in mission.agents)


frame = 0
while not (swarm_done() if args.swarm else mission.finished) and mission.t < args.max_time:
    while args.swarm and fails and mission.t >= fails[0][1]:
        i, _, fall = fails.pop(0)
        mission.fail(i, fall=fall)
    mission.step(DT)
    if int(round(mission.t / DT)) % EVERY == 0:
        tc = Usd.TimeCode(frame)
        if args.swarm:
            for v, a in zip(visuals, mission.agents):
                v.update(a.drone.pos, a.drone.attitude_deg(), 0.0 if a.failed else DT * EVERY, tc)
            anchor = None
        else:
            visuals[0].update(mission.drone.pos, mission.drone.attitude_deg(), DT * EVERY, tc)
            anchor = mission.anchor
        balls.update(mission.balls, mission.t, anchor, tc)
        frame += 1
stage.SetStartTimeCode(0)
stage.SetEndTimeCode(max(frame - 1, 1))
stage.SetTimeCodesPerSecond(30.0)
stage.SetFramesPerSecond(30.0)
stage.GetRootLayer().Save()
usdz = os.path.join(args.out, "voo_animado.usdz")
UsdUtils.CreateNewUsdzPackage(usda, usdz)
s = mission.stats()
if args.swarm and grid is not None:
    s["success"] = swarm_done()
print(f"{frame} quadros ({frame / 30:.1f} s) | chegou: {s['success']} | bolas: {s['balls_thrown']} "
      f"| acertos: {s['balls_hit_drone']} | desvios: {s['dodges']}")
if args.swarm:
    print(f"enxame: {s['arrived']}/{s['drones']} chegaram | colisoes entre drones: {s['drone_collisions']} "
          f"| menor distancia entre drones: {s['min_pair_dist_m']} m")
print(f"arquivos: {usda}  {usdz}")
