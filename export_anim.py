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
ap.add_argument("--map", default="", help="brutalista = mapa de espinhos")
ap.add_argument("--swarm", type=int, default=0, help="N drones em enxame (bolas em linha reta)")
args = ap.parse_args()

DT, EVERY = 1.0 / 60.0, 2          # simula a 60 Hz, grava a 30 Hz
os.makedirs(args.out, exist_ok=True)
if args.swarm:
    mission = SwarmMission(n=args.swarm, seed=args.seed, rest_time=args.rest)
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

frame = 0
while not mission.finished:
    mission.step(DT)
    if int(round(mission.t / DT)) % EVERY == 0:
        tc = Usd.TimeCode(frame)
        if args.swarm:
            for v, a in zip(visuals, mission.agents):
                v.update(a.drone.pos, a.drone.attitude_deg(), DT * EVERY, tc)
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
print(f"{frame} quadros ({frame / 30:.1f} s) | chegou: {s['success']} | bolas: {s['balls_thrown']} "
      f"| acertos: {s['balls_hit_drone']} | desvios: {s['dodges']}")
if args.swarm:
    print(f"enxame: {s['arrived']}/{s['drones']} chegaram | colisoes entre drones: {s['drone_collisions']} "
          f"| menor distancia entre drones: {s['min_pair_dist_m']} m")
print(f"arquivos: {usda}  {usdz}")
