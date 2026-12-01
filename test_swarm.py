"""
test_swarm.py - Mapa brutalista + enxame, em Python puro.   python test_swarm.py
(~1-2 min: planeja varias rotas em Python puro)
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


CODE = r"""
import json, swarm, scene_config as cfg
from planner3d import Planner3D, verify
pl = Planner3D(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION, drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
for _, o in cfg.OBSTACLES: pl.add_obstacle(o)
p = pl.plan(cfg.START, cfg.GOAL)
res = [swarm.run(3, s) for s in (1, 2, 3, 4)]
print(json.dumps({"n_obs": len(cfg.OBSTACLES), "route_ok": bool(p) and verify(p, pl),
  "route_len": sum(((a[0]-b[0])**2+(a[1]-b[1])**2+(a[2]-b[2])**2)**.5 for a, b in zip(p, p[1:])), "res": res,
  "kinds": sorted({n.split('_')[0] for n, _ in cfg.OBSTACLES})}))
"""


def run(map_name):
    env = dict(os.environ, DRONE_MAP=map_name)
    out = subprocess.run([sys.executable, "-c", CODE], cwd=HERE, env=env, capture_output=True, text=True, timeout=1500)
    if out.returncode:
        print(out.stderr[-800:])
    import json
    return json.loads(out.stdout.strip().splitlines()[-1])


if __name__ == "__main__":
    for name, label in (("brutalista", "mapa brutalista"), ("", "mapa padrao")):
        print(f"\n[{label}: rota + enxame de 3 drones com bolas]")
        r = run(name)
        if name:
            check("tem espinhos de chao, de teto, colunas e o muro com porta",
                  {"espinho", "coluna", "muro"} <= set(r["kinds"]), f"({r['n_obs']} blocos)")
            check("rota START->GOAL existe, e segura e faz desvio (> 24.15 m)",
                  r["route_ok"] and r["route_len"] > 24.15, f"({r['route_len']:.1f} m)")
        res = r["res"]
        check("todos os drones chegam em todas as missoes", all(x["success"] for x in res))
        check("nenhuma colisao entre drones", sum(x["drone_collisions"] for x in res) == 0,
              f"(menor distancia {min(x['min_pair_dist_m'] for x in res)} m)")
        check("nenhuma bola acerta", sum(x["balls_hit_drone"] for x in res) == 0,
              f"({sum(x['balls_thrown'] for x in res)} bolas)")
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
