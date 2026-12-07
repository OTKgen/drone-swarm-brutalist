"""
bench_robust.py - Testes de robustez do enxame (sem ROS, sem GPU).

    DRONE_MAP=padrao      python3 tools/bench_robust.py --out robust_padrao.json
    DRONE_MAP=brutalista  python3 tools/bench_robust.py --quick

Cenarios:
  porta     : parede com uma porta de largura W; 4 drones atravessam (todos no mesmo sentido, e metade em cada sentido)
  falha     : um drone falha (paira ou cai) em t = 2, 5 ou 8 s; os outros precisam chegar sem tocar nele
  falhaporta: o drone que falha PARA NA PORTA e a bloqueia; os outros nao podem bater (podem ficar sem rota)
  falhagrade: falha de um seguidor / do lider durante a grade
  bolas     : bolas mais rapidas e mais perto (escada de dificuldade) e duas bolas ao mesmo tempo
Metricas: chegaram, menor distancia entre drones (toque < 0,7 m), toques, tempo, bolas lancadas/acertos.
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import scene_config as cfg   # noqa: E402
import swarm as S            # noqa: E402
from planner3d import Box   # noqa: E402

DT = 1 / 60
WALL_X = (9.5, 10.5)


def door_mission(width, two_way, n=4, tmax=90.0):
    m = S.SwarmMission(n=n, seed=1, throw=False, live=True, hold=True)
    m.planner.obstacles.clear()
    m.planner._free_cache.clear()
    hi_z = cfg.BOUNDS_MAX[2]
    m.planner.add_obstacle(Box((WALL_X[0], 0.0, 0.0), (WALL_X[1], 10.0 - width / 2, hi_z)))
    m.planner.add_obstacle(Box((WALL_X[0], 10.0 + width / 2, 0.0), (WALL_X[1], 20.0, hi_z)))
    ys = [7.2, 8.8, 11.2, 12.8][:n]
    items = []
    for i, y in enumerate(ys):
        right_to_left = two_way and i % 2 == 1
        x0, x1 = (17.0, 3.0) if right_to_left else (3.0, 17.0)
        m.agents[i].drone.pos[:] = [x0, y, 3.0]
        m.agents[i].drone.vel[:] = [0.0, 0.0, 0.0]
        items.append((i, (x1, y, 3.0)))
    errors = m.set_goals(items)
    return m, errors


def run_until(m, tmax, hook=None):
    stall = [0.0] * len(m.agents)
    max_stall = 0.0
    while m.t < tmax:
        m.step(DT)
        if hook:
            hook(m)
        for i, a in enumerate(m.agents):
            if not a.arrived and not a.failed and a.drone.speed < 0.1:
                stall[i] += DT
                max_stall = max(max_stall, stall[i])
            else:
                stall[i] = 0.0
        if all(a.arrived or a.failed for a in m.agents):
            return True, max_stall
    return False, max_stall


def row(m, ok, stall, **extra):
    d = dict(ok=ok, t=round(m.t, 1), min_pair=round(m.min_pair, 2), touch=m.collisions,
             crashed=any(a.crashed and not a.failed for a in m.agents), stall=round(stall, 1),
             hits=m.thrower.hits, throws=m.thrower.throws, dodges=[a.ctrl.dodges for a in m.agents])
    d.update(extra)
    return d


def sc_door(width, two_way):
    m, errors = door_mission(width, two_way)
    if errors:
        return dict(ok=False, no_route=True, errors=list(errors.values())[:1], t=0, min_pair=None, touch=0,
                    crashed=False, stall=0, hits=0, throws=0, dodges=[])
    ok, stall = run_until(m, 90.0)
    return row(m, ok, stall)


def sc_fail(n, k, t_fail, fall):
    m = S.SwarmMission(n=n, seed=1, throw=False)
    state = {"done": False}

    def hook(m):
        if not state["done"] and m.t >= t_fail:
            state["done"] = True
            state["err"] = m.fail(k, fall=fall)
    ok, stall = run_until(m, 90.0, hook)
    return row(m, ok, stall, fail_errors=len(state.get("err", {})))


def sc_fail_door(width, fall):
    m, errors = door_mission(width, True)
    state = {"done": False}

    def hook(m):
        if not state["done"] and m.agents[0].drone.pos[0] > WALL_X[0] - 0.3:
            state["done"] = True
            state["err"] = m.fail(0, fall=fall)
    ok, stall = run_until(m, 60.0, hook)
    blocked = len(state.get("err", {}))
    return row(m, ok, stall, blocked=blocked, failed_at=state["done"])


def sc_fail_grid(n, who, t_fail=8.0):
    m = S.SwarmMission(n=n, seed=1, throw=False, live=True, hold=True)
    goal = (17.0, 3.0, 4.0)
    m.set_formation(goal, cols=2)
    state = {"done": False}

    def hook(m):
        if not state["done"] and m.t >= t_fail:
            state["done"] = True
            m.fail(0 if who == "lider" else 1, fall=False)
    stop_t = 90.0
    while m.t < stop_t:
        m.step(DT)
        hook(m)
        if state["done"] and m.pending is None and all(a.arrived or a.failed for a in m.agents):
            break
    return row(m, all(a.arrived or a.failed for a in m.agents), 0.0)


LEVELS = {                     # (velocidade m/s, distancia m) do lancamento
    "padrao 6-9 m/s, 9-14 m": ((6.0, 9.0), (9.0, 14.0)),
    "rapida 9-12 m/s": ((9.0, 12.0), (9.0, 14.0)),
    "mais rapida 12-16 m/s": ((12.0, 16.0), (9.0, 14.0)),
    "perto 9-12 m/s, 5-8 m": ((9.0, 12.0), (5.0, 8.0)),
}


def sc_balls(level, seed, n=4, double=False):
    spd, dist = LEVELS[level]
    m = S.SwarmMission(n=n, seed=seed, throw=not double, rest_time=0.3, start_delay=2.0)
    m.thrower.speed_range, m.thrower.dist_range = spd, dist
    nxt = [2.5]

    def hook(m):
        if double and m.t >= nxt[0]:
            nxt[0] = m.t + 2.5
            live = [a for a in m.agents if not a.failed and not a.arrived]
            for a in m.rng.sample(live, min(2, len(live))):
                m.thrower.throw(m.t, a.drone.pos, a.drone.vel)
    ok, stall = run_until(m, 120.0, hook)
    return row(m, ok, stall)


def agg(rows):
    k = len(rows)
    mp = [r["min_pair"] for r in rows if r["min_pair"] is not None]
    return dict(runs=k, ok=sum(bool(r["ok"]) for r in rows), no_route=sum(bool(r.get("no_route")) for r in rows),
                min_pair=min(mp) if mp else None, touch=sum(r["touch"] for r in rows),
                crashed=sum(bool(r["crashed"]) for r in rows),
                t_mean=round(sum(r["t"] for r in rows) / k, 1), stall_max=max(r["stall"] for r in rows),
                throws=sum(r["throws"] for r in rows), hits=sum(r["hits"] for r in rows),
                max_dodges=max((max(r["dodges"]) if r["dodges"] else 0) for r in rows))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--only", default="", help="porta,falha,falhaporta,falhagrade,bolas")
    a = ap.parse_args()
    only = set(a.only.split(",")) if a.only else {"porta", "falha", "falhaporta", "falhagrade", "bolas"}
    t0 = time.time()
    res = {}
    if "porta" in only:
        for w in ((3.0, 2.0) if a.quick else (3.0, 2.4, 2.0, 1.8)):
            for two in (False, True):
                res[f"porta {w} m {'2 sentidos' if two else '1 sentido'}"] = [sc_door(w, two)]
    if "falha" in only:
        for fall in (False, True):
            rows = []
            for k in ((0, 2) if a.quick else (0, 1, 3)):
                for tf in ((3.0,) if a.quick else (2.0, 5.0, 8.0)):
                    rows.append(sc_fail(4, k, tf, fall))
            res[f"falha n=4 {'queda' if fall else 'paira'}"] = rows
    if "falhaporta" in only:
        for fall in (False, True):
            res[f"falha na porta 2.4 m {'queda' if fall else 'paira'}"] = [sc_fail_door(2.4, fall)]
    if "falhagrade" in only:
        for who in ("seguidor", "lider"):
            res[f"falha na grade ({who}) n=4"] = [sc_fail_grid(4, who)]
    if "bolas" in only:
        for level in (list(LEVELS)[:2] if a.quick else LEVELS):
            res[f"bolas {level}"] = [sc_balls(level, sd) for sd in ((1,) if a.quick else (1, 2, 3))]
        res["2 bolas juntas 6-9 m/s"] = [sc_balls("padrao 6-9 m/s, 9-14 m", sd, double=True)
                                          for sd in ((1,) if a.quick else (1, 2, 3))]
        res["2 bolas juntas 9-12 m/s"] = [sc_balls("rapida 9-12 m/s", sd, double=True)
                                           for sd in ((1,) if a.quick else (1, 2, 3))]
    print(f"mapa={os.environ.get('DRONE_MAP', 'padrao') or 'padrao'}  ({time.time() - t0:.0f} s)")
    print(f"{'cenario':38} {'ok':>5} {'sem rota':>8} {'menor':>6} {'toques':>6} {'bateu':>5} {'parado s':>8} {'t_med':>6} {'bolas':>6} {'acertos':>7} {'desv':>5}")
    out = {}
    for k, rows in res.items():
        s = agg(rows)
        out[k] = dict(summary=s, rows=rows)
        print(f"{k:38} {s['ok']:>2}/{s['runs']:<2} {s['no_route']:>8} {str(s['min_pair']):>6} {s['touch']:>6} {s['crashed']:>5} "
              f"{s['stall_max']:>8} {s['t_mean']:>6} {s['throws']:>6} {s['hits']:>7} {s['max_dodges']:>5}")
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
