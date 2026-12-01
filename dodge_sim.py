"""
dodge_sim.py - Missao completa com bolas lancadas no drone, em Python puro (sem ROS, sem Isaac).

O drone voa START -> GOAL pela rota do A*. Um Thrower joga bolas contra ele. O
DodgeController analisa, desvia e volta ao ponto de antes do desvio.

    python dodge_sim.py                 # 1 missao, mostra o resumo
    python dodge_sim.py --trials 30     # varias missoes com sementes diferentes
"""
from __future__ import annotations

import argparse
import math

import scene_config as cfg
from dodge import CRUISE, DodgeController
from drone_dynamics import DroneParams, PointMassDrone
from planner3d import Planner3D, WaypointFollower
from threats import Thrower


def build_planner():
    pl = Planner3D(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION,
                   drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
    for _, o in cfg.OBSTACLES:
        pl.add_obstacle(o)
    return pl


def run(seed=1, throw_every=2.0, noise=0.02, timeout=90.0, dodge_on=True,
        speed_range=(6.0, 9.0), start=cfg.START, goal=cfg.GOAL, planner=None, path=None):
    planner = planner or build_planner()
    path = path or planner.plan(start, goal)
    follower = WaypointFollower(path, lookahead=2.0, arrive_tol=0.25)
    params = DroneParams()
    drone = PointMassDrone(list(start), params)
    ctrl = DodgeController(planner, params)
    thr = Thrower(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, [o for _, o in cfg.OBSTACLES],
                  drone_radius=cfg.DRONE_RADIUS, speed_range=speed_range, seed=seed)
    import random
    rng = random.Random(seed + 1000)

    dt, ctl_dt, obs_dt = 0.01, 0.02, 1.0 / 30.0
    t = t_ctl = t_obs = 0.0
    t_throw = 1.0
    v_cmd = (0.0, 0.0, 0.0)
    state = CRUISE
    arrived = False
    min_clear = float("inf")
    min_ball = float("inf")
    states_seen = set()
    last_anchor = None
    anchor_err = []
    while t < timeout:
        t += dt
        if t >= t_throw and t < timeout - 10:
            thr.throw(t, drone.pos, drone.vel)
            t_throw += throw_every
        thr.step(t, t - dt, drone.pos)
        for b in thr.balls:
            min_ball = min(min_ball, math.dist(b.pos(t), drone.pos) - b.radius)
        if t >= t_obs:
            t_obs += obs_dt
            if dodge_on:
                ctrl.observe(t, [(b.ident, tuple(c + rng.gauss(0, noise) for c in b.pos(t)), b.radius)
                                 for b in thr.balls])
        if t >= t_ctl:
            t_ctl += ctl_dt
            pos = tuple(drone.pos)
            if not arrived:
                tgt = follower.target(pos)
                v_nom = [params.kp * (tgt[k] - pos[k]) for k in range(3)]
                n = math.sqrt(sum(c * c for c in v_nom))
                if n > params.max_speed:
                    v_nom = [c * params.max_speed / n for c in v_nom]
            else:
                v_nom = [0.0, 0.0, 0.0]
            prev_state = ctrl.state
            v_cmd, state = ctrl.update(t, pos, drone.vel, v_nom) if dodge_on else (v_nom, CRUISE)
            if prev_state != CRUISE and state == CRUISE and last_anchor is not None:
                anchor_err.append(math.dist(pos, last_anchor))
            if state != CRUISE and ctrl.anchor is not None:
                last_anchor = ctrl.anchor
            states_seen.add(state)
            if (not arrived and state == CRUISE and math.dist(pos, goal) < 0.25
                    and drone.speed < 0.3):
                arrived = True
        drone.step_velocity(v_cmd, dt)
        min_clear = min(min_clear, planner.clearance(tuple(drone.pos)))
        if arrived and not thr.balls and state == CRUISE and t > t_throw - throw_every + 0.5:
            break
    return {
        "seed": seed, "t": round(t, 2), "arrived": arrived,
        "throws": thr.throws, "hits": thr.hits, "dodges": ctrl.dodges,
        "wall_hit": min_clear <= cfg.DRONE_RADIUS, "min_clear": round(min_clear, 2),
        "max_detour": round(ctrl.max_detour, 2), "anchor_err": [round(e, 2) for e in anchor_err],
        "states": sorted(states_seen), "log": ctrl.log, "final_state": ctrl.state,
        "final_dist": round(math.dist(drone.pos, goal), 2),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--every", type=float, default=2.0)
    ap.add_argument("--no-dodge", action="store_true")
    a = ap.parse_args()
    pl = build_planner()
    path = pl.plan(cfg.START, cfg.GOAL)
    res = [run(a.seed + i, a.every, dodge_on=not a.no_dodge, planner=pl, path=path) for i in range(a.trials)]
    if a.trials == 1:
        r = res[0]
        for k, v in r.items():
            if k != "log":
                print(f"{k}: {v}")
        for tt, txt in r["log"]:
            print(f"  t={tt:6.2f}  {txt}")
    else:
        tot_t = sum(r["throws"] for r in res)
        tot_h = sum(r["hits"] for r in res)
        print(f"missoes: {len(res)} | chegaram: {sum(r['arrived'] for r in res)} | "
              f"bolas: {tot_t} | acertos no drone: {tot_h} | bateu em obstaculo: {sum(r['wall_hit'] for r in res)}")
        print("seeds com acerto:", [r["seed"] for r in res if r["hits"]])
