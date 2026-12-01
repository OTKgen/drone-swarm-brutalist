"""
swarm.py - Enxame de N drones, Python puro (sem ROS, sem Isaac). Cada drone:
  - planeja a PROPRIA rota (A*) do seu ponto de partida ao seu ponto de chegada (formacao);
  - usa um DodgeController proprio, que trata como "ameacas" as bolas lancadas E os outros drones.

Como os drones se evitam (sem comunicacao complexa, so posicoes):
  - Prioridade por indice: o drone i desvia dos drones j < i (os de menor indice nao cedem).
    Isso evita o impasse de dois drones cedendo ao mesmo tempo.
  - Drone que ja CHEGOU e esta parado vira obstaculo para todos os outros.
Limite: usa bolas em linha reta (gravidade 0), porque o DodgeController tem uma gravidade so.
"""
from __future__ import annotations

import math
import random

import scene_config as cfg
from dodge import CRUISE, DodgeController
from drone_dynamics import DroneParams, PointMassDrone
from planner3d import Planner3D, WaypointFollower
from threats import ThrowGate, Thrower

# deslocamentos (x, y, z) da formacao em torno de START / GOAL
START_OFFS = [(0, 0, 0), (2, 0, 0.8), (0, 2, 1.6), (2, 2, 2.4), (4, 0, 0.4), (0, 4, 1.2)]
GOAL_OFFS = [(0, 0, 0), (-2, 0, 0.8), (0, -2, 1.6), (-2, -2, 2.4), (-4, 0, 0.4), (0, -4, 1.2)]


def free_spot(planner, p, taken, min_sep=1.6):
    """Ponto livre mais proximo de p (busca em volta), longe dos ja usados."""
    best = None
    for r in [0.0] + [0.5 * k for k in range(1, 13)]:
        for k in range(16 if r else 1):
            a = 2 * math.pi * k / 16
            q = (p[0] + r * math.cos(a), p[1] + r * math.sin(a), p[2])
            if planner.is_free(q) and all(math.dist(q, t) >= min_sep for t in taken):
                return q
    return best


class Agent:
    def __init__(self, idx, start, goal, planner, params):
        self.idx, self.goal = idx, goal
        self.path = planner.plan(start, goal)
        if self.path is None:
            raise RuntimeError(f"drone {idx}: sem caminho {start} -> {goal}")
        self.follower = WaypointFollower(self.path, lookahead=2.0, arrive_tol=0.25)
        self.drone = PointMassDrone(list(start), params)
        self.ctrl = DodgeController(planner, params, gravity=0.0)
        self.target = start
        self.arrived = False
        self.crashed = False
        self.min_clear = float("inf")


class SwarmMission:
    OBS_DT = 1.0 / 30.0
    TIMEOUT = 150.0

    def __init__(self, n=3, seed=1, throw=True, rest_time=1.0, start_delay=3.0, noise=0.02):
        if not 1 <= n <= len(START_OFFS):
            raise ValueError(f"n entre 1 e {len(START_OFFS)}")
        self.planner = Planner3D(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION,
                                 drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
        for _, o in cfg.OBSTACLES:
            self.planner.add_obstacle(o)
        params = DroneParams()
        self.agents = []
        starts, goals = [], []
        for i in range(n):
            s = free_spot(self.planner, tuple(a + b for a, b in zip(cfg.START, START_OFFS[i])), starts)
            g = free_spot(self.planner, tuple(a + b for a, b in zip(cfg.GOAL, GOAL_OFFS[i])), goals)
            if s is None or g is None:
                raise RuntimeError(f"drone {i}: nao achei ponto livre de partida/chegada")
            starts.append(s)
            goals.append(g)
            self.agents.append(Agent(i, s, g, self.planner, params))
        self.thrower = Thrower(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, [o for _, o in cfg.OBSTACLES],
                               drone_radius=cfg.DRONE_RADIUS, gravity=0.0, seed=seed)
        self.gate = ThrowGate(rest_time=rest_time, start_delay=start_delay)
        self.rng = random.Random(seed + 1000)
        self.enabled, self.noise = throw, noise
        self.t = 0.0
        self._t_obs = 0.0
        self.finished = False
        self.success = False
        self.reason = ""
        self.collisions = 0            # pares de drones que se tocaram (conta 1 por par)
        self._touching = set()
        self.min_pair = float("inf")

    @property
    def balls(self):
        return self.thrower.balls

    def _noise(self, p):
        return tuple(c + self.rng.gauss(0.0, self.noise) for c in p)

    def _observe(self):
        balls = [(b.ident, self._noise(b.pos(self.t)), b.radius) for b in self.thrower.balls]
        for a in self.agents:
            items = list(balls)
            for o in self.agents:
                if o is a:
                    continue
                if o.idx < a.idx or o.arrived:          # prioridade + parados no objetivo
                    items.append((1000 + o.idx, tuple(o.drone.pos), cfg.DRONE_RADIUS))
            a.ctrl.observe(self.t, items)

    def step(self, dt):
        if self.finished:
            return
        t_prev, self.t = self.t, self.t + dt
        all_cruise = all(a.ctrl.state == CRUISE for a in self.agents)
        if self.gate.update(self.t, self.enabled, CRUISE if all_cruise else "DODGE", len(self.thrower.balls)):
            tgt = self.agents[self.rng.randrange(len(self.agents))]
            self.thrower.throw(self.t, tgt.drone.pos, tgt.drone.vel)
        for a in self.agents:
            self.thrower.step(self.t, t_prev, a.drone.pos)
        if self.t >= self._t_obs:
            self._t_obs = self.t + self.OBS_DT
            self._observe()

        for a in self.agents:
            d = a.drone
            pos = tuple(d.pos)
            if a.ctrl.state == CRUISE and not a.arrived:
                a.target = a.follower.target(pos)
            p = d.params
            v_nom = [0.0, 0.0, 0.0] if a.arrived else [p.kp * (a.target[k] - pos[k]) for k in range(3)]
            n = math.sqrt(sum(c * c for c in v_nom))
            if n > p.max_speed:
                v_nom = [c * p.max_speed / n for c in v_nom]
            v, st = a.ctrl.update(self.t, pos, d.vel, v_nom)
            d.step_velocity(v, dt)
            for k in range(3):
                lo, hi = cfg.BOUNDS_MIN[k], cfg.BOUNDS_MAX[k]
                if d.pos[k] < lo or d.pos[k] > hi:
                    d.pos[k], d.vel[k] = min(max(d.pos[k], lo), hi), 0.0
            a.min_clear = min(a.min_clear, self.planner.clearance(tuple(d.pos)))
            if a.min_clear <= cfg.DRONE_RADIUS:
                a.crashed = True
            if (not a.arrived and st == CRUISE and math.dist(d.pos, a.goal) < 0.25 and d.speed < 0.3):
                a.arrived = True

        for i, a in enumerate(self.agents):
            for b in self.agents[i + 1:]:
                dist = math.dist(a.drone.pos, b.drone.pos)
                self.min_pair = min(self.min_pair, dist)
                key = (a.idx, b.idx)
                if dist < 2 * cfg.DRONE_RADIUS:
                    if key not in self._touching:
                        self._touching.add(key)
                        self.collisions += 1
                else:
                    self._touching.discard(key)

        if all(a.arrived for a in self.agents):
            self._finish(True, "todos chegaram")
        elif any(a.crashed for a in self.agents):
            self._finish(False, "um drone bateu em obstaculo fixo")
        elif self.t >= self.TIMEOUT:
            self._finish(False, "tempo esgotado")

    def _finish(self, ok, why):
        self.finished, self.success, self.reason = True, ok, why

    def stats(self):
        return {
            "success": self.success, "reason": self.reason, "time_s": round(self.t, 2),
            "drones": len(self.agents), "arrived": sum(a.arrived for a in self.agents),
            "balls_thrown": self.thrower.throws, "balls_hit_drone": self.thrower.hits,
            "drone_collisions": self.collisions, "min_pair_dist_m": round(self.min_pair, 2),
            "dodges": [a.ctrl.dodges for a in self.agents],
            "min_clearance_m": [round(a.min_clear, 2) for a in self.agents],
        }


def run(n=3, seed=1, throw=True, dt=1.0 / 60.0):
    m = SwarmMission(n=n, seed=seed, throw=throw)
    while not m.finished:
        m.step(dt)
    return m.stats()


if __name__ == "__main__":
    import argparse
    import json
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-balls", action="store_true")
    a = ap.parse_args()
    print(json.dumps(run(a.n, a.seed, not a.no_balls), indent=2))
