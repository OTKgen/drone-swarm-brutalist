"""
mission.py - Missao completa em Python puro: planeja a rota, voa e mede o resultado.

Nao importa nada do Isaac Sim. O script do Isaac Sim (isaac_drone.py) so chama
`mission.step(dt)` a cada quadro e desenha o resultado; os mesmos numeros saem
daqui quando voce roda `python test_all.py` no notebook.
"""
from __future__ import annotations

import math
import time

import scene_config as cfg
from drone_dynamics import DroneParams, PointMassDrone
from planner3d import Planner3D, WaypointFollower, path_length


class MissionError(RuntimeError):
    pass


class Mission:
    LOOKAHEAD = 2.0         # m a frente no caminho
    ARRIVE_DIST = 0.25      # m do objetivo
    ARRIVE_SPEED = 0.30     # m/s (precisa estar quase parado)
    TIMEOUT = 120.0         # s de simulacao

    def __init__(self, start=cfg.START, goal=cfg.GOAL, params: DroneParams | None = None):
        self.start, self.goal = tuple(start), tuple(goal)
        self.planner = Planner3D(
            cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION,
            drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY,
        )
        for _, obstacle in cfg.OBSTACLES:
            self.planner.add_obstacle(obstacle)

        t0 = time.perf_counter()
        try:
            self.path = self.planner.plan(self.start, self.goal)
        except ValueError as e:
            raise MissionError(f"Ponto inicial/final invalido: {e}") from e
        self.plan_time = time.perf_counter() - t0
        if self.path is None:
            raise MissionError("O planejador nao achou caminho entre START e GOAL.")

        self.follower = WaypointFollower(self.path, lookahead=self.LOOKAHEAD,
                                         arrive_tol=self.ARRIVE_DIST)
        self.drone = PointMassDrone(list(self.start), params or DroneParams())
        self.t = 0.0
        self.min_clearance = float("inf")
        self.collided = False
        self.finished = False
        self.success = False
        self.reason = ""
        self.target = self.start

    # ------------------------------------------------------------------
    def step(self, dt: float) -> None:
        if self.finished:
            return
        pos = tuple(self.drone.pos)
        self.target = self.follower.target(pos)
        self.drone.step(self.target, dt)
        self.t += dt

        pos = tuple(self.drone.pos)
        clear = self.planner.clearance(pos)
        self.min_clearance = min(self.min_clearance, clear)
        if clear <= cfg.DRONE_RADIUS or not self.planner.in_bounds(pos):
            self.collided = True
            self._finish(False, "colisao ou saiu dos limites")
            return
        if (math.dist(pos, self.goal) < self.ARRIVE_DIST
                and self.drone.speed < self.ARRIVE_SPEED):
            self._finish(True, "chegou ao objetivo")
        elif self.t >= self.TIMEOUT:
            self._finish(False, "tempo esgotado")

    def _finish(self, success: bool, reason: str) -> None:
        self.finished, self.success, self.reason = True, success, reason

    # ------------------------------------------------------------------
    def stats(self) -> dict:
        return {
            "success": self.success,
            "reason": self.reason,
            "flight_time_s": round(self.t, 2),
            "planning_time_ms": round(self.plan_time * 1000, 1),
            "waypoints": len(self.path),
            "path_length_m": round(path_length(self.path), 2),
            "straight_line_m": round(math.dist(self.start, self.goal), 2),
            "min_clearance_m": round(self.min_clearance, 3),
            "drone_radius_m": cfg.DRONE_RADIUS,
            "final_distance_to_goal_m": round(math.dist(self.drone.pos, self.goal), 3),
        }
