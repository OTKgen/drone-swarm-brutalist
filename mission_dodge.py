"""
mission_dodge.py - Missao com bolas lancadas + desvio + retorno, em Python puro (sem ROS, sem Isaac).

Mesma interface do mission.py (`step(dt)`, `finished`, `success`, `stats()`), entao o isaac_drone.py
troca uma classe pela outra. Usa dodge.py (DodgeController) e threats.py (Thrower, ThrowGate).
"""
from __future__ import annotations

import math
import random

import scene_config as cfg
from dodge import CRUISE, DodgeController
from mission import Mission
from threats import ThrowGate, Thrower


class DodgeMission(Mission):
    OBS_DT = 1.0 / 30.0     # a "medida" das bolas chega a 30 Hz

    def __init__(self, *, seed=1, ballistic=True, rest_time=1.0, start_delay=3.0,
                 noise=0.02, throw=True, **kw):
        super().__init__(**kw)
        g = 9.81 if ballistic else 0.0
        self.ctrl = DodgeController(self.planner, self.drone.params, gravity=g)
        self.thrower = Thrower(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, [o for _, o in cfg.OBSTACLES],
                               drone_radius=cfg.DRONE_RADIUS, gravity=g, seed=seed)
        self.gate = ThrowGate(rest_time=rest_time, start_delay=start_delay)
        self.rng = random.Random(seed + 1000)
        self.noise = noise
        self.enabled = throw
        self._t_obs = 0.0
        self.states_seen = {CRUISE}

    # visuais ------------------------------------------------------------
    @property
    def balls(self):
        return self.thrower.balls

    @property
    def state(self):
        return self.ctrl.state

    @property
    def anchor(self):
        return self.ctrl.anchor

    # --------------------------------------------------------------------
    def step(self, dt: float) -> None:
        if self.finished:
            return
        t_prev, self.t = self.t, self.t + dt
        d = self.drone
        if self.gate.update(self.t, self.enabled, self.ctrl.state, len(self.thrower.balls)):
            self.thrower.throw(self.t, d.pos, d.vel)
        self.thrower.step(self.t, t_prev, d.pos)
        if self.t >= self._t_obs:
            self._t_obs = self.t + self.OBS_DT
            self.ctrl.observe(self.t, [
                (b.ident, tuple(c + self.rng.gauss(0.0, self.noise) for c in b.pos(self.t)), b.radius)
                for b in self.thrower.balls])

        pos = tuple(d.pos)
        if self.ctrl.state == CRUISE:
            self.target = self.follower.target(pos)     # em DODGE/RETURN o alvo congela
        p = d.params
        v_nom = [p.kp * (self.target[k] - pos[k]) for k in range(3)]
        n = math.sqrt(sum(c * c for c in v_nom))
        if n > p.max_speed:
            v_nom = [c * p.max_speed / n for c in v_nom]
        v_cmd, state = self.ctrl.update(self.t, pos, d.vel, v_nom)
        self.states_seen.add(state)
        d.step_velocity(v_cmd, dt)
        for k in range(3):                              # fisica simples: nao sai do mapa
            lo, hi = cfg.BOUNDS_MIN[k], cfg.BOUNDS_MAX[k]
            if d.pos[k] < lo or d.pos[k] > hi:
                d.pos[k] = min(max(d.pos[k], lo), hi)
                d.vel[k] = 0.0

        pos = tuple(d.pos)
        clear = self.planner.clearance(pos)
        self.min_clearance = min(self.min_clearance, clear)
        if clear <= cfg.DRONE_RADIUS:
            self.collided = True
            self._finish(False, "colisao com obstaculo fixo")
        elif (state == CRUISE and math.dist(pos, self.goal) < self.ARRIVE_DIST
              and d.speed < self.ARRIVE_SPEED):
            self._finish(True, "chegou ao objetivo")
        elif self.t >= self.TIMEOUT:
            self._finish(False, "tempo esgotado")

    def stats(self) -> dict:
        s = super().stats()
        s.update({"balls_thrown": self.thrower.throws, "balls_hit_drone": self.thrower.hits,
                  "dodges": self.ctrl.dodges, "max_detour_m": round(self.ctrl.max_detour, 2),
                  "dodge_log": self.ctrl.log[-20:]})
        return s
