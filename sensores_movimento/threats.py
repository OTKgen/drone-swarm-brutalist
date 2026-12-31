"""
threats.py - Objetos lancados contra o drone (simulacao). Python puro.

`Ball`     : esfera em voo balistico (so gravidade), posicao analitica no tempo.
`Thrower`  : sorteia lancamentos mirados no drone (com adiantamento pela velocidade dele),
             sem atravessar obstaculos fixos. Conta lancamentos e acertos.

Quem usa: dodge_sim.py (teste sem ROS) e thrower_node.py (ROS 2).
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

G_VEC = (0.0, 0.0, -9.81)


def seg_point_dist(a, b, p) -> float:
    """Menor distancia entre o segmento a-b e o ponto p."""
    ab = [b[k] - a[k] for k in range(3)]
    n2 = sum(c * c for c in ab)
    t = 0.0 if n2 == 0 else max(0.0, min(1.0, sum((p[k] - a[k]) * ab[k] for k in range(3)) / n2))
    return math.dist([a[k] + ab[k] * t for k in range(3)], p)


@dataclass
class Ball:
    ident: int
    p0: tuple
    v0: tuple
    t0: float
    radius: float
    hit: bool = False
    gravity: float = 9.81

    def pos(self, t: float):
        s = t - self.t0
        g = (0.0, 0.0, -self.gravity)
        return tuple(self.p0[k] + self.v0[k] * s + 0.5 * g[k] * s * s for k in range(3))


@dataclass
class Thrower:
    bounds_min: tuple
    bounds_max: tuple
    obstacles: list                       # objetos com .distance(p)
    drone_radius: float = 0.35
    radius: float = 0.15                  # raio da bola (m)
    speed_range: tuple = (6.0, 9.0)       # m/s (velocidade media ate o alvo)
    dist_range: tuple = (9.0, 14.0)       # m (distancia do lancador ate o drone)
    lead: bool = True                     # mira onde o drone estara se nao reagir
    gravity: float = 9.81                 # 0 = linha reta
    seed: int = 1
    max_age: float = 8.0
    balls: list = field(default_factory=list)
    throws: int = 0
    hits: int = 0

    def __post_init__(self):
        self.rng = random.Random(self.seed)
        self._next_id = 0

    # ------------------------------------------------------------------
    def _inside(self, p, margin=0.2):
        return all(self.bounds_min[k] + margin <= p[k] <= self.bounds_max[k] - margin for k in range(3))

    def _trajectory_free(self, ball: Ball, dur: float) -> bool:
        n = max(8, int(dur / 0.05))
        for i in range(n + 1):
            p = ball.pos(ball.t0 + dur * i / n)
            if any(o.distance(p) <= ball.radius for o in self.obstacles):
                return False
        return True

    def throw(self, t: float, drone_pos, drone_vel):
        """Tenta criar um lancamento mirado no drone. Devolve a Ball ou None."""
        for _ in range(60):
            speed = self.rng.uniform(*self.speed_range)
            dist = self.rng.uniform(*self.dist_range)
            az = self.rng.uniform(0.0, 2.0 * math.pi)
            el = math.radians(self.rng.uniform(-10.0, 35.0))
            launch = (drone_pos[0] + dist * math.cos(el) * math.cos(az),
                      drone_pos[1] + dist * math.cos(el) * math.sin(az),
                      drone_pos[2] + dist * math.sin(el))
            if not self._inside(launch):
                continue
            tf = dist / speed
            aim = tuple(drone_pos[k] + (drone_vel[k] * tf if self.lead else 0.0) for k in range(3))
            tf = math.dist(launch, aim) / speed
            gv = (0.0, 0.0, -self.gravity)
            v0 = tuple((aim[k] - launch[k]) / tf - 0.5 * gv[k] * tf for k in range(3))
            ball = Ball(self._next_id, launch, v0, t, self.radius, gravity=self.gravity)
            if not self._trajectory_free(ball, tf):
                continue
            self._next_id += 1
            self.throws += 1
            self.balls.append(ball)
            return ball
        return None

    def step(self, t: float, t_prev: float, drone_pos):
        """Remove bolas fora do jogo e conta acertos (varre o segmento t_prev -> t)."""
        alive = []
        for b in self.balls:
            p_now = b.pos(t)
            if not b.hit and seg_point_dist(b.pos(max(t_prev, b.t0)), p_now, drone_pos) <= b.radius + self.drone_radius:
                b.hit = True
                self.hits += 1
            gone = (t - b.t0 > self.max_age or (self.gravity > 0 and p_now[2] < 0.0)
                    or not all(self.bounds_min[k] - 3.0 <= p_now[k] <= self.bounds_max[k] + 3.0 for k in range(3)))
            if not gone:
                alive.append(b)
        self.balls = alive


@dataclass
class ThrowGate:
    """Decide QUANDO lancar a proxima bola.

    So libera um lancamento quando: lancador ligado, nenhuma bola em voo e o drone esta em
    CRUISE (ou seja, ja voltou ao ponto de antes do desvio) ha pelo menos `rest_time` segundos.
    O primeiro lancamento espera `start_delay`. Se `wait_for_return` = False, volta ao modo
    antigo: uma bola a cada `interval` segundos.
    """
    rest_time: float = 1.0
    start_delay: float = 3.0
    wait_for_return: bool = True
    interval: float = 3.0
    ready_since: float | None = None
    first_done: bool = False
    last_throw: float = -1e9

    def reset(self):
        self.ready_since = None

    def update(self, t: float, enabled: bool, dodge_state: str, n_active: int) -> bool:
        if not enabled:
            self.ready_since = None
            return False
        if not self.wait_for_return:
            if t - self.last_throw >= self.interval:
                self.last_throw = t
                return True
            return False
        if dodge_state != "CRUISE" or n_active > 0:
            self.ready_since = None
            return False
        if self.ready_since is None:
            self.ready_since = t
        wait = self.rest_time if self.first_done else max(self.start_delay, self.rest_time)
        if t - self.ready_since >= wait:
            self.ready_since = None
            self.first_done = True
            self.last_throw = t
            return True
        return False
