"""
drone_dynamics.py - Drone simplificado (massa pontual com limites de velocidade/aceleracao).

Python puro. A dinamica roda AQUI (nao no motor de fisica do Isaac Sim); o Isaac Sim
so desenha o drone na posicao/orientacao calculada. Vantagens: roda igual em qualquer
maquina, e da pra testar sem GPU.

Modelo:
    v_des = clamp(kp * (alvo - pos), max_speed)        # quer ir ao alvo
    a_cmd = clamp((v_des - vel) / tau, max_accel)       # resposta de 1a ordem, limitada
    vel  += a_cmd * dt ;  pos += vel * dt

Atitude (so visual): um quadricoptero inclina o empuxo na direcao da aceleracao,
tilt = atan(a_horizontal / (g + a_z)). O yaw acompanha a direcao de movimento.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

G = 9.81


def _norm(v):
    return math.sqrt(sum(c * c for c in v))


def _clamp_norm(v, limit):
    n = _norm(v)
    if n <= limit or n == 0.0:
        return list(v)
    s = limit / n
    return [c * s for c in v]


@dataclass
class DroneParams:
    max_speed: float = 3.0     # m/s
    max_accel: float = 4.0     # m/s^2
    kp: float = 1.5            # ganho posicao -> velocidade desejada (1/s)
    tau: float = 0.35          # constante de tempo da resposta de velocidade (s)
    max_yaw_rate: float = 120.0  # graus/s
    max_tilt_deg: float = 35.0


@dataclass
class PointMassDrone:
    pos: list
    params: DroneParams = field(default_factory=DroneParams)
    vel: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    acc: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    yaw_deg: float = 0.0

    def __post_init__(self):
        self.pos = [float(c) for c in self.pos]

    @property
    def speed(self) -> float:
        return _norm(self.vel)

    def desired_velocity(self, target):
        """Velocidade que o drone quer ter para ir ao alvo (mesma conta do step)."""
        p = self.params
        err = [target[k] - self.pos[k] for k in range(3)]
        return _clamp_norm([p.kp * e for e in err], p.max_speed)

    def step(self, target, dt: float) -> None:
        """Um passo indo em direcao a um ponto-alvo."""
        self.step_velocity(self.desired_velocity(target), dt)

    def step_velocity(self, v_des, dt: float) -> None:
        """Um passo seguindo um comando de velocidade (usado pelo no ROS 2 via cmd_vel)."""
        p = self.params
        v_des = _clamp_norm(list(v_des), p.max_speed)
        a_cmd = _clamp_norm([(v_des[k] - self.vel[k]) / p.tau for k in range(3)], p.max_accel)
        self.acc = a_cmd
        for k in range(3):
            self.vel[k] += a_cmd[k] * dt
            self.pos[k] += self.vel[k] * dt
        self._update_yaw(dt)

    def _update_yaw(self, dt: float) -> None:
        vx, vy = self.vel[0], self.vel[1]
        if math.hypot(vx, vy) < 0.3:
            return  # quase parado: mantem o yaw
        desired = math.degrees(math.atan2(vy, vx))
        diff = (desired - self.yaw_deg + 180.0) % 360.0 - 180.0
        step = self.params.max_yaw_rate * dt
        self.yaw_deg += max(-step, min(step, diff))

    def attitude_deg(self):
        """(roll, pitch, yaw) em graus, ordem XYZ do USD (gira em X, depois Y, depois Z).

        pitch > 0 = nariz para baixo (aceleracao para frente);
        roll  < 0 = lado esquerdo para baixo (aceleracao para a esquerda).
        """
        yaw = math.radians(self.yaw_deg)
        fwd = (math.cos(yaw), math.sin(yaw))
        left = (-math.sin(yaw), math.cos(yaw))
        a_f = self.acc[0] * fwd[0] + self.acc[1] * fwd[1]
        a_l = self.acc[0] * left[0] + self.acc[1] * left[1]
        denom = max(G + self.acc[2], 1.0)
        lim = self.params.max_tilt_deg
        pitch = max(-lim, min(lim, math.degrees(math.atan2(a_f, denom))))
        roll = max(-lim, min(lim, -math.degrees(math.atan2(a_l, denom))))
        return roll, pitch, self.yaw_deg
