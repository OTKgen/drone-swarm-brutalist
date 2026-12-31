"""Sensores e rede simulados. O observador 0..N-1 e um drone; N e a base."""
import heapq
import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class SensorConfig:
    range_m: float = 6.0
    fov_deg: float = 220.0
    pos_sigma: float = 0.025
    vel_sigma: float = 0.10
    period: float = 0.10
    delay: float = 0.20
    loss: float = 0.10
    heartbeat: float = 0.25
    timeout: float = 1.25
    radio_pos: bool = True        # cada drone transmite a propria posicao por radio
    radio_period: float = 0.10    # s entre transmissoes
    radio_sigma: float = 0.10     # m de erro na posicao que o drone calcula de si mesmo
    radio_max_age: float = 1.0    # s: mensagem mais velha que isso e descartada

    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()):
            raise ValueError("parametro nao finito")
        if not (0 < self.fov_deg <= 360 and 0 <= self.loss <= 1 and self.range_m > 0
                and min(self.pos_sigma, self.vel_sigma, self.delay) >= 0
                and min(self.period, self.heartbeat, self.timeout) > 0):
            raise ValueError("parametros de sensor/rede invalidos")


class Network:
    def __init__(self, n, seed, config, suite=None):
        self.config = config
        self.suite = suite
        self.sensor = random.Random(seed + 2000)
        self.radio = random.Random(seed + 3000)
        self.tracks = [{} for _ in range(n)]
        self.last = [{j: 0.0 for j in range(n) if j != i} for i in range(n + 1)]
        self.pending = []
        self.next_ping = self.next_scan = 0.0
        self.sent = self.lost = 0
        self.gps = random.Random(seed + 6000)
        self.link = random.Random(seed + 7000)
        self.air = []
        self.heard = [{} for _ in range(n)]      # heard[i][j] = (hora, pos, vel, parado)
        self.next_tx = 0.0

    def _radio(self, mission):
        t, c = mission.t, self.config
        if t >= self.next_tx:
            self.next_tx = t + c.radio_period
            for a in mission.agents:
                if a.failed:
                    continue
                pos = tuple(self.gps.gauss(v, c.radio_sigma) for v in a.drone.pos)
                vel = tuple(self.gps.gauss(v, c.vel_sigma) for v in a.drone.vel)
                for b in mission.agents:
                    if b is not a and self.link.random() >= c.loss:
                        heapq.heappush(self.air, (t + c.delay, t, b.idx, a.idx, pos, vel, a.arrived))
        while self.air and self.air[0][0] <= t:
            _, stamp, i, j, pos, vel, parado = heapq.heappop(self.air)
            self.heard[i][j] = (stamp, pos, vel, parado)

    def fresh(self, observer, t):
        """{id: (posicao corrigida pelo atraso, velocidade, parado)} das mensagens recentes."""
        return {j: (tuple(p + v * (t - s) for p, v in zip(pos, vel)), vel, parado)
                for j, (s, pos, vel, parado) in self.heard[observer].items()
                if t - s <= self.config.radio_max_age}

    def missing(self, observer, t):
        return {j for j, stamp in self.last[observer].items() if t - stamp >= self.config.timeout}

    def update(self, mission):
        t, c = mission.t, self.config
        if c.radio_pos:
            self._radio(mission)
        if t >= self.next_ping:
            self.next_ping = t + c.heartbeat
            for a in mission.agents:
                if a.failed:
                    continue
                for i, peers in enumerate(self.last):
                    if a.idx not in peers:
                        continue
                    self.sent += 1
                    if self.radio.random() < c.loss:
                        self.lost += 1
                    else:
                        heapq.heappush(self.pending, (t + c.delay, t, i, a.idx))
        while self.pending and self.pending[0][0] <= t:
            _, stamp, i, j = heapq.heappop(self.pending)
            self.last[i][j] = stamp
        if t < self.next_scan:
            return
        self.next_scan = t + c.period
        if self.suite:
            for a in mission.agents:
                if a.failed:
                    self.suite.tracks[a.idx].clear()
                    self.tracks[a.idx] = {}
                else:
                    self.tracks[a.idx] = self.suite.scan(mission, a)
            return
        for a in mission.agents:
            tracks = self.tracks[a.idx]
            tracks.clear()
            if a.failed:
                continue
            yaw = math.radians(a.drone.yaw_deg)
            for b in mission.agents:
                if b is a:
                    continue
                dx, dy, dz = (v-u for u,v in zip(a.drone.pos,b.drone.pos))
                angle = math.atan2(dy,dx) - yaw
                bearing = abs(math.atan2(math.sin(angle),math.cos(angle)))
                if math.hypot(dx,dy,dz) > c.range_m or bearing > math.radians(c.fov_deg/2):
                    continue
                if not getattr(mission,"truth_sight",mission.sight)(a.drone.pos,b.drone.pos,lim=0.001):
                    continue
                pos = tuple(self.sensor.gauss(v,c.pos_sigma) for v in b.drone.pos)
                vel = tuple(self.sensor.gauss(v,c.vel_sigma) for v in b.drone.vel)
                tracks[b.idx] = (pos,vel)
