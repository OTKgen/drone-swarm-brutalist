"""Sensores de vizinhanca (UWB, camera de profundidade, ToF, LiDAR) e fusao por rastreador.

O drone NAO le mais a posicao e a velocidade do vizinho. Cada sensor gera medidas ruidosas; um rastreador
(filtro de Kalman por eixo, velocidade constante) junta tudo e entrega ao ORCA {id: (posicao, velocidade)}.

- UWB: distancia ao vizinho COM identidade. Nao da direcao. Atravessa obstaculo, com vies (NLOS).
- Camera de profundidade: direcao + profundidade ruidosa, campo de visao limitado, SEM identidade, sem velocidade.
- ToF multizona: curto alcance, cones nos 6 eixos do corpo, SEM identidade.
- LiDAR: 360 graus em azimute, faixa vertical limitada, SEM identidade.

Todos os parametros sao ESTIMATIVAS de ficha tecnica, sem calibracao e sem hardware real.
Simplificacoes: a pose propria do observador e conhecida; drone nao oculta drone; sem latencia de sensor;
sem falsos positivos; obstaculos continuam sendo conhecidos pelo planejador (mapa), nao pelos sensores.
"""
import math
import random
from dataclasses import dataclass, field


@dataclass(frozen=True)
class UwbConfig:
    range_m: float = 15.0
    sigma: float = 0.10          # m
    nlos_bias: float = 0.30      # m somados quando nao ha linha de visada
    loss: float = 0.05


@dataclass(frozen=True)
class CameraConfig:
    hfov_deg: float = 87.0       # estilo RealSense D435
    vfov_deg: float = 58.0
    range_m: float = 6.0
    depth_k: float = 0.010       # sigma_z = depth_k * z^2
    ang_sigma_deg: float = 0.5
    p_near: float = 0.95         # prob. de detecao ate 4 m, cai linear ate p_far no alcance maximo
    p_far: float = 0.60
    yaws_deg: tuple = (0.0, 180.0)   # camera frontal e traseira


@dataclass(frozen=True)
class TofConfig:
    range_m: float = 3.5
    half_cone_deg: float = 22.5      # 8x8 zonas, ~45 graus por modulo
    sigma: float = 0.03
    ang_sigma_deg: float = 3.0
    p_detect: float = 0.9


@dataclass(frozen=True)
class LidarConfig:
    range_m: float = 10.0
    vfov_half_deg: float = 30.0
    sigma: float = 0.03
    ang_sigma_deg: float = 0.3
    p_detect: float = 0.9


@dataclass(frozen=True)
class SuiteConfig:
    uwb: UwbConfig | None = None
    camera: CameraConfig | None = None
    tof: TofConfig | None = None
    lidar: LidarConfig | None = None
    accel_sigma: float = 2.0     # m/s^2: ruido de processo do rastreador
    drop_after: float = 1.0      # s sem medida: o rastro some
    gate: float = 0.5            # m somados ao portao estatistico

    @staticmethod
    def parse(text, cams=2):
        """'uwb,cam,tof,lidar' -> SuiteConfig. 'ideal' ou vazio -> None (comportamento antigo)."""
        names = {s.strip() for s in (text or "").split(",") if s.strip()}
        if not names or names == {"ideal"}:
            return None
        bad = names - {"uwb", "cam", "tof", "lidar"}
        if bad:
            raise ValueError(f"sensor desconhecido: {sorted(bad)}")
        yaws = (0.0, 180.0) if cams == 2 else (0.0, 90.0, 180.0, 270.0)
        return SuiteConfig(
            uwb=UwbConfig() if "uwb" in names else None,
            camera=CameraConfig(yaws_deg=yaws) if "cam" in names else None,
            tof=TofConfig() if "tof" in names else None,
            lidar=LidarConfig() if "lidar" in names else None)


def _sight(mission):
    return getattr(mission, "truth_sight", mission.sight)


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v) if n > 1e-9 else (1.0, 0.0, 0.0)


def _angle(u, v):
    d = max(-1.0, min(1.0, sum(a * b for a, b in zip(u, v))))
    return math.acos(d)


class _Axis:
    """Kalman 1D com estado (posicao, velocidade)."""
    __slots__ = ("p", "v", "ppp", "ppv", "pvv")

    def __init__(self, p, var_p, var_v):
        self.p, self.v = p, 0.0
        self.ppp, self.ppv, self.pvv = var_p, 0.0, var_v

    def predict(self, dt, q):
        self.p += self.v * dt
        ppp = self.ppp + 2 * dt * self.ppv + dt * dt * self.pvv + q * dt ** 4 / 4
        ppv = self.ppv + dt * self.pvv + q * dt ** 3 / 2
        pvv = self.pvv + q * dt * dt
        self.ppp, self.ppv, self.pvv = ppp, ppv, pvv

    def update(self, z, r):
        s = self.ppp + r
        kp, kv = self.ppp / s, self.ppv / s
        y = z - self.p
        self.p += kp * y
        self.v += kv * y
        ppp, ppv, pvv = self.ppp, self.ppv, self.pvv
        self.ppp = (1 - kp) * ppp
        self.ppv = (1 - kp) * ppv
        self.pvv = pvv - kv * ppv


class _Track:
    def __init__(self, key, pos, sigma, t):
        self.key = key
        self.axes = [_Axis(c, sigma * sigma, 4.0) for c in pos]   # v ~ N(0, 2 m/s)
        self.t_seen = t
        self.last_range = None

    @property
    def pos(self):
        return tuple(a.p for a in self.axes)

    @property
    def vel(self):
        return tuple(a.v for a in self.axes)

    @property
    def var_p(self):
        return sum(a.ppp for a in self.axes) / 3.0


class SensorSuite:
    """Um rastreador por observador. `scan(mission, a)` devolve {id: (pos, vel)} para o ORCA."""

    def __init__(self, n, seed, config):
        self.cfg = config
        self.rng = random.Random(seed + 4000)
        self.tracks = [dict() for _ in range(n)]
        self.anon = 0
        self.last_t = [None] * n
        self.err_sum = 0.0
        self.err_n = 0
        self.id_swaps = 0
        self.dets = 0

    # ------------------------------------------------------------------ medidas
    def _noisy(self, obs, d, r, sigma_r, ang_sigma_deg):
        u = _unit(d)
        s = math.radians(ang_sigma_deg)
        u2 = _unit(tuple(c + self.rng.gauss(0, s) for c in u))
        rm = max(0.05, r + self.rng.gauss(0, sigma_r))
        pos = tuple(o + rm * c for o, c in zip(obs, u2))
        sig = math.sqrt(sigma_r ** 2 + (r * s) ** 2)
        return pos, max(sig, 0.02)

    def _detections(self, mission, a, targets):
        """Medidas SEM identidade de camera, ToF e LiDAR."""
        c = self.cfg
        obs = tuple(a.drone.pos)
        yaw = math.radians(a.drone.yaw_deg)
        dets = []
        for b in targets:
            d = tuple(v - u for u, v in zip(obs, b.drone.pos))
            r = math.sqrt(sum(x * x for x in d))
            if r < 1e-6 or not _sight(mission)(obs, b.drone.pos, lim=0.001):
                continue
            az = math.atan2(d[1], d[0]) - yaw
            el = math.atan2(d[2], math.hypot(d[0], d[1]))
            cam, tof, lid = c.camera, c.tof, c.lidar
            if cam and r <= cam.range_m:
                for cy in cam.yaws_deg:
                    rel = math.atan2(math.sin(az - math.radians(cy)), math.cos(az - math.radians(cy)))
                    if abs(rel) <= math.radians(cam.hfov_deg / 2) and abs(el) <= math.radians(cam.vfov_deg / 2):
                        f = 1.0 if r <= 4.0 else (r - 4.0) / max(cam.range_m - 4.0, 1e-6)
                        p = cam.p_near + (cam.p_far - cam.p_near) * f
                        if self.rng.random() < p:
                            dets.append(self._noisy(obs, d, r, cam.depth_k * r * r, cam.ang_sigma_deg))
                        break
            if tof and r <= tof.range_m:
                body = (math.cos(yaw), math.sin(yaw), 0.0), (-math.sin(yaw), math.cos(yaw), 0.0), (0.0, 0.0, 1.0)
                axes = [ax for v in body for ax in (v, tuple(-x for x in v))]
                u = _unit(d)
                if any(_angle(u, ax) <= math.radians(tof.half_cone_deg) for ax in axes) \
                        and self.rng.random() < tof.p_detect:
                    dets.append(self._noisy(obs, d, r, tof.sigma + 0.01 * r, tof.ang_sigma_deg))
            if lid and r <= lid.range_m and abs(el) <= math.radians(lid.vfov_half_deg) \
                    and self.rng.random() < lid.p_detect:
                dets.append(self._noisy(obs, d, r, lid.sigma + 0.005 * r, lid.ang_sigma_deg))
        return dets

    def _uwb(self, mission, a, targets):
        u = self.cfg.uwb
        out = {}
        if not u:
            return out
        obs = tuple(a.drone.pos)
        for b in targets:
            if b.failed:
                continue                        # drone morto nao emite
            r = math.dist(obs, b.drone.pos)
            if r > u.range_m or self.rng.random() < u.loss:
                continue
            bias = 0.0 if _sight(mission)(obs, b.drone.pos, lim=0.001) else u.nlos_bias
            out[b.idx] = r + bias + self.rng.gauss(0, u.sigma)
        return out

    # ---------------------------------------------------------------- rastreador
    def scan(self, mission, a):
        c = self.cfg
        t = mission.t
        tracks = self.tracks[a.idx]
        last = self.last_t[a.idx]
        dt = 0.1 if last is None else max(1e-3, t - last)
        self.last_t[a.idx] = t
        for tr in tracks.values():
            for ax in tr.axes:
                ax.predict(dt, c.accel_sigma)
        obs = tuple(a.drone.pos)
        targets = [b for b in mission.agents if b is not a]
        dets = self._detections(mission, a, targets)
        ranges = self._uwb(mission, a, targets)
        self.dets += len(dets)

        # associa cada deteccao ao melhor rastro (portao estatistico + conferencia de distancia UWB)
        unassigned = []
        for pos, sig in dets:
            best, best_cost = None, None
            for key, tr in tracks.items():
                d = math.dist(pos, tr.pos)
                gate = 3.0 * math.sqrt(tr.var_p + sig * sig) + c.gate
                if d > gate:
                    continue
                r = ranges.get(key) if isinstance(key, int) else None
                if r is not None:
                    resid = abs(math.dist(obs, pos) - r)
                    if resid > 3.0 * math.sqrt(c.uwb.sigma ** 2 + sig * sig) + 0.4:
                        continue
                    d += resid
                if best_cost is None or d < best_cost:
                    best, best_cost = key, d
            if best is None:
                unassigned.append((pos, sig))
            else:
                tr = tracks[best]
                for ax, z in zip(tr.axes, pos):
                    ax.update(z, sig * sig)
                tr.t_seen = t

        # deteccoes novas: junta duplicatas (varios sensores no mesmo alvo) e cria rastros
        clusters = []
        for pos, sig in unassigned:
            for cl in clusters:
                if math.dist(pos, cl[0]) < 0.8:
                    w0, w1 = 1 / cl[1] ** 2, 1 / sig ** 2
                    cl[0] = tuple((p0 * w0 + p1 * w1) / (w0 + w1) for p0, p1 in zip(cl[0], pos))
                    cl[1] = math.sqrt(1 / (w0 + w1))
                    break
            else:
                clusters.append([pos, sig])
        free = {j: r for j, r in ranges.items() if j not in tracks}
        for pos, sig in clusters:
            key = None
            if free:
                dr = math.dist(obs, pos)
                j, r = min(free.items(), key=lambda kv: abs(kv[1] - dr))
                if abs(r - dr) <= 3.0 * math.sqrt(c.uwb.sigma ** 2 + sig * sig) + 0.4:
                    key = j
                    free.pop(j)
            if key is None:
                self.anon += 1
                key = ("a", self.anon)
            tracks[key] = _Track(key, pos, sig, t)

        # UWB sozinho: corrige so a distancia do rastro rotulado (sem direcao nao cria posicao)
        for j, r in ranges.items():
            tr = tracks.get(j)
            if tr is None or tr.t_seen == t:
                continue
            d = [p - o for p, o in zip(tr.pos, obs)]
            dn = math.sqrt(sum(x * x for x in d))
            if dn < 1e-6:
                continue
            k = tr.var_p / (tr.var_p + c.uwb.sigma ** 2)
            for ax, comp in zip(tr.axes, d):
                ax.update(ax.p + k * (r - dn) * comp / dn, tr.var_p)
            # nao renova t_seen: sem direcao o rastro continua "cego" e expira

        for key in [k for k, tr in tracks.items() if t - tr.t_seen > c.drop_after]:
            del tracks[key]
        self._score(mission, a, tracks)
        return {k: (tr.pos, tr.vel) for k, tr in tracks.items()}

    def _score(self, mission, a, tracks):
        for key, tr in tracks.items():
            near = min((b for b in mission.agents if b is not a),
                       key=lambda b: math.dist(b.drone.pos, tr.pos))
            if math.dist(near.drone.pos, tr.pos) > 1.5:
                continue
            if isinstance(key, int) and near.idx != key:
                self.id_swaps += 1
            self.err_sum += math.dist(near.drone.pos, tr.pos)
            self.err_n += 1

    def stats(self):
        return {"erro_pos_m": self.err_sum / self.err_n if self.err_n else None,
                "trocas_de_id": self.id_swaps, "deteccoes": self.dets}
