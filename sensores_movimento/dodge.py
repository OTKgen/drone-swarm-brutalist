"""
dodge.py - Desvio de objetos lancados + retorno ao ponto de antes do desvio. Python puro.

Fluxo (a cada ciclo de controle):

    1. ThreatTracker   : recebe posicoes medidas dos objetos, estima a velocidade de cada um
                         (regressao linear sobre uma janela curta, com a gravidade removida).
    2. Previsao        : cada objeto segue um arco balistico  p(s) = p + v s + g s^2 / 2.
    3. Teste           : simula o drone (mesma dinamica do drone_dynamics.py) por HORIZON
                         segundos com o comando em exame e mede a menor folga em relacao a
                         cada objeto (varrendo o segmento entre passos, sem "pular" a bola).
    4. Maquina de estados
         CRUISE : segue a rota. Se o comando da rota causa colisao prevista -> DODGE.
                  Nesse instante guarda a ancora = posicao antes de desviar.
         DODGE  : escolhe entre ~60 velocidades candidatas a de menor desvio que seja segura
                  (folga a objetos, obstaculos fixos e limites). Se o caminho de volta a
                  ancora ficar seguro por `hold_time` -> RETURN.
         RETURN : volta a ancora (reta, ou A* se a reta nao esta livre). Se o retorno voltar
                  a ser perigoso -> DODGE (a ancora original e mantida). Chegou -> CRUISE,
                  e a rota continua de onde parou.

Limites: so enxerga o que vem em `observe` (nada de sensores aqui); supoe objetos esfericos
em voo balistico; se NENHUMA velocidade candidata for segura, escolhe a de maior folga e
pode ser atingido.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

if __package__:
    from . import scene_config as cfg
    from .drone_dynamics import DroneParams
else:
    import scene_config as cfg
    from drone_dynamics import DroneParams

G = (0.0, 0.0, -9.81)   # padrao; configuravel por rastreador/controlador (0 = bola em linha reta)
CRUISE, DODGE, RETURN = "CRUISE", "DODGE", "RETURN"


def _clamp_norm(v, limit):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if n <= limit or n == 0.0:
        return (v[0], v[1], v[2])
    s = limit / n
    return (v[0] * s, v[1] * s, v[2] * s)


def _seg_origin_dist(a, b):
    """Menor distancia da origem ao segmento a-b."""
    abx, aby, abz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    n2 = abx * abx + aby * aby + abz * abz
    t = 0.0 if n2 == 0 else max(0.0, min(1.0, -(a[0] * abx + a[1] * aby + a[2] * abz) / n2))
    x, y, z = a[0] + abx * t, a[1] + aby * t, a[2] + abz * t
    return math.sqrt(x * x + y * y + z * z)


# ----------------------------------------------------------------------------- rastreador
@dataclass
class _Track:
    radius: float
    obs: deque = field(default_factory=lambda: deque(maxlen=8))


class ThreatTracker:
    def __init__(self, stale_s: float = 0.5, min_obs: int = 3, max_span: float = 0.4,
                 gravity: float = 9.81):
        self.g = (0.0, 0.0, -float(gravity))
        self.tracks: dict = {}
        self.stale_s, self.min_obs, self.max_span = stale_s, min_obs, max_span

    def observe(self, t: float, items) -> None:
        """items: lista de (id, (x, y, z), raio) medidos no instante t."""
        for ident, pos, radius in items:
            tr = self.tracks.setdefault(ident, _Track(radius))
            tr.radius = radius
            tr.obs.append((t, tuple(pos)))

    def drop(self, ident) -> None:
        self.tracks.pop(ident, None)

    def active(self, t: float):
        """Lista de (id, pos_agora, vel_agora, raio) dos objetos com estimativa valida."""
        out = []
        for ident in list(self.tracks):
            tr = self.tracks[ident]
            t_last = tr.obs[-1][0]
            if t - t_last > self.stale_s:
                del self.tracks[ident]
                continue
            obs = [o for o in tr.obs if t_last - o[0] <= self.max_span]
            if len(obs) < self.min_obs:
                continue
            # q = p - g (t - t_last)^2 / 2  e linear em t:  q = a + v (t - t_last)
            ts = [o[0] - t_last for o in obs]
            tbar = sum(ts) / len(ts)
            sxx = sum((x - tbar) ** 2 for x in ts)
            if sxx < 1e-9:
                continue
            p_est, v_est = [], []
            for k in range(3):
                qs = [o[1][k] - 0.5 * self.g[k] * s * s for o, s in zip(obs, ts)]
                qbar = sum(qs) / len(qs)
                v = sum((x - tbar) * (q - qbar) for x, q in zip(ts, qs)) / sxx
                p_est.append(qbar - v * tbar)
                v_est.append(v)
            s0 = t - t_last
            pos = tuple(p_est[k] + v_est[k] * s0 + 0.5 * self.g[k] * s0 * s0 for k in range(3))
            vel = tuple(v_est[k] + self.g[k] * s0 for k in range(3))
            out.append((ident, pos, vel, tr.radius))
        return out


# ----------------------------------------------------------------------------- controlador
_DIRS = []
for _x in (-1, 0, 1):
    for _y in (-1, 0, 1):
        for _z in (-1, 0, 1):
            if (_x, _y, _z) != (0, 0, 0):
                _n = math.sqrt(_x * _x + _y * _y + _z * _z)
                _DIRS.append((_x / _n, _y / _n, _z / _n))


class DodgeController:
    def __init__(self, planner, params: DroneParams | None = None,
                 margin: float = 0.25, horizon: float = 2.0, dt: float = 0.1,
                 decide_period: float = 0.05, hold_time: float = 0.3,
                 return_tol: float = 0.3, static_margin: float = 0.15,
                 drone_radius: float = cfg.DRONE_RADIUS, gravity: float = 9.81):
        self.planner = planner
        self.gz = -float(gravity)
        self.params = params or DroneParams()
        self.margin = margin
        self.horizon, self.dt = horizon, dt
        self.decide_period = decide_period
        self.hold_time = hold_time
        self.return_tol = return_tol
        self.static_margin = static_margin
        self.drone_radius = drone_radius

        self.tracker = ThreatTracker(gravity=gravity)
        self.state = CRUISE
        self.anchor = None
        self.dodges = 0
        self.max_detour = 0.0          # maior distancia da ancora durante o desvio (m)
        self.log: list = []            # (t, texto) das transicoes
        self._v_dodge = (0.0, 0.0, 0.0)
        self._t_decide = -1e9
        self._t_safe_since = None
        self._ret_path = None
        self._ret_i = 0

    # ------------------------------------------------------------------ entrada
    def observe(self, t, items):
        self.tracker.observe(t, items)

    # ------------------------------------------------------------------ simulacao curta
    def _rollout(self, pos, vel, v_cmd, threats):
        """Devolve (folga_minima, trajetoria). folga < 0 = colisao prevista."""
        p = self.params
        dt, n = self.dt, int(round(self.horizon / self.dt))
        v_cmd = _clamp_norm(v_cmd, p.max_speed)
        x, y, z = pos
        vx, vy, vz = vel
        traj = [(x, y, z)]
        # posicoes futuras de cada objeto relativas ao drone, calculadas ao longo do voo
        prev = [(tp[0] - x, tp[1] - y, tp[2] - z) for _, tp, _, _ in threats]
        need = [r + self.drone_radius + self.margin for _, _, _, r in threats]
        worst = float("inf")
        inv_tau, amax = 1.0 / p.tau, p.max_accel
        for i in range(1, n + 1):
            ax, ay, az = (v_cmd[0] - vx) * inv_tau, (v_cmd[1] - vy) * inv_tau, (v_cmd[2] - vz) * inv_tau
            an = math.sqrt(ax * ax + ay * ay + az * az)
            if an > amax:
                s = amax / an
                ax, ay, az = ax * s, ay * s, az * s
            vx += ax * dt
            vy += ay * dt
            vz += az * dt
            x += vx * dt
            y += vy * dt
            z += vz * dt
            traj.append((x, y, z))
            s = i * dt
            for j, (_, tp, tv, _) in enumerate(threats):
                cur = (tp[0] + tv[0] * s - x, tp[1] + tv[1] * s - y,
                       tp[2] + tv[2] * s + 0.5 * self.gz * s * s - z)
                gap = _seg_origin_dist(prev[j], cur) - need[j]
                if gap < worst:
                    worst = gap
                prev[j] = cur
        return worst, traj

    def _static_ok(self, traj):
        lo, hi = self.planner.lo, self.planner.hi
        m = self.drone_radius + self.static_margin
        obs = self.planner.obstacles
        for pt in traj[1:]:
            for k in range(3):
                if pt[k] < lo[k] + m or pt[k] > hi[k] - m:
                    return False
            for o in obs:
                if o.distance(pt) <= m:
                    return False
        return True

    # ------------------------------------------------------------------ retorno
    def _return_cmd(self, pos):
        kp, vmax = self.params.kp, self.params.max_speed
        a = self.anchor
        if self.planner.segment_free(pos, a):
            self._ret_path = None
            tgt = a
        else:
            if self._ret_path is None:
                try:
                    self._ret_path = self.planner.plan(pos, a)
                except ValueError:
                    self._ret_path = None
                self._ret_i = 0
            if self._ret_path:
                while (self._ret_i < len(self._ret_path) - 1
                       and math.dist(pos, self._ret_path[self._ret_i]) < 0.5):
                    self._ret_i += 1
                tgt = self._ret_path[self._ret_i]
            else:
                tgt = a
        return _clamp_norm((kp * (tgt[0] - pos[0]), kp * (tgt[1] - pos[1]), kp * (tgt[2] - pos[2])), vmax)

    # ------------------------------------------------------------------ escolha do desvio
    def _pick(self, pos, vel, v_base, threats):
        vmax = self.params.max_speed
        cands = [tuple(v_base), (0.0, 0.0, 0.0)]
        for sp in (vmax, 0.6 * vmax, 0.3 * vmax):
            cands += [(d[0] * sp, d[1] * sp, d[2] * sp) for d in _DIRS]
        scored = []
        for v in cands:
            gap, traj = self._rollout(pos, vel, v, threats)
            dev = math.dist(v, v_base)
            keep = math.dist(v, self._v_dodge)
            cost = dev + 0.5 * keep - min(max(gap, 0.0), 0.6)
            scored.append((gap, cost, v, traj))
        safe = sorted((s for s in scored if s[0] >= 0.0), key=lambda s: s[1])
        for gap, cost, v, traj in safe:
            if self._static_ok(traj):
                return v
        # nada seguro: a de maior folga que ao menos nao bate em parede
        for gap, cost, v, traj in sorted(scored, key=lambda s: -s[0]):
            if self._static_ok(traj):
                return v
        return (0.0, 0.0, 0.0)

    def _valid_anchor(self, pos):
        """Ancora dentro dos limites (com folga de parede) e numa celula livre; senao o retorno nunca fica 'seguro'."""
        lo, hi = self.planner.lo, self.planner.hi
        m = self.drone_radius + self.static_margin
        a = tuple(min(max(pos[k], lo[k] + m), hi[k] - m) for k in range(3))
        if not self.planner.is_free(a):
            idx = self.planner._nearest_free_idx(a, radius=4)
            if idx is not None:
                a = self.planner._pos(idx)
        return a

    def reset(self):
        """Volta a CRUISE e esquece a ancora (ex.: chegou um novo objetivo)."""
        self.state = CRUISE
        self.anchor = None
        self._v_dodge = (0.0, 0.0, 0.0)
        self._t_decide = -1e9
        self._t_safe_since = None
        self._ret_path = None
        self._ret_i = 0

    def _set(self, t, state, why):
        self.log.append((round(t, 3), f"{self.state}->{state} {why}"))
        self.state = state

    # ------------------------------------------------------------------ ciclo
    def update(self, t, pos, vel, v_nom):
        """pos/vel do drone, v_nom = comando da rota (ou zero). Devolve (v_cmd, estado)."""
        pos, vel = tuple(pos), tuple(vel)
        threats = self.tracker.active(t)

        if self.state == CRUISE:
            if not threats:
                return tuple(v_nom), CRUISE
            gap, _ = self._rollout(pos, vel, v_nom, threats)
            if gap >= 0.0:
                return tuple(v_nom), CRUISE
            self.anchor = self._valid_anchor(pos)
            self.dodges += 1
            self._v_dodge = tuple(vel)
            self._t_decide = -1e9
            self._t_safe_since = None
            self._ret_path = None
            self._set(t, DODGE, f"ancora=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f}) folga={gap:.2f}")

        v_base = self._return_cmd(pos)
        self.max_detour = max(self.max_detour, math.dist(pos, self.anchor))

        if self.state == RETURN and math.dist(pos, self.anchor) < self.return_tol:
            self._set(t, CRUISE, "voltou a ancora")
            self.anchor = None
            return tuple(v_nom), CRUISE

        if t - self._t_decide >= self.decide_period:
            self._t_decide = t
            gap_base = self._rollout(pos, vel, v_base, threats)[0] if threats else 1.0
            safe_base = gap_base >= (0.0 if self.state == RETURN else 0.1)
            if safe_base and self._static_ok(self._rollout(pos, vel, v_base, [])[1]):
                if self.state == DODGE:
                    if self._t_safe_since is None:
                        self._t_safe_since = t
                    if t - self._t_safe_since >= self.hold_time:
                        self._set(t, RETURN, "caminho de volta seguro")
                        self._t_safe_since = None
                self._v_dodge = tuple(v_base)
            else:
                self._t_safe_since = None
                if self.state == RETURN:
                    self._set(t, DODGE, f"retorno perigoso folga={gap_base:.2f}")
                self._v_dodge = self._pick(pos, vel, v_base, threats)
        return self._v_dodge, self.state
