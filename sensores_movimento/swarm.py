"""
swarm.py - Enxame de N drones, Python puro (sem ROS, sem Isaac). Cada drone:
  - planeja a PROPRIA rota (A*) do seu ponto de partida ao seu ponto de chegada (formacao);
  - desvia das BOLAS com o DodgeController (estado CRUISE -> DODGE -> RETURN);
  - se separa dos OUTROS DRONES com ORCA (orca.py): reciproco, sem prioridade por indice.

Como os drones se evitam (so posicoes e velocidades, sem negociacao):
  - Cada um escolhe a velocidade mais perto da desejada que nao leva a colisao em ORCA_TAU segundos,
    assumindo que o outro faz o mesmo (cada um assume metade do desvio). Drone parado no objetivo
    nao reage, entao quem passa assume o desvio inteiro.
  - Depois do ORCA, uma checagem de folga estatica impede que o desvio empurre o drone contra a parede.
  - A bola entra no ORCA como vizinho que nao reage (so para o ajuste nao anular o desvio dela).
Limite: usa bolas em linha reta (gravidade 0), porque o DodgeController tem uma gravidade so.
"""
from __future__ import annotations

import copy
import bisect
import math
import random

if __package__:                      # dentro do pacote ROS (drone_nav)
    from . import scene_config as cfg
    from .dodge import CRUISE, DodgeController
    from .drone_dynamics import DroneParams, PointMassDrone
    from .orca import Neighbor, orca_velocity
    from .planner3d import Planner3D, Sphere, WaypointFollower
    from .threats import ThrowGate, Thrower
else:
    import scene_config as cfg
    from dodge import CRUISE, DodgeController
    from drone_dynamics import DroneParams, PointMassDrone
    from orca import Neighbor, orca_velocity
    from planner3d import Planner3D, Sphere, WaypointFollower
    from threats import ThrowGate, Thrower

# deslocamentos (x, y, z) da formacao em torno de START / GOAL
START_OFFS = [(0, 0, 0), (2, 0, 0.8), (0, 2, 1.6), (2, 2, 2.4), (4, 0, 0.4), (0, 4, 1.2)]
GOAL_OFFS = [(0, 0, 0), (-2, 0, 0.8), (0, -2, 1.6), (-2, -2, 2.4), (-4, 0, 0.4), (0, -4, 1.2)]
FORMATION_OFFS = START_OFFS      # (so usado para dar nomes: a formacao em voo e uma fila, veja set_formation)
FORM_SPACING = 1.6               # m entre linhas/colunas da grade (e entre drones da fila)
FORM_COLS = 2                    # colunas da grade (1 = fila indiana)
FORM_SPEED = 1.8                 # m/s: velocidade do lider quando tem seguidores
IDLE_DODGE_MAX = 1.5             # s em DODGE/RETURN sem nenhuma ameaca ate soltar o drone
TRAIL_LOOK = 2.0                 # m a frente na trilha quando o drone esta atrasado
W_GROW = 0.5                     # abertura da grade volta a crescer a 0,5/s (fecha na hora)
ORCA_TAU = 2.0                   # s: horizonte da separacao entre drones
ORCA_GAP = 0.25                  # m de folga somados aos dois raios (distancia minima desejada = 0,95 m)
ORCA_RANGE = 6.0                 # m: so considera vizinhos mais perto que isso
SIGHT_MARGIN = 0.2               # m de folga (alem do raio do drone) para "enxergar" um ponto em linha reta
SLOT_NEAR = 6.0                  # m: com o lider parado, so vai ao lugar final se estiver a menos disso
PARKED_SPEED = 0.3               # m/s: drone chegado e mais lento que isso nao reage (quem passa desvia)
WALL_ACC = 2.5                   # m/s2: freada assumida perto de parede (menor que a aceleracao maxima, 4)
WALL_NEAR = 2.6                  # m alem da folga: so obstaculos mais perto que isso viram restricao (> distancia de freada)
STANDOFF_DIST = 5.0              # m: dois drones presos a menos disso um do outro estao em impasse
YIELD_TIME, YIELD_SPEED = 2.0, 0.9   # impasse: o de maior indice recua por YIELD_TIME s a YIELD_SPEED m/s
BRAKE_VIOL = 0.15                # m/s: se o ORCA nao acha velocidade livre por mais que isso, o drone freia
STALL_SPEED, STALL_TIME = 0.25, 1.0   # drone parado (fora do destino) ha mais que isso esta "preso"
STATIC_MARGIN = 0.12             # m de folga extra sobre o raio do drone nessa checagem
LAG_FREE, LAG_SLOPE = 1.0, 1.5   # lider desacelera se algum seguidor atrasar mais que LAG_FREE (m)


class TrailFollower:
    """Seguidor de GRADE: cada drone fica numa linha (row) e coluna (col) da grade, atras do lider.
    O alvo e um ponto da trilha do lider (por onde ele ja voou, entao esta livre), deslocado para o
    lado (col). `w` (0..1) e a abertura da grade: 1 = grade completa, 0 = fila indiana (usada em
    passagens estreitas). Veja SwarmMission._update_openness."""

    def __init__(self, leader, rank, spacing, cols, mission):
        self.leader, self.rank, self.spacing = leader, rank, spacing
        if mission.formation == "v":
            wing = (rank + 1) // 2 / math.sqrt(2)
            self.row, self.col = wing, wing if rank % 2 else -wing
        else:
            self.row, self.col = divmod(rank, max(1, cols))
        self.mission = mission
        self.i_f = 0                      # indice da trilha onde este drone esta (so avanca)
        self.s_f = 0.0                    # progresso (m) na trilha do lider
        self.slot_search = None
        self.slot_wf, self.slot_for = None, None   # rota ate o lugar final quando ha parede no caminho

    def trail_point(self, s):
        tr, ts = self.leader.trail, self.leader.trail_s
        s = max(0.0, min(s, ts[-1]))
        i = bisect.bisect_left(ts, s)
        if i <= 0:
            i = 1
        if i >= len(ts):
            i = len(ts) - 1
        if i < 1:
            return tr[0], (1.0, 0.0)
        f = (s - ts[i - 1]) / max(ts[i] - ts[i - 1], 1e-9)
        p = tuple(tr[i - 1][k] + (tr[i][k] - tr[i - 1][k]) * f for k in range(3))
        tx, ty = tr[i][0] - tr[i - 1][0], tr[i][1] - tr[i - 1][1]
        n = math.hypot(tx, ty)
        return p, ((tx / n, ty / n) if n > 1e-6 else getattr(self, "_t", (1.0, 0.0)))

    def target_w(self, w):
        behind = self.spacing * (w * self.row + (1.0 - w) * self.rank)
        p, (tx, ty) = self.trail_point(self.leader.trail_s[-1] - behind)
        self._t = (tx, ty)
        lat = w * self.spacing * self.col
        return (p[0] + lat * ty, p[1] - lat * tx, p[2])      # direita do sentido de voo

    def progress(self, pos):
        ts, tr = self.leader.trail_s, self.leader.trail
        hi = min(self.i_f + 40, len(tr))
        self.i_f = min(range(self.i_f, hi), key=lambda i: math.dist(tr[i], pos))
        return ts[self.i_f]

    def deficit(self):
        """Quanto este seguidor esta ATRASADO (m) em relacao ao seu lugar na fila indiana. Medido na
        trilha, entao nao muda quando a grade abre/fecha (so o atraso real freia o lider)."""
        return max(0.0, self.leader.trail_s[-1] - self.rank * self.spacing - self.s_f)

    def target(self, pos):
        """Se estiver longe do ponto ideal, persegue a trilha por onde o lider passou (lookahead),
        em vez de ir em linha reta (que atravessaria obstaculos). Com o lider parado no destino,
        vai para o seu LUGAR FINAL fixo na grade (se o caminho ate la estiver livre)."""
        m = self.mission
        if self.leader.arrived:
            q = m.final_slot(self)
            if q is not None and math.dist(pos, q) < SLOT_NEAR:
                if m.sight(tuple(pos), q):
                    self.slot_wf = self.slot_for = self.slot_search = None
                    return q
                if self.slot_for != q:
                    self.slot_for, self.slot_wf = q, None
                    self.slot_search = m.planner.plan_steps(tuple(pos), q)
                if self.slot_search is not None:
                    try:
                        next(self.slot_search)
                    except StopIteration as done:
                        self.slot_search = None
                        if done.value:
                            self.slot_wf = WaypointFollower(done.value, lookahead=2.0, arrive_tol=0.25)
                    except ValueError:
                        self.slot_search = None
                if self.slot_wf is not None:
                    return self.slot_wf.target(pos)
        w = m.form_w
        s_f = self.s_f = self.progress(pos)
        behind = self.spacing * (w * self.row + (1.0 - w) * self.rank)
        if self.leader.trail_s[-1] - behind - s_f <= TRAIL_LOOK:
            return self.target_w(w)
        return self.trail_point(s_f + TRAIL_LOOK)[0]


def free_spot(planner, p, taken, min_sep=1.6, ok=None):
    """Ponto livre mais proximo de p (busca em volta), longe dos ja usados. `ok(q)` filtra mais."""
    best = None
    for r in [0.0] + [0.5 * k for k in range(1, 13)]:
        for k in range(16 if r else 1):
            a = 2 * math.pi * k / 16
            q = (p[0] + r * math.cos(a), p[1] + r * math.sin(a), p[2])
            if planner.is_free(q) and all(math.dist(q, t) >= min_sep for t in taken) and (ok is None or ok(q)):
                return q
    return best


class Agent:
    def __init__(self, idx, start, goal, planner, params, hold=False):
        self.idx, self.goal = idx, goal
        if hold:                         # parado no ponto de partida, espera comando (set_goal)
            self.path, self.follower = [tuple(start)], None
        else:
            self.path = planner.plan(start, goal)
            if self.path is None:
                raise RuntimeError(f"drone {idx}: sem caminho {start} -> {goal}")
            self.follower = WaypointFollower(self.path, lookahead=2.0, arrive_tol=0.25)
        self.mode = "path"         # "path": rota propria (A*)  |  "trail": segue a trilha do lider
        self.leader = None
        self.trail, self.trail_s = [], []      # trilha deste drone (usada pelos seguidores dele)
        self.has_followers = False
        self.lag = 0.0
        self.idle_dodge = 0.0
        self.drone = PointMassDrone(list(start), params)
        self.ctrl = DodgeController(planner, params, gravity=0.0)
        self.target = start
        self.arrived = bool(hold)
        self.crashed = False
        self.stall_t = 0.0         # s parado fora do destino (detecta impasse)
        self.yield_until, self.yield_dir = 0.0, (0.0, 0.0, 0.0)   # recuo para deixar o outro passar
        self.failed = False        # falha simulada (SwarmMission.fail): paira ou cai, vira obstaculo parado
        self.fall = False
        self.min_clear = float("inf")
        self.hover = False          # True: para e espera (replanejamento do mapa descoberto)


class SwarmMission:
    OBS_DT = 1.0 / 30.0
    TIMEOUT = 150.0

    def __init__(self, n=3, seed=1, throw=True, rest_time=1.0, start_delay=3.0, noise=0.02,
                 live=False, hold=False):
        """live=True: a missao nunca termina (modo interativo, objetivos por set_goal).
        hold=True: os drones esperam parados no ponto de partida (sem planejar rota)."""
        if not 1 <= n <= len(START_OFFS):
            raise ValueError(f"n entre 1 e {len(START_OFFS)}")
        self.planner = Planner3D(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION,
                                 drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
        for _, o in cfg.OBSTACLES:
            self.planner.add_obstacle(o)
        self.truth_obstacles = [o for _, o in cfg.OBSTACLES]   # verdade do simulador (sensores e colisao; o planejador pode saber menos)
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
            self.agents.append(Agent(i, s, s if hold else g, self.planner, params, hold=hold))
        self.thrower = Thrower(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, [o for _, o in cfg.OBSTACLES],
                               drone_radius=cfg.DRONE_RADIUS, gravity=0.0, seed=seed)
        self.gate = ThrowGate(rest_time=rest_time, start_delay=start_delay)
        self.rng = random.Random(seed + 1000)
        self.enabled, self.noise = throw, noise
        self.jobs = {}
        self.requested = {}
        self.goal_adjustments = {}
        self.plan_errors = {}
        self.live = live
        self.pending = None            # fila esperando os drones se reunirem: (goal, spacing, order)
        self._slots = None             # lugares finais da grade {idx: ponto}, calculados quando o lider chega
        self.pending_error = ""
        self.form_w = 1.0              # abertura da grade (1 = aberta, 0 = fila)
        self.formation = 'grade'
        self.form_cols = FORM_COLS
        self._w_cap = 1.0
        self._w_clock = 0.0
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

    def sight(self, a, b, lim=None):
        """Reta a-b livre de obstaculos com folga de drone (menor que a margem do A*: um drone que
        ja esta dentro da margem, por causa de um desvio, ainda enxerga o caminho)."""
        lim = cfg.DRONE_RADIUS + SIGHT_MARGIN if lim is None else lim
        obs = self.planner.obstacles
        n = max(1, math.ceil(math.dist(a, b) / 0.3))
        for i in range(n + 1):
            f = i / n
            p = tuple(a[k] + (b[k] - a[k]) * f for k in range(3))
            if not self.planner.in_bounds(p) or any(o.distance(p) < lim for o in obs):
                return False
        return True

    def truth_sight(self, a, b, lim=None):
        """Como sight, mas contra os obstaculos VERDADEIROS (usado pelos sensores simulados)."""
        lim = cfg.DRONE_RADIUS + SIGHT_MARGIN if lim is None else lim
        n = max(1, math.ceil(math.dist(a, b) / 0.3))
        for i in range(n + 1):
            f = i / n
            p = tuple(a[k] + (b[k] - a[k]) * f for k in range(3))
            if not self.planner.in_bounds(p) or any(o.distance(p) < lim for o in self.truth_obstacles):
                return False
        return True

    def final_slot(self, f):
        """Lugar final fixo do seguidor `f` na grade, com o lider parado: atras e ao lado do lider,
        no sentido da ultima aproximacao. Calculado uma vez para todos (cada lugar livre e separado)."""
        lead = f.leader
        if self._slots is None:
            fs = sorted((a.follower for a in self.agents if a.mode == "trail" and a.leader is lead),
                        key=lambda x: x.rank)
            p0 = tuple(lead.drone.pos)
            back, _ = fs[0].trail_point(max(0.0, lead.trail_s[-1] - 2.0))
            hx, hy = p0[0] - back[0], p0[1] - back[1]
            n = math.hypot(hx, hy)
            hx, hy = (hx / n, hy / n) if n > 0.3 else getattr(fs[0], "_t", (1.0, 0.0))
            taken, slots = [p0], {}
            for x in fs:
                want = (p0[0] - x.row * x.spacing * hx + x.col * x.spacing * hy,
                        p0[1] - x.row * x.spacing * hy - x.col * x.spacing * hx, p0[2])
                q = free_spot(self.planner, want, taken, min_sep=0.9 * x.spacing,
                              ok=lambda c: self.sight(p0, c))
                slots[x] = q
                if q is not None:
                    taken.append(q)
            self._slots = slots
        return self._slots.get(f)

    def _observe(self):
        """So as bolas vao para o DodgeController. Os outros drones ficam com o ORCA (_separate)."""
        balls = [(b.ident, self._noise(b.pos(self.t)), b.radius) for b in self.thrower.balls]
        for a in self.agents:
            a.ctrl.observe(self.t, balls)

    @staticmethod
    def _enforce_walls(v, walls, vmax):
        """Ultima palavra: projeta v para dentro das restricoes das paredes (desliza ao longo delas)."""
        v = tuple(v)
        for _ in range(4):
            bad = False
            for n, c in walls:
                s = v[0] * n[0] + v[1] * n[1] + v[2] * n[2] - c
                if s < -0.02:
                    v = (v[0] - s * n[0], v[1] - s * n[1], v[2] - s * n[2])
                    bad = True
            if not bad:
                break
        sp = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        return v if sp <= vmax or sp < 1e-12 else tuple(c * vmax / sp for c in v)

    def _walls(self, pos, vel):
        """Restricoes v.n >= c dos obstaculos fixos proximos (caixas e esferas). A velocidade que pode
        entrar na parede e a da distancia de freada (raiz de 2 a d); se ja esta mais rapido que isso,
        manda frear (c > 0)."""
        lim = cfg.DRONE_RADIUS + STATIC_MARGIN
        out = []
        for o in self.planner.obstacles:
            if hasattr(o, "lo"):
                q = tuple(min(max(pos[k], o.lo[k]), o.hi[k]) for k in range(3))
            else:
                q = o.center
            nv = tuple(pos[k] - q[k] for k in range(3))
            d = math.sqrt(nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2])
            if hasattr(o, "radius"):
                d -= o.radius
            if d > lim + WALL_NEAR or d < 1e-9 and not hasattr(o, "radius"):
                continue
            n = math.sqrt(sum(c * c for c in nv))
            if n < 1e-9:
                continue
            nv = tuple(c / n for c in nv)
            if d >= lim:
                v_in = -(vel[0] * nv[0] + vel[1] * nv[1] + vel[2] * nv[2])
                allowed = math.sqrt(2.0 * WALL_ACC * max(d - lim - 0.3 * max(v_in, 0.0), 0.0))   # 0,3 s de atraso do drone
                c = (v_in - allowed) if v_in > allowed else -allowed
            else:
                c = min(1.0, (lim - d) * 3.0)
            out.append((nv, c))
        return out

    def _neighbors(self, a):
        pos = a.drone.pos
        nbs = []
        for o in self.agents:
            if o is a:
                continue
            rel = tuple(o.drone.pos[k] - pos[k] for k in range(3))
            if rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2] > ORCA_RANGE * ORCA_RANGE:
                continue
            parked = o.failed or (o.arrived and o.drone.speed < PARKED_SPEED)
            alpha = 1.0 if parked else 0.5
            if (not parked and a.stall_t > STALL_TIME and o.stall_t > STALL_TIME
                    and rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2] < STANDOFF_DIST ** 2):
                alpha = 1.0 if a.idx > o.idx else 0.5          # impasse (porta estreita): o de maior indice cede mais
                if a.idx > o.idx:
                    h = math.hypot(rel[0], rel[1])
                    if h > 1e-6:
                        a.yield_until, a.yield_dir = self.t + YIELD_TIME, (-rel[0] / h, -rel[1] / h, 0.0)
            nbs.append(Neighbor(rel, tuple(o.drone.vel), 2 * cfg.DRONE_RADIUS + ORCA_GAP, alpha))
        return nbs

    def _separate(self, a, v, threats):
        """Ajusta a velocidade v do drone `a` para nao colidir com os outros drones (ORCA) nem com as
        bolas, sem empurra-lo contra uma parede. `threats` = bolas estimadas (id, pos, vel, raio)."""
        d = a.drone
        pos = d.pos
        nbs = self._neighbors(a)
        n_drones = len(nbs)
        for _, bp, bv, br in threats:
            rel = tuple(bp[k] - pos[k] for k in range(3))
            if rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2] < 12.0 * 12.0:
                nbs.append(Neighbor(rel, tuple(bv), cfg.DRONE_RADIUS + br + a.ctrl.margin, 1.0))
        walls = self._walls(pos, d.vel)
        if self.t < a.yield_until:                                # recua para o outro passar
            v = tuple(YIELD_SPEED * c for c in a.yield_dir)
        if nbs:
            diag = {"n": n_drones}                              # freia so por drone; bola nao da para "esperar"
            v2 = orca_velocity(tuple(d.vel), v, d.params.max_speed, nbs, tau=ORCA_TAU, walls=walls, diag=diag)
            if diag.get("viol_nb", 0.0) > BRAKE_VIOL:         # sem velocidade livre (porta apertada): freia, nao espreme
                v2 = tuple(c * 0.2 for c in v2)
        else:
            v2 = tuple(v)
        return self._enforce_walls(v2, walls, d.params.max_speed) if walls else v2      # parede pesa mais que o colega

    def step(self, dt):
        if self.finished:
            return
        t_prev, self.t = self.t, self.t + dt
        self._advance_search()
        self._update_openness(dt)
        if self.pending and not self.jobs and all(self.agents[i].arrived for i in self.pending[2][1:]):
            goal, spacing, order, cols, formation = self.pending
            self.pending = None
            try:
                self.set_formation(goal, spacing, order, force=True, cols=cols, formation=formation)
            except ValueError as e:
                self.pending_error = str(e)
        live_agents = [a for a in self.agents if not a.failed]
        all_cruise = all(a.ctrl.state == CRUISE for a in live_agents)
        if live_agents and self.gate.update(self.t, self.enabled, CRUISE if all_cruise else "DODGE",
                                            len(self.thrower.balls)):
            tgt = live_agents[self.rng.randrange(len(live_agents))]
            self.thrower.throw(self.t, tgt.drone.pos, tgt.drone.vel)
        for a in live_agents:
            self.thrower.step(self.t, t_prev, a.drone.pos)
        if self.t >= self._t_obs:
            self._t_obs = self.t + self.OBS_DT
            self._observe()

        for a in self.agents:
            d = a.drone
            pos = tuple(d.pos)
            p = d.params
            if a.failed:
                self._step_failed(a, dt)
                continue
            if a.mode == "trail":
                tgt = a.follower.target(pos)                       # ponto da trilha do lider
                a.lag = a.follower.deficit()
                if a.arrived and a.leader.arrived and math.dist(pos, tgt) > 0.9:
                    a.arrived = False                              # lugar mudou (ou foi empurrado): volta
                a.goal = tgt
                if a.ctrl.state == CRUISE:
                    a.target = tgt
                lv = a.leader.drone.vel                            # acompanha a velocidade do lider
                v_nom = [lv[k] + p.kp * (tgt[k] - pos[k]) for k in range(3)] if not a.arrived else [0.0] * 3
            else:
                if a.ctrl.state == CRUISE and not a.arrived:
                    a.target = a.follower.target(pos)
                v_nom = [0.0, 0.0, 0.0] if a.arrived else [p.kp * (a.target[k] - pos[k]) for k in range(3)]
                if a.hover:                                        # replanejando: espera parado
                    v_nom = [0.0, 0.0, 0.0]
                if a.has_followers and not a.arrived:              # lider espera seguidor atrasado
                    lag = max((o.lag for o in self.agents if o.mode == "trail" and o.leader is a), default=0.0)
                    k = max(0.1, min(1.0, 1.0 - (lag - LAG_FREE) / LAG_SLOPE))
                    n0 = math.sqrt(sum(c * c for c in v_nom))
                    if n0 > FORM_SPEED:                            # em formacao o lider voa mais devagar
                        k = min(k, FORM_SPEED / n0)
                    v_nom = [c * k for c in v_nom]
            n = math.sqrt(sum(c * c for c in v_nom))
            if n > p.max_speed:
                v_nom = [c * p.max_speed / n for c in v_nom]
            v, st = a.ctrl.update(self.t, pos, d.vel, v_nom)
            thr = a.ctrl.tracker.active(self.t) if st != CRUISE else []
            moving = any(math.sqrt(sum(c * c for c in tv[2])) > 1.0 for tv in thr)   # bola (ou drone) vindo
            if st != CRUISE and (not thr or (d.speed < 0.1 and not moving)):         # vigia: desvio preso
                a.idle_dodge += dt
                if a.idle_dodge > IDLE_DODGE_MAX:                      # (retorno bloqueado) -> volta a rota
                    a.ctrl.reset()
                    v, st, a.idle_dodge = tuple(v_nom), CRUISE, 0.0
            else:
                a.idle_dodge = 0.0
            v = self._separate(a, v, a.ctrl.tracker.active(self.t))
            d.step_velocity(v, dt)
            a.stall_t = a.stall_t + dt if (not a.arrived and d.speed < STALL_SPEED) else 0.0
            for k in range(3):
                lo, hi = cfg.BOUNDS_MIN[k], cfg.BOUNDS_MAX[k]
                if d.pos[k] < lo or d.pos[k] > hi:
                    d.pos[k], d.vel[k] = min(max(d.pos[k], lo), hi), 0.0
            if a.has_followers and math.dist(d.pos, a.trail[-1]) >= 0.1:    # migalhas de pao
                a.trail_s.append(a.trail_s[-1] + math.dist(d.pos, a.trail[-1]))
                a.trail.append(tuple(d.pos))
            a.min_clear = min(a.min_clear, min((o.distance(tuple(d.pos)) for o in self.truth_obstacles), default=float("inf")))
            if a.min_clear <= cfg.DRONE_RADIUS:
                a.crashed = True
            tol, vtol = (0.25, 0.3) if a.mode == "path" else (0.5, 0.4)
            if (not a.arrived and st == CRUISE and math.dist(d.pos, a.goal) < tol and d.speed < vtol
                    and (a.mode == "path" or a.leader.arrived)):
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

        if self.live:
            return
        if self.plan_errors and not self.transient_errors():
            self._finish(False, next(iter(self.plan_errors.values())))
        elif self.t >= self.TIMEOUT:
            self._finish(False, "tempo esgotado")
        elif self.jobs or self.pending:
            return
        elif all(a.arrived or a.failed for a in self.agents) and any(not a.failed for a in self.agents):
            self._finish(True, "todos chegaram" if not any(a.failed for a in self.agents)
                         else "todos os drones sem falha chegaram")
        elif all(a.failed for a in self.agents):
            self._finish(False, "todos os drones falharam")
        elif any(a.crashed and not a.failed for a in self.agents):
            self._finish(False, "um drone bateu em obstaculo fixo")

    def _plan_around_parked(self, a, start, goal):
        """A* que trata o PONTO FINAL dos outros drones (onde eles estao parados ou vao parar)
        como obstaculo, para a rota contornar em vez de atravessar. Se assim nao houver caminho,
        planeja sem eles (o desvio resolve na hora)."""
        parked = [Sphere(self.requested.get(o.idx, o.goal), cfg.DRONE_RADIUS + 0.4)
                  for o in self.agents if o is not a]
        for extra in ([parked, []] if parked else [[]]):
            pl = copy.copy(self.planner)
            pl.obstacles = self.planner.obstacles + extra
            pl._free_cache = {}
            try:
                fallback = None if extra else lambda p: self._available(a.idx, p)
                path = yield from pl.plan_steps(start, goal, closest_ok=fallback)
            except ValueError:
                path = None
            if path:
                return path, pl

    def _advance_search(self):
        if not self.jobs:
            return
        idx = next(iter(self.jobs))
        job = self.jobs.pop(idx)
        try:
            next(job)
            self.jobs[idx] = job
        except StopIteration:
            self.requested.pop(idx, None)
        except ValueError as error:
            self.requested.pop(idx, None)
            self.plan_errors[idx] = self.pending_error = str(error)
            self.pending = None

    def transient_errors(self):
        """Erro que ainda pode se resolver sozinho (base: nunca)."""
        return False

    @staticmethod
    def _escape_ok(planner, pos, q):
        """Drone dentro da margem do A* (obstaculo descoberto tarde): aceita sair se nunca chega mais perto
        de um obstaculo do que ja esta e fica sempre a mais de um raio de drone."""
        if planner.is_free(pos):
            return False
        c0 = planner.clearance(pos)
        floor = max(cfg.DRONE_RADIUS + 0.05, min(c0, planner.margin) - 0.05)
        n = max(1, math.ceil(math.dist(pos, q) / (planner.res / 2)))
        for i in range(1, n + 1):
            p = tuple(pos[k] + (q[k] - pos[k]) * i / n for k in range(3))
            if not planner.in_bounds(p) or planner.clearance(p) < floor:
                return False
        return True

    def _route(self, a, goal, formation=None):
        while True:
            start = tuple(a.drone.pos)
            if formation is None:
                result = yield from self._plan_around_parked(a, start, goal)
                path, planner = result if result else (None, self.planner)
            else:
                planner = self.planner
                path = yield from planner.plan_steps(start, goal, closest_ok=planner.valid_destination)
            if not path:
                raise ValueError("sem caminho ate o objetivo")
            pos = tuple(a.drone.pos)
            for k in reversed(range(len(path))):
                if planner.segment_free(pos, path[k]) or self._escape_ok(planner, pos, path[k]):
                    path = [pos] + path[k:]
                    break
            else:
                if pos == start:
                    raise ValueError("sem conexao livre com a rota")
                yield
                continue
            break
        if path[-1] != goal:
            original = self.goal_adjustments.get(a.idx, {}).get("requested", goal)
            goal = path[-1]
            self._record_goal(a.idx, original, goal)
        if formation is not None:
            self._depart(goal, path, *formation)
            return
        if a.ctrl.state != CRUISE:
            a.ctrl.reset()
        a.goal, a.path = goal, path
        a.mode, a.leader = "path", None
        a.follower = WaypointFollower(path, lookahead=2.0, arrive_tol=0.25)
        a.target, a.arrived = pos, False

    def telemetry_point(self):
        """Amostra independente em segundos e metros, no referencial XYZ da simulacao."""
        points = [tuple(a.drone.pos) for a in self.agents]
        return {"t_s": self.t, "goal_adjustments": dict(self.goal_adjustments), "drones": [
            {"id": a.idx, "xyz_m": points[a.idx], "failed": a.failed}
            for a in self.agents], "distances": [
            {"ids": (i, j), "m": math.dist(points[i], points[j])}
            for i in range(len(points)) for j in range(i + 1, len(points))]}

    @staticmethod
    def _coordinates(goal):
        if not isinstance(goal, (list, tuple)) or len(goal) != 3:
            raise ValueError("informe tres coordenadas XYZ")
        try:
            goal = tuple(float(c) for c in goal)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("coordenadas invalidas") from exc
        if not all(math.isfinite(c) for c in goal):
            raise ValueError("coordenadas nao finitas")
        return goal

    def _record_goal(self, idx, requested, resolved):
        if requested == resolved:
            self.goal_adjustments.pop(idx, None)
        else:
            self.goal_adjustments[idx] = {
                "requested": requested, "resolved": resolved,
                "distance_m": math.dist(requested, resolved),
            }

    def _reserved(self, exclude):
        return [self.requested.get(a.idx, a.goal) for a in self.agents if a.idx not in exclude]

    def _available(self, idx, point):
        return self.planner.valid_destination(point) and all(
            math.dist(point, other) >= 2 * cfg.DRONE_RADIUS + 0.3
            for other in self._reserved({idx}))

    def set_goals(self, items):
        """items = [(i, (x, y, z)), ...]. Manda cada drone i para o seu ponto: valida, grava TODOS
        os pontos novos e so depois planeja (assim uma rota contorna o ponto final dos outros).
        Devolve {i: motivo} dos que foram recusados; os outros seguem normalmente."""
        errors, requests, good = {}, {}, {}
        for i, g in dict(items).items():
            if not isinstance(i, int) or not 0 <= i < len(self.agents):
                errors[i] = "drone inexistente"
                continue
            try:
                requests[i] = self._coordinates(g)
            except ValueError as e:
                errors[i] = str(e)
        reserved = self._reserved(requests)

        def available(point):
            return self.planner.valid_destination(point) and all(
                math.dist(point, other) >= 2 * cfg.DRONE_RADIUS + 0.3 for other in reserved)

        # Um pedido bloqueado nao deve tomar o lugar de outro pedido valido.
        for i, g in requests.items():
            if available(g):
                good[i] = g
                reserved.append(g)
        for i, g in requests.items():
            if i not in good:
                try:
                    good[i] = self.planner.nearby_destination(g, self.agents[i].drone.pos, available)
                    reserved.append(good[i])
                except ValueError as e:
                    errors[i] = str(e)
        for i, g in good.items():
            self._record_goal(i, requests[i], g)
            self.plan_errors.pop(i, None)
            self.requested[i] = g
            self.jobs[i] = self._route(self.agents[i], g)
        return errors

    def set_formation(self, goal, spacing=FORM_SPACING, order=None, force=False, cols=None, formation=None):
        """Todos voam juntos em FILA: o primeiro de `order` (lider) vai ao ponto `goal` pela rota
        do A*; os outros seguem a trilha dele, cada um `spacing` m atras do anterior (distancia fixa
        ao longo do caminho). Chegam todos juntos, na fila, com o lider em `goal`.
        Levanta ValueError se o ponto do lider for ruim."""
        order = list(order) if order is not None else [a.idx for a in self.agents]
        lead = self.agents[order[0]]
        original = self._coordinates(goal)
        goal = self.planner.nearby_destination(original, lead.drone.pos, self.planner.valid_destination)
        cols = self.form_cols if cols is None else cols
        if formation is not None:
            layouts = {'fila': 1, 'grade': FORM_COLS, 'linha': len(order), 'v': 2}
            if formation not in layouts:
                raise ValueError("formacao desconhecida")
            cols = layouts[formation]
        if not math.isfinite(spacing) or spacing <= 0 or cols < 1:
            raise ValueError("espacamento e colunas devem ser positivos")
        for idx in order:
            self.jobs.pop(idx, None)
            self.requested.pop(idx, None)
            self.goal_adjustments.pop(idx, None)
            self.plan_errors.pop(idx, None)
        self._record_goal(lead.idx, original, goal)
        self.form_cols = cols
        if not force and not self._gathered(order):
            # 1) o lider para; 2) os outros vao (A*) para perto dele; 3) quando todos chegarem, a fila parte
            lead.arrived, lead.goal, lead.mode, lead.leader = True, tuple(lead.drone.pos), "path", None
            taken, items = [tuple(lead.drone.pos)], []
            for k, i in enumerate(order[1:], start=1):
                o = FORMATION_OFFS[k % len(FORMATION_OFFS)]
                q = free_spot(self.planner, tuple(lead.drone.pos[c] + o[c] for c in range(3)), taken)
                if q is None:
                    raise ValueError("sem lugar livre para reunir os drones perto do lider")
                taken.append(q)
                items.append((i, q))
            errors = self.set_goals(items)
            if errors:
                raise ValueError(str(errors))
            self.pending = (original, spacing, order, cols, formation)
            return "reunindo"
        self.pending = None
        self.requested[lead.idx] = goal
        self.jobs[lead.idx] = self._route(lead, goal, (order, spacing, cols, formation))
        return "planejando"

    def _depart(self, goal, path, order, spacing, cols, formation):
        self.formation = formation or ('fila' if cols == 1 else 'grade')
        lead = self.agents[order[0]]
        self._slots = None
        self.form_w = 0.0
        # trilha inicial = fila de onde os drones estao agora (do ultimo seguidor ate o lider)
        chain = [tuple(self.agents[i].drone.pos) for i in reversed(order)]
        lead.trail, lead.trail_s = [chain[0]], [0.0]
        for q in chain[1:]:
            lead.trail_s.append(lead.trail_s[-1] + math.dist(q, lead.trail[-1]))
            lead.trail.append(q)
        lead.has_followers = True
        n_ch = len(order)
        for i in order:
            a = self.agents[i]
            if a.ctrl.state != CRUISE:
                a.ctrl.reset()
            a.arrived = False
            a.target = tuple(a.drone.pos)
            a.lag = 0.0
            if a is lead:
                a.mode, a.leader, a.goal, a.path = "path", None, goal, path
                a.follower = WaypointFollower(path, lookahead=2.0, arrive_tol=0.25)
            else:
                rank = order.index(i)
                a.mode, a.leader, a.path = "trail", lead, [tuple(a.drone.pos)]
                a.follower = TrailFollower(lead, rank, spacing, cols, self)
                a.follower.i_f = n_ch - 1 - rank       # onde ele esta na trilha inicial
        return "partindo"

    def _update_openness(self, dt):
        """Escolhe a maior abertura w da grade cujos alvos dos seguidores estao todos livres de
        obstaculos. Fecha na hora (passagem estreita) e reabre devagar."""
        fs = [a for a in self.agents if a.mode == "trail" and a.follower is not None]
        if not fs:
            return
        self._w_clock += dt
        if self._w_clock < 0.1:
            self.form_w = min(self.form_w, self._w_cap)
            return
        self._w_clock = 0.0
        best = 0.0
        for w in (1.0, 0.75, 0.5, 0.25):
            if all(self.planner.is_free(a.follower.target_w(w)) for a in fs):
                best = w
                break
        self._w_cap = best
        if best < self.form_w:
            self.form_w = best
        else:
            self.form_w = min(best, self.form_w + W_GROW * 0.1)

    def _gathered(self, order):
        """Os seguidores ja estao perto do lider, com caminho livre ate ele (ou ja seguem a fila)?"""
        lead = self.agents[order[0]]
        for i in order[1:]:
            a = self.agents[i]
            if a.mode == "trail" and a.leader is lead:
                continue
            if (not a.arrived or math.dist(a.drone.pos, lead.drone.pos) > 6.0
                    or not self.planner.segment_free(tuple(a.drone.pos), tuple(lead.drone.pos))):
                return False
        return True

    def _step_failed(self, a, dt):
        d = a.drone
        if a.fall:
            floor = cfg.DRONE_RADIUS
            if d.pos[2] > floor + 1e-3:
                d.vel[2] = max(d.vel[2] - 9.81 * dt, -12.0)
                d.vel[0] *= 0.98
                d.vel[1] *= 0.98
                for k in range(3):
                    d.pos[k] += d.vel[k] * dt
                if d.pos[2] <= floor:
                    d.pos[2], d.vel[0], d.vel[1], d.vel[2] = floor, 0.0, 0.0, 0.0
            else:
                d.vel[0] = d.vel[1] = d.vel[2] = 0.0
        else:
            d.step_velocity((0.0, 0.0, 0.0), dt)               # paira onde esta

    def fail(self, i, fall=False):
        """Simula a FALHA do drone i: ele paira (ou cai ate o chao) e vira obstaculo parado. Os outros
        replanejam em volta dele e a missao so exige que os drones sem falha cheguem. Se era o lider da
        grade, os seguidores ficam parados onde estao (a grade acaba). Devolve {j: motivo} dos drones
        que nao conseguiram novo caminho."""
        a = self.agents[i]
        if a.failed:
            return {}
        self.jobs.clear()
        destinations = self.requested.copy()
        self.requested.clear()
        had = [o for o in self.agents if o.mode == "trail" and o.leader is a]
        a.failed, a.fall = True, bool(fall)
        a.mode, a.leader, a.arrived, a.has_followers = "path", None, True, False
        a.goal = (a.drone.pos[0], a.drone.pos[1], cfg.DRONE_RADIUS) if fall else tuple(a.drone.pos)   # onde vai ficar
        if a.ctrl.state != CRUISE:
            a.ctrl.reset()
        if self.pending and (i in self.pending[2]):
            self.pending = None
        self._slots = None
        for o in had:                                           # grade sem lider: seguram posicao
            o.mode, o.leader, o.arrived, o.goal = "path", None, True, tuple(o.drone.pos)
            o.has_followers = False
        items = [(o.idx, destinations.get(o.idx, o.goal)) for o in self.agents
                 if not o.failed and o.mode == "path" and (not o.arrived or o.idx in destinations)]
        return self.set_goals(items) if items else {}

    def stop(self):
        """Para todo mundo onde esta (cancela fila e reuniao em andamento)."""
        self.jobs.clear()
        self.requested.clear()
        self.goal_adjustments.clear()
        self.plan_errors.clear()
        self.pending = None
        self._slots = None
        for a in self.agents:
            if a.ctrl.state != CRUISE:
                a.ctrl.reset()
            a.mode, a.leader, a.arrived = "path", None, True
            a.goal = tuple(a.drone.pos)
            a.has_followers = False

    def set_goal(self, i, goal):
        """Um drone so. Levanta ValueError (com o motivo) se o ponto for ruim."""
        err = self.set_goals([(i, goal)])
        if i in err:
            raise ValueError(err[i])

    def _finish(self, ok, why):
        self.finished, self.success, self.reason = True, ok, why

    def stats(self):
        return {
            "success": self.success, "reason": self.reason, "time_s": round(self.t, 2),
            "drones": len(self.agents), "arrived": sum(a.arrived and not a.failed for a in self.agents),
            "failed": [a.idx for a in self.agents if a.failed],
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
