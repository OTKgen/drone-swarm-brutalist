"""Missao experimental com slots independentes, tarefas e sensores opcionais."""
import copy
import os
import random
import math
import time

if __package__:
    from .swarm import SwarmMission, WaypointFollower, Neighbor, Sphere, ORCA_GAP, PARKED_SPEED, FORM_SPACING, cfg, free_spot
    from .sim_network import Network
    from .sensores import SensorSuite
    from .mapa_sensores import MapaDescoberto
else:
    from swarm import SwarmMission, WaypointFollower, Neighbor, Sphere, ORCA_GAP, PARKED_SPEED, FORM_SPACING, cfg, free_spot
    from sim_network import Network
    from sensores import SensorSuite
    from mapa_sensores import MapaDescoberto


RETENTAVEL = ("sem caminho", "sem conexao livre")   # mapa ainda mudando: vale tentar de novo


class FieldMission(SwarmMission):
    MAP_PERIOD = 0.2     # s entre varreduras do mapa descoberto
    MAP_RES = float(__import__('os').environ.get('MAP_RES', '0.5'))
    REPLAN_MIN = 1.0     # s minimos entre replanejamentos do mesmo drone
    RETRY_MAX = float(os.environ.get('RETRY_MAX', '8.0'))
    LOOKAHEAD = float(os.environ.get('LOOKAHEAD', '2.0'))

    def __init__(self, n=3, seed=1, sensor=None, suite=None, descobrir=False, **kwargs):
        super().__init__(n=n, seed=seed, **kwargs)
        self.suite = SensorSuite(n, seed, suite) if suite else None
        self.network = Network(n, seed, sensor, self.suite) if sensor else None
        self.mapa = None
        self.replans = 0
        self._next_map = 0.0
        self._last_replan = {}
        self._first_error = {}
        self._retry_at = {}
        if descobrir:
            if not suite or not kwargs.get("hold"):
                raise ValueError("descobrir exige sensores (suite) e hold=True")
            self.mapa = MapaDescoberto(suite, random.Random(seed + 5000), self.MAP_RES)
            self.planner.obstacles.clear()           # o enxame comeca sem saber nada do mapa
            self.planner._free_cache.clear()
        self.tasks = []
        self.assignments = {}
        self.slots = {}

    def _neighbors(self, a):
        if not self.network:
            return super()._neighbors(a)
        missing = self.network.missing(a.idx, self.t)
        raio = 2*cfg.DRONE_RADIUS + ORCA_GAP
        radio = self.network.fresh(a.idx, self.t)
        nbs = []
        for pos, vel, parado in radio.values():
            alpha = 1.0 if parado and math.hypot(*vel) < PARKED_SPEED else 0.5
            nbs.append(Neighbor(tuple(x-y for x,y in zip(pos,a.drone.pos)), vel,
                                raio, alpha))
        for j,(pos,vel) in self.network.tracks[a.idx].items():
            # sensor: so o que o radio nao explica (drone mudo ou defeituoso)
            if j in radio or any(math.dist(pos, r[0]) < 1.0 for r in radio.values()):
                continue
            nbs.append(Neighbor(tuple(x-y for x,y in zip(pos,a.drone.pos)), vel, raio,
                                1.0 if j in missing else 0.5))
        return nbs

    def _plan_around_parked(self, a, start, goal):
        planner = copy.copy(self.planner)
        planner.obstacles = list(self.planner.obstacles)
        planner._free_cache = {}
        for o in self.agents:
            if o is not a:
                planner.obstacles.append(Sphere(self.requested.get(o.idx,o.goal), cfg.DRONE_RADIUS + 0.4))
        for candidate in (planner, self.planner):
            if candidate.segment_free(start,goal):
                return [start,goal], candidate
            if not candidate.is_free(goal):
                continue
            fallback = None if candidate is planner else lambda p: self._available(a.idx, p)
            path = yield from candidate.plan_steps(start, goal, heuristic_weight=1.8,
                                                   closest_ok=fallback)
            if path:
                return path,candidate

    def set_goals(self,items):
        items = list(items)
        errors = super().set_goals(items)
        for i,_ in items:
            if i not in errors:
                self.slots.pop(i,None)
                self.jobs.pop(-1,None)
        return errors

    def set_formation(self, goal, spacing=FORM_SPACING, order=None, force=False, cols=None, formation=None):
        if formation not in (None,"grade") or (formation is None and (self.form_cols if cols is None else cols) == 1):
            self.jobs.pop(-1, None)
            self.slots.clear()
            self.tasks.clear()
            self.assignments.clear()
            return super().set_formation(goal,spacing,order,force,cols,formation)
        order = list(order) if order is not None else [a.idx for a in self.agents if not a.failed]
        cols = self.form_cols if cols is None else cols
        if cols < 1 or not math.isfinite(spacing) or spacing <= 0 or not order:
            raise ValueError("grade invalida")
        original = self._coordinates(goal)
        rotations = []
        for angle in (0, 45, -45, 90, 180, 135, -90, -135):
            theta = math.radians(angle)
            offsets = {}
            for rank, idx in enumerate(order):
                row, col = divmod(rank, cols)
                offsets[idx] = (spacing*(col*math.cos(theta)-row*math.sin(theta)),
                                spacing*(col*math.sin(theta)+row*math.cos(theta)), 0)
            rotations.append(offsets)

        reserved = self._reserved(order)
        def fits(point):
            return self.planner.valid_destination(point) and all(
                math.dist(point, other) >= 2 * cfg.DRONE_RADIUS + 0.3 for other in reserved)

        def orientation(anchor):
            if fits(anchor):
                for offsets in rotations:
                    if all(fits(self._shift(anchor, offsets[i])) for i in order[1:]):
                        return offsets
            return None

        lead = self.agents[order[0]]
        goal = self.planner.nearby_destination(original, lead.drone.pos, orientation)
        offsets = orientation(goal)
        self.jobs.clear()
        self.plan_errors.clear()
        self.requested.clear()
        self.pending = None
        self.tasks.clear()
        self.assignments.clear()
        self.goal_adjustments.clear()
        self._record_goal(lead.idx, original, goal)
        self.slots = {i: self._shift(goal, d) for i, d in offsets.items()}
        self.formation = "grade"
        self.jobs[-1] = self._grid_routes(order, goal, offsets, orientation)
        return "planejando"

    @staticmethod
    def _shift(p,d):
        return tuple(x+y for x,y in zip(p,d))

    def _grid_routes(self, order, goal, offsets, orientation):
        lead = self.agents[order[0]]
        planner = copy.copy(self.planner)
        planner._free_cache = {}
        def fits(anchor):
            return all(self.planner.is_free(self._shift(anchor,d)) for d in offsets.values())
        planner.is_free = fits
        start = free_spot(planner,tuple(lead.drone.pos),[])
        corridor = None
        if start is not None:
            corridor = yield from planner.plan_steps(start,goal,heuristic_weight=2.0)
        if not corridor:
            corridor = yield from self.planner.plan_steps(tuple(lead.drone.pos), goal,
                                                          heuristic_weight=1.8, closest_ok=orientation)
        if not corridor:
            raise ValueError("sem corredor ate a grade")
        if corridor[-1] != goal:
            original = self.goal_adjustments.get(lead.idx, {}).get("requested", goal)
            goal = corridor[-1]
            offsets = orientation(goal)
            self._record_goal(lead.idx, original, goal)
            self.slots = {i: self._shift(goal, d) for i, d in offsets.items()}
        paths = {}
        for i in order:
            pos = tuple(self.agents[i].drone.pos)
            path = [pos]
            for anchor in corridor[1:] or [goal]:
                end = self._shift(anchor,offsets[i])
                if not self.planner.is_free(end):
                    end = free_spot(self.planner,end,[])
                if end is None:
                    continue
                if self.planner.segment_free(path[-1],end):
                    path.append(end)
                else:
                    leg = yield from self.planner.plan_steps(path[-1],end,heuristic_weight=1.8)
                    if not leg:
                        raise ValueError(f"sem rota para slot {i}")
                    path.extend(leg[1:])
            paths[i] = path
        ready = {}
        for i,path in paths.items():
            a = self.agents[i]
            if a.failed:
                continue
            pos = tuple(a.drone.pos)
            if math.dist(pos,path[0]) > 0.1:
                joins = [k for k,q in enumerate(path) if self.planner.segment_free(pos,q)]
                if not joins:
                    raise ValueError(f"sem conexao com a rota {i}")
                path = [pos] + path[joins[-1]:]
            ready[i] = path
        for i, path in ready.items():
            a = self.agents[i]
            a.ctrl.reset()
            a.has_followers, a.leader, a.mode = False,None,"path"
            a.path, a.goal, a.arrived = path,path[-1],False
            a.follower = WaypointFollower(path,lookahead=1.2,arrive_tol=0.25)

    ADVANCE_BUDGET = float(os.environ.get('ADVANCE_BUDGET', '0.003'))  # s reais por tick p/ busca A*
    # 0.003 e seguro pra tempo real (no); um valor maior (ex.: 1.0) tira a dependencia do
    # tempo de CPU disponivel em benchmarks em lote, onde nao ha restricao de tempo real.

    def _advance_search(self):
        # Um lote de expansoes sempre termina. O relogio limita os lotes adicionais.
        deadline = time.perf_counter() + self.ADVANCE_BUDGET
        while self.jobs:
            super()._advance_search()
            if time.perf_counter() >= deadline:
                break

    def _reserved(self, exclude):
        exclude = set(exclude)
        if self.network:
            exclude.update(self.network.missing(len(self.agents), self.t))
        return super()._reserved(exclude)

    def set_tasks(self, points):
        goals = [self._coordinates(p) for p in points]
        if not goals:
            raise ValueError("informe pelo menos um ponto")
        self.stop()
        self.task_start = self.t
        self.tasks = [{"requested": p, "xyz_m": p, "state": "pending", "owner": None}
                      for p in goals]
        self._dispatch()

    def _dispatch(self):
        missing = (self.network.missing(len(self.agents),self.t) if self.network else
                   {a.idx for a in self.agents if a.failed})
        for i,k in list(self.assignments.items()):
            a,task = self.agents[i],self.tasks[k]
            if i in missing:
                task.update(state="pending", owner=None, xyz_m=task["requested"])
                self.jobs.pop(i,None)
                self.requested.pop(i,None)
                a.arrived, a.goal = True,tuple(a.drone.pos)
            elif i in self.plan_errors:
                task.update(state="unreachable")
            elif i not in self.jobs and a.arrived and math.dist(a.drone.pos,task["xyz_m"]) < 0.3:
                task.update(state="visited")
            else:
                continue
            del self.assignments[i]
        candidates = sorted((math.dist(a.drone.pos,t["xyz_m"]),a.idx,k)
                            for a in self.agents if a.idx not in missing
                            for k,t in enumerate(self.tasks) if t["state"]=="pending")
        for _,i,k in candidates:
            t = self.tasks[k]
            if i in self.assignments or t["state"] != "pending":
                continue
            if self.set_goals([(i,t["requested"])]):
                continue
            t.update(state="assigned", owner=i, xyz_m=self.requested[i])
            self.assignments[i]=k

    def _record_goal(self, idx, requested, resolved):
        super()._record_goal(idx, requested, resolved)
        if idx in self.assignments:
            self.tasks[self.assignments[idx]]["xyz_m"] = resolved

    def stop(self):
        super().stop()
        self.plan_errors.clear()
        self.tasks.clear()
        self.assignments.clear()
        self.slots.clear()

    def fail(self,i,fall=False):
        if not self.network:
            return super().fail(i,fall)
        a=self.agents[i]
        a.failed,a.fall,a.arrived=True,fall,True
        self.jobs.pop(i,None)
        self.requested.pop(i,None)
        return {}

    def transient_errors(self):
        """Modo descobrir: erro 'sem caminho' ainda dentro da janela de RETRY_MAX s."""
        if self.mapa is None or not self.plan_errors:
            return False
        for i, msg in self.plan_errors.items():
            if not msg.startswith(RETENTAVEL):
                return False
            if self.t - self._first_error.setdefault(i, self.t) >= self.RETRY_MAX:
                return False
        return True

    def _retry_plan_errors(self):
        """Modo descobrir: 'sem caminho' costuma ser mapa que mudou. Segura o drone e tenta de novo
        ate RETRY_MAX s; so falha se persistir."""
        for i in list(self._first_error):
            if i not in self.plan_errors and i not in self._retry_at:
                del self._first_error[i]          # rota voltou a funcionar: zera a janela
        for i in list(self.plan_errors):
            if not self.plan_errors[i].startswith(RETENTAVEL):
                continue
            first = self._first_error.setdefault(i, self.t)
            if self.t - first >= self.RETRY_MAX or i in self.jobs or -1 in self.jobs:
                continue
            del self.plan_errors[i]
            if self.pending_error == self.plan_errors.get(i):
                self.pending_error = None
            self._retry_at[i] = self.t + self.REPLAN_MIN
            self.agents[i].hover = True
        for i, when in list(self._retry_at.items()):
            if self.t >= when:
                del self._retry_at[i]
                self._last_replan[i] = self.t
                self.replans += 1
                self.set_goals([(i, self.requested.get(i, self.agents[i].goal))])

    def _update_map(self):
        if self.t < self._next_map:
            return
        self._next_map = self.t + self.MAP_PERIOD
        self._retry_plan_errors()
        novo = False
        for a in self.agents:
            if not a.failed:
                novo |= self.mapa.varrer(self.truth_obstacles, tuple(a.drone.pos),
                                         math.radians(a.drone.yaw_deg), cfg.BOUNDS_MAX)
        if novo:
            self.planner.obstacles[:] = self.mapa.caixas()
            self.planner._free_cache.clear()
        for a in self.agents:
            i = a.idx
            invalida = False
            if (novo and not a.failed and a.mode == "path" and not a.arrived and a.follower is not None
                    and i not in self.jobs and -1 not in self.jobs):
                pts = [tuple(a.drone.pos)] + list(a.follower.path[a.follower.i + 1:])
                # so replaneja se o trecho A FRENTE (LOOKAHEAD m) ficou bloqueado
                ahead = 0.0
                for p, q in zip(pts, pts[1:]):
                    if ahead > self.LOOKAHEAD:
                        break
                    if not self.planner.segment_free(p, q):
                        invalida = True
                        break
                    ahead += math.dist(p, q)
            if invalida and self.t - self._last_replan.get(i, -9e9) >= self.REPLAN_MIN:
                self._last_replan[i] = self.t
                self.replans += 1
                self.set_goals([(i, self.requested.get(i, a.goal))])
            a.hover = bool(i in self.jobs or -1 in self.jobs or (invalida and i not in self.plan_errors))

    def step(self,dt):
        if self.finished:
            return
        if self.mapa:
            self._update_map()
        if self.network:
            self.network.update(self)
            for a in self.agents:
                if a.mode=="trail" and a.leader.idx in self.network.missing(a.idx,self.t):
                    a.mode,a.leader,a.arrived,a.goal="path",None,True,tuple(a.drone.pos)
        for i,goal in self.slots.items():
            a = self.agents[i]
            if not a.failed and not a.arrived and a.stall_t > 1.5 and i not in self.jobs and -1 not in self.jobs:
                super().set_goals([(i,goal)])
                a.stall_t = 0.0
        if self.tasks:
            self._dispatch()
            live=self.live
            self.live=True
            try:
                super().step(dt)
            finally:
                self.live=live
            if any(a.crashed and not a.failed for a in self.agents):
                self._finish(False,"colisao com obstaculo")
            elif all(t["state"]=="visited" for t in self.tasks):
                if not live:
                    self._finish(True,"todos os pontos visitados")
            elif self.t - self.task_start >= self.TIMEOUT or any(t["state"]=="unreachable" for t in self.tasks):
                self._finish(False,"tarefas incompletas")
        else:
            super().step(dt)

    def telemetry_point(self):
        data=super().telemetry_point()
        data["tasks"]=[dict(t) for t in self.tasks]
        data["slots"]=dict(self.slots)
        if self.network:
            n=self.network
            data["observations"]=[{str(k):v for k,v in t.items()} for t in n.tracks]
            data["missing_signal"]=[sorted(n.missing(i,self.t)) for i in range(len(n.last))]
            data["packets"]={"sent":n.sent,"lost":n.lost}
        return data
