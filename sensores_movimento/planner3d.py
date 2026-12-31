"""
planner3d.py - Planejador de rota 3D para drone com desvio de obstaculos.

Python puro (so biblioteca padrao). Nao depende do Isaac Sim, entao pode ser
testado em qualquer maquina e depois plugado no drone (Pegasus / Isaac Sim).

Uso rapido:
    p = Planner3D((0, 0, 0), (12, 12, 6), resolution=0.5)
    p.add_obstacle(Box((5, 0, 0), (6, 8, 6)))
    p.add_obstacle(Sphere((3, 3, 2), 1.0))
    path = p.plan((1, 1, 1), (11, 11, 2))      # lista de pontos (x, y, z)

    seguidor = WaypointFollower(path, lookahead=1.0)
    alvo = seguidor.target(posicao_atual_do_drone)   # chame a cada passo da simulacao
    if seguidor.done(posicao_atual_do_drone): ...

Rodar `python planner3d.py` executa um demo e testes automaticos.
"""
from __future__ import annotations

import heapq
import itertools
import math
import random
import time
from dataclasses import dataclass

Point = tuple[float, float, float]


# --------------------------------------------------------------------------
# Obstaculos
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class Box:
    """Caixa alinhada aos eixos: lo = canto minimo, hi = canto maximo."""
    lo: Point
    hi: Point

    def distance(self, p: Point) -> float:
        dx = max(self.lo[0] - p[0], 0.0, p[0] - self.hi[0])
        dy = max(self.lo[1] - p[1], 0.0, p[1] - self.hi[1])
        dz = max(self.lo[2] - p[2], 0.0, p[2] - self.hi[2])
        return math.sqrt(dx * dx + dy * dy + dz * dz)


@dataclass(frozen=True)
class Sphere:
    center: Point
    radius: float

    def distance(self, p: Point) -> float:
        return max(math.dist(p, self.center) - self.radius, 0.0)


# --------------------------------------------------------------------------
# Planejador A*
# --------------------------------------------------------------------------
class Planner3D:
    def __init__(self, bounds_min: Point, bounds_max: Point,
                 resolution: float = 0.5, drone_radius: float = 0.3,
                 safety: float = 0.2):
        self.lo = tuple(float(v) for v in bounds_min)
        self.hi = tuple(float(v) for v in bounds_max)
        self.res = float(resolution)
        self.drone_radius = drone_radius
        self.margin = drone_radius + safety          # distancia minima aos obstaculos
        self.obstacles: list = []
        self.shape = tuple(
            int(math.floor((h - l) / self.res)) + 1 for l, h in zip(self.lo, self.hi)
        )
        self._free_cache: dict[tuple[int, int, int], bool] = {}
        self._offsets = [
            d for d in itertools.product((-1, 0, 1), repeat=3) if d != (0, 0, 0)
        ]

    # ---- obstaculos / colisao -------------------------------------------
    def add_obstacle(self, obstacle) -> None:
        self.obstacles.append(obstacle)
        self._free_cache.clear()

    def in_bounds(self, p: Point) -> bool:
        return all(l <= v <= h for v, l, h in zip(p, self.lo, self.hi))

    def is_free(self, p: Point) -> bool:
        if not self.in_bounds(p):
            return False
        return all(o.distance(p) > self.margin for o in self.obstacles)

    def clearance(self, p: Point) -> float:
        """Distancia do ponto ate o obstaculo mais proximo (inf se nao ha obstaculos)."""
        return min((o.distance(p) for o in self.obstacles), default=float("inf"))

    def valid_destination(self, p):
        return all(l + self.margin <= v <= h - self.margin
                   for l, v, h in zip(self.lo, p, self.hi)) and self.is_free(p)

    def nearby_destination(self, goal, origin, accept):
        """Varre uma malha centrada no pedido em ordem de distancia, sem ordenar o mapa todo."""
        if len(goal) != 3 or not all(math.isfinite(c) for c in goal):
            raise ValueError("coordenadas invalidas")
        center = tuple(min(h - self.margin, max(l + self.margin, v))
                       for l, v, h in zip(self.lo, goal, self.hi))
        if accept(center):
            return center
        queued = {(0, 0, 0)}
        heap = [(0, 0, 0, (0, 0, 0), center)]
        while heap:
            _, _, _, idx, point = heapq.heappop(heap)
            if point != center and accept(point):
                # Refina a ultima celula na direcao do pedido, sempre do lado livre.
                blocked = center
                for _ in range(5):
                    mid = tuple((x + y) / 2 for x, y in zip(blocked, point))
                    if accept(mid):
                        point = mid
                    else:
                        blocked = mid
                return point
            for axis in range(3):
                for sign in (-1, 1):
                    neighbor = list(idx)
                    neighbor[axis] += sign
                    key = tuple(neighbor)
                    if key in queued:
                        continue
                    queued.add(key)
                    value = center[axis] + key[axis] * self.res
                    if not self.lo[axis] + self.margin <= value <= self.hi[axis] - self.margin:
                        continue
                    q = point[:axis] + (value,) + point[axis + 1:]
                    heapq.heappush(heap, (math.dist(q, goal), abs(q[2]-center[2]),
                                          math.dist(q, origin), key, q))
        raise ValueError("nenhum destino livre no mapa")

    def segment_free(self, a: Point, b: Point) -> bool:
        n = max(1, math.ceil(math.dist(a, b) / (self.res / 2)))
        for i in range(n + 1):
            t = i / n
            p = tuple(a[k] + (b[k] - a[k]) * t for k in range(3))
            if not self.is_free(p):
                return False
        return True

    # ---- grade ------------------------------------------------------------
    def _pos(self, idx) -> Point:
        return tuple(self.lo[k] + idx[k] * self.res for k in range(3))

    def _idx(self, p: Point):
        return tuple(
            min(max(int(round((p[k] - self.lo[k]) / self.res)), 0), self.shape[k] - 1)
            for k in range(3)
        )

    def _node_free(self, idx) -> bool:
        v = self._free_cache.get(idx)
        if v is None:
            v = self.is_free(self._pos(idx))
            self._free_cache[idx] = v
        return v

    def _nearest_free_idx(self, p: Point, radius: int = 2):
        c = self._idx(p)
        if self._pos(c) == tuple(p) and self._node_free(c):
            return c
        best, best_d = None, float("inf")
        for d in itertools.product(range(-radius, radius + 1), repeat=3):
            idx = (c[0] + d[0], c[1] + d[1], c[2] + d[2])
            if not all(0 <= idx[k] < self.shape[k] for k in range(3)):
                continue
            if self._node_free(idx):
                dist = math.dist(self._pos(idx), p)
                if dist < best_d:
                    best, best_d = idx, dist
        return best

    # ---- planejamento -----------------------------------------------------
    def plan(self, start: Point, goal: Point, smooth: bool = True,
             max_expansions: int = 500_000, closest_ok=None):
        """Retorna lista de pontos de start ate goal, ou None se nao houver caminho."""
        search = self.plan_steps(start, goal, smooth, max_expansions, closest_ok=closest_ok)
        while True:
            try:
                next(search)
            except StopIteration as done:
                return done.value

    def plan_steps(self, start, goal, smooth=True, max_expansions=500_000, heuristic_weight=1.0,
                   closest_ok=None):
        """Busca cooperativa. Cada next processa no maximo 16 retiradas da fila."""
        if not self.is_free(start):
            idx = self._nearest_free_idx(start, radius=4)      # ex.: drone encostado na borda depois de um desvio
            if idx is None:
                raise ValueError("Ponto inicial fora dos limites ou perto demais de um obstaculo")
            start = self._pos(idx)
        if not self.is_free(goal):
            raise ValueError("Ponto final fora dos limites ou perto demais de um obstaculo")

        s_idx = self._nearest_free_idx(start)
        g_idx = self._nearest_free_idx(goal)
        if s_idx is None or (g_idx is None and closest_ok is None):
            return None

        counter = itertools.count()
        open_heap = [(0.0, next(counter), s_idx)]
        g_cost = {s_idx: 0.0}
        parent = {s_idx: None}
        closed = set()
        goal_pos = self._pos(g_idx) if g_idx is not None else goal
        closest, best_distance = None, math.inf

        expansions = 0
        pops = 0
        while open_heap:
            if pops == 16:
                yield
                pops = 0
            pops += 1
            _, _, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            if cur == g_idx:
                break
            closed.add(cur)
            expansions += 1
            if expansions > max_expansions:
                return None
            cur_pos = self._pos(cur)
            if closest_ok is not None:
                distance = math.dist(cur_pos, goal)
                if distance < best_distance and closest_ok(cur_pos):
                    closest, best_distance = cur, distance
            for d in self._offsets:
                nb = (cur[0] + d[0], cur[1] + d[1], cur[2] + d[2])
                if not all(0 <= nb[k] < self.shape[k] for k in range(3)):
                    continue
                if nb in closed or not self._node_free(nb):
                    continue
                nb_pos = self._pos(nb)
                # ponto medio basta: extremos e meio livres com margem >= raio + 0.22 m => aresta (<= 0.87 m) livre
                if not self.is_free(tuple((cur_pos[k] + nb_pos[k]) / 2 for k in range(3))):
                    continue
                new_g = g_cost[cur] + math.dist(cur_pos, nb_pos)
                if new_g < g_cost.get(nb, float("inf")):
                    g_cost[nb] = new_g
                    parent[nb] = cur
                    f = new_g + heuristic_weight * math.dist(nb_pos, goal_pos)
                    heapq.heappush(open_heap, (f, next(counter), nb))
        else:
            # Um destino livre pode estar isolado por paredes. Reaproveita a busca
            # completa para chegar ao ponto acessivel mais proximo.
            if closest is None:
                return None
            g_idx, goal = closest, self._pos(closest)

        if g_idx not in parent:
            return None

        nodes = []
        cur = g_idx
        while cur is not None:
            nodes.append(self._pos(cur))
            cur = parent[cur]
        nodes.reverse()

        path = [tuple(float(v) for v in start)] + nodes + [tuple(float(v) for v in goal)]
        path = _dedupe(path)
        if smooth:
            path = yield from self._smooth_steps(path)
        return path

    def _smooth_steps(self, path):
        """Remove pontos desnecessarios: liga direto quando a linha esta livre."""
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.segment_free(path[i], path[j]):
                yield
                j -= 1
            out.append(path[j])
            i = j
        return out


def _dedupe(path, eps: float = 1e-6):
    out = [path[0]]
    for p in path[1:]:
        if math.dist(p, out[-1]) > eps:
            out.append(p)
    return out


def path_length(path) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def densify(path, step: float = 0.25):
    """Reamostra o caminho com pontos a cada `step` metros."""
    out = [path[0]]
    for a, b in zip(path, path[1:]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        for i in range(1, n + 1):
            t = i / n
            out.append(tuple(a[k] + (b[k] - a[k]) * t for k in range(3)))
    return out


# --------------------------------------------------------------------------
# Seguidor de waypoints (para usar a cada passo da simulacao)
# --------------------------------------------------------------------------
def _project_t(a: Point, b: Point, p: Point) -> float:
    ab = [b[k] - a[k] for k in range(3)]
    denom = sum(v * v for v in ab)
    if denom == 0:
        return 1.0
    return sum((p[k] - a[k]) * ab[k] for k in range(3)) / denom


class WaypointFollower:
    """Dado a posicao atual, devolve um ponto-alvo `lookahead` metros a frente no caminho."""

    def __init__(self, path, lookahead: float = 1.0, arrive_tol: float = 0.3):
        self.path = list(path) if len(path) > 1 else [path[0], path[0]]
        self.lookahead = lookahead
        self.arrive_tol = arrive_tol
        self.i = 0

    def done(self, pos: Point) -> bool:
        return math.dist(pos, self.path[-1]) < self.arrive_tol

    def target(self, pos: Point) -> Point:
        path = self.path
        while self.i < len(path) - 2:
            if _project_t(path[self.i], path[self.i + 1], pos) >= 1.0:
                self.i += 1
                continue
            # valvula de escape: segmento curto e o drone ja esta bem mais longe do seu
            # inicio do que o proprio segmento (ex.: ORCA empurrou pro lado). Sem isso o
            # indice nunca avanca e o alvo fica travado para sempre no mesmo ponto.
            seg_len = math.dist(path[self.i], path[self.i + 1])
            if seg_len < 1.0 and math.dist(pos, path[self.i]) > max(2 * seg_len, 1.0):
                self.i += 1
                continue
            break
        a, b = path[self.i], path[self.i + 1]
        t = min(max(_project_t(a, b, pos), 0.0), 1.0)
        point = tuple(a[k] + (b[k] - a[k]) * t for k in range(3))
        remaining = self.lookahead
        seg = self.i
        while True:
            end = path[seg + 1]
            d = math.dist(point, end)
            if d >= remaining and d > 0:
                f = remaining / d
                return tuple(point[k] + (end[k] - point[k]) * f for k in range(3))
            remaining -= d
            point = end
            seg += 1
            if seg >= len(path) - 1:
                return path[-1]


# --------------------------------------------------------------------------
# Demo e testes
# --------------------------------------------------------------------------
def verify(path, planner: Planner3D, step: float = 0.05) -> bool:
    """Confere com amostragem fina se o drone nunca encosta num obstaculo.

    O planejador trabalha com uma margem de seguranca (raio + safety) e amostra os
    segmentos a cada res/2. Como a distancia ate um obstaculo varia no maximo 1 m
    por metro andado, a folga real fica sempre acima de margem - (res/2)/2, que e
    maior que o raio do drone. Por isso o teste aqui e a colisao fisica
    (folga > raio do drone) e nao a margem de seguranca.
    """
    for a, b in zip(path, path[1:]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        for i in range(n + 1):
            t = i / n
            p = tuple(a[k] + (b[k] - a[k]) * t for k in range(3))
            if not planner.in_bounds(p) or planner.clearance(p) <= planner.drone_radius:
                return False
    return True


def demo():
    p = Planner3D((0, 0, 0), (12, 12, 6), resolution=0.5, drone_radius=0.3, safety=0.2)
    p.add_obstacle(Box((5, 0, 0), (6, 8, 6)))      # parede com vao em y > 8
    p.add_obstacle(Sphere((3, 3, 2), 1.0))
    p.add_obstacle(Box((8, 6, 0), (9, 12, 3)))     # muro baixo: passa por cima

    start, goal = (1.0, 1.0, 1.0), (11.0, 11.0, 2.0)
    t0 = time.perf_counter()
    path = p.plan(start, goal)
    dt = time.perf_counter() - t0

    print("=== DEMO ===")
    if path is None:
        print("Sem caminho!")
        return False
    print(f"Pontos no caminho: {len(path)}  |  tempo: {dt * 1000:.0f} ms")
    for pt in path:
        print("  ", tuple(round(v, 2) for v in pt))
    print(f"Comprimento: {path_length(path):.2f} m (reta: {math.dist(start, goal):.2f} m)")
    ok = verify(path, p)
    print("Caminho livre de colisao:", ok)

    # simula um drone ideal seguindo o alvo do seguidor
    # (o drone corta um pouco as curvas; o que importa e nunca encostar de verdade,
    #  ou seja, folga > raio do drone)
    f = WaypointFollower(path, lookahead=0.6)
    pos, steps, min_clear = start, 0, float("inf")
    while not f.done(pos) and steps < 3000:
        tgt = f.target(pos)
        d = math.dist(pos, tgt)
        v = min(0.1, d)                       # 0.1 m por passo
        pos = tuple(pos[k] + (tgt[k] - pos[k]) / d * v for k in range(3)) if d > 0 else pos
        min_clear = min(min_clear, p.clearance(pos))
        if min_clear <= p.drone_radius:
            print("Colisao durante o voo simulado em", pos)
            return False
        steps += 1
    print(f"Seguidor chegou ao destino em {steps} passos: {f.done(pos)}"
          f" | menor folga ate obstaculo: {min_clear:.2f} m (raio do drone: {p.drone_radius} m)")
    return ok and f.done(pos)


def random_tests(n: int = 30):
    print("\n=== TESTES ALEATORIOS ===")
    rng = random.Random(42)
    found = ok_paths = skipped = 0
    for _ in range(n):
        p = Planner3D((0, 0, 0), (15, 15, 6), resolution=0.5)
        for _ in range(12):
            c = (rng.uniform(1, 14), rng.uniform(1, 14), rng.uniform(0, 6))
            p.add_obstacle(Sphere(c, rng.uniform(0.5, 1.5)))
        for _ in range(4):
            lo = (rng.uniform(1, 12), rng.uniform(1, 12), 0.0)
            hi = (lo[0] + rng.uniform(0.5, 2), lo[1] + rng.uniform(0.5, 2), rng.uniform(2, 6))
            p.add_obstacle(Box(lo, hi))
        start = (0.5, 0.5, 1.0)
        goal = (14.5, 14.5, 2.0)
        if not (p.is_free(start) and p.is_free(goal)):
            skipped += 1
            continue
        path = p.plan(start, goal)
        if path is not None:
            found += 1
            if verify(path, p):
                ok_paths += 1
    valid = n - skipped
    print(f"Cenarios validos: {valid} | com caminho: {found} | caminhos sem colisao: {ok_paths}")
    return found == ok_paths


if __name__ == "__main__":
    a = demo()
    b = random_tests()
    print("\nTUDO OK" if (a and b) else "\nFALHOU")
