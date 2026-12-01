"""Logica pura de deteccao de ameaca e escolha de ponto de escape para o drone."""
from __future__ import annotations

import math
from dataclasses import dataclass

Point = tuple[float, float, float]


@dataclass(frozen=True)
class DynamicObstacle:
    obstacle_id: int
    position: Point
    velocity: Point
    radius: float


def _add(a: Point, b: Point) -> Point:
    return tuple(a[i] + b[i] for i in range(3))


def _sub(a: Point, b: Point) -> Point:
    return tuple(a[i] - b[i] for i in range(3))


def _scale(v: Point, s: float) -> Point:
    return tuple(c * s for c in v)


def _dot(a: Point, b: Point) -> float:
    return sum(a[i] * b[i] for i in range(3))


def predict_collision(drone_pos: Point, drone_vel: Point,
                      obstacles: list[DynamicObstacle], drone_radius: float,
                      safety: float, horizon: float = 2.5):
    """Retorna (obstaculo, ttc, distancia_minima) para a ameaca mais urgente."""
    threat = None
    for obstacle in obstacles:
        rel_pos = _sub(obstacle.position, drone_pos)
        rel_vel = _sub(obstacle.velocity, drone_vel)
        speed_sq = _dot(rel_vel, rel_vel)
        if speed_sq < 1e-8:
            continue
        ttc = max(0.0, -_dot(rel_pos, rel_vel) / speed_sq)
        if ttc > horizon:
            continue
        closest = math.sqrt(sum(c * c for c in _add(rel_pos, _scale(rel_vel, ttc))))
        required = drone_radius + obstacle.radius + safety
        if closest <= required and (threat is None or ttc < threat[1]):
            threat = (obstacle, ttc, closest)
    return threat


def point_is_safe(point: Point, obstacles: list[DynamicObstacle],
                   drone_radius: float, safety: float,
                   horizon: float = 1.5) -> bool:
    """Verifica a separacao do ponto para obstaculos em varios instantes futuros."""
    for obstacle in obstacles:
        required = drone_radius + obstacle.radius + safety
        for step in range(7):
            t = horizon * step / 6.0
            predicted = _add(obstacle.position, _scale(obstacle.velocity, t))
            if math.dist(point, predicted) <= required:
                return False
    return True


def trajectory_is_safe(start: Point, end: Point, obstacles: list[DynamicObstacle],
                       drone_radius: float, safety: float,
                       duration: float = 0.8) -> bool:
    """Verifica a trajetoria do drone enquanto os obstaculos continuam se movendo."""
    required_extra = drone_radius + safety
    for step in range(11):
        fraction = step / 10.0
        t = duration * fraction
        drone_point = tuple(start[k] + (end[k] - start[k]) * fraction for k in range(3))
        for obstacle in obstacles:
            obstacle_point = _add(obstacle.position, _scale(obstacle.velocity, t))
            if math.dist(drone_point, obstacle_point) <= required_extra + obstacle.radius:
                return False
    return True


def choose_escape_point(drone_pos: Point, obstacles: list[DynamicObstacle],
                        planner, drone_radius: float, safety: float,
                        distance: float = 1.6) -> Point | None:
    """Escolhe um deslocamento lateral/vertical livre e com maior folga prevista."""
    directions = [
        (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0),
        (0.707, 0.707, 0), (0.707, -0.707, 0),
        (-0.707, 0.707, 0), (-0.707, -0.707, 0),
        (0, 0, 1), (0, 0, -1),
    ]
    candidates = []
    for direction in directions:
        candidate = _add(drone_pos, _scale(direction, distance))
        if not planner.is_free(candidate) or not planner.segment_free(drone_pos, candidate):
            continue
        if not trajectory_is_safe(drone_pos, candidate, obstacles, drone_radius,
                                  safety, duration=0.8):
            continue
        if not point_is_safe(candidate, obstacles, drone_radius, safety, horizon=1.0):
            continue
        clearance = min(
            (math.dist(candidate, _add(o.position, _scale(o.velocity, 0.8)))
             - o.radius - drone_radius for o in obstacles),
            default=float("inf"),
        )
        candidates.append((clearance, candidate))
    if not candidates:
        return None
    return max(candidates, key=lambda item: item[0])[1]


def continuous_avoidance_velocity(drone_pos: Point, nominal_velocity: Point,
                                  obstacles: list[DynamicObstacle], planner,
                                  drone_radius: float, safety: float,
                                  max_speed: float, horizon: float = 2.5,
                                  influence_margin: float = 0.45) -> tuple[Point, int | None]:
    """Combina avanço nominal e correção evasiva no mesmo comando de velocidade.

    A correção é aplicada perpendicularmente à direção de avanço (ou no eixo Z
    quando necessário). O retorno é (velocidade_combinada, id_da_ameaca).
    Não cria uma etapa de parada/espera nem troca o alvo da rota.
    """
    base = tuple(float(c) for c in nominal_velocity)
    base_speed = math.sqrt(_dot(base, base))
    if base_speed < 1e-6 or not obstacles:
        return base, None

    threat_data = []
    for obstacle in obstacles:
        rel_pos = _sub(obstacle.position, drone_pos)
        rel_vel = _sub(obstacle.velocity, base)
        speed_sq = _dot(rel_vel, rel_vel)
        if speed_sq < 1e-8:
            continue
        t_closest = max(0.0, min(horizon, -_dot(rel_pos, rel_vel) / speed_sq))
        rel_closest = _add(rel_pos, _scale(rel_vel, t_closest))
        distance = math.sqrt(_dot(rel_closest, rel_closest))
        required = drone_radius + obstacle.radius + safety
        if distance < required + influence_margin:
            threat_data.append((required, distance, t_closest, rel_closest, obstacle))

    if not threat_data:
        return base, None

    # Direções candidatas laterais à rota. O planejador rejeita lados bloqueados
    # por obstáculos estáticos; o teste de folga prevê a posição do móvel.
    horizontal = math.hypot(base[0], base[1])
    if horizontal > 1e-6:
        side = (-base[1] / horizontal, base[0] / horizontal, 0.0)
    else:
        side = (1.0, 0.0, 0.0)
    directions = [side, _scale(side, -1.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)]

    # Trata primeiro a ameaça com menor folga prevista.
    required, distance, ttc, rel_closest, obstacle = min(
        threat_data, key=lambda item: item[1] - item[0]
    )
    urgency_time = max(0.35, ttc)
    correction_speed = min(max_speed * 0.8,
                           max(0.35, (required + influence_margin - distance) / urgency_time))

    best = None
    for direction in directions:
        probe_distance = max(0.6, min(1.2, correction_speed * 0.6))
        probe = _add(drone_pos, _scale(direction, probe_distance))
        if not planner.is_free(probe) or not planner.segment_free(drone_pos, probe):
            continue
        # Distância prevista depois de aplicar a componente lateral.
        predicted_rel = _sub(rel_closest, _scale(direction, correction_speed * urgency_time))
        clearance = math.sqrt(_dot(predicted_rel, predicted_rel)) - required
        candidate = (clearance, direction)
        if best is None or candidate[0] > best[0]:
            best = candidate

    # Em espaço muito confinado, ainda tenta a direção vertical mais segura;
    # não zera o avanço nominal.
    direction = best[1] if best is not None else (0.0, 0.0, 1.0)
    combined = _add(base, _scale(direction, correction_speed))
    norm = math.sqrt(_dot(combined, combined))
    if norm > max_speed:
        combined = _scale(combined, max_speed / norm)

    # Protege a componente de avanço: a evasão não pode inverter a rota.
    forward = _dot(combined, base) / max(base_speed, 1e-9)
    if forward < min(0.25, base_speed * 0.25):
        lateral = _sub(combined, _scale(base, _dot(combined, base) / (base_speed * base_speed)))
        lateral_norm = math.sqrt(_dot(lateral, lateral))
        allowed_lateral = math.sqrt(max(0.0, max_speed * max_speed - (0.25 * base_speed) ** 2))
        if lateral_norm > allowed_lateral and lateral_norm > 1e-9:
            lateral = _scale(lateral, allowed_lateral / lateral_norm)
        combined = _add(_scale(base, 0.25), lateral)

    return tuple(combined), obstacle.obstacle_id
