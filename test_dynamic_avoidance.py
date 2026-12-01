"""Testes unitarios do desvio dinamico (nao precisam de ROS 2)."""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from planner3d import Planner3D
from dynamic_avoidance import (
    DynamicObstacle, choose_escape_point, point_is_safe, predict_collision, trajectory_is_safe,
    continuous_avoidance_velocity,
)


def check(name, condition, detail=""):
    print(("OK" if condition else "FALHA"), name, detail)
    if not condition:
        raise SystemExit(1)


def main():
    planner = Planner3D((0, -5, 0), (10, 5, 8), resolution=0.5,
                        drone_radius=0.35, safety=0.45)
    drone_pos = (0.0, 0.0, 2.0)
    drone_vel = (0.0, 0.0, 0.0)
    incoming = DynamicObstacle(10, (3.0, 0.0, 2.0), (-2.0, 0.0, 0.0), 0.4)

    threat = predict_collision(drone_pos, drone_vel, [incoming], 0.35, 0.45, 2.5)
    check("detecta obstaculo em rota de colisao", threat is not None)
    check("estima TTC proximo de 1.5 s", threat is not None and abs(threat[1] - 1.5) < 1e-6)

    safe_obstacle = DynamicObstacle(11, (3.0, 4.0, 2.0), (-2.0, 0.0, 0.0), 0.4)
    check("nao dispara desvio para obstaculo fora da rota",
          predict_collision(drone_pos, drone_vel, [safe_obstacle], 0.35, 0.45, 2.5) is None)

    escape = choose_escape_point(drone_pos, [incoming], planner, 0.35, 0.45, 1.6)
    check("encontra ponto de escape", escape is not None)
    check("ponto de escape respeita obstaculos estaticos",
          escape is not None and planner.segment_free(drone_pos, escape))
    check("ponto de escape nao esta na trajetoria prevista da esfera",
          escape is not None and point_is_safe(escape, [incoming], 0.35, 0.45, 1.0))
    check("trajetoria ate o escape nao cruza a esfera",
          escape is not None and trajectory_is_safe(drone_pos, escape, [incoming], 0.35, 0.45, 0.8))
    check("ponto original fica bloqueado enquanto a esfera se aproxima",
          not point_is_safe(drone_pos, [incoming], 0.35, 0.45, 1.5))

    passed = DynamicObstacle(10, (-3.0, 0.0, 2.0), (-2.0, 0.0, 0.0), 0.4)
    check("permite retorno depois que o obstaculo passou",
          point_is_safe(drone_pos, [passed], 0.35, 0.45, 1.5))
    # Desvio contínuo: a componente de avanço permanece positiva enquanto
    # surge uma componente lateral para escapar da esfera que vem de frente.
    nominal = (2.0, 0.0, 0.0)
    moving_toward = DynamicObstacle(12, (3.0, 0.0, 2.0), (-1.5, 0.0, 0.0), 0.4)
    combined, threat_id = continuous_avoidance_velocity(
        drone_pos, nominal, [moving_toward], planner, 0.35, 0.45, 3.0, horizon=2.5
    )
    check("desvio contínuo identifica a ameaça", threat_id == 12)
    check("mantém avanço na direção do objetivo", combined[0] > 0.0, f"vx={combined[0]:.2f}")
    check("adiciona componente lateral ou vertical", abs(combined[1]) + abs(combined[2]) > 0.05)
    check("respeita velocidade máxima combinada", math.sqrt(sum(c*c for c in combined)) <= 3.0 + 1e-9)
    clear_velocity, clear_id = continuous_avoidance_velocity(
        drone_pos, nominal, [safe_obstacle], planner, 0.35, 0.45, 3.0, horizon=2.5
    )
    check("mantém velocidade nominal sem ameaça", clear_id is None and clear_velocity == nominal)

    print("\nTodos os testes de desvio dinamico passaram.")


if __name__ == "__main__":
    main()
