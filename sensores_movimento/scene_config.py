"""
scene_config.py - Cenario e parametros da missao (unica fonte de verdade).

O planejador e o construtor de cena do Isaac Sim leem DAQUI, entao os obstaculos
que o planejador "enxerga" sao exatamente os que aparecem na simulacao.

Unidades: metros. Eixos: Z para cima (padrao do Isaac Sim).
"""
if __package__:           # dentro do pacote ROS 2 (drone_nav): import relativo
    from .planner3d import Box, Sphere
else:                     # uso "solto" (python test_all.py, Isaac Sim)
    from planner3d import Box, Sphere

# Limites do espaco de voo
BOUNDS_MIN = (0.0, 0.0, 0.0)
BOUNDS_MAX = (20.0, 20.0, 8.0)

# Missao
START = (1.0, 1.0, 1.5)
GOAL = (18.0, 18.0, 3.0)

# Planejador
RESOLUTION = 0.5     # tamanho da celula da grade (m)
DRONE_RADIUS = 0.35  # raio do drone, incluindo as helices (m)
SAFETY = 0.45        # folga extra que o planejador mantem dos obstaculos (m)

# Camera simulada: posicao no corpo do drone (x frente, y esquerda, z cima), em metros.
# Usada pelo renderizador, pelo TF estatico e pelo marcador do RViz.
CAMERA_OFFSET = (0.0, 0.0, 0.09)

# Obstaculos: (nome, objeto). Box(lo, hi) = canto minimo e maximo.
OBSTACLES = [
    # Parede longa com vao no lado y > 12 (obriga a contornar)
    ("parede_1", Box((7.0, 0.0, 0.0), (8.0, 12.0, 8.0))),
    # Muro baixo: da pra passar por cima (z > 3)
    ("muro_baixo", Box((12.0, 8.0, 0.0), (13.0, 20.0, 3.0))),
    # Pilares
    ("pilar_1", Box((3.0, 4.0, 0.0), (4.0, 5.0, 7.0))),
    ("pilar_2", Box((4.5, 9.0, 0.0), (5.5, 10.0, 7.0))),
    ("pilar_3", Box((15.0, 3.0, 0.0), (16.0, 4.0, 6.0))),
    # Esferas "flutuando" (ex.: balões)
    ("esfera_1", Sphere((10.0, 14.0, 4.0), 1.5)),
    ("esfera_2", Sphere((16.0, 12.0, 3.0), 1.2)),
    ("esfera_3", Sphere((10.0, 5.0, 2.5), 1.3)),
]


# Mapas alternativos: DRONE_MAP=brutalista ou DRONE_MAP=labirinto
import os as _os  # noqa: E402

if _os.environ.get("DRONE_MAP", "") == "brutalista":
    if __package__:
        from .scene_brutalist import OBSTACLES  # noqa: E402,F811
    else:
        from scene_brutalist import OBSTACLES  # noqa: E402,F811
elif _os.environ.get("DRONE_MAP") == "labirinto":
    if __package__:
        from .scene_labirinto import OBSTACLES  # noqa: E402,F811
    else:
        from scene_labirinto import OBSTACLES  # noqa: E402,F811
