"""
scene_brutalist.py - Mapa brutalista: muro com porta + "espinhos" de varios tamanhos espalhados de
um lado ao outro do mapa (y = 0..20) e do chao ao teto (z = 0..8).

Ativar: `DRONE_MAP=brutalista python3 <script>` (ROS: `DRONE_MAP=brutalista ros2 launch ...`).
Sem a variavel, vale o mapa de scene_config.py.

Espinhos (so Box, para o planejador e o USD entenderem):
  - de chao:  ziguezague de 3 degraus que afina para cima (ponta em cima)
  - de teto:  o inverso, pendurado no teto (ponta embaixo)
  - coluna:   do chao ao teto (z 0..8), fecha o caminho por cima e por baixo
Gerados com semente fixa: o mapa e sempre o mesmo. Vaos entre espinhos >= GAP (cabe o drone).
"""
import math
import random

if __package__:
    from .planner3d import Box
else:
    from planner3d import Box

SEED = 11
GAP = 2.3                    # folga minima entre espinhos (m); o drone precisa de ~2.0 (raio 0.35 + safety 0.45, dos dois lados = 1.6)
ZMAX = 8.0
KEEP_OUT = [((1.0, 1.0), 3.0), ((18.0, 18.0), 3.0)]      # em volta de START e GOAL
DOOR_X = (8.0, 11.5)         # porta do muro
WALL_Y = (9.5, 10.5)


def _tiers(name, cx, cy, w, z0, z1, up):
    """Espinho escalonado: 3 degraus. up=True afina para cima (chao); False afina para baixo (teto)."""
    out, h = [], (z1 - z0) / 3.0
    for i in range(3):
        k = i if up else 2 - i                 # degrau i: largura w*(1, .62, .3) (de chao) ou invertido
        ww = w * (1.0, 0.62, 0.30)[k] / 2.0
        lo, hi = z0 + i * h, z0 + (i + 1) * h
        out.append((f"{name}_d{i}", Box((cx - ww, cy - ww, lo), (cx + ww, cy + ww, hi))))
    return out


def build():
    rng = random.Random(SEED)
    obs = [("muro_porta_a", Box((0.0, WALL_Y[0], 0.0), (DOOR_X[0], WALL_Y[1], ZMAX))),
           ("muro_porta_b", Box((DOOR_X[1], WALL_Y[0], 0.0), (20.0, WALL_Y[1], ZMAX)))]
    placed = []                                 # (cx, cy, meia largura da base)
    # 4 espinhos fixos em cima da diagonal START-GOAL: a rota reta nao passa
    for k, (name, cx, cy, w, kind, z) in enumerate([("a", 4.6, 4.6, 1.4, "coluna", 0), ("b", 6.8, 6.8, 1.6, "chao", 7.5),
                                                    ("c", 13.2, 13.2, 1.6, "teto", 1.5), ("d", 15.4, 15.4, 1.2, "coluna", 0)]):
        if kind == "coluna":
            obs.append((f"coluna_fixa_{name}", Box((cx - w / 2, cy - w / 2, 0.0), (cx + w / 2, cy + w / 2, ZMAX))))
        elif kind == "chao":
            obs += _tiers(f"espinho_chao_fixo_{name}", cx, cy, w, 0.0, z, up=True)
        else:
            obs += _tiers(f"espinho_teto_fixo_{name}", cx, cy, w, z, ZMAX, up=False)
        placed.append((cx, cy, w / 2))
    kinds = ["chao", "teto", "coluna", "chao", "teto", "chao"]
    n = 0
    for _ in range(4000):
        if n >= 22:
            break
        cx, cy = rng.uniform(1.0, 19.0), rng.uniform(0.8, 19.2)
        w = rng.choice([0.8, 1.0, 1.3, 1.7, 2.2])
        if any(math.dist((cx, cy), c) < r + w / 2 for c, r in KEEP_OUT):
            continue
        if DOOR_X[0] - 1.8 < cx < DOOR_X[1] + 1.8 and WALL_Y[0] - 2.5 < cy < WALL_Y[1] + 2.5:
            continue                            # nao tampa a porta
        if abs(cy - sum(WALL_Y) / 2) < w / 2 + 1.0:
            continue                            # nem encosta no muro
        if any(math.dist((cx, cy), (px, py)) < w / 2 + pw + GAP for px, py, pw in placed):
            continue
        if n < 4 and abs(cx - cy) / math.sqrt(2) > 3.0:
            continue                            # os primeiros ficam perto da diagonal START-GOAL
        kind = kinds[n % len(kinds)]
        if kind == "coluna":
            h = (0.5 * w, 0.5 * w)
            obs.append((f"coluna_{n}", Box((cx - h[0], cy - h[1], 0.0), (cx + h[0], cy + h[1], ZMAX))))
        elif kind == "chao":
            top = rng.choice([4.5, 6.0, 7.5])
            obs += _tiers(f"espinho_chao_{n}", cx, cy, w, 0.0, top, up=True)
        else:
            bottom = rng.choice([3.5, 2.5, 1.5])
            obs += _tiers(f"espinho_teto_{n}", cx, cy, w, bottom, ZMAX, up=False)
        placed.append((cx, cy, w / 2))
        n += 1
    return obs


OBSTACLES = build()
