"""Mapas arbitrarios: gerador aleatorio com garantia de solucao e aplicacao em scene_config.

`gerar_mapa(seed, tipo)` devolve (obstaculos, limites_max, partida, chegada).
`aplicar_mapa(...)` grava isso em scene_config; depois e so criar a missao (SwarmMission/FieldMission).
Tipos: esparso (pilares, lajes e esferas soltos), paredes (paredes com vaos), floresta (muitos pilares).
"""
import math
import random

import scene_config as cfg
from planner3d import Box, Planner3D, Sphere

TIPOS = ("esparso", "paredes", "floresta")
FUNDO = (0.0, 0.0, 0.0)


def _zonas(limites, partida, chegada):
    return [(partida[0], partida[1], 5.0), (chegada[0], chegada[1], 5.0)]


def _livre_zona(box_lo, box_hi, zonas):
    cx, cy = (box_lo[0] + box_hi[0]) / 2, (box_lo[1] + box_hi[1]) / 2
    ext = max(box_hi[0] - box_lo[0], box_hi[1] - box_lo[1]) / 2
    return all(math.hypot(cx - zx, cy - zy) > zr + ext for zx, zy, zr in zonas)


def _gerar(rng, tipo, limites, zonas):
    W, D, H = limites
    obs = []
    if tipo in ("esparso", "floresta"):
        n = rng.randint(10, 16) if tipo == "esparso" else rng.randint(26, 40)
        tentativas = 0
        while len(obs) < n and tentativas < n * 20:
            tentativas += 1
            kind = rng.random()
            x, y = rng.uniform(1.0, W - 1.0), rng.uniform(1.0, D - 1.0)
            if tipo == "floresta" or kind < 0.5:                       # pilar
                s = rng.uniform(0.7, 1.3)
                lo, hi = (x, y, 0.0), (x + s, y + s, rng.uniform(0.5 * H, H))
                if tipo == "floresta" and rng.random() < 0.3:          # pilar suspenso (passa por baixo)
                    lo = (x, y, rng.uniform(1.0, 2.5))
            elif kind < 0.75:                                          # laje/muro baixo
                sx, sy = rng.uniform(2.0, 5.0), rng.uniform(0.5, 1.0)
                if rng.random() < 0.5:
                    sx, sy = sy, sx
                lo, hi = (x, y, 0.0), (x + sx, y + sy, rng.uniform(1.5, 3.5))
            else:                                                      # esfera flutuante
                r = rng.uniform(0.8, 1.8)
                c = (x, y, rng.uniform(1.5, H - 1.5))
                if _livre_zona((c[0] - r, c[1] - r, 0), (c[0] + r, c[1] + r, 0), zonas):
                    obs.append((f"esfera_{len(obs)}", Sphere(c, r)))
                continue
            hi = (min(hi[0], W), min(hi[1], D), min(hi[2], H))
            if _livre_zona(lo, hi, zonas):
                obs.append((f"{'pilar' if hi[2]-lo[2] > 3 else 'laje'}_{len(obs)}", Box(lo, hi)))
    elif tipo == "paredes":
        n = rng.randint(2, 4)
        eixo = rng.choice("xy")
        L, T = (W, D) if eixo == "x" else (D, W)                       # L: comprimento da parede, T: direcao de travessia
        for k in range(n):
            pos = T * (k + 1) / (n + 1) + rng.uniform(-1.0, 1.0)
            gap_c = rng.uniform(3.0, L - 3.0)
            gap_w = rng.uniform(2.6, 4.2)
            janela = rng.random() < 0.4                                # vao em altura (passa por cima ou por baixo)
            espessura = rng.uniform(0.6, 1.0)
            if janela:
                z0 = rng.uniform(1.0, 2.5)
                caixas = [(0.0, L, 0.0, z0), (0.0, L, min(H, z0 + 3.0), H)]
            else:
                caixas = [(0.0, gap_c - gap_w / 2, 0.0, H), (gap_c + gap_w / 2, L, 0.0, H)]
            for u0, u1, z0, z1 in caixas:
                if u1 - u0 < 0.1 or z1 - z0 < 0.1:
                    continue
                if eixo == "x":
                    lo, hi = (u0, pos, z0), (u1, pos + espessura, z1)
                else:
                    lo, hi = (pos, u0, z0), (pos + espessura, u1, z1)
                obs.append((f"parede_{k}_{len(obs)}", Box(lo, hi)))
    else:
        raise ValueError(f"tipo desconhecido: {tipo}")
    return obs


def _resolve(obstaculos, limites, partida, chegada, offs_inicio, offs_fim):
    """True se o A* acha rota de cada partida a cada chegada (mapa verdadeiro)."""
    pl = Planner3D(FUNDO, limites, resolution=cfg.RESOLUTION, drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
    for _, o in obstaculos:
        pl.add_obstacle(o)
    for a, b in zip(offs_inicio, offs_fim):
        s = tuple(p + q for p, q in zip(partida, a))
        g = tuple(p + q for p, q in zip(chegada, b))
        if not (pl.is_free(s) and pl.is_free(g)):
            return False
        if pl.plan(s, g) is None:
            return False
    return True


def gerar_mapa(seed, tipo="esparso", limites=(20.0, 20.0, 8.0), drones=6):
    """Mapa aleatorio resolvivel. Devolve (obstaculos, limites, partida, chegada)."""
    from swarm import GOAL_OFFS, START_OFFS
    W, D, H = limites
    if min(W, D) < 12 or H < 5:
        raise ValueError("limites pequenos demais (minimo 12 x 12 x 5)")
    partida = (1.5, 1.5, 1.5)
    chegada = (W - 2.5, D - 2.5, min(3.0, H - 1.0))
    zonas = _zonas(limites, partida, chegada)
    for tentativa in range(40):
        rng = random.Random(seed * 1000 + tentativa)
        obs = _gerar(rng, tipo, limites, zonas)
        if _resolve(obs, limites, partida, chegada, START_OFFS[:drones], GOAL_OFFS[:drones]):
            return obs, tuple(limites), partida, chegada
    raise RuntimeError(f"nao achei mapa resolvivel (tipo={tipo}, seed={seed})")


def aplicar_mapa(obstaculos, limites, partida, chegada):
    """Grava o mapa em scene_config. Chame ANTES de criar a missao."""
    cfg.OBSTACLES = list(obstaculos)
    cfg.BOUNDS_MIN = FUNDO
    cfg.BOUNDS_MAX = tuple(limites)
    cfg.START = tuple(partida)
    cfg.GOAL = tuple(chegada)


def mapa_aleatorio(seed, tipo="esparso", limites=(20.0, 20.0, 8.0), drones=6):
    m = gerar_mapa(seed, tipo, limites, drones)
    aplicar_mapa(*m)
    return m


def pontos_aleatorios(seed, n, rodadas=1, origem=None, min_dist=8.0, sep=2.0):
    """Pontos de chegada aleatorios que o mapa VERDADEIRO permite alcancar (A*), com `rodadas` etapas por drone.

    Devolve lista de rodadas; cada rodada e uma lista de n pontos (um por drone), livres, com pelo menos
    `sep` m entre si e `min_dist` m do ponto anterior do mesmo drone. Chame depois de aplicar_mapa.
    """
    from swarm import START_OFFS
    rng = random.Random(seed * 7919 + 13)
    W, D, H = cfg.BOUNDS_MAX
    pl = Planner3D(FUNDO, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION, drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
    for _, o in cfg.OBSTACLES:
        pl.add_obstacle(o)
    atual = [tuple(p + q for p, q in zip(origem or cfg.START, START_OFFS[i])) for i in range(n)]
    rodadas_pts = []
    for _ in range(rodadas):
        escolhidos = []
        for i in range(n):
            for _t in range(300):
                p = (rng.uniform(1.0, W - 1.0), rng.uniform(1.0, D - 1.0), rng.uniform(1.0, H - 1.5))
                if math.dist(p, atual[i]) < min_dist or not pl.is_free(p):
                    continue
                if any(math.dist(p, q) < sep for q in escolhidos):
                    continue
                if pl.plan(atual[i], p) is None:
                    continue
                escolhidos.append(p)
                break
            else:
                raise RuntimeError(f"sem ponto alcancavel para o drone {i} (seed={seed})")
        rodadas_pts.append(escolhidos)
        atual = list(escolhidos)
    return rodadas_pts


def ponto_alvo(seed, n, origem=None, min_dist=4.0, max_tent=500):
    """Um unico ponto de chegada aleatorio (varia em X, Y e Z) que o mapa VERDADEIRO permite todos os
    `n` drones alcancarem (A* a partir de cada ponto de partida). Pensado pra "corrida": todo mundo mira
    o MESMO ponto. Chame depois de aplicar_mapa."""
    from swarm import START_OFFS
    rng = random.Random(seed * 104729 + 17)
    W, D, H = cfg.BOUNDS_MAX
    pl = Planner3D(FUNDO, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION, drone_radius=cfg.DRONE_RADIUS, safety=cfg.SAFETY)
    for _, o in cfg.OBSTACLES:
        pl.add_obstacle(o)
    starts = [tuple(p + q for p, q in zip(origem or cfg.START, START_OFFS[i])) for i in range(n)]
    for _ in range(max_tent):
        p = (rng.uniform(1.0, W - 1.0), rng.uniform(1.0, D - 1.0), rng.uniform(1.0, H - 1.5))
        if not pl.is_free(p) or any(math.dist(p, s) < min_dist for s in starts):
            continue
        if all(pl.plan(s, p) is not None for s in starts):
            return p
    raise RuntimeError(f"sem ponto alcancavel por todos (seed={seed})")
