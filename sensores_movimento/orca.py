"""
orca.py - Separacao reciproca em 3D (ORCA, van den Berg et al.) para o enxame. Python puro.

Cada drone enxerga posicao e velocidade dos vizinhos (o enxame compartilha o estado) e escolhe a
velocidade mais perto da desejada que NAO leva a colisao nos proximos `tau` segundos. Os dois lados de
um par dividem o esforco (alpha = 0,5 cada), entao nao ha prioridade por indice nem vai-e-vem.
Vizinho parado (nao reage) fica com alpha = 1: quem se move contorna sozinho.

Uso:
    nb = [Neighbor(p, v, raio_somado, alpha), ...]
    v_novo = orca_velocity(v_atual, v_desejada, v_max, nb, tau=2.0)

Referencia: RVO2-3D (planos de velocidade). A escolha final usa projecoes sucessivas nos semiespacos
(aproxima o ponto mais proximo; se nao houver solucao, devolve a de menor violacao).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


WALL_WEIGHT = 5.0     # violar uma parede e pior que violar um vizinho


@dataclass
class Neighbor:
    p: tuple            # posicao RELATIVA: vizinho - eu
    v: tuple            # velocidade do vizinho
    radius: float       # raio somado (os dois corpos + folga)
    alpha: float = 0.5  # parte do esforco que EU assumo (0,5 reciproco, 1,0 se o vizinho nao reage)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add_scaled(a, b, s):
    return (a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s)


def _norm(a):
    return math.sqrt(_dot(a, a))


def orca_plane(p, v_rel, radius, tau, dt_overlap=0.4):
    """Menor mudanca `u` na velocidade relativa que evita a colisao. Devolve (u, n), n unitario."""
    dist2 = _dot(p, p)
    r2 = radius * radius
    if dist2 > r2:
        w = _sub(v_rel, tuple(c / tau for c in p))
        wl2 = _dot(w, w)
        d1 = _dot(w, p)
        if d1 < 0.0 and d1 * d1 > r2 * wl2:          # projeta na calota (corte do cone)
            wl = math.sqrt(wl2)
            n = tuple(c / wl for c in w)
            u = tuple(c * (radius / tau - wl) for c in n)
        else:                                          # projeta na superficie do cone
            a = dist2
            b = _dot(p, v_rel)
            cr = _cross(p, v_rel)
            c = _dot(v_rel, v_rel) - _dot(cr, cr) / (dist2 - r2)
            t = (b + math.sqrt(max(b * b - a * c, 0.0))) / a
            w = _sub(v_rel, tuple(t * q for q in p))
            wl = _norm(w)
            if wl < 1e-6:                              # v_rel no eixo: qualquer lado serve, escolhe um
                d = math.sqrt(dist2)
                sin_t = radius / d
                cos_t = math.sqrt(max(1.0 - sin_t * sin_t, 0.0))
                sd = _side(p)
                n = tuple(cos_t * sd[k] - sin_t * p[k] / d for k in range(3))
                wl = 0.0
            else:
                n = tuple(q / wl for q in w)
            u = tuple(q * (radius * t - wl) for q in n)
    else:                                              # ja encostados: afasta rapido
        w = _sub(v_rel, tuple(c / dt_overlap for c in p))
        wl = _norm(w)
        if wl < 1e-6:
            d = math.sqrt(dist2)
            n = tuple(-q / d for q in p) if d > 1e-9 else (1.0, 0.0, 0.0)
            wl = 0.0
        else:
            n = tuple(q / wl for q in w)
        u = tuple(q * (radius / dt_overlap - wl) for q in n)
    return u, n


def _side(p):
    """Direcao lateral unitaria a p, IMPAR em p (side(-p) = -side(p)): num frente a frente exato os dois
    desviam para lados opostos em vez de travar (o ORCA puro trava quando tudo e simetrico)."""
    s = _cross(p, (0.0, 0.0, 1.0))
    n = _norm(s)
    if n < 1e-6 * max(_norm(p), 1e-9):
        s = _cross(p, (1.0, 0.0, 0.0))
        n = _norm(s)
    return tuple(c / n for c in s)


def _clip(v, vmax):
    n = _norm(v)
    return v if n <= vmax or n < 1e-12 else tuple(c * vmax / n for c in v)


def _unstick(v_pref, neighbors, near=3.8, cos_min=0.9, close_min=0.3, gain=0.3):
    """Desempate: se o vizinho mais proximo esta NA FRENTE da velocidade desejada e eu me aproximo dele,
    inclina a velocidade desejada para o lado (lado impar em p, entao um par se separa em lados opostos).
    O ORCA puro para os dois quando tudo e simetrico (frente a frente exato, vizinho parado no caminho)."""
    vp_n = _norm(v_pref)
    if vp_n < 1e-6:
        return v_pref
    best = None
    for nb in neighbors:
        d = _norm(nb.p)
        if d < 1e-9 or d > near:
            continue
        cos = _dot(v_pref, nb.p) / (vp_n * d)
        closing = _dot(_sub(v_pref, nb.v), nb.p) / d
        if cos > cos_min and closing > close_min and (best is None or d < best[0]):
            best = (d, nb.p)
    if best is None:
        return v_pref
    sd = _side(best[1])
    return _add_scaled(tuple(v_pref), sd, gain * vp_n)


def orca_velocity(v_own, v_pref, vmax, neighbors, tau=2.0, iters=40, dt_overlap=0.4, walls=(), diag=None):
    """Velocidade mais perto de v_pref que respeita todos os planos ORCA (e |v| <= vmax).

    walls: lista de (n, c) com n unitario: restricao DURA v . n >= c (obstaculo fixo: n aponta para
    fora dele; c < 0 deixa chegar perto, c > 0 manda afastar). As paredes entram por ultimo e pesam mais
    na hora de escolher a menos pior quando nao ha solucao (porta estreita demais para dois).
    diag (dict, opcional): recebe "viol_nb" = quanto a resposta ainda invade os planos dos PRIMEIROS diag["n"]
    vizinhos (todos, se n nao for dado). > 0 quando nao ha velocidade livre: quem chama pode preferir frear a espremer."""
    planes = []
    for nb in neighbors:
        v_rel = _sub(v_own, nb.v)
        u, n = orca_plane(nb.p, v_rel, nb.radius, tau, dt_overlap)
        point = _add_scaled(v_own, u, nb.alpha)
        planes.append((point, n, 1.0))
    for n, c in walls:
        planes.append((tuple(c * q for q in n), n, WALL_WEIGHT))
    v_pref = _unstick(v_pref, neighbors)
    v = _clip(tuple(v_pref), vmax)
    if not planes:
        return v
    n_nb = diag.get("n", len(neighbors)) if diag is not None else len(neighbors)   # so os primeiros n vizinhos contam em viol_nb
    best, best_viol = v, float("inf")
    for _ in range(iters):
        for point, n, _w in planes:
            s = _dot(_sub(v, point), n)
            if s < 0.0:
                v = _add_scaled(v, n, -s)
        v = _clip(v, vmax)
        viol = max((w * max(0.0, -_dot(_sub(v, pt), n)) for pt, n, w in planes), default=0.0)
        if viol < best_viol:
            best, best_viol = v, viol
        if viol < 1e-4:
            if diag is not None:
                diag["viol_nb"] = 0.0
            return v
    if diag is not None:
        diag["viol_nb"] = max((max(0.0, -_dot(_sub(best, pt), n)) for pt, n, _w in planes[:n_nb]), default=0.0)
    return best
