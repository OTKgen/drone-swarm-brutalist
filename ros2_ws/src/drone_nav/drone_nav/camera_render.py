"""Renderizador simples de camera pinhole para o cenario estatico do drone.

Nao depende de OpenCV, numpy, ROS ou Isaac Sim. Os raios sao lancados contra os
obstaculos conhecidos em scene_config.py e o chao, produzindo RGB8.

Convencoes:
  * corpo (base_link): X frente, Y esquerda, Z cima;
  * camera optica: X direita, Y baixo, Z frente (= +X do corpo);
  * quaternions em ordem (x, y, z, w).
"""
from __future__ import annotations

import math

from . import scene_config as cfg
from .planner3d import Box

# Rotacao corpo -> optica: matriz [0 0 1; -1 0 0; 0 -1 0] como quaternion XYZW.
# (X optico = -Y do corpo, Y optico = -Z do corpo, Z optico = +X do corpo.)
OPTICAL_FROM_BODY_QUAT = (0.5, -0.5, 0.5, -0.5)

SKY_COLOR = (105, 165, 220)
BOX_COLOR = (205, 83, 58)
SPHERE_COLOR = (235, 165, 55)


def check_params(width, height, horizontal_fov_deg):
    """Valida resolucao e campo de visao; levanta ValueError se invalidos."""
    if width <= 0 or height <= 0:
        raise ValueError("resolucao da camera deve ser positiva")
    if not 1.0 <= horizontal_fov_deg < 179.0:
        raise ValueError("campo de visao horizontal deve estar entre 1 e 179 graus")


def intrinsics(width, height, horizontal_fov_deg):
    """(fx, fy, cx, cy) da camera pinhole, sem renderizar nada."""
    check_params(width, height, horizontal_fov_deg)
    fx = width / (2.0 * math.tan(math.radians(horizontal_fov_deg) / 2.0))
    return fx, fx, (width - 1) / 2.0, (height - 1) / 2.0


def _rotate(q, v):
    x, y, z, w = q
    # Rotacao quaternion-vetor sem criar os quaternions intermediarios.
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty,
            v[1] + w * ty + z * tx - x * tz,
            v[2] + w * tz + x * ty - y * tx)


def _ray_box(origin, direction, box):
    near, far = 0.0, float("inf")
    for axis in range(3):
        o, d = origin[axis], direction[axis]
        lo, hi = box.lo[axis], box.hi[axis]
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
            continue
        a, b = (lo - o) / d, (hi - o) / d
        if a > b:
            a, b = b, a
        near, far = max(near, a), min(far, b)
        if near > far:
            return None
    return near if far >= 0.0 else None


def _ray_sphere(origin, direction, sphere):
    oc = tuple(origin[k] - sphere.center[k] for k in range(3))
    b = sum(oc[k] * direction[k] for k in range(3))
    c = sum(v * v for v in oc) - sphere.radius * sphere.radius
    disc = b * b - c
    if disc < 0.0:
        return None
    t = -b - math.sqrt(disc)
    if t < 0.0:
        t = -b + math.sqrt(disc)
    return t if t >= 0.0 else None


def render_rgb(width, height, horizontal_fov_deg, position, orientation_xyzw,
               max_range=40.0):
    """Retorna (bytes RGB, fx, fy, cx, cy); camera olha para +X do corpo."""
    fx, fy, cx, cy = intrinsics(width, height, horizontal_fov_deg)
    q = orientation_xyzw
    offset = _rotate(q, cfg.CAMERA_OFFSET)  # camera no topo do corpo
    origin = tuple(position[k] + offset[k] for k in range(3))
    obstacles = cfg.OBSTACLES
    image = bytearray(width * height * 3)

    for py in range(height):
        y_cam = (py - cy) / fy
        for px in range(width):
            x_cam = (px - cx) / fx
            # Convencao optica: +X direita, +Y para baixo, +Z a frente.
            ray_opt = (x_cam, y_cam, 1.0)
            ray_base = (ray_opt[2], -ray_opt[0], -ray_opt[1])
            ray = _rotate(q, ray_base)
            norm = math.sqrt(sum(c * c for c in ray))
            ray = tuple(c / norm for c in ray)

            nearest, color, hit_something = max_range, SKY_COLOR, False
            # Chao plano com leve grade para dar referencia de escala e atitude.
            if ray[2] < -1e-9:
                t_ground = -origin[2] / ray[2]
                if 0.0 <= t_ground < nearest:
                    hit = tuple(origin[k] + t_ground * ray[k] for k in range(3))
                    if (cfg.BOUNDS_MIN[0] <= hit[0] <= cfg.BOUNDS_MAX[0]
                            and cfg.BOUNDS_MIN[1] <= hit[1] <= cfg.BOUNDS_MAX[1]):
                        nearest, hit_something = t_ground, True
                        grid = abs(hit[0] - round(hit[0])) < 0.035 or abs(hit[1] - round(hit[1])) < 0.035
                        color = (110, 115, 105) if grid else (74, 82, 73)

            for _name, obstacle in obstacles:
                is_box = isinstance(obstacle, Box)
                t = _ray_box(origin, ray, obstacle) if is_box else _ray_sphere(origin, ray, obstacle)
                if t is not None and 0.0 <= t < nearest:
                    nearest, hit_something = t, True
                    color = BOX_COLOR if is_box else SPHERE_COLOR

            # Escurece superficies distantes; o ceu (nada atingido) fica com a cor cheia.
            shade = max(0.45, 1.0 - nearest / (max_range * 1.8)) if hit_something else 1.0
            i = (py * width + px) * 3
            image[i:i + 3] = bytes(int(c * shade) for c in color)

    return bytes(image), fx, fy, cx, cy
