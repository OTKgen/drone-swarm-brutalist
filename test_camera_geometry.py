"""
test_camera_geometry.py - Testa a GEOMETRIA da camera simulada (sem ROS, sem Isaac Sim).

Confere para onde a camera olha e se a imagem nao esta espelhada ou de cabeca para baixo:
frente, yaw, esquerda/direita, cima, inclinacao, ceu, posicao da camera e coerencia entre o
TF optico e os raios do renderizador.

    python test_camera_geometry.py
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "ros2_ws", "src", "drone_nav"))

from drone_nav import camera_render as cr          # noqa: E402
from drone_nav import scene_config as cfg          # noqa: E402
from drone_nav.planner3d import Box, Sphere        # noqa: E402

W, H = 81, 61            # impares: existe um pixel central exato (40, 30)
CX, CY = 40, 30
IDENT = (0.0, 0.0, 0.0, 1.0)
failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


def qz(deg):   # yaw
    a = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(a), math.cos(a))


def qy(deg):   # pitch (+ = nariz para baixo)
    a = math.radians(deg) / 2
    return (0.0, math.sin(a), 0.0, math.cos(a))


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def pixel(img, x, y):
    i = (y * W + x) * 3
    return tuple(img[i:i + 3])


def pixels_where(img, pred):
    return [(x, y) for y in range(H) for x in range(W) if pred(pixel(img, x, y))]


def is_sphere(c):
    return c[0] > 150 and c[1] > 100 and c[2] < 80 and c[1] > c[2] + 60


def is_ground(c):
    return 30 < c[0] < 125 and 30 < c[2] < 125 and abs(c[0] - c[2]) < 15 and c[1] >= c[0]


def only(obstacles):
    """Troca a lista de obstaculos so durante o teste."""
    class _Ctx:
        def __enter__(self):
            self.saved = cfg.OBSTACLES
            cfg.OBSTACLES = obstacles

        def __exit__(self, *a):
            cfg.OBSTACLES = self.saved
    return _Ctx()


def mean(v):
    return sum(v) / len(v) if v else float("nan")


def test_directions():
    print("\n[direcao da camera]")
    z = cfg.CAMERA_OFFSET[2]

    img, *_ = cr.render_rgb(W, H, 90.0, (1.0, 1.0, 1.5), IDENT)
    t = 7.0 - 1.0   # parede_1 em x = 7, camera em x = 1
    shade = max(0.45, 1.0 - t / (40.0 * 1.8))
    expected = tuple(int(c * shade) for c in cr.BOX_COLOR)
    check("pixel central olha +X do corpo e acerta a parede a 6 m",
          pixel(img, CX, CY) == expected, f"({pixel(img, CX, CY)} vs {expected})")

    img, *_ = cr.render_rgb(W, H, 90.0, (10.0, 1.0, 1.5), qz(90))
    check("yaw +90 graus olha para +Y (acerta a esfera_3)", is_sphere(pixel(img, CX, CY)),
          f"({pixel(img, CX, CY)})")

    # os testes abaixo usam UMA esfera, no nivel do centro optico da camera
    base = (1.0, 1.0, 1.5 - z)
    with only([("e", Sphere((6.0, 3.0, 1.5), 0.6))]):     # +Y = esquerda do drone
        img, *_ = cr.render_rgb(W, H, 90.0, base, IDENT)
        xs = [p[0] for p in pixels_where(img, is_sphere)]
    check("objeto a ESQUERDA (+Y) aparece na metade esquerda", bool(xs) and mean(xs) < CX,
          f"(x medio {mean(xs):.1f}, centro {CX})")

    with only([("e", Sphere((6.0, -1.0, 1.5), 0.6))]):    # -Y = direita
        img, *_ = cr.render_rgb(W, H, 90.0, base, IDENT)
        xs = [p[0] for p in pixels_where(img, is_sphere)]
    check("objeto a DIREITA (-Y) aparece na metade direita", bool(xs) and mean(xs) > CX,
          f"(x medio {mean(xs):.1f})")

    with only([("e", Sphere((6.0, 1.0, 4.0), 0.6))]):     # acima
        img, *_ = cr.render_rgb(W, H, 90.0, base, IDENT)
        ys = [p[1] for p in pixels_where(img, is_sphere)]
    check("objeto ACIMA aparece nas linhas de cima", bool(ys) and mean(ys) < CY,
          f"(y medio {mean(ys):.1f}, centro {CY})")


def test_pitch_and_sky():
    print("\n[inclinacao e ceu]")
    flat, *_ = cr.render_rgb(W, H, 90.0, (1.0, 1.0, 5.0), IDENT)
    down, *_ = cr.render_rgb(W, H, 90.0, (1.0, 1.0, 5.0), qy(30))
    g_flat = len(pixels_where(flat, is_ground))
    g_down = len(pixels_where(down, is_ground))
    check("pitch +30 (nariz para baixo) mostra MAIS chao", g_down > g_flat,
          f"(pixels de chao: reto {g_flat}, inclinado {g_down})")

    up, *_ = cr.render_rgb(W, H, 90.0, (1.0, 1.0, 7.5), qy(-30))   # olhando para cima
    check("ceu sai com a cor cheia, sem escurecer", pixel(up, CX, 5) == cr.SKY_COLOR,
          f"({pixel(up, CX, 5)})")


def test_camera_position():
    print("\n[posicao da camera no corpo]")
    # laje fina que so contem a altura do centro optico (z + CAMERA_OFFSET[2]); o raio
    # central e horizontal, entao so acerta se a camera estiver mesmo em z = 1.5 + offset.
    z0 = 1.5
    zc = z0 + cfg.CAMERA_OFFSET[2]
    slab = Box((2.0, -5.0, zc - 0.02), (3.0, 5.0, zc + 0.02))
    with only([("laje", slab)]):
        img, *_ = cr.render_rgb(W, H, 90.0, (1.0, 1.0, z0), IDENT)
        hit_with_offset = pixel(img, CX, CY) != cr.SKY_COLOR
    check("centro optico fica CAMERA_OFFSET acima do centro do corpo", hit_with_offset)


def test_tf_matches_rays():
    print("\n[TF optico x raios]")
    q = cr.OPTICAL_FROM_BODY_QUAT
    check("quaternion de montagem e unitario", abs(sum(c * c for c in q) - 1.0) < 1e-12)
    worst = 0.0
    for body in (IDENT, qz(37), qy(-20), (0.1, 0.2, 0.3, math.sqrt(1 - 0.14))):
        n = math.sqrt(sum(c * c for c in body))
        body = tuple(c / n for c in body)
        cam = qmul(body, q)
        pairs = (
            (cr._rotate(cam, (0, 0, 1)), cr._rotate(body, (1, 0, 0))),    # Z optico = frente
            (cr._rotate(cam, (1, 0, 0)), cr._rotate(body, (0, -1, 0))),   # X optico = direita
            (cr._rotate(cam, (0, 1, 0)), cr._rotate(body, (0, 0, -1))),   # Y optico = baixo
        )
        worst = max(worst, max(abs(a - b) for u, v in pairs for a, b in zip(u, v)))
    check("eixos do TF optico == eixos usados pelos raios", worst < 1e-9, f"(erro max {worst:.1e})")


def test_params_and_intrinsics():
    print("\n[parametros e intrinsecos]")
    for args in ((0, 60, 90.0), (80, 0, 90.0), (80, 60, 0.5), (80, 60, 179.0)):
        try:
            cr.check_params(*args)
            ok = False
        except ValueError:
            ok = True
        check(f"check_params{args} recusa", ok)
    img, fx, fy, cx, cy = cr.render_rgb(80, 60, 90.0, (1.0, 1.0, 1.5), IDENT)
    check("intrinsics() == o que render_rgb devolve", (fx, fy, cx, cy) == cr.intrinsics(80, 60, 90.0))
    check("FOV 90 em 80 px: fx = 40 e centro optico no meio",
          abs(fx - 40.0) < 1e-9 and abs(cx - 39.5) < 1e-9 and abs(cy - 29.5) < 1e-9)
    check("imagem tem width*height*3 bytes", len(img) == 80 * 60 * 3)


def test_speed():
    print("\n[velocidade]")
    t0 = time.perf_counter()
    cr.render_rgb(80, 60, 90.0, (1.0, 1.0, 1.5), IDENT)
    dt = time.perf_counter() - t0
    check("80x60 renderiza em menos de 1 s", dt < 1.0, f"({dt:.3f} s)")


if __name__ == "__main__":
    test_directions()
    test_pitch_and_sky()
    test_camera_position()
    test_tf_matches_rays()
    test_params_and_intrinsics()
    test_speed()
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
