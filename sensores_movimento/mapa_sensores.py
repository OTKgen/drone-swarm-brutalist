"""Mapa de obstaculos descoberto pelos sensores (o drone NAO conhece o mapa verdadeiro).

Cada drone lanca raios dentro do campo de visao de camera/LiDAR/ToF contra os obstaculos VERDADEIROS (so o
simulador conhece). Cada retorno ruidoso marca um voxel ocupado no mapa compartilhado do enxame (comunicacao ideal).
O planejador usa so esse mapa: espaco desconhecido conta como livre (otimista) e o drone replaneja ao descobrir.

Simplificacoes: pose propria exata; sem remocao de voxels (nao ha obstaculo movel); ruido da camera de profundidade
cresce com a distancia; superficies sao cascas finas (o planejador, com margem, nao atravessa a casca).
"""
import math

from planner3d import Box

STEP_DEG = 6.0


def _dirs_cone(hfov, vfov, step=STEP_DEG):
    out = []
    na, ne = max(1, int(round(hfov / step))), max(1, int(round(vfov / step)))
    for i in range(na + 1):
        az = math.radians(-hfov / 2 + hfov * i / na)
        for j in range(ne + 1):
            el = math.radians(-vfov / 2 + vfov * j / ne)
            out.append((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
    return out


def _rot_z(v, ang):
    c, s = math.cos(ang), math.sin(ang)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def raios_corpo(suite):
    """Raios no referencial do corpo: lista de (direcao, alcance, sigma_base, sigma_por_m, sigma_por_m2)."""
    out = []
    cam, tof, lid = suite.camera, suite.tof, suite.lidar
    if cam:
        base = _dirs_cone(cam.hfov_deg, cam.vfov_deg)
        for yaw in cam.yaws_deg:
            for d in base:
                out.append((_rot_z(d, math.radians(yaw)), cam.range_m, 0.0, 0.0, cam.depth_k))
    if lid:
        na = int(360 / STEP_DEG)
        ne = max(1, int(round(2 * lid.vfov_half_deg / 10.0)))
        for i in range(na):
            az = math.radians(i * STEP_DEG)
            for j in range(ne + 1):
                el = math.radians(-lid.vfov_half_deg + 2 * lid.vfov_half_deg * j / ne)
                out.append(((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)),
                            lid.range_m, lid.sigma, 0.005, 0.0))
    if tof:
        eixos = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
        for ax in eixos:
            # base ortonormal local ao eixo
            h = (0, 0, 1) if abs(ax[2]) < 0.9 else (1, 0, 0)
            u = (ax[1] * h[2] - ax[2] * h[1], ax[2] * h[0] - ax[0] * h[2], ax[0] * h[1] - ax[1] * h[0])
            un = math.sqrt(sum(c * c for c in u))
            u = tuple(c / un for c in u)
            w = (ax[1] * u[2] - ax[2] * u[1], ax[2] * u[0] - ax[0] * u[2], ax[0] * u[1] - ax[1] * u[0])
            for a in (-15, 0, 15):
                for b in (-15, 0, 15):
                    ta, tb = math.tan(math.radians(a)), math.tan(math.radians(b))
                    v = tuple(ax[k] + ta * u[k] + tb * w[k] for k in range(3))
                    n = math.sqrt(sum(c * c for c in v))
                    out.append((tuple(c / n for c in v), tof.range_m, tof.sigma, 0.01, 0.0))
    return out


def raio_caixa(o, d, rmax, lo, hi):
    tmin, tmax = 0.0, rmax
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if o[k] < lo[k] or o[k] > hi[k]:
                return None
            continue
        t1, t2 = (lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmin > tmax:
            return None
    return tmin


def raio_esfera(o, d, rmax, c, r):
    oc = tuple(o[k] - c[k] for k in range(3))
    b = sum(oc[k] * d[k] for k in range(3))
    cc = sum(x * x for x in oc) - r * r
    disc = b * b - cc
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    if t < 0 or t > rmax:
        return None
    return t


def distancia_raio(obstaculos, o, d, rmax):
    best = None
    for ob in obstaculos:
        if hasattr(ob, "lo"):
            t = raio_caixa(o, d, rmax, ob.lo, ob.hi)
        else:
            t = raio_esfera(o, d, rmax, ob.center, ob.radius)
        if t is not None and (best is None or t < best):
            best = t
    return best


class MapaDescoberto:
    """Voxels ocupados vistos pelos sensores + caixas fundidas para o planejador."""

    def __init__(self, suite, rng, res=0.25):
        self.res, self.rng = res, rng
        self.raios = raios_corpo(suite)
        self.occ = set()
        self.version = 0
        self.hits = 0

    def varrer(self, verdade, pos, yaw_rad, limites):
        """Um drone em `pos` olha. Devolve True se descobriu voxels novos."""
        near = [ob for ob in verdade if ob.distance(pos) <= 10.5]
        if not near:
            return False
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        novo = False
        for d, rmax, s0, s1, s2 in self.raios:
            dw = (c * d[0] - s * d[1], s * d[0] + c * d[1], d[2])
            t = distancia_raio(near, pos, dw, rmax)
            if t is None:
                continue
            t += self.rng.gauss(0.0, s0 + s1 * t + s2 * t * t)
            p = tuple(pos[k] + max(t, 0.05) * dw[k] for k in range(3))
            if not all(0.0 <= p[k] <= limites[k] for k in range(3)):
                continue
            cell = tuple(int(math.floor(p[k] / self.res)) for k in range(3))
            self.hits += 1
            if cell not in self.occ:
                self.occ.add(cell)
                novo = True
        if novo:
            self.version += 1
        return novo

    def caixas(self):
        """Funde voxels em caixas (corridas em x, depois y, depois z)."""
        res = self.res
        linhas = {}
        for (i, j, k) in self.occ:
            linhas.setdefault((j, k), []).append(i)
        runs = []                                   # (y, z, x0, x1)
        for (j, k), xs in linhas.items():
            xs.sort()
            a = b = xs[0]
            for x in xs[1:]:
                if x == b + 1:
                    b = x
                else:
                    runs.append((j, k, a, b))
                    a = b = x
            runs.append((j, k, a, b))
        por_xz = {}
        for j, k, a, b in runs:
            por_xz.setdefault((k, a, b), []).append(j)
        retang = []                                 # (z, x0, x1, y0, y1)
        for (k, a, b), ys in por_xz.items():
            ys.sort()
            j0 = j1 = ys[0]
            for y in ys[1:]:
                if y == j1 + 1:
                    j1 = y
                else:
                    retang.append((k, a, b, j0, j1))
                    j0 = j1 = y
            retang.append((k, a, b, j0, j1))
        por_xy = {}
        for k, a, b, j0, j1 in retang:
            por_xy.setdefault((a, b, j0, j1), []).append(k)
        out = []
        for (a, b, j0, j1), zs in por_xy.items():
            zs.sort()
            k0 = k1 = zs[0]
            for z in zs[1:]:
                if z == k1 + 1:
                    k1 = z
                else:
                    out.append(Box((a * res, j0 * res, k0 * res), ((b + 1) * res, (j1 + 1) * res, (k1 + 1) * res)))
                    k0 = k1 = z
            out.append(Box((a * res, j0 * res, k0 * res), ((b + 1) * res, (j1 + 1) * res, (k1 + 1) * res)))
        return out
