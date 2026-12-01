"""
scene_builder.py - Monta a cena e o drone no Isaac Sim usando so USD puro (pxr).

Usa apenas `pxr` (Usd, UsdGeom, UsdLux, UsdPhysics, Gf, Vt), que e estavel entre versoes
do Isaac Sim. Evita de proposito World/Core API, que mudou na 6.x. Tambem roda fora do
Isaac Sim com `pip install usd-core` (e assim que o test_all.py testa este arquivo).

Convencoes: metros, Z para cima.
"""
from __future__ import annotations

from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics, Vt

import scene_config as cfg
from planner3d import Box, Sphere

ROTOR_SPIN_DEG_PER_S = 2400.0


def _color(prim_gprim, rgb):
    prim_gprim.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])


def _xf(prim):
    return UsdGeom.XformCommonAPI(prim)


def _add_cube(stage, path, center, dims, rgb, collision=False):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = _xf(cube)
    xf.SetTranslate(Gf.Vec3d(*center))
    xf.SetScale(Gf.Vec3f(*dims))
    _color(cube, rgb)
    if collision:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _add_sphere(stage, path, center, radius, rgb, collision=False):
    sph = UsdGeom.Sphere.Define(stage, path)
    sph.CreateRadiusAttr(radius)
    _xf(sph).SetTranslate(Gf.Vec3d(*center))
    _color(sph, rgb)
    if collision:
        UsdPhysics.CollisionAPI.Apply(sph.GetPrim())
    return sph


def _add_curve(stage, path, points, rgb, width):
    curve = UsdGeom.BasisCurves.Define(stage, path)
    curve.CreateTypeAttr("linear")
    curve.CreateCurveVertexCountsAttr(Vt.IntArray([len(points)]))
    curve.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in points]))
    curve.CreateWidthsAttr(Vt.FloatArray([width]))
    curve.SetWidthsInterpolation("constant")
    _color(curve, rgb)
    return curve


# ----------------------------------------------------------------------------
# Cena
# ----------------------------------------------------------------------------
def build_scene(stage, path_points=None):
    """Cria ceu, chao, obstaculos, marcadores de inicio/fim e (opcional) a rota planejada."""
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # fisica (so para os obstaculos terem colisao caso voce queira usar depois)
    UsdPhysics.Scene.Define(stage, "/World/physicsScene")

    # luzes
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(3000.0)
    _xf(sun).SetRotate(Gf.Vec3f(-50.0, 0.0, 35.0), UsdGeom.XformCommonAPI.RotationOrderXYZ)

    # chao
    lo, hi = cfg.BOUNDS_MIN, cfg.BOUNDS_MAX
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    _add_cube(stage, "/World/Ground", (cx, cy, lo[2] - 0.05),
              (hi[0] - lo[0] + 4, hi[1] - lo[1] + 4, 0.1), (0.55, 0.58, 0.55), collision=True)

    # obstaculos
    UsdGeom.Xform.Define(stage, "/World/Obstacles")
    for name, obs in cfg.OBSTACLES:
        path = f"/World/Obstacles/{name}"
        if isinstance(obs, Box):
            center = tuple((obs.lo[k] + obs.hi[k]) / 2 for k in range(3))
            dims = tuple(obs.hi[k] - obs.lo[k] for k in range(3))
            _add_cube(stage, path, center, dims, (0.80, 0.35, 0.25), collision=True)
        elif isinstance(obs, Sphere):
            _add_sphere(stage, path, obs.center, obs.radius, (0.90, 0.60, 0.20), collision=True)
        else:
            raise TypeError(f"Tipo de obstaculo nao suportado: {type(obs).__name__}")

    # inicio (verde) e objetivo (vermelho): so visuais, sem colisao
    _add_sphere(stage, "/World/Markers/Start", cfg.START, 0.25, (0.1, 0.8, 0.2))
    _add_sphere(stage, "/World/Markers/Goal", cfg.GOAL, 0.25, (0.9, 0.1, 0.1))

    if path_points:
        _add_curve(stage, "/World/PlannedPath", path_points, (1.0, 0.9, 0.1), 0.06)
    return stage


# ----------------------------------------------------------------------------
# Drone (visual)
# ----------------------------------------------------------------------------
class DroneVisual:
    """Quadricoptero feito de formas simples. Atualize com update(pos, rpy_deg, dt)."""

    ARM = 0.25  # distancia do centro ate cada rotor (m)

    def __init__(self, stage, root="/World/Drone"):
        self.stage = stage
        self.root = UsdGeom.Xform.Define(stage, root)
        self._root_xf = _xf(self.root)
        self._rotors = []
        self._angle = 0.0

        _add_cube(stage, f"{root}/Body", (0, 0, 0), (0.26, 0.16, 0.07), (0.15, 0.15, 0.18))
        # bracos em X
        for i, yaw in enumerate((45.0, -45.0)):
            arm = _add_cube(stage, f"{root}/Arm{i}", (0, 0, 0.0), (0.75, 0.035, 0.03), (0.2, 0.2, 0.22))
            _xf(arm).SetRotate(Gf.Vec3f(0, 0, yaw), UsdGeom.XformCommonAPI.RotationOrderXYZ)
        # frente (nariz) em vermelho, para dar pra ver pra onde ele aponta
        _add_cube(stage, f"{root}/Nose", (0.15, 0, 0.0), (0.06, 0.12, 0.05), (0.9, 0.15, 0.15))
        # bateria (em cima), camera (na frente, na altura de CAMERA_OFFSET) e patins de pouso
        _add_cube(stage, f"{root}/Battery", (-0.02, 0, 0.055), (0.16, 0.09, 0.04), (0.1, 0.25, 0.55))
        cam = _add_sphere(stage, f"{root}/Camera", (0.15, 0, -0.03), 0.028, (0.02, 0.02, 0.02))
        cam.GetPrim().SetCustomDataByKey("note", "camera simulada: CAMERA_OFFSET em scene_config")
        for i, sy in enumerate((1, -1)):
            _add_cube(stage, f"{root}/Skid{i}", (0, sy * 0.10, -0.09), (0.34, 0.015, 0.015), (0.2, 0.2, 0.22))
            for j, sx in enumerate((1, -1)):
                _add_cube(stage, f"{root}/Leg{i}{j}", (sx * 0.11, sy * 0.10, -0.045),
                          (0.012, 0.012, 0.09), (0.2, 0.2, 0.22))
        # luzes de posicao: frente verde/vermelha, tras branca
        _add_sphere(stage, f"{root}/LedL", (-0.12, 0.09, 0.0), 0.014, (0.1, 0.9, 0.1))
        _add_sphere(stage, f"{root}/LedR", (-0.12, -0.09, 0.0), 0.014, (0.95, 0.1, 0.1))

        a = self.ARM
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):
            rpath = f"{root}/Rotor{i}"
            rotor = UsdGeom.Xform.Define(stage, rpath)
            _xf(rotor).SetTranslate(Gf.Vec3d(sx * a, sy * a, 0.05))
            disk = UsdGeom.Cylinder.Define(stage, f"{rpath}/Disk")
            disk.CreateRadiusAttr(0.11)
            disk.CreateHeightAttr(0.008)
            disk.CreateAxisAttr("Z")
            _color(disk, (0.55, 0.65, 0.8))
            _add_cube(stage, f"{rpath}/Blade", (0, 0, 0.008), (0.24, 0.02, 0.004), (0.05, 0.05, 0.05))
            # rotores vizinhos giram em sentidos opostos
            self._rotors.append((rotor, 1.0 if i % 2 == 0 else -1.0))

    def update(self, pos, rpy_deg, dt, time=Usd.TimeCode.Default()):
        """`time` so e usado para gravar animacao (export_anim.py); no Isaac fica no padrao."""
        self._root_xf.SetTranslate(Gf.Vec3d(*pos), time)
        self._root_xf.SetRotate(Gf.Vec3f(*rpy_deg), UsdGeom.XformCommonAPI.RotationOrderXYZ, time)
        self._angle = (self._angle + ROTOR_SPIN_DEG_PER_S * dt) % 360.0
        for rotor, sign in self._rotors:
            _xf(rotor).SetRotate(Gf.Vec3f(0, 0, sign * self._angle),
                                 UsdGeom.XformCommonAPI.RotationOrderXYZ, time)


class Trail:
    """Linha ciano que mostra por onde o drone realmente voou."""

    def __init__(self, stage, path="/World/FlightTrail"):
        self.stage = stage
        self.path = path
        self.points = []
        self.curve = None

    def add(self, pos, min_dist=0.1):
        p = tuple(float(c) for c in pos)
        if self.points:
            q = self.points[-1]
            if (p[0]-q[0])**2 + (p[1]-q[1])**2 + (p[2]-q[2])**2 < min_dist**2:
                return
        self.points.append(p)

    def flush(self):
        if len(self.points) < 2:
            return
        if self.curve is None:
            self.curve = _add_curve(self.stage, self.path, self.points, (0.1, 0.9, 1.0), 0.04)
            return
        self.curve.GetCurveVertexCountsAttr().Set(Vt.IntArray([len(self.points)]))
        self.curve.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*p) for p in self.points]))


class BallsVisual:
    """Pool de esferas para as bolas lancadas + marcador laranja da ancora do desvio."""

    def __init__(self, stage, radius=0.15, size=8, root="/World/Balls"):
        UsdGeom.Xform.Define(stage, root)
        self.balls = []
        for i in range(size):
            sph = _add_sphere(stage, f"{root}/Ball{i}", (0, 0, -50), radius, (0.95, 0.1, 0.1))
            UsdGeom.Imageable(sph.GetPrim()).MakeInvisible()
            self.balls.append((sph, _xf(sph)))
        self.anchor = _add_sphere(stage, f"{root}/Anchor", (0, 0, -50), 0.18, (1.0, 0.5, 0.0))
        UsdGeom.Imageable(self.anchor.GetPrim()).MakeInvisible()
        self._anchor_xf = _xf(self.anchor)
        self._shown_anchor = False
        self._visible = [False] * size

    @staticmethod
    def _vis(prim, flag, time):
        img = UsdGeom.Imageable(prim)
        if time == Usd.TimeCode.Default():
            img.MakeVisible() if flag else img.MakeInvisible()
        else:   # animacao: grava o token de visibilidade neste instante
            img.GetVisibilityAttr().Set(UsdGeom.Tokens.inherited if flag else UsdGeom.Tokens.invisible, time)

    def _show(self, i, flag, time):
        if self._visible[i] != flag:
            self._vis(self.balls[i][0].GetPrim(), flag, time)
            self._visible[i] = flag

    def update(self, balls, t, anchor=None, time=Usd.TimeCode.Default()):
        for i, (_, xf) in enumerate(self.balls):
            if i < len(balls):
                xf.SetTranslate(Gf.Vec3d(*balls[i].pos(t)), time)
                self._show(i, True, time)
            else:
                self._show(i, False, time)
        if anchor is not None:
            self._anchor_xf.SetTranslate(Gf.Vec3d(*anchor), time)
        if (anchor is not None) != self._shown_anchor:
            self._vis(self.anchor.GetPrim(), anchor is not None, time)
            self._shown_anchor = anchor is not None
