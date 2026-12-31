import math, os
os.environ.setdefault("DRONE_MAP", "padrao")
import scene_config as cfg
import mapas

def test_pontos():
    mapas.mapa_aleatorio(3, "esparso", drones=3)
    a = mapas.pontos_aleatorios(5, 3, 2)
    b = mapas.pontos_aleatorios(5, 3, 2)
    assert a == b and len(a) == 2 and all(len(r) == 3 for r in a)
    W, D, H = cfg.BOUNDS_MAX
    for r in a:
        for i, p in enumerate(r):
            assert 0 < p[0] < W and 0 < p[1] < D and 0 < p[2] < H
            for j in range(i):
                assert math.dist(p, r[j]) >= 2.0
    assert a != mapas.pontos_aleatorios(6, 3, 2)

if __name__ == "__main__":
    test_pontos(); print("test_pontos OK")
