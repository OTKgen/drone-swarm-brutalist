"""
test_orca.py - Testa a separacao reciproca (orca.py) sozinha, sem mapa e sem bolas.

Cenarios classicos: frente a frente, cruzamento, 6 drones trocando de lugar num circulo, 3D, e um
drone que atravessa um que esta parado. Os drones usam a dinamica real (PointMassDrone).

    python test_orca.py
"""
import math
import random
import sys

from drone_dynamics import DroneParams, PointMassDrone
from orca import Neighbor, orca_plane, orca_velocity

R_DRONE = 0.35
R_SUM = 2 * R_DRONE + 0.25
FAILS = []


def check(name, ok, extra=""):
    print(("  OK    " if ok else "  FALHA ") + name + (f" ({extra})" if extra else ""))
    if not ok:
        FAILS.append(name)


def simulate(starts, goals, passive=(), tmax=40.0, dt=0.02, tau=2.0, kp=1.5):
    prm = DroneParams()
    ds = [PointMassDrone(list(s), prm) for s in starts]
    n = len(ds)
    min_d = float("inf")
    t = 0.0
    arrived_t = [None] * n
    while t < tmax:
        t += dt
        cmds = []
        for i, d in enumerate(ds):
            if i in passive:
                cmds.append((0.0, 0.0, 0.0))
                continue
            v_pref = [kp * (goals[i][k] - d.pos[k]) for k in range(3)]
            nm = math.sqrt(sum(c * c for c in v_pref))
            if nm > prm.max_speed:
                v_pref = [c * prm.max_speed / nm for c in v_pref]
            nbs = []
            for j, o in enumerate(ds):
                if j == i:
                    continue
                rel = tuple(o.pos[k] - d.pos[k] for k in range(3))
                if math.sqrt(sum(c * c for c in rel)) < 8.0:
                    nbs.append(Neighbor(rel, tuple(o.vel), R_SUM, 1.0 if j in passive else 0.5))
            cmds.append(orca_velocity(tuple(d.vel), v_pref, prm.max_speed, nbs, tau=tau))
        for d, c in zip(ds, cmds):
            d.step_velocity(c, dt)
        for i in range(n):
            for j in range(i + 1, n):
                min_d = min(min_d, math.dist(ds[i].pos, ds[j].pos))
            if arrived_t[i] is None and i not in passive and math.dist(ds[i].pos, goals[i]) < 0.3:
                arrived_t[i] = t
        if all(a is not None for i, a in enumerate(arrived_t) if i not in passive):
            break
    return min_d, arrived_t, t


def main():
    print("\n[plano ORCA: casos simples]")
    u, n = orca_plane((4.0, 0.0, 0.0), (2.0, 0.0, 0.0), 1.0, 2.0)          # vindo de frente, colisao em 2 s
    check("frente a frente: o plano empurra a velocidade relativa para longe da colisao",
          abs(math.sqrt(sum(c * c for c in n)) - 1.0) < 1e-9 and math.sqrt(sum(c * c for c in u)) > 0)
    v = orca_velocity((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 3.0, [])
    check("sem vizinho: devolve a velocidade desejada", v == (1.0, 0.0, 0.0))
    v = orca_velocity((0.0, 0.0, 0.0), (9.0, 0.0, 0.0), 3.0, [])
    check("limita a velocidade maxima", abs(math.sqrt(sum(c * c for c in v)) - 3.0) < 1e-9)
    v = orca_velocity((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 3.0, [Neighbor((20.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0)])
    check("vizinho longe nao atrapalha", math.dist(v, (1.0, 0.0, 0.0)) < 1e-6, str(v))

    print("\n[simulacao com a dinamica real]")
    md, arr, t = simulate([(-6, 0, 3), (6, 0, 3)], [(6, 0, 3), (-6, 0, 3)])
    check("frente a frente: ninguem se encosta", md > 0.7, f"menor {md:.2f}")
    check("frente a frente: os dois chegam", all(a is not None for a in arr), f"t={t:.1f}")
    md, arr, t = simulate([(-6, 0, 3), (0, -6, 3)], [(6, 0, 3), (0, 6, 3)])
    check("cruzamento: ninguem se encosta", md > 0.7, f"menor {md:.2f}")
    check("cruzamento: os dois chegam", all(a is not None for a in arr))
    for n in (4, 6):
        starts = [(10 + 5 * math.cos(2 * math.pi * k / n), 10 + 5 * math.sin(2 * math.pi * k / n), 4.0) for k in range(n)]
        goals = [(10 - 5 * math.cos(2 * math.pi * k / n), 10 - 5 * math.sin(2 * math.pi * k / n), 4.0) for k in range(n)]
        md, arr, t = simulate(starts, goals, tmax=60.0)
        check(f"troca em circulo com {n} drones: ninguem se encosta", md > 0.7, f"menor {md:.2f}")
        check(f"troca em circulo com {n} drones: todos chegam", all(a is not None for a in arr), f"t={t:.1f}")
    rng = random.Random(3)
    worst, ok_all = 9.0, True
    for trial in range(8):
        n = 6
        pts = []
        while len(pts) < 2 * n:
            q = (rng.uniform(2, 18), rng.uniform(2, 18), rng.uniform(1.5, 6))
            if all(math.dist(q, p) > 1.8 for p in pts):
                pts.append(q)
        md, arr, t = simulate(pts[:n], pts[n:], tmax=60.0)
        worst = min(worst, md)
        ok_all = ok_all and all(a is not None for a in arr)
    check("6 drones, 8 sorteios 3D: ninguem se encosta", worst > 0.7, f"menor {worst:.2f}")
    check("6 drones, 8 sorteios 3D: todos chegam", ok_all)
    md, arr, t = simulate([(-6, 0, 3), (0, 0, 3)], [(6, 0, 3), (0, 0, 3)], passive=(1,))
    check("atravessa um drone parado sem encostar", md > 0.7, f"menor {md:.2f}")
    check("atravessa um drone parado e chega", arr[0] is not None)


if __name__ == "__main__":
    main()
    print("\nTUDO OK" if not FAILS else f"\n{len(FAILS)} FALHA(S)")
    sys.exit(1 if FAILS else 0)
