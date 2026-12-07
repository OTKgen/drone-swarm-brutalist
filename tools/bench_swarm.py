"""
bench_swarm.py - Mede o enxame (sem ROS, sem GPU). Compara versoes do controle/desvio.

    DRONE_MAP=padrao      python3 tools/bench_swarm.py --out bench_padrao.json
    DRONE_MAP=brutalista  python3 tools/bench_swarm.py --out bench_brutalista.json
    python3 tools/bench_swarm.py --quick        # menos rodadas

Cenarios:
  form    : set_formation (grade) de N drones ate 3 destinos, sem bolas
  formb   : o mesmo com bolas (4 drones)
  indep   : cada drone vai ao seu destino (SwarmMission padrao), sem bolas e com bolas
Metricas por cenario: chegaram, menor distancia entre drones (tocam se < 0,7 m), pares que se tocaram,
desvios por drone (tremor = valor alto), bolas que acertaram, tempo, erro de distancia na grade.
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import scene_config as cfg   # noqa: E402
import swarm as S            # noqa: E402

GOALS = [(4.0, 16.0, 5.0), (17.0, 3.0, 4.0), (14.0, 5.0, 3.0)]
DT = 1 / 60


def grid_pairs(n, cols):
    out = []
    for i in range(n):
        for j in range(i + 1, n):
            ri, ci = divmod(i, cols)
            rj, cj = divmod(j, cols)
            if abs(ri - rj) + abs(ci - cj) == 1:
                out.append((i, j))
    return out


def run_form(n, goal, throw, seed, tmax=120.0):
    m = S.SwarmMission(n=n, seed=seed, throw=throw, live=True, hold=True)
    m.set_formation(goal, cols=2)
    pairs = grid_pairs(n, 2)
    errs = []
    done = False
    while m.t < tmax:
        m.step(DT)
        if int(m.t / DT) % 15 == 0 and m.form_w >= 0.95 and m.pending is None and not m.agents[0].arrived:
            errs += [abs(math.dist(m.agents[i].drone.pos, m.agents[j].drone.pos) - S.FORM_SPACING) for i, j in pairs]
        if m.pending is None and m.agents[min(1, n - 1)].mode == "trail" and all(a.arrived for a in m.agents):
            done = True
            break
    return dict(ok=done, t=round(m.t, 1), min_pair=round(m.min_pair, 2), touch=m.collisions,
                dodges=[a.ctrl.dodges for a in m.agents], hits=m.thrower.hits, throws=m.thrower.throws,
                err_mean=round(sum(errs) / len(errs), 2) if errs else None,
                err_p95=round(sorted(errs)[int(0.95 * len(errs))], 2) if errs else None)


def run_indep(n, throw, seed):
    m = S.SwarmMission(n=n, seed=seed, throw=throw)
    while not m.finished:
        m.step(DT)
    st = m.stats() if hasattr(m, "stats") else {}
    return dict(ok=m.success, t=round(m.t, 1), min_pair=round(m.min_pair, 2), touch=m.collisions,
                dodges=[a.ctrl.dodges for a in m.agents], hits=m.thrower.hits, throws=m.thrower.throws,
                crashed=any(a.crashed for a in m.agents), reason=m.reason)


def summarize(rows):
    k = len(rows)
    return dict(
        runs=k, ok=sum(r["ok"] for r in rows),
        min_pair=min(r["min_pair"] for r in rows), touch=sum(r["touch"] for r in rows),
        max_dodges=max(max(r["dodges"]) for r in rows), hits=sum(r["hits"] for r in rows),
        t_mean=round(sum(r["t"] for r in rows) / k, 1),
        err_mean=(round(sum(r["err_mean"] for r in rows if r.get("err_mean") is not None) /
                        max(1, sum(1 for r in rows if r.get("err_mean") is not None)), 2)
                  if any(r.get("err_mean") is not None for r in rows) else None))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--only", default="", help="form,formb,indep (padrao: tudo)")
    a = ap.parse_args()
    only = set(a.only.split(",")) if a.only else {"form", "formb", "indep"}
    seeds = (1,) if a.quick else (1, 2, 3)
    goals = GOALS[:2] if a.quick else GOALS
    ns = (4, 6) if a.quick else (3, 4, 6)
    res = {}
    t0 = time.time()
    for n in (ns if "form" in only else ()):
        rows = []
        for g in goals:
            try:
                rows.append(run_form(n, g, False, 1))
            except ValueError as e:
                print("  (pulado)", n, g, e)
        res[f"form n={n}"] = rows
    rows = []
    for g in (goals if "formb" in only else ()):
        for sd in seeds:
            try:
                rows.append(run_form(4, g, True, sd))
            except ValueError:
                pass
    if "formb" in only:
        res["formb n=4 (bolas)"] = rows
    for n in (((4, 6) if a.quick else (3, 4, 5, 6)) if "indep" in only else ()):
        for throw in (False, True):
            res[f"indep n={n} {'bolas' if throw else 'sem bolas'}"] = [run_indep(n, throw, sd) for sd in seeds]
    print(f"mapa={os.environ.get('DRONE_MAP', 'padrao') or 'padrao'}  ({time.time() - t0:.0f} s)")
    print(f"{'cenario':26} {'ok':>5} {'menor':>6} {'toques':>6} {'max_desv':>8} {'acertos':>7} {'t_med':>6} {'err_grade':>9}")
    out = {}
    for k, rows in res.items():
        if not rows:
            continue
        s = summarize(rows)
        out[k] = dict(summary=s, rows=rows)
        print(f"{k:26} {s['ok']:>2}/{s['runs']:<2} {s['min_pair']:>6} {s['touch']:>6} {s['max_dodges']:>8} {s['hits']:>7} {s['t_mean']:>6} {str(s['err_mean']):>9}")
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
