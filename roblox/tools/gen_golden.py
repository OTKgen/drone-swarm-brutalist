#!/usr/bin/env python3
"""Gera roblox/tests/golden.lua: saidas do Python (o nucleo VALIDADO) para o Luau reproduzir.
Rodar da raiz do repositorio:  python3 roblox/tools/gen_golden.py
Cobre: dinamica, A* (os dois mapas), ORCA. (Dodge e enxame: ver gen_golden_dodge.py / testes de comportamento.)"""
import math
import os
import random
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
os.environ.pop("DRONE_MAP", None)

import scene_brutalist  # noqa: E402
import scene_config as cfg  # noqa: E402
from dodge import DodgeController, ThreatTracker  # noqa: E402
from drone_dynamics import DroneParams, PointMassDrone  # noqa: E402
from orca import Neighbor, orca_plane, orca_velocity  # noqa: E402
from planner3d import Planner3D, WaypointFollower, path_length  # noqa: E402


def lua(v, ind=0):
    t = "\t" * (ind + 1)
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return "math.huge" if v == float("inf") else repr(float(v))
    if isinstance(v, str):
        return '"%s"' % v
    if isinstance(v, (list, tuple)):
        if all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v):
            return "{" + ", ".join(lua(x) for x in v) + "}"
        return "{\n" + "".join(t + lua(x, ind + 1) + ",\n" for x in v) + "\t" * ind + "}"
    if isinstance(v, dict):
        return "{\n" + "".join(f"{t}{k} = {lua(x, ind + 1)},\n" for k, x in v.items()) + "\t" * ind + "}"
    raise TypeError(type(v))


def dynamics_cases():
    cases = []
    d = PointMassDrone([1.0, 1.0, 1.5], DroneParams())
    dt = 1 / 60
    plan = [((3.0, 0.0, 0.0), 120), ((0.0, 2.0, 1.0), 120), ((-2.0, -2.0, -1.0), 120), ((0.0, 0.0, 0.0), 60)]
    steps = []
    n = 0
    for v, k in plan:
        for _ in range(k):
            d.step_velocity(v, dt)
            n += 1
            if n % 30 == 0:
                r, p, y = d.attitude_deg()
                steps.append({"n": n, "pos": list(d.pos), "vel": list(d.vel), "yaw": d.yaw_deg, "roll": r, "pitch": p})
    cases.append({"dt": dt, "plan": [{"v": list(v), "k": k} for v, k in plan], "checks": steps})
    return cases


def mk_planner(obs):
    p = Planner3D(cfg.BOUNDS_MIN, cfg.BOUNDS_MAX, resolution=cfg.RESOLUTION, drone_radius=cfg.DRONE_RADIUS,
                  safety=cfg.SAFETY)
    for _, o in obs:
        p.add_obstacle(o)
    return p


def planner_cases():
    out = {}
    maps = {"padrao": cfg.OBSTACLES, "brutalista": scene_brutalist.build()}
    pairs = {
        "padrao": [((1, 1, 1.5), (18, 18, 3)), ((3, 3, 1.5), (18, 5, 4)), ((2, 18, 2), (17, 2, 5)), ((1, 1, 1.5), (9, 16, 6))],
        "brutalista": [((1, 1, 1.5), (18, 18, 3)), ((3, 3, 1.5), (18, 5, 4)), ((2, 18, 2), (17, 2, 5)), ((19, 1, 7), (2, 19, 1.5))],
    }
    rng = random.Random(5)
    for name, obs in maps.items():
        p = mk_planner(obs)
        plans = []
        for s, g in pairs[name]:
            if not (p.is_free(s) and p.is_free(g)):
                print("  (par descartado, ponto nao livre)", name, s, g)
                continue
            path = p.plan(s, g)
            plans.append({"start": list(s), "goal": list(g), "found": path is not None,
                          "length": path_length(path) if path else 0.0, "n": len(path) if path else 0,
                          "path": [list(q) for q in path] if path else []})
        # amostras de is_free / clearance / segment_free
        samples = []
        for _ in range(60):
            q = (rng.uniform(0, 20), rng.uniform(0, 20), rng.uniform(0, 8))
            samples.append({"p": list(q), "free": p.is_free(q), "clear": p.clearance(q)})
        segs = []
        for _ in range(40):
            a = (rng.uniform(0.5, 19.5), rng.uniform(0.5, 19.5), rng.uniform(0.5, 7.5))
            b = (a[0] + rng.uniform(-4, 4), a[1] + rng.uniform(-4, 4), a[2] + rng.uniform(-2, 2))
            segs.append({"a": list(a), "b": list(b), "free": p.segment_free(a, b)})
        # seguidor sobre o primeiro caminho
        path = plans[0]["path"]
        f = WaypointFollower([tuple(q) for q in path], lookahead=2.0, arrive_tol=0.25)
        fol = []
        for i in range(0, len(path) - 1):
            for t in (0.3, 0.8):
                pos = [path[i][k] + (path[i + 1][k] - path[i][k]) * t for k in range(3)]
                fol.append({"pos": pos, "target": list(f.target(tuple(pos))), "done": f.done(tuple(pos))})
        out[name] = {"plans": plans, "samples": samples, "segs": segs, "follower": fol}
    return out


def orca_cases():
    rng = random.Random(7)
    cases = []
    for i in range(80):
        n = rng.choice([1, 1, 2, 3, 4])
        nbs = []
        for _ in range(n):
            d = rng.uniform(0.4, 6.0)
            az, el = rng.uniform(0, 2 * math.pi), rng.uniform(-0.6, 0.6)
            p = (d * math.cos(el) * math.cos(az), d * math.cos(el) * math.sin(az), d * math.sin(el))
            v = (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-1, 1))
            alpha = rng.choice([0.5, 0.5, 1.0])
            nbs.append(Neighbor(p, v, 0.95, alpha))
        # casos simetricos exatos (frente a frente)
        if i % 10 == 0:
            nbs = [Neighbor((4.0, 0.0, 0.0), (-1.5, 0.0, 0.0), 0.95, 0.5)]
        v_own = (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-0.5, 0.5))
        v_pref = (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-1, 1))
        if i % 10 == 0:
            v_own, v_pref = (1.5, 0.0, 0.0), (2.0, 0.0, 0.0)
        walls = []
        for _ in range(rng.choice([0, 0, 1, 2])):
            a = rng.uniform(0, 2 * math.pi)
            nn = (math.cos(a), math.sin(a), 0.0)
            walls.append((nn, rng.uniform(-1.5, 0.8)))
        diag = {"n": len(nbs)}
        v = orca_velocity(v_own, v_pref, 3.0, nbs, tau=2.0, walls=walls, diag=diag)
        cases.append({"v_own": list(v_own), "v_pref": list(v_pref),
                      "nbs": [{"p": list(b.p), "v": list(b.v), "radius": b.radius, "alpha": b.alpha} for b in nbs],
                      "walls": [{"n": list(n), "c": c} for n, c in walls],
                      "out": list(v), "viol_nb": diag["viol_nb"]})
    planes = []
    for _ in range(30):
        d = rng.uniform(0.3, 5.0)
        az, el = rng.uniform(0, 2 * math.pi), rng.uniform(-0.8, 0.8)
        p = (d * math.cos(el) * math.cos(az), d * math.cos(el) * math.sin(az), d * math.sin(el))
        vr = (rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-3, 3))
        u, nrm = orca_plane(p, vr, 0.95, 2.0)
        planes.append({"p": list(p), "v_rel": list(vr), "u": list(u), "n": list(nrm)})
    return cases, planes


def tracker_cases():
    """ThreatTracker: bola com e sem gravidade, observada a 30 Hz com ruido gravado."""
    out = []
    rng = random.Random(3)
    for g in (0.0, 9.81):
        tr = ThreatTracker(gravity=g)
        p0, v0 = (10.0, 5.0, 3.0), (-6.0, 1.0, 2.0)
        obs, checks = [], []
        for i in range(30):
            t = 0.5 + i / 30
            pos = [p0[k] + v0[k] * (t - 0.5) + (0.5 * -g * (t - 0.5) ** 2 if k == 2 else 0.0) + rng.gauss(0, 0.02)
                   for k in range(3)]
            tr.observe(t, [(7, pos, 0.15)])
            obs.append({"t": t, "pos": pos})
            for t_q in (t, t + 0.1):
                a = tr.active(t_q)
                checks.append({"t": t_q, "n": len(a), "pos": list(a[0][1]) if a else [], "vel": list(a[0][2]) if a else []})
        # depois de parar de observar: fica obsoleto
        late = tr.active(obs[-1]["t"] + 0.7)
        out.append({"g": g, "obs": obs, "checks": checks, "late_n": len(late)})
    return out


def dodge_cases():
    """Malha fechada drone + DodgeController + bola reta (gravidade 0) com observacoes gravadas."""
    maps = {"padrao": cfg.OBSTACLES, "brutalista": scene_brutalist.build()}
    scenarios = [("padrao", (2.0, 2.0, 2.0), (17.0, 17.0, 3.0), 200.0, 5.0, 1),
                 ("padrao", (2.0, 15.0, 2.0), (17.0, 3.0, 3.0), 100.0, 15.0, 2),
                 ("brutalista", (1.5, 1.5, 1.5), (18.0, 18.0, 3.0), 215.0, 10.0, 3),
                 ("brutalista", (3.0, 13.0, 5.0), (15.0, 13.0, 4.0), 30.0, 0.0, 4)]
    out = []
    for mapname, start, goal, az_deg, el_deg, seed in scenarios:
        pl = mk_planner(maps[mapname])
        params = DroneParams()
        ctrl = DodgeController(pl, params, gravity=0.0)
        d = PointMassDrone(list(start), params)
        rng = random.Random(seed)
        t0, dt, obs_dt = 1.0, 1 / 60, 1 / 30
        az, el = math.radians(az_deg), math.radians(el_deg)
        # passagem em seco (sem bola) para saber onde o drone estara quando a bola chegar: mira ali
        tf = 10 / 7.0
        dry = PointMassDrone(list(start), params)
        tt = 0.0
        while tt < t0 + tf:
            tt += dt
            vn = [params.kp * (goal[k] - dry.pos[k]) for k in range(3)]
            nn0 = math.sqrt(sum(c * c for c in vn))
            if nn0 > params.max_speed:
                vn = [c * params.max_speed / nn0 for c in vn]
            dry.step_velocity(vn, dt)
        aim = list(dry.pos)
        p0 = [aim[0] + 10 * math.cos(el) * math.cos(az), aim[1] + 10 * math.cos(el) * math.sin(az), aim[2] + 10 * math.sin(el)]
        v0 = [(aim[k] - p0[k]) / tf for k in range(3)]

        def ball(t):
            return [p0[k] + v0[k] * (t - t0) for k in range(3)]

        t, t_obs, obs_rec, samples, n = 0.0, 0.0, [], [], 0
        for step in range(int(7.0 / dt)):
            t += dt
            if t >= t_obs:
                t_obs = t + obs_dt
                if t >= t0:
                    pos = [c + rng.gauss(0, 0.02) for c in ball(t)]
                    ctrl.observe(t, [(0, pos, 0.15)])
                    obs_rec.append({"t": t, "pos": pos})
            v_nom = [params.kp * (goal[k] - d.pos[k]) for k in range(3)]
            nn = math.sqrt(sum(c * c for c in v_nom))
            if nn > params.max_speed:
                v_nom = [c * params.max_speed / nn for c in v_nom]
            v, st = ctrl.update(t, d.pos, d.vel, v_nom)
            d.step_velocity(v, dt)
            n += 1
            if n % 30 == 0:
                samples.append({"n": n, "pos": list(d.pos), "state": st})
        out.append({"map": mapname, "start": list(start), "goal": list(goal), "t0": t0, "dt": dt, "obs_dt": obs_dt,
                    "obs": obs_rec, "samples": samples, "dodges": ctrl.dodges,
                    "log": [x[1].split(" ")[0] for x in ctrl.log]})
    return out


def swarm_cases():
    """Enxame completo SEM bolas (deterministico): resultado do Python para o Luau reproduzir."""
    import json
    import subprocess
    out = []
    for m in ("padrao", "brutalista"):
        for n in (3, 4, 5, 6):
            code = ("import swarm, json;"
                    f"s = swarm.run(n={n}, seed=1, throw=False);"
                    "print(json.dumps(s))")
            env = dict(os.environ, DRONE_MAP=m)
            r = subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True, check=True)
            s = json.loads(r.stdout.strip().splitlines()[-1])
            out.append({"map": m, "n": n, "success": s["success"], "time_s": s["time_s"],
                        "collisions": s["drone_collisions"], "min_pair": s["min_pair_dist_m"],
                        "min_clear": s["min_clearance_m"]})
    return out


def main():
    oc, op = orca_cases()
    data = {"dynamics": dynamics_cases(), "planner": planner_cases(), "orca": oc, "orca_plane": op,
            "tracker": tracker_cases(), "dodge": dodge_cases(),
            "swarm": swarm_cases()}
    txt = "--!nonstrict\n-- GERADO por roblox/tools/gen_golden.py a partir do Python validado. Nao edite.\nreturn " + lua(data) + "\n"
    out = os.path.join(ROOT, "roblox", "tests", "golden.lua")
    with open(out, "w") as f:
        f.write(txt)
    print("ok", out, len(txt) // 1024, "KB")


main()
