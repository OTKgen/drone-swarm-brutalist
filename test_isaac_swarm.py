"""
test_isaac_swarm.py - Testa isaac_swarm.py SEM Isaac Sim (precisa: pip install usd-core).

Cria modulos falsos `isaacsim` e `omni.usd` (stage USD em memoria, SimulationApp de mentira) e roda o
isaac_swarm.py de verdade ate o fim, uma vez por cenario (cada um num processo, porque o mapa e lido na importacao).
Valida a fiacao: N drones, bolas, grade, falha, CSV, summary, USD, codigos de saida e erros de argumento.
NAO valida: renderizacao, GPU, a API real do Isaac Sim 6.2.

    python test_isaac_swarm.py
"""
import csv
import json
import os
import runpy
import subprocess
import sys
import tempfile
import types

HERE = os.path.dirname(os.path.abspath(__file__))
failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


def child(argv):
    """Roda o script dentro de um Isaac de mentira. Executado em subprocesso."""
    from pxr import Usd

    class FakeApp:
        def __init__(self, cfg):
            pass

        def is_running(self):
            return True

        def update(self):
            pass

        def close(self):
            pass

    class FakeCtx:
        stage = None

        def new_stage(self):
            FakeCtx.stage = Usd.Stage.CreateInMemory()

        def get_stage(self):
            return FakeCtx.stage

    isaacsim = types.ModuleType("isaacsim")
    isaacsim.SimulationApp = FakeApp
    omni = types.ModuleType("omni")
    omni_usd = types.ModuleType("omni.usd")
    omni_usd.get_context = lambda: FakeCtx()
    omni.usd = omni_usd
    sys.modules.update({"isaacsim": isaacsim, "omni": omni, "omni.usd": omni_usd})
    sys.argv = ["isaac_swarm.py"] + argv
    try:
        runpy.run_path(os.path.join(HERE, "isaac_swarm.py"), run_name="__main__")
    except SystemExit as e:
        sys.exit(e.code)


def run(extra):
    out = tempfile.mkdtemp()
    p = subprocess.run([sys.executable, os.path.abspath(__file__), "--child", "--out", out] + extra,
                       capture_output=True, text=True, timeout=900)
    return p, out


def scenario(label, extra, n, balls=False, expect_ok=True, failed=(), hits_zero=True):
    print(f"\n[{label}]")
    p, out = run(extra)
    check("codigo de saida " + ("0 (chegaram)" if expect_ok else "1"), p.returncode == (0 if expect_ok else 1),
          f"(codigo {p.returncode})" + ("" if p.returncode in (0, 1) else "\n" + p.stderr[-600:]))
    if p.returncode not in (0, 1):
        return None
    s = json.load(open(os.path.join(out, "swarm_summary.json")))
    check("summary: success", bool(s["success"]) == expect_ok, f"({s['reason']}, t = {s['time_s']} s)")
    check(f"summary: {n} drones", s["drones"] == n)
    check("summary: falhas registradas", s["failed"] == list(failed), f"({s['failed']})")
    rows = list(csv.DictReader(open(os.path.join(out, "swarm_trajectory.csv"))))
    check("CSV tem uma coluna de posicao por drone", all(f"d{i}_x" in rows[0] for i in range(n)) and f"d{n}_x" not in rows[0])
    from pxr import Usd
    stage = Usd.Stage.Open(os.path.join(out, "swarm_scene.usda"))
    check("USD tem os drones e as trilhas",
          all(stage.GetPrimAtPath(f"/World/Drone{i}/Body").IsValid() for i in range(n))
          and stage.GetPrimAtPath(f"/World/Drone{n}").IsValid() is False
          and all(stage.GetPrimAtPath(f"/World/FlightTrail{i}").IsValid() for i in range(n)))
    check("USD " + ("tem" if balls else "nao tem") + " bolas",
          stage.GetPrimAtPath("/World/Balls/Ball0").IsValid() == balls)
    if balls:
        check("lancou bolas", s["balls_thrown"] >= 1, f"({s['balls_thrown']})")
        if hits_zero:
            check("nenhuma bola acertou", s["balls_hit_drone"] == 0)
    check("nenhum toque entre drones", s["drone_collisions"] == 0, f"(menor distancia {s['min_pair_dist_m']} m)")
    return s


def args_error(label, extra, texto):
    print(f"\n[{label}]")
    p, _ = run(extra)
    check("recusa o argumento (codigo 2) e explica", p.returncode == 2 and texto in p.stderr, f"(codigo {p.returncode})")


if __name__ == "__main__":
    if "--child" in sys.argv:
        child([a for a in sys.argv[1:] if a != "--child"])
        sys.exit(0)
    scenario("3 drones, sem bolas (mapa simples)", ["--n", "3", "--no-balls"], 3)
    scenario("4 drones com bolas (mapa simples)", ["--n", "4", "--seed", "2"], 4, balls=True)
    scenario("4 drones, mapa brutalista, sem bolas", ["--n", "4", "--map", "brutalista", "--no-balls"], 4)
    scenario("grade de 4 drones ate (17, 3, 4)", ["--n", "4", "--grid", "17,3,4", "--no-balls"], 4)
    scenario("falha: drone 1 paira aos 3 s, drone 2 cai aos 5 s", ["--n", "4", "--no-balls", "--fail", "1@3", "--fail", "2@5:queda"],
             4, failed=(1, 2))
    args_error("falha com drone que nao existe", ["--n", "3", "--fail", "5@2"], "nao existe")
    args_error("falha mal escrita", ["--n", "3", "--fail", "abc"], "--fail")
    args_error("grade mal escrita", ["--n", "3", "--grid", "1,2"], "x,y,z")
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
