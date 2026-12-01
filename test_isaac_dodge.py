"""
test_isaac_dodge.py - Testa o script do Isaac Sim SEM Isaac Sim (precisa: pip install usd-core).

Cria modulos falsos `isaacsim` e `omni.usd` (stage USD em memoria, SimulationApp de mentira) e roda o
isaac_drone.py de verdade, ate o fim. Valida a fiacao: missao com bolas, desvio, visuais, CSV, summary, USD.
NAO valida: renderizacao, GPU, a API real do Isaac Sim 6.2.

    python test_isaac_dodge.py
"""
import csv
import json
import os
import runpy
import sys
import tempfile
import types

from pxr import Usd

HERE = os.path.dirname(os.path.abspath(__file__))
failures = []


def check(name, cond, info=""):
    print(("  OK   " if cond else "  FALHA"), name, info)
    if not cond:
        failures.append(name)


class FakeApp:
    n = 0

    def __init__(self, cfg):
        pass

    def is_running(self):
        return True

    def update(self):
        FakeApp.n += 1

    def close(self):
        pass


class FakeCtx:
    stage = None

    def new_stage(self):
        FakeCtx.stage = Usd.Stage.CreateInMemory()

    def get_stage(self):
        return FakeCtx.stage


def run_script(extra):
    out = tempfile.mkdtemp()
    isaacsim = types.ModuleType("isaacsim")
    isaacsim.SimulationApp = FakeApp
    omni = types.ModuleType("omni")
    omni_usd = types.ModuleType("omni.usd")
    omni_usd.get_context = lambda: FakeCtx()
    omni.usd = omni_usd
    sys.modules.update({"isaacsim": isaacsim, "omni": omni, "omni.usd": omni_usd})
    old = sys.argv
    sys.argv = ["isaac_drone.py", "--out", out] + extra
    code = None
    try:
        runpy.run_path(os.path.join(HERE, "isaac_drone.py"), run_name="__main__")
    except SystemExit as e:
        code = e.code
    finally:
        sys.argv = old
        sys.modules.pop("mission", None)
    return code, out


def test(extra, label, balls):
    print(f"\n[{label}]")
    code, out = run_script(extra)
    check("termina com codigo 0 (chegou)", code == 0, f"(codigo {code})")
    s = json.load(open(os.path.join(out, "summary.json")))
    check("summary: success", s["success"], f"(t = {s['flight_time_s']} s)")
    rows = list(csv.DictReader(open(os.path.join(out, "trajectory.csv"))))
    check("trajectory.csv com colunas state e balls", "state" in rows[0] and "balls" in rows[0])
    stage = Usd.Stage.Open(os.path.join(out, "drone_scene.usda"))
    has_balls = stage.GetPrimAtPath("/World/Balls/Ball0").IsValid()
    check("USD tem as bolas" if balls else "USD sem bolas", has_balls == balls)
    check("USD tem camera, patins e bateria do drone",
          all(stage.GetPrimAtPath(f"/World/Drone/{n}").IsValid() for n in ("Camera", "Skid0", "Battery")))
    if balls:
        check("lancou bolas", s["balls_thrown"] >= 2, f"({s['balls_thrown']} bolas)")
        check("nenhuma bola acertou o drone", s["balls_hit_drone"] == 0)
        check("desviou ao menos 1 vez e voltou", s["dodges"] >= 1 and any("CRUISE" in l[1] for l in s["dodge_log"]),
              f"({s['dodges']} desvios, desvio max {s['max_detour_m']} m)")
        check("estado DODGE aparece no CSV", any(r["state"] == "DODGE" for r in rows))
        check("folga minima > raio do drone", s["min_clearance_m"] > 0.35, f"({s['min_clearance_m']} m)")
    return s


if __name__ == "__main__":
    test([], "com bolas em arco (padrao)", True)
    test(["--straight", "--seed", "4"], "com bolas em linha reta", True)
    test(["--no-balls"], "sem bolas (A -> B)", False)
    print("\n" + ("TUDO OK" if not failures else f"FALHARAM: {failures}"))
    sys.exit(1 if failures else 0)
